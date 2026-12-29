#include "baekgu_safety/command_guard.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace baekgu_safety
{

const char * name(State s)
{
  switch (s) {
    case State::Run: return "RUN";
    case State::Stand: return "STAND";
    case State::Sit: return "SIT";
    case State::Stop: return "STOP";
  }
  return "STOP";
}

const char * name(Reason r)
{
  switch (r) {
    case Reason::None: return "none";
    case Reason::LinkLost: return "link_lost";
    case Reason::BadCommand: return "bad_command";
    case Reason::StopButton: return "stop_button";
    case Reason::LinkGone: return "link_gone";
    case Reason::Cut: return "cut";
    case Reason::BadTime: return "bad_time";
    case Reason::StaleSensor: return "stale_sensor";
    case Reason::BadTilt: return "bad_tilt";
    case Reason::BadLoopTime: return "bad_loop_time";
    case Reason::Tilt: return "tilt";
    case Reason::Overrun: return "overrun";
  }
  return "none";
}

static bool finite(const Command & c)
{
  return std::all_of(c.begin(), c.end(), [](double v) {return std::isfinite(v);});
}

CommandGuard::CommandGuard(const Limits & limits)
: limits_(limits)
{
  bool ok = finite(limits.low) && finite(limits.high) && finite(limits.accel) && limits.max_overruns > 0;
  for (int k = 0; k < 3; ++k) {
    ok = ok && limits.low[k] <= 0.0 && limits.high[k] >= 0.0 && limits.accel[k] > 0.0;  // zero must stay reachable
  }
  for (double v : {limits.cmd_timeout_s, limits.sensor_timeout_s, limits.max_tilt_rad, limits.dt, limits.link_gone_s,
      limits.sit_stand_s, limits.sit_time_s, limits.sit_hold_s})
  {
    ok = ok && std::isfinite(v) && v > 0.0;
  }
  if (!ok) {
    throw std::invalid_argument("command guard limits: every range must include 0, every time and rate must be positive");
  }
}

void CommandGuard::reset()
{
  cmd_ = {};
  overruns_ = 0;
  stopped_ = sitting_ = Reason::None;
  zero_since_.reset();
  lowering_since_.reset();
  link_ok_time_.reset();
}

Command CommandGuard::limit(const Command & want, double slow)
{
  for (int k = 0; k < 3; ++k) {
    const double target = std::min(limits_.high[k], std::max(limits_.low[k], want[k])) * slow;
    const double step = limits_.accel[k] * limits_.dt;
    cmd_[k] += std::max(-step, std::min(step, target - cmd_[k]));
  }
  return cmd_;
}

bool CommandGuard::link_ok(const Input & in) const
{
  // abs: a time from the future means a wrong clock, and would never look stale
  return in.cmd_time && std::abs(in.now - *in.cmd_time) <= limits_.cmd_timeout_s && finite(in.cmd);
}

bool CommandGuard::sit_done(double now)
{
  const Command c = limit({}, 1.0);
  if (c[0] != 0.0 || c[1] != 0.0 || c[2] != 0.0) {
    return false;                                         // still slowing down
  }
  if (!zero_since_) {
    zero_since_ = now;
  }
  if (now - *zero_since_ < limits_.sit_stand_s) {
    return false;
  }
  if (!lowering_since_) {
    lowering_since_ = now;
  }
  return now - *lowering_since_ >= limits_.sit_time_s + limits_.sit_hold_s;
}

Reason CommandGuard::bad_input(const Input & in) const
{
  if (!std::isfinite(in.now) || !std::isfinite(in.sensor_time)) {
    return Reason::BadTime;
  }
  if (std::abs(in.now - in.sensor_time) > limits_.sensor_timeout_s) {
    return Reason::StaleSensor;
  }
  if (!std::isfinite(in.roll) || !std::isfinite(in.pitch)) {
    return Reason::BadTilt;
  }
  if (in.loop_dt && !std::isfinite(*in.loop_dt)) {
    return Reason::BadLoopTime;
  }
  return Reason::None;
}

Output CommandGuard::step(const Input & in)
{
  if (stopped_ != Reason::None) {
    return {State::Stop, {}, stopped_};
  }
  Reason soft = in.stop ? Reason::StopButton : Reason::None;   // ends in Sit
  Reason hard = in.cut ? Reason::Cut : Reason::None;           // ends in Stop
  if (hard == Reason::None) {
    hard = bad_input(in);
    if (hard != Reason::None && in.stop) {
      hard = soft;
    }
  }
  if (hard == Reason::None &&
    (std::abs(in.roll) > limits_.max_tilt_rad || std::abs(in.pitch) > limits_.max_tilt_rad))
  {
    hard = Reason::Tilt;
  }
  if (hard == Reason::None && in.loop_dt) {
    overruns_ = *in.loop_dt > 2 * limits_.dt ? overruns_ + 1 : 0;
    if (overruns_ >= limits_.max_overruns) {
      hard = Reason::Overrun;
    }
  }
  if (soft == Reason::None && link_ok_time_ && std::isfinite(in.now) &&
    in.now - *link_ok_time_ >= limits_.link_gone_s && !link_ok(in))
  {
    soft = Reason::LinkGone;
  }
  if (hard == Reason::None && (soft != Reason::None || sitting_ != Reason::None)) {
    if (sitting_ == Reason::None) {
      sitting_ = soft;
    }
    if (!sit_done(in.now)) {
      return {State::Sit, cmd_, sitting_};
    }
    hard = sitting_;
  }
  if (hard != Reason::None) {
    stopped_ = hard;
    cmd_ = {};
    return {State::Stop, {}, hard};
  }
  // written so that a NaN time also counts as lost
  if (!in.cmd_time || !(std::abs(in.now - *in.cmd_time) <= limits_.cmd_timeout_s)) {
    return {State::Stand, limit({}, 1.0), Reason::LinkLost};
  }
  if (!finite(in.cmd)) {
    return {State::Stand, limit({}, 1.0), Reason::BadCommand};
  }
  link_ok_time_ = in.cmd_time;
  const double slow = std::isfinite(in.slow) ? std::min(1.0, std::max(0.0, in.slow)) : 0.0;
  return {State::Run, limit(in.cmd, slow), Reason::None};
}

}  // namespace baekgu_safety
