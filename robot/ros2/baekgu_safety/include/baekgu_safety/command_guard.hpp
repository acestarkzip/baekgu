// Velocity command guard: the command, tilt and stop rules of robot/deploy/supervisor.py in C++, without ROS.
// test/test_same_as_python.py feeds both the same random inputs and compares every step.
// NOT here: servo temperature, voltage, load, bus loss, joint tracking and the crouch targets. Those stay in supervisor.py.
// This is not an emergency stop circuit.
#pragma once

#include <array>
#include <optional>

namespace baekgu_safety
{

using Command = std::array<double, 3>;  // vx (m/s), vy (m/s), wz (rad/s)

enum class State { Run, Stand, Sit, Stop };

enum class Reason
{
  None, LinkLost, BadCommand,                             // Run, Stand
  StopButton, LinkGone,                                   // Sit, then Stop
  Cut, BadTime, StaleSensor, BadTilt, BadLoopTime, Tilt, Overrun  // Stop at once
};

const char * name(State s);
const char * name(Reason r);

struct Limits
{
  Command low{-0.2, -0.15, -0.8};
  Command high{0.3, 0.15, 0.8};
  Command accel{0.5, 0.5, 2.0};  // largest change per second
  double cmd_timeout_s = 0.3;
  double sensor_timeout_s = 0.1;
  double max_tilt_rad = 0.6;
  double dt = 0.02;
  int max_overruns = 5;
  double link_gone_s = 10.0;     // link lost this long after it had worked: sit down
  double sit_stand_s = 0.3;
  double sit_time_s = 1.2;
  double sit_hold_s = 0.2;
};

struct Input
{
  double now = 0.0;
  double sensor_time = 0.0;
  double roll = 0.0;
  double pitch = 0.0;
  Command cmd{};
  std::optional<double> cmd_time;  // when the command was SENT, on the same clock as now
  bool stop = false;               // sit down, then stop
  bool cut = false;                // stop at once
  std::optional<double> loop_dt;
  double slow = 1.0;               // 0..1; not a number counts as 0
};

struct Output
{
  State state = State::Stand;
  Command cmd{};
  Reason reason = Reason::None;
};

class CommandGuard
{
public:
  explicit CommandGuard(const Limits & limits = Limits{});
  Output step(const Input & in);
  void reset();  // only a person clears a latched stop

private:
  Command limit(const Command & want, double slow);
  bool link_ok(const Input & in) const;
  bool sit_done(double now);
  Reason bad_input(const Input & in) const;

  Limits limits_;
  Command cmd_{};
  int overruns_ = 0;
  Reason stopped_ = Reason::None;
  Reason sitting_ = Reason::None;
  std::optional<double> zero_since_, lowering_since_, link_ok_time_;
};

}  // namespace baekgu_safety
