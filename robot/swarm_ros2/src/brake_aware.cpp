#include "baekgu_swarm_ros2/brake_aware.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace baekgu_swarm {
namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr int kPreferredX = 21, kPreferredY = 13;  // grid over the whole command range
constexpr int kStepGrid = 5;                       // grid over what the guard can reach in one step
constexpr int kMaxSteps = 1000;
struct Vec { double x, y; };

Vec to_body(Vec v, double c, double s) { return {c * v.x + s * v.y, -s * v.x + c * v.y}; }
Vec to_world(Vec v, double c, double s) { return {c * v.x - s * v.y, s * v.x + c * v.y}; }
double toward_zero(double v, double step) { return v > step ? v - step : v < -step ? v + step : 0.0; }

// Displacement in the body frame after 1..steps guard steps: first `v`, then braking. The heading is held.
void brake_path(Vec v, double step, double dt, int steps, std::vector<Vec> & out) {
  out.resize(static_cast<std::size_t>(steps));
  Vec p{0, 0};
  for (auto & point : out) {
    p = {p.x + dt * v.x, p.y + dt * v.y};
    point = p;
    v = {toward_zero(v.x, step), toward_zero(v.y, step)};
  }
}
struct Halfspace { double a, b, c; std::size_t step; };  // a*dx + b*dy >= c for the body displacement at that step
}  // namespace

bool valid_config(const BrakeAwareConfig & c) {
  for (double v : {c.minimum_distance, c.accel, c.dt, c.goal_gain, c.horizon_s})
    if (!std::isfinite(v) || v <= 0 || v > 1e6) return false;
  for (double v : {c.margin, c.plan_extra, c.conflict_weight, c.side_weight, c.wait_weight})
    if (!std::isfinite(v) || v < 0 || v > 1e6) return false;
  if (!std::isfinite(c.speed_ratio) || c.speed_ratio < 0.1 || c.speed_ratio > 2) return false;
  return kMaxVx / (c.accel * c.dt) < kMaxSteps - 3;
}

double SpeedRatio::update(double cmd_vx, double cmd_vy, double vx, double vy, double dt) {
  constexpr double kSlowest = 0.05, kTime = 1.0;  // m/s, s
  const double commanded = std::hypot(cmd_vx, cmd_vy);
  if (!std::isfinite(commanded) || !std::isfinite(vx) || !std::isfinite(vy) || !std::isfinite(dt) || dt <= 0 ||
      commanded < kSlowest) return value_;
  const double ratio = (cmd_vx * vx + cmd_vy * vy) / (commanded * commanded);
  value_ += std::min(1.0, dt / kTime) * (std::clamp(ratio, 0.3, 1.2) - value_);
  return value_;
}

ControlOutput calculate_brake_aware(const State & self, const Goal & goal, const std::vector<State> & neighbors,
                                    const BrakeAwareConfig & cfg) {
  if (!valid_config(cfg) || !finite_state(self) || !std::isfinite(goal.x) || !std::isfinite(goal.y) ||
      std::abs(goal.x) > 1e6 || std::abs(goal.y) > 1e6) return {};
  for (const auto & n : neighbors) if (!finite_state(n)) return {};

  const double c = std::cos(self.yaw), s = std::sin(self.yaw);
  const double step = cfg.accel * cfg.dt, distance = cfg.minimum_distance + cfg.margin;
  const Vec now = to_body({self.vx, self.vy}, c, s);
  const Vec rest{toward_zero(now.x, step), toward_zero(now.y, step)};  // braking: always allowed

  // Preferred velocity: toward the goal, but not into a conflict within the horizon.
  const Vec to_goal = to_body({goal.x - self.x, goal.y - self.y}, c, s);
  const Vec target{std::clamp(cfg.goal_gain * to_goal.x, kMinVx, kMaxVx),
                   std::clamp(cfg.goal_gain * to_goal.y, kMinVy, kMaxVy)};
  std::vector<std::array<Vec, 2>> seen;  // neighbour in the body frame: position, velocity
  for (const auto & n : neighbors)
    seen.push_back({to_body({n.x - self.x, n.y - self.y}, c, s), to_body({n.vx, n.vy}, c, s)});
  const double clear = distance + cfg.plan_extra;
  const double wanted = std::hypot(target.x, target.y);
  auto cost = [&](Vec u) {
    double total = std::hypot(u.x - target.x, u.y - target.y);
    if (wanted > 1e-9) total += cfg.wait_weight * std::min(1.0, wanted / kMaxVy) * std::max(0.0, 1.0 - std::hypot(u.x, u.y) / std::min(wanted, kMaxVy));
    for (const auto & [r, v] : seen) {
      const Vec w{cfg.speed_ratio * u.x - v.x, cfg.speed_ratio * u.y - v.y};
      const double speed2 = w.x * w.x + w.y * w.y, closing = r.x * w.x + r.y * w.y;
      if (closing <= 0 || speed2 < 1e-12) continue;
      const double cross = r.x * w.y - r.y * w.x;  // same sign for both robots; < 0 passes on the right
      const double gap2 = r.x * r.x + r.y * r.y - clear * clear;
      const double root = closing * closing - speed2 * gap2;
      if (root <= 0) continue;                     // passes clear
      const double when = gap2 <= 0 ? 0.0 : (closing - std::sqrt(root)) / speed2;
      if (when >= cfg.horizon_s) continue;
      total += cfg.conflict_weight * (1.0 - when / cfg.horizon_s);
      if (cross > 0) total += cfg.side_weight;
    }
    return total;
  };
  Vec preferred = target;
  double best = cost(target);
  for (int i = 0; i < kPreferredX; ++i) for (int j = 0; j < kPreferredY; ++j) {
    const Vec u{kMinVx + (kMaxVx - kMinVx) * i / (kPreferredX - 1), kMinVy + (kMaxVy - kMinVy) * j / (kPreferredY - 1)};
    const double value = cost(u);
    if (value < best - 1e-12) { best = value; preferred = u; }
  }

  // Own side of the middle line between both braking paths, for every step until both stand still.
  double fastest = std::max(std::abs(now.x), std::abs(now.y)) + step;
  std::vector<Vec> theirs;
  for (const auto & n : neighbors) {
    const Vec v = to_body({n.vx, n.vy}, std::cos(n.yaw), std::sin(n.yaw));
    fastest = std::max({fastest, std::abs(v.x), std::abs(v.y)});
  }
  const int steps = static_cast<int>(std::min<double>(kMaxSteps, std::ceil(fastest / step) + 1));
  std::vector<Vec> mine;
  brake_path(rest, step, cfg.dt, steps, mine);
  std::vector<Halfspace> sides;
  for (const auto & n : neighbors) {
    const double nc = std::cos(n.yaw), ns = std::sin(n.yaw);
    const Vec v = to_body({n.vx, n.vy}, nc, ns);
    brake_path({toward_zero(v.x, step), toward_zero(v.y, step)}, step, cfg.dt, steps, theirs);
    for (std::size_t k = 0; k < mine.size(); ++k) {
      const Vec w = to_world(theirs[k], nc, ns);
      const Vec other = to_body({n.x + w.x - self.x, n.y + w.y - self.y}, c, s);
      const Vec d{mine[k].x - other.x, mine[k].y - other.y};
      const double length = std::hypot(d.x, d.y);
      if (length < 1e-6) return {{0, 0, 0}, Result::infeasible};
      const double a = d.x / length, b = d.y / length;
      // Already too close (a late or wrong state): never closer than braking would bring us, so apart is still allowed.
      const double keep = 0.5 * std::min(distance, length);
      sides.push_back({a, b, a * 0.5 * (mine[k].x + other.x) + b * 0.5 * (mine[k].y + other.y) + keep, k});
    }
  }

  // The best velocity the guard can really deliver in one step.
  auto axis = [&](double v, double want, double low, double high, std::array<double, kStepGrid + 2> & out) {
    const double from = std::max(low, v - step), to = std::min(high, v + step);
    if (from > to) { out.fill(toward_zero(v, step)); return; }  // outside the range: only braking
    for (int i = 0; i < kStepGrid; ++i) out[i] = from + (to - from) * i / (kStepGrid - 1);
    out[kStepGrid] = std::clamp(want, from, to);
    out[kStepGrid + 1] = toward_zero(v, step);
  };
  std::array<double, kStepGrid + 2> xs{}, ys{};
  axis(now.x, preferred.x, kMinVx, kMaxVx, xs);
  axis(now.y, preferred.y, kMinVy, kMaxVy, ys);
  Vec chosen = rest;
  double chosen_cost = std::hypot(rest.x - preferred.x, rest.y - preferred.y);
  std::vector<Vec> path;
  for (double x : xs) for (double y : ys) {
    const double value = std::hypot(x - preferred.x, y - preferred.y);
    if (value >= chosen_cost - 1e-12) continue;
    brake_path({x, y}, step, cfg.dt, steps, path);
    const bool ok = std::all_of(sides.begin(), sides.end(), [&](const Halfspace & h) {
      return h.a * path[h.step].x + h.b * path[h.step].y >= h.c - 1e-9;
    });
    if (ok) { chosen = {x, y}; chosen_cost = value; }
  }
  const double yaw_error = std::remainder(-self.yaw, 2 * kPi);
  return {{std::clamp(chosen.x, kMinVx, kMaxVx), std::clamp(chosen.y, kMinVy, kMaxVy),
           std::clamp(yaw_error, kMinWz, kMaxWz)}, Result::ok};
}
}  // namespace baekgu_swarm
