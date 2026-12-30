#include "baekgu_swarm_ros2/controller.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace baekgu_swarm {
namespace {
struct Vec { double x, y; };
struct Halfspace { double a, b, c; };  // a*x + b*y >= c
constexpr double kEps = 1e-10;
constexpr double kPi = 3.14159265358979323846;

bool reasonable(double x) { return std::isfinite(x) && std::abs(x) <= 1e6; }
Vec to_body(Vec v, double yaw) {
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c * v.x + s * v.y, -s * v.x + c * v.y};
}
bool feasible(Vec v, const std::vector<Halfspace> & bounds) {
  if (!std::isfinite(v.x) || !std::isfinite(v.y)) return false;
  for (const auto & h : bounds) {
    if (h.a * v.x + h.b * v.y < h.c - kEps) return false;
  }
  return true;
}
}  // namespace

bool finite_state(const State & s) {
  return reasonable(s.x) && reasonable(s.y) && reasonable(s.vx) &&
         reasonable(s.vy) && reasonable(s.yaw);
}

ControlOutput calculate(const State & self, const Goal & goal,
                        const std::vector<State> & neighbors,
                        double minimum_distance, double alpha, double goal_gain) {
  if (!finite_state(self) || !reasonable(goal.x) || !reasonable(goal.y) ||
      !reasonable(minimum_distance) || minimum_distance <= 0 ||
      !reasonable(alpha) || alpha <= 0 || !reasonable(goal_gain) || goal_gain <= 0) {
    return {};
  }
  // Box bounds are expressed in the same body frame as the published command.
  std::vector<Halfspace> constraints{{1, 0, kMinVx}, {-1, 0, -kMaxVx},
                                     {0, 1, kMinVy}, {0, -1, -kMaxVy}};
  const Vec desired = to_body({goal.x - self.x, goal.y - self.y}, self.yaw);
  const Vec target{std::clamp(goal_gain * desired.x, kMinVx, kMaxVx),
                   std::clamp(goal_gain * desired.y, kMinVy, kMaxVy)};
  for (const auto & n : neighbors) {
    if (!finite_state(n)) return {};
    const Vec p = to_body({self.x - n.x, self.y - n.y}, self.yaw);
    const Vec v = to_body({n.vx, n.vy}, self.yaw);
    const double h = p.x * p.x + p.y * p.y - minimum_distance * minimum_distance;
    const Halfspace bound{2 * p.x, 2 * p.y, 2 * (p.x * v.x + p.y * v.y) - alpha * h};
    if (!std::isfinite(bound.a) || !std::isfinite(bound.b) || !std::isfinite(bound.c)) return {};
    constraints.push_back(bound);
  }

  // The closest point in a 2-D convex polygon is either the target, a
  // projection onto an edge, or a vertex. This avoids external QP solvers.
  Vec best{};
  double best_cost = std::numeric_limits<double>::infinity();
  auto consider = [&](Vec candidate) {
    if (!feasible(candidate, constraints)) return;
    const double dx = candidate.x - target.x, dy = candidate.y - target.y;
    const double cost = dx * dx + dy * dy;
    if (cost < best_cost) { best = candidate; best_cost = cost; }
  };
  consider(target);
  for (const auto & h : constraints) {
    const double norm = h.a * h.a + h.b * h.b;
    if (norm <= kEps) continue;
    const double correction = (h.c - h.a * target.x - h.b * target.y) / norm;
    consider({target.x + correction * h.a, target.y + correction * h.b});
  }
  for (std::size_t i = 0; i < constraints.size(); ++i) {
    for (std::size_t j = i + 1; j < constraints.size(); ++j) {
      const auto & a = constraints[i];
      const auto & b = constraints[j];
      const double det = a.a * b.b - b.a * a.b;
      if (std::abs(det) <= kEps) continue;
      consider({(a.c * b.b - b.c * a.b) / det, (a.a * b.c - b.a * a.c) / det});
    }
  }
  if (!std::isfinite(best_cost)) return {{0, 0, 0}, Result::infeasible};
  best.x = std::clamp(best.x, kMinVx, kMaxVx);
  best.y = std::clamp(best.y, kMinVy, kMaxVy);
  if (!feasible(best, constraints)) return {{0, 0, 0}, Result::infeasible};
  // Face world yaw zero; x/y remain independently controlled in body frame.
  const double yaw_error = std::remainder(-self.yaw, 2 * kPi);
  return {{best.x, best.y, std::clamp(yaw_error, kMinWz, kMaxWz)}, Result::ok};
}

FreshState::FreshState(std::int64_t timeout_ns) : timeout_ns_(timeout_ns) {}
bool FreshState::ingest(const State & state, std::int64_t source_ns,
                        std::int64_t ros_now_ns, std::int64_t steady_now_ns) {
  if (timeout_ns_ <= 0 || !finite_state(state) || source_ns < 0 || ros_now_ns < 0 ||
      steady_now_ns < 0 || (arrival_ns_ >= 0 && steady_now_ns < arrival_ns_)) {
    valid_ = false;
    return false;
  }
  if (source_ns - ros_now_ns > kClockAheadNs || ros_now_ns - source_ns >= timeout_ns_ ||
      source_ns <= last_stamp_ns_) return false;  // ignored; the last good state keeps its own age
  state_ = state;
  last_stamp_ns_ = source_ns;
  arrival_ns_ = steady_now_ns;
  valid_ = true;
  return true;
}
bool FreshState::fresh(std::int64_t ros_now_ns, std::int64_t steady_now_ns) const {
  return valid_ && timeout_ns_ > 0 && last_stamp_ns_ - ros_now_ns <= kClockAheadNs &&
         steady_now_ns >= arrival_ns_ && ros_now_ns - last_stamp_ns_ < timeout_ns_ &&
         steady_now_ns - arrival_ns_ < timeout_ns_;
}
}  // namespace baekgu_swarm
