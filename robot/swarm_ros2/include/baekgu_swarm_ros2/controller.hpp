#pragma once

#include <cstdint>
#include <vector>

namespace baekgu_swarm {

// Positions and velocities are in a common world frame; yaw is radians.
struct State {
  double x{0.0};
  double y{0.0};
  double vx{0.0};
  double vy{0.0};
  double yaw{0.0};
};
struct Goal { double x{0.0}; double y{0.0}; };
struct Command { double vx{0.0}; double vy{0.0}; double wz{0.0}; };
enum class Result { ok, invalid_input, infeasible };
struct ControlOutput { Command command; Result result{Result::invalid_input}; };

// Same body-frame bounds as isaac_lab/swarm/swarm_core.py LOW/HIGH.
constexpr double kMinVx = -0.2, kMaxVx = 0.3;
constexpr double kMinVy = -0.15, kMaxVy = 0.15;
constexpr double kMinWz = -0.8, kMaxWz = 0.8;
constexpr std::int64_t kTimeoutNs = 300000000;
constexpr std::int64_t kClockAheadNs = 50000000;  // a sender's clock may be this far ahead

// Non-reciprocal, velocity-level CBF for ideal holonomic point robots. It
// predicts each neighbour using its last reported velocity. No collision or
// physical-safety guarantee follows when the assumptions do not hold.
ControlOutput calculate(const State & self, const Goal & goal,
                        const std::vector<State> & neighbors,
                        double minimum_distance = 0.6, double alpha = 1.0,
                        double goal_gain = 0.6);
bool finite_state(const State & state);

// Freshness requires both a recent source stamp in ROS time and recent arrival
// in a steady monotonic clock. A late, repeated, overtaken or far-future packet is
// ignored: the last good state stays usable until its own timeout, so one odd packet
// does not stop a robot, and a stream of odd packets still does. A state with broken
// numbers or a steady clock running backwards invalidates the cache at once.
class FreshState {
 public:
  explicit FreshState(std::int64_t timeout_ns = kTimeoutNs);
  bool ingest(const State & state, std::int64_t source_ns,
              std::int64_t ros_now_ns, std::int64_t steady_now_ns);
  bool fresh(std::int64_t ros_now_ns, std::int64_t steady_now_ns) const;
  const State & state() const { return state_; }
  void invalidate() { valid_ = false; }
 private:
  std::int64_t timeout_ns_;
  std::int64_t last_stamp_ns_{-1};
  std::int64_t arrival_ns_{-1};
  State state_{};
  bool valid_{false};
};

}  // namespace baekgu_swarm
