#pragma once

#include <vector>

#include "baekgu_swarm_ros2/controller.hpp"

namespace baekgu_swarm {

// Avoidance that knows the acceleration limit of the command guard behind it.
//
// Safety: every robot works out, from the same shared states, where it and each neighbour would be at every future
// step if both braked now. Between the two braking positions of one step lies a middle line; each robot may only
// choose a velocity whose "one step, then brake" path stays on its own side by half the distance. Two robots that
// both do this keep the distance, and braking always stays allowed, so there is always a next step.
// This holds for ideal kinematic robots with exact, simultaneous states and the same rule on both sides. It does NOT
// cover message delay, position error, walking or contact: `margin` has to pay for those and must be tested.
//
// Progress: a preferred velocity is picked from the whole command range by looking for conflicts within `horizon_s`,
// with a small preference for passing on the right, the same side for both robots.
struct BrakeAwareConfig {
  double minimum_distance{0.6};  // m, between centres
  double margin{0.02};           // m, added to minimum_distance
  double accel{0.5};             // m/s^2 per body axis, as Limits::accel of baekgu_safety
  double dt{0.02};               // s, step of the command guard
  double goal_gain{0.6};         // 1/s
  double horizon_s{8.0};         // s, how far ahead conflicts count
  double plan_extra{0.05};        // m, room left when choosing a way round; not a safety distance
  double conflict_weight{0.3};
  double side_weight{0.2};       // preference for passing on the right
  double wait_weight{0.15};      // cost of standing still while the goal is far; else waiting behind a parked robot is cheapest
  double speed_ratio{1.0};       // measured speed / commanded speed of the own body; only used to look ahead
};

// How much of its commanded speed the own body really reaches, smoothed. A walking robot is slower than its command; a plan
// with the commanded speed passes too early in front of others. Unknown (standing, starting) = the last value, at first 1.
class SpeedRatio {
 public:
  // Both velocities in the same frame. Only the part of the measured one along the command counts.
  double update(double cmd_vx, double cmd_vy, double vx, double vy, double dt);
  double value() const { return value_; }
 private:
  double value_{1.0};
};

ControlOutput calculate_brake_aware(const State & self, const Goal & goal, const std::vector<State> & neighbors,
                                    const BrakeAwareConfig & config = BrakeAwareConfig{});
bool valid_config(const BrakeAwareConfig & config);

}  // namespace baekgu_swarm
