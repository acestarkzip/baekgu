// Reproducible planar benchmark of the existing controller and command guard.
// This is a numerical point/disk model, NOT ROS, MuJoCo, Isaac or hardware.
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>

#include "baekgu_safety/command_guard.hpp"
#include "baekgu_swarm_ros2/brake_aware.hpp"
#include "baekgu_swarm_ros2/controller.hpp"

namespace {
constexpr int kRobots = 3;
constexpr double kDt = 0.02;
constexpr double kMinimum = 0.6;  // disks of radius 0.3 m, not robot geometry
constexpr double kAlpha = 1.0;
constexpr double kGoalTolerance = 0.12;
constexpr double kDuration = 30.0;
constexpr double kStillSpeed = 0.01;
constexpr double kStillSeconds = 3.0;
constexpr double kEps = 1e-9;
using baekgu_swarm::State;
using baekgu_swarm::Goal;

double norm(double x, double y) { return std::hypot(x, y); }

struct Result {
  bool arrived{false}, collided{false}, stationary_deadlock{false};
  double elapsed{0}, min_distance{std::numeric_limits<double>::infinity()};
  double max_guard_difference{0}, compute_us_per_tick{0};
  std::size_t ticks{0}, constraints{0}, raw_violation{0};
  std::size_t guard_violation{0}, pair_violation{0}, infeasible{0};
};

Result run(unsigned seed, bool avoidance, bool use_guard, double cbf_distance, bool brake_aware) {
  std::mt19937 gen(seed);
  std::uniform_real_distribution<double> jitter(-0.04, 0.04);
  std::array<State, kRobots> state{{
      {-1.4, -0.15 + jitter(gen), 0, 0, 0},
      {0.0 + jitter(gen), -1.4, 0, 0, 0},
      {1.4, 0.15 + jitter(gen), 0, 0, 0}}};
  const std::array<Goal, kRobots> goals{{{1.4, -0.15}, {0.0, 1.4}, {-1.4, 0.15}}};
  std::array<baekgu_safety::CommandGuard, kRobots> guards;
  Result result;
  double no_motion = 0;
  std::chrono::nanoseconds calculation{};
  for (int step = 0; step < static_cast<int>(kDuration / kDt); ++step) {
    const double t = step * kDt;
    std::array<baekgu_swarm::Command, kRobots> raw{}, applied{};
    std::array<bool, kRobots> has_solution{};
    const auto start = std::chrono::steady_clock::now();
    for (int i = 0; i < kRobots; ++i) {
      std::vector<State> neighbors;
      if (avoidance) {
        for (int j = 0; j < kRobots; ++j) if (i != j) neighbors.push_back(state[j]);
      }
      const auto out = brake_aware
          ? baekgu_swarm::calculate_brake_aware(state[i], goals[i], neighbors)
          : baekgu_swarm::calculate(state[i], goals[i], neighbors, cbf_distance, kAlpha);
      if (out.result != baekgu_swarm::Result::ok) ++result.infeasible;
      has_solution[i] = out.result == baekgu_swarm::Result::ok;
      raw[i] = out.command;  // calculate() already returns zero if infeasible
      baekgu_safety::Input in;
      in.now = t;
      in.sensor_time = t;
      in.cmd_time = t;
      in.loop_dt = kDt;
      in.cmd = {raw[i].vx, raw[i].vy, raw[i].wz};
      if (use_guard) {
        const auto after = guards[i].step(in);
        applied[i] = {after.cmd[0], after.cmd[1], after.cmd[2]};
      } else {
        applied[i] = raw[i];
      }
      result.max_guard_difference = std::max(
          result.max_guard_difference, norm(raw[i].vx - applied[i].vx, raw[i].vy - applied[i].vy));
    }
    calculation += std::chrono::steady_clock::now() - start;
    ++result.ticks;

    // With yaw=0, commands and state velocities share the world frame.
    // Each check uses exactly the neighbor velocity snapshot the CBF saw.
    if (avoidance) {
      for (int i = 0; i < kRobots; ++i) {
        if (!has_solution[i]) continue;  // no valid CBF output to compare
        for (int j = 0; j < kRobots; ++j) {
          if (i == j) continue;
          const double px = state[i].x - state[j].x, py = state[i].y - state[j].y;
          const double h = px * px + py * py - cbf_distance * cbf_distance;
          auto residual = [&](const baekgu_swarm::Command & command) {
            return 2 * (px * (command.vx - state[j].vx) + py * (command.vy - state[j].vy)) + kAlpha * h;
          };
          ++result.constraints;
          if (residual(raw[i]) < -kEps) ++result.raw_violation;
          if (residual(applied[i]) < -kEps) ++result.guard_violation;
          // Both agents act at once. Their actual new velocity may differ
          // from the previous neighbor velocity used in the CBF calculation.
          if (2 * (px * (applied[i].vx - applied[j].vx) +
                   py * (applied[i].vy - applied[j].vy)) + kAlpha * h < -kEps)
            ++result.pair_violation;
        }
      }
    }
    bool all_arrived = true;
    double max_speed = 0;
    for (int i = 0; i < kRobots; ++i) {
      state[i].vx = applied[i].vx;
      state[i].vy = applied[i].vy;
      state[i].x += kDt * state[i].vx;
      state[i].y += kDt * state[i].vy;
      all_arrived = all_arrived && norm(state[i].x - goals[i].x, state[i].y - goals[i].y) <= kGoalTolerance;
      max_speed = std::max(max_speed, norm(state[i].vx, state[i].vy));
    }
    for (int i = 0; i < kRobots; ++i) for (int j = i + 1; j < kRobots; ++j) {
      const double d = norm(state[i].x - state[j].x, state[i].y - state[j].y);
      result.min_distance = std::min(result.min_distance, d);
      if (d < kMinimum) result.collided = true; // overlap is detected, not physically resolved
    }
    result.elapsed = (step + 1) * kDt;
    if (all_arrived) { result.arrived = true; break; }
    no_motion = max_speed < kStillSpeed ? no_motion + kDt : 0;
    if (no_motion >= kStillSeconds) { result.stationary_deadlock = true; break; }
  }
  result.compute_us_per_tick =
      std::chrono::duration<double, std::micro>(calculation).count() / result.ticks;
  return result;
}
}  // namespace

int main(int argc, char ** argv) {
  try {
    if (argc != 3) throw std::invalid_argument("usage: crossing_eval FIRST_SEED TRIALS");
    std::size_t used_seed = 0, used_trials = 0;
    const std::string seed_text(argv[1]), trials_text(argv[2]);
    const unsigned long seed = std::stoul(seed_text, &used_seed);
    const unsigned long trials = std::stoul(trials_text, &used_trials);
    if (used_seed != seed_text.size() || used_trials != trials_text.size())
      throw std::invalid_argument("seed and trials must be whole numbers");
    if (seed > 1000000000UL || trials < 1 || trials > 1000 || seed + trials > 1000000000UL)
      throw std::invalid_argument("seed must be 0..1e9; trials must be 1..1000");
    std::cout << "seed,mode,arrived,disk_overlap,success,stationary_deadlock,elapsed_s,"
                 "min_center_distance_m,raw_constraint_violations,guard_constraint_violations,pair_constraint_violations,"
                 "constraint_samples,infeasible_outputs,max_guard_delta_mps,compute_us_per_tick\n";
    std::cout << std::fixed << std::setprecision(6);
    for (unsigned long i = 0; i < trials; ++i) for (int mode = 0; mode < 5; ++mode) {
      const bool avoidance = mode != 0;
      const bool use_guard = mode != 2;
      const double cbf_distance = mode == 3 ? kMinimum + 0.05 : kMinimum;
      const auto x = run(static_cast<unsigned>(seed + i), avoidance, use_guard, cbf_distance, mode == 4);
      const char * mode_name = mode == 0 ? "no_avoid_guard" : mode == 1 ? "cbf_guard"
                                          : mode == 2 ? "cbf_no_guard" : mode == 3 ? "cbf_guard_margin05" : "brake_aware_guard";
      std::cout << seed + i << ',' << mode_name << ',' << x.arrived << ','
                << x.collided << ',' << (x.arrived && !x.collided) << ',' << x.stationary_deadlock
                << ',' << x.elapsed << ',' << x.min_distance << ',' << x.raw_violation << ','
                << x.guard_violation << ',' << x.pair_violation << ',' << x.constraints << ',' << x.infeasible << ','
                << x.max_guard_difference << ',' << x.compute_us_per_tick << '\n';
    }
  } catch (const std::exception & e) {
    std::cerr << e.what() << '\n';
    return EXIT_FAILURE;
  }
}
