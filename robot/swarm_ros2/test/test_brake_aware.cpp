#include <algorithm>
#include <cmath>
#include <limits>
#include <random>
#include <vector>
#include <gtest/gtest.h>

#include "baekgu_safety/command_guard.hpp"
#include "baekgu_swarm_ros2/brake_aware.hpp"

using namespace baekgu_swarm;

namespace {
constexpr double kDt = 0.02;
double apart(const State & a, const State & b) { return std::hypot(a.x - b.x, a.y - b.y); }
double nearest(const std::vector<State> & s) {
  double d = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < s.size(); ++i) for (std::size_t j = i + 1; j < s.size(); ++j) d = std::min(d, apart(s[i], s[j]));
  return d;
}
baekgu_safety::Input guard_input(const Command & c, int k) {
  baekgu_safety::Input in;
  in.now = in.sensor_time = k * kDt;
  in.cmd_time = in.now;
  in.loop_dt = kDt;
  in.cmd = {c.vx, c.vy, c.wz};
  return in;
}
}  // namespace

TEST(BrakeAware, KeepsDistanceThroughTheGuardWhateverTheGoalsAre) {
  // Goals jump at random inside a crowded square, so the robots keep being sent at each other at full speed.
  const BrakeAwareConfig config;
  const double keep = config.minimum_distance + config.margin;
  std::mt19937 gen(1);
  std::uniform_real_distribution<double> place(-1.2, 1.2), chance(0, 1);
  double closest = 1e9;
  for (int run = 0; run < 60; ++run) {
    std::vector<State> s;
    while (s.size() < 5) {
      const State next{place(gen), place(gen), 0, 0, 0};
      if (std::all_of(s.begin(), s.end(), [&](const State & o) { return apart(o, next) > keep; })) s.push_back(next);
      else if (chance(gen) < 0.001) s.clear();  // unlucky start: no room left
    }
    std::vector<Goal> goal(5);
    std::vector<baekgu_safety::CommandGuard> guard(5);
    for (int k = 0; k < 500; ++k) {
      auto next = s;
      for (std::size_t i = 0; i < s.size(); ++i) {
        if (k == 0 || chance(gen) < 0.01) goal[i] = {place(gen), place(gen)};
        std::vector<State> others;
        for (std::size_t j = 0; j < s.size(); ++j) if (j != i) others.push_back(s[j]);
        const auto out = calculate_brake_aware(s[i], goal[i], others, config);
        ASSERT_EQ(out.result, Result::ok);
        const auto after = guard[i].step(guard_input(out.command, k));
        ASSERT_NEAR(after.cmd[0], out.command.vx, 1e-9);  // the guard has nothing left to change
        ASSERT_NEAR(after.cmd[1], out.command.vy, 1e-9);
        next[i].vx = after.cmd[0]; next[i].vy = after.cmd[1];
        next[i].x += kDt * next[i].vx; next[i].y += kDt * next[i].vy;
      }
      s = next;
      closest = std::min(closest, nearest(s));
      ASSERT_GE(nearest(s), keep - 1e-6) << "run " << run << " step " << k;
    }
  }
  EXPECT_LT(closest, keep + 0.005);  // the test really pushed them together
}

TEST(BrakeAware, TooCloseRobotsOnlyMoveApart) {
  const Goal far_right{3, 0}, far_left{-3, 0};
  State a{0, 0, 0, 0, 0}, b{0.5, 0.02, 0, 0, 0};  // late or wrong states put them inside the distance
  double before = apart(a, b);
  for (int k = 0; k < 200; ++k) {
    const auto x = calculate_brake_aware(a, far_right, {b}), y = calculate_brake_aware(b, far_left, {a});
    a.vx = x.command.vx; a.vy = x.command.vy; b.vx = y.command.vx; b.vy = y.command.vy;
    a.x += kDt * a.vx; a.y += kDt * a.vy; b.x += kDt * b.vx; b.y += kDt * b.vy;
    const double now = apart(a, b);
    if (before < 0.62) { ASSERT_GE(now, before - 1e-6); }
    before = now;
  }
}

TEST(BrakeAware, FailsClosed) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const State me{};
  BrakeAwareConfig bad_accel, bad_margin, tiny_step;
  bad_accel.accel = 0; bad_margin.margin = -0.1; tiny_step.accel = 1e-6;
  for (const auto & out : {calculate_brake_aware(me, {nan, 0}, {}), calculate_brake_aware(me, {1, 0}, {{1, 0, nan, 0, 0}}),
                           calculate_brake_aware(me, {1, 0}, {}, bad_accel), calculate_brake_aware(me, {1, 0}, {}, bad_margin),
                           calculate_brake_aware(me, {1, 0}, {}, tiny_step)}) {
    EXPECT_EQ(out.result, Result::invalid_input);
    EXPECT_EQ(out.command.vx, 0); EXPECT_EQ(out.command.vy, 0); EXPECT_EQ(out.command.wz, 0);
  }
  const auto same_place = calculate_brake_aware(me, {1, 0}, {me});
  EXPECT_EQ(same_place.result, Result::infeasible);
  EXPECT_EQ(same_place.command.vx, 0);
}

TEST(BrakeAware, StaysWithinTheCommandRangeAndReachesAFreeGoal) {
  State s{0, 0, 0, 0, 1.2};
  const Goal goal{1.0, -0.5};
  for (int k = 0; k < 1000; ++k) {
    const auto c = calculate_brake_aware(s, goal, {}).command;
    ASSERT_GE(c.vx, kMinVx); ASSERT_LE(c.vx, kMaxVx); ASSERT_GE(c.vy, kMinVy); ASSERT_LE(c.vy, kMaxVy); ASSERT_LE(std::abs(c.wz), kMaxWz);
    s.vx = std::cos(s.yaw) * c.vx - std::sin(s.yaw) * c.vy;
    s.vy = std::sin(s.yaw) * c.vx + std::cos(s.yaw) * c.vy;
    s.x += kDt * s.vx; s.y += kDt * s.vy; s.yaw += kDt * c.wz;
  }
  EXPECT_LT(std::hypot(s.x - goal.x, s.y - goal.y), 0.05);
}
