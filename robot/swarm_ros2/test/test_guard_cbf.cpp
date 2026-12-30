#include <gtest/gtest.h>

#include "baekgu_safety/command_guard.hpp"
#include "baekgu_swarm_ros2/controller.hpp"

namespace {
double residual(double vx) {
  // Self at 0, neighbour at 0.8 m approaching at 0.2 m/s, d=0.6.
  return 2.0 * (-0.8) * (vx - (-0.2)) + (0.8 * 0.8 - 0.6 * 0.6);
}
}  // namespace

TEST(GuardCbfInteraction, AccelerationLimitCanBreakAFeasibleConstraint) {
  baekgu_safety::CommandGuard guard;
  baekgu_safety::Input in;
  in.loop_dt = 0.02;
  in.cmd = {0.3, 0.0, 0.0};
  baekgu_safety::Output guarded;
  // Give the guard an existing forward speed before a new neighbour is seen.
  for (int i = 0; i < 40; ++i) {
    in.now = i * 0.02;
    in.sensor_time = in.now;
    in.cmd_time = in.now;
    guarded = guard.step(in);
  }
  ASSERT_NEAR(guarded.cmd[0], 0.3, 1e-9);

  const baekgu_swarm::State self{0, 0, 0.3, 0, 0};
  const baekgu_swarm::State neighbor{0.8, 0, -0.2, 0, 0};
  const auto cbf = baekgu_swarm::calculate(self, {1.0, 0.0}, {neighbor});
  ASSERT_EQ(cbf.result, baekgu_swarm::Result::ok);
  ASSERT_GE(residual(cbf.command.vx), -1e-9);
  in.now += 0.02;
  in.sensor_time = in.now;
  in.cmd_time = in.now;
  in.cmd = {cbf.command.vx, cbf.command.vy, cbf.command.wz};
  guarded = guard.step(in);
  EXPECT_GT(guarded.cmd[0], cbf.command.vx);
  EXPECT_LT(residual(guarded.cmd[0]), -1e-3);
}
