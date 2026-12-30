#include <cmath>
#include <limits>
#include <vector>
#include <gtest/gtest.h>
#include "baekgu_swarm_ros2/controller.hpp"

using namespace baekgu_swarm;

TEST(Controller, RespectsBodyFrameLimitsAndRotation) {
  const auto out = calculate({0, 0, 0, 0, 1.5707963267948966}, {0, 100}, {});
  ASSERT_EQ(out.result, Result::ok);
  EXPECT_DOUBLE_EQ(out.command.vx, kMaxVx);
  EXPECT_GE(out.command.vy, kMinVy);
  EXPECT_LE(out.command.vy, kMaxVy);
  EXPECT_GE(out.command.wz, kMinWz);
  EXPECT_LE(out.command.wz, kMaxWz);
}
TEST(Controller, KeepsCbfConstraintForApproachingNeighbor) {
  const State me{0, 0, 0, 0, 0};
  const State neighbor{0.65, 0, -0.1, 0, 0};
  const auto out = calculate(me, {1, 0}, {neighbor});
  ASSERT_EQ(out.result, Result::ok);
  const double px = me.x - neighbor.x;
  const double h = px * px - 0.6 * 0.6;
  EXPECT_GE(2 * px * (out.command.vx - neighbor.vx) + h, -1e-9);
  EXPECT_LT(out.command.vx, 0.0);
}
TEST(Controller, InfeasibleOverlapProducesExplicitZero) {
  const auto out = calculate({0, 0, 0, 0, 0}, {1, 0}, {{0, 0, 0, 0, 0}});
  EXPECT_EQ(out.result, Result::infeasible);
  EXPECT_DOUBLE_EQ(out.command.vx, 0);
  EXPECT_DOUBLE_EQ(out.command.vy, 0);
  EXPECT_DOUBLE_EQ(out.command.wz, 0);
}
TEST(Controller, InvalidParametersAndNanFailClosed) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  for (const auto & out : {calculate({0, 0, 0, 0, 0}, {nan, 0}, {}),
                           calculate({0, 0, 0, 0, 0}, {1, 0}, {{1, 0, nan, 0, 0}}),
                           calculate({0, 0, 0, 0, 0}, {1, 0}, {}, -1.0)}) {
    EXPECT_EQ(out.result, Result::invalid_input);
    EXPECT_DOUBLE_EQ(out.command.vx, 0);
    EXPECT_DOUBLE_EQ(out.command.vy, 0);
    EXPECT_DOUBLE_EQ(out.command.wz, 0);
  }
}
TEST(Controller, ConflictingNeighborsProduceZero) {
  const auto out = calculate({0, 0, 0, 0, 0}, {1, 0},
                             {{0.2, 0, 0, 0, 0}, {-0.2, 0, 0, 0, 0}});
  EXPECT_EQ(out.result, Result::infeasible);
  EXPECT_DOUBLE_EQ(out.command.vx, 0);
}
TEST(FreshState, TimesOutAtExactlyThreeTenthsByEitherClock) {
  FreshState sample;
  ASSERT_TRUE(sample.ingest({0, 0, 0, 0, 0}, 1000000000, 1000000000, 2000000000));
  EXPECT_TRUE(sample.fresh(1299999999, 2299999999));
  EXPECT_FALSE(sample.fresh(1300000000, 2299999999));
  EXPECT_FALSE(sample.fresh(1299999999, 2300000000));
  EXPECT_FALSE(sample.fresh(999999999, 2200000000));
}
TEST(FreshState, RejectsFutureStaleDuplicateAndNanWithoutRefreshing) {
  FreshState sample;
  const State valid{0, 0, 0, 0, 0};
  ASSERT_TRUE(sample.ingest(valid, 1000000000, 1000000000, 1000000000));
  EXPECT_FALSE(sample.ingest(valid, 1000000000, 1050000000, 1050000000));
  EXPECT_FALSE(sample.fresh(1050000000, 1050000000));
  EXPECT_FALSE(sample.ingest(valid, 1500000000, 1400000000, 1400000000));
  EXPECT_FALSE(sample.ingest(valid, 1100000000, 1400000000, 1400000000));
  State bad = valid;
  bad.y = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(sample.ingest(bad, 1400000000, 1400000000, 1400000000));
  EXPECT_FALSE(sample.fresh(1400000000, 1400000000));
  EXPECT_TRUE(sample.ingest(valid, 1400000001, 1400000001, 1400000001));
  EXPECT_TRUE(sample.fresh(1400000001, 1400000001));
}
TEST(FreshState, NegativeInvalidAndBackwardSteadyTimeFailClosed) {
  FreshState sample;
  const State valid{0, 0, 0, 0, 0};
  EXPECT_FALSE(sample.ingest(valid, -1, 0, 0));
  ASSERT_TRUE(sample.ingest(valid, 100, 100, 100));
  EXPECT_FALSE(sample.ingest(valid, 101, 101, 99));
  EXPECT_FALSE(sample.fresh(101, 101));
}
