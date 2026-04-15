// Plan 02-04 Task 1 <behavior> Tests 5-6:
// T-02-01 mitigation gates (monotonic, stale, NaN, covariance) covered as
// pure-function tests.  We keep the full-node gtest out-of-scope here to
// avoid requiring an executor + fake clock inside colcon test; the gate
// semantics below are what the node enforces.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "ekf_to_px4_bridge/input_gate.hpp"

using ekf_to_px4_bridge::position_is_finite;
using ekf_to_px4_bridge::quaternion_is_finite;
using ekf_to_px4_bridge::timestamp_is_fresh;
using ekf_to_px4_bridge::timestamp_is_monotonic;
using ekf_to_px4_bridge::position_variance_ok;

TEST(TimestampMonotonic, StrictIncreaseAccepted) {
  EXPECT_TRUE(timestamp_is_monotonic(/*current=*/1000, /*last=*/999));
}

TEST(TimestampMonotonic, EqualRejected) {
  EXPECT_FALSE(timestamp_is_monotonic(1000, 1000));
}

TEST(TimestampMonotonic, DecreaseRejected) {
  EXPECT_FALSE(timestamp_is_monotonic(999, 1000));
}

TEST(TimestampMonotonic, FirstSampleFromZeroAccepted) {
  // Node initialises last_us_ = 0; any non-zero sample is accepted.
  EXPECT_TRUE(timestamp_is_monotonic(1, 0));
}

TEST(TimestampStale, FreshMessageAccepted) {
  // 50 ms old, 100 ms gate -> fresh.
  EXPECT_TRUE(timestamp_is_fresh(/*now=*/1'000'000,
                                 /*sample=*/950'000,
                                 /*max_age=*/100'000));
}

TEST(TimestampStale, StaleRejected) {
  // 150 ms old, 100 ms gate -> stale.
  EXPECT_FALSE(timestamp_is_fresh(1'000'000, 850'000, 100'000));
}

TEST(TimestampStale, BoundaryAccepted) {
  EXPECT_TRUE(timestamp_is_fresh(1'000'000, 900'000, 100'000));
}

TEST(TimestampStale, SmallFutureAccepted) {
  // Small clock slop into the future is still fresh.
  EXPECT_TRUE(timestamp_is_fresh(1'000'000, 1'050'000, 100'000));
}

TEST(Finiteness, NaNPositionRejected) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(position_is_finite(nan, 0.0, 0.0));
  EXPECT_FALSE(position_is_finite(0.0, nan, 0.0));
  EXPECT_FALSE(position_is_finite(0.0, 0.0, nan));
}

TEST(Finiteness, InfPositionRejected) {
  const double inf = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(position_is_finite(inf, 0.0, 0.0));
}

TEST(Finiteness, FinitePositionAccepted) {
  EXPECT_TRUE(position_is_finite(1.0, -2.0, 3.0));
  EXPECT_TRUE(position_is_finite(0.0, 0.0, 0.0));
}

TEST(Finiteness, NaNQuaternionRejected) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(quaternion_is_finite(nan, 0.0, 0.0, 0.0));
  EXPECT_FALSE(quaternion_is_finite(1.0, 0.0, nan, 0.0));
}

TEST(Finiteness, FiniteQuaternionAccepted) {
  EXPECT_TRUE(quaternion_is_finite(1.0, 0.0, 0.0, 0.0));
}

TEST(PositionVariance, ReasonableAccepted) {
  EXPECT_TRUE(position_variance_ok(0.01, 0.01, 0.01));
  EXPECT_TRUE(position_variance_ok(1.0, 1.0, 1.0));
}

TEST(PositionVariance, NegativeRejected) {
  EXPECT_FALSE(position_variance_ok(-0.01, 0.01, 0.01));
}

TEST(PositionVariance, NaNRejected) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(position_variance_ok(nan, 0.01, 0.01));
}

TEST(PositionVariance, AboveCeilingRejected) {
  EXPECT_FALSE(position_variance_ok(1000.0, 0.01, 0.01));
}

int main(int argc, char ** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
