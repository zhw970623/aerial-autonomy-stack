// Copyright 2026 TianShu UAV Team
// Unit tests for gps_bridge::eph_epv_to_cov.
#include <gtest/gtest.h>

#include "gps_bridge/conversions.hpp"

TEST(NavSatFixCov, EphEpvMapping) {
  // eph=0.3m (1σ horiz), epv=0.5m (1σ vert) — typical RTK-fixed.
  auto c = gps_bridge::eph_epv_to_cov(0.3f, 0.5f);
  // Diagonal holds variances (σ²).
  // Tolerance 1e-6 accounts for float->double promotion inside
  // eph_epv_to_cov: 0.3f is not exactly 0.3 in IEEE-754 single precision.
  EXPECT_NEAR(c[0], 0.09, 1e-6);  // east
  EXPECT_NEAR(c[4], 0.09, 1e-6);  // north
  EXPECT_NEAR(c[8], 0.25, 1e-6);  // up
  // Off-diagonals strictly zero.
  EXPECT_DOUBLE_EQ(c[1], 0.0);
  EXPECT_DOUBLE_EQ(c[2], 0.0);
  EXPECT_DOUBLE_EQ(c[3], 0.0);
  EXPECT_DOUBLE_EQ(c[5], 0.0);
  EXPECT_DOUBLE_EQ(c[6], 0.0);
  EXPECT_DOUBLE_EQ(c[7], 0.0);
}

TEST(NavSatFixCov, ZeroInputs) {
  // Degenerate (0,0) — stale/uninitialised PX4 sample must not crash.
  auto c = gps_bridge::eph_epv_to_cov(0.0f, 0.0f);
  for (double v : c) {
    EXPECT_DOUBLE_EQ(v, 0.0);
  }
}

TEST(NavSatFixCov, LargeValues) {
  // Degraded fix: eph=5m, epv=10m — squared values must remain exact.
  auto c = gps_bridge::eph_epv_to_cov(5.0f, 10.0f);
  EXPECT_NEAR(c[0], 25.0, 1e-6);
  EXPECT_NEAR(c[4], 25.0, 1e-6);
  EXPECT_NEAR(c[8], 100.0, 1e-6);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
