// Copyright 2026 TianShu UAV Team
// Unit tests for imu_bridge::frd_to_flu.
#include <gtest/gtest.h>

#include <array>

#include "imu_bridge/frd_flu.hpp"

TEST(FrdToFlu, CanonicalVector) {
  auto r = imu_bridge::frd_to_flu({1.0, 2.0, 3.0});
  EXPECT_DOUBLE_EQ(r[0], 1.0);   // forward preserved
  EXPECT_DOUBLE_EQ(r[1], -2.0);  // right -> left
  EXPECT_DOUBLE_EQ(r[2], -3.0);  // down -> up
}

TEST(FrdToFlu, StaticGravity) {
  // Level static drone: PX4 FRD accelerometer reports +9.81 in z (down).
  // FLU must see -9.81 in z (up). Gravity subtraction is downstream.
  auto r = imu_bridge::frd_to_flu({0.0, 0.0, 9.81});
  EXPECT_DOUBLE_EQ(r[0], 0.0);
  EXPECT_DOUBLE_EQ(r[1], 0.0);
  EXPECT_DOUBLE_EQ(r[2], -9.81);
}

TEST(FrdToFlu, ZeroVector) {
  auto r = imu_bridge::frd_to_flu({0.0, 0.0, 0.0});
  EXPECT_DOUBLE_EQ(r[0], 0.0);
  EXPECT_DOUBLE_EQ(r[1], 0.0);
  EXPECT_DOUBLE_EQ(r[2], 0.0);
}

TEST(FrdToFlu, Involution) {
  // Applying FRD->FLU twice must return the original vector (sign flips twice
  // on y and z). This protects against accidental left-handed conventions.
  const std::array<double, 3> v = {0.7, -1.3, 2.5};
  auto once = imu_bridge::frd_to_flu(v);
  auto twice = imu_bridge::frd_to_flu(once);
  EXPECT_DOUBLE_EQ(twice[0], v[0]);
  EXPECT_DOUBLE_EQ(twice[1], v[1]);
  EXPECT_DOUBLE_EQ(twice[2], v[2]);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
