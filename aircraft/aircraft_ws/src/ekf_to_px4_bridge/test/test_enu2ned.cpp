// gtest coverage for the pure ENU->NED helpers in enu_ned.hpp.
// Plan 02-04 Task 1 <behavior> Tests 1-4.

#include <gtest/gtest.h>

#include <cmath>

#include "ekf_to_px4_bridge/enu_ned.hpp"

using ekf_to_px4_bridge::enu_quat_to_ned_quat;
using ekf_to_px4_bridge::enu_to_ned_position;

TEST(EnuNedPosition, KnownMapping) {
  // ENU (east=1, north=2, up=3) -> NED (north=2, east=1, down=-3)
  const auto ned = enu_to_ned_position(1.0, 2.0, 3.0);
  EXPECT_DOUBLE_EQ(ned[0], 2.0);
  EXPECT_DOUBLE_EQ(ned[1], 1.0);
  EXPECT_DOUBLE_EQ(ned[2], -3.0);
}

TEST(EnuNedPosition, ZeroStaysZero) {
  const auto ned = enu_to_ned_position(0.0, 0.0, 0.0);
  EXPECT_DOUBLE_EQ(ned[0], 0.0);
  EXPECT_DOUBLE_EQ(ned[1], 0.0);
  EXPECT_DOUBLE_EQ(ned[2], 0.0);
}

TEST(EnuNedPosition, UnitEast) {
  // pure +east -> +east in NED, i.e. (0, 1, 0)
  const auto ned = enu_to_ned_position(1.0, 0.0, 0.0);
  EXPECT_DOUBLE_EQ(ned[0], 0.0);
  EXPECT_DOUBLE_EQ(ned[1], 1.0);
  EXPECT_DOUBLE_EQ(ned[2], 0.0);
}

// Quaternion: ROS FLU-to-ENU identity (body == world) should produce a
// particular NED rotation (the "frame rewiring" quaternion).  The exact value
// is deterministic: q = q_aux_enu2ned * 1 * q_aux_flu2frd.
TEST(EnuNedQuat, RosIdentityGivesKnownFrameRewire) {
  Eigen::Quaterniond q_enu_flu(1.0, 0.0, 0.0, 0.0);
  Eigen::Quaterniond q_ned_frd = enu_quat_to_ned_quat(q_enu_flu);

  // Expected: q_aux_enu2ned * q_aux_flu2frd
  const double k = std::sqrt(2.0) / 2.0;
  Eigen::Quaterniond q_expected =
      Eigen::Quaterniond(0.0, k, k, 0.0) * Eigen::Quaterniond(0.0, 1.0, 0.0, 0.0);
  q_expected.normalize();

  // Quaternions are equal up to global sign.
  const double dot =
      std::abs(q_ned_frd.w() * q_expected.w() + q_ned_frd.x() * q_expected.x() +
               q_ned_frd.y() * q_expected.y() + q_ned_frd.z() * q_expected.z());
  EXPECT_NEAR(dot, 1.0, 1e-9);
}

// Round-trip sanity: applying the rotation encoded by the returned quaternion
// to the standard FRD body +x axis should yield +north in NED when the robot
// is pointing at +east in ENU (i.e. FLU +x == east, which is north in NED
// after rewire). We rotate the FRD +x unit vector through q_ned_frd; the
// result should be (+north, 0, 0) = (+1, 0, 0) when the robot's FLU +x is
// aligned with ENU +east (yaw = -pi/2 about up).
TEST(EnuNedQuat, Yaw90AboutUp) {
  // Yaw +90 about ENU +up: FLU +x (forward) now points to ENU +north
  // (y axis). So the corresponding NED rotation should map FRD +x (forward)
  // to NED +east (y axis).
  const double half = std::sqrt(2.0) / 2.0;
  Eigen::Quaterniond q_enu_flu(half, 0.0, 0.0, half);  // w, x, y, z
  Eigen::Quaterniond q_ned_frd = enu_quat_to_ned_quat(q_enu_flu);

  Eigen::Vector3d fwd_ned = q_ned_frd * Eigen::Vector3d(1.0, 0.0, 0.0);
  // Expected: NED vector along +north (1, 0, 0) because FLU +forward aligned
  // with ENU +north -> FRD +forward aligned with NED +north.
  EXPECT_NEAR(fwd_ned.x(), 1.0, 1e-9);
  EXPECT_NEAR(fwd_ned.y(), 0.0, 1e-9);
  EXPECT_NEAR(fwd_ned.z(), 0.0, 1e-9);
}

TEST(EnuNedQuat, NormalizedOutput) {
  Eigen::Quaterniond q_enu_flu(1.0, 0.0, 0.0, 0.0);
  Eigen::Quaterniond q = enu_quat_to_ned_quat(q_enu_flu);
  EXPECT_NEAR(q.norm(), 1.0, 1e-9);
}

int main(int argc, char ** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
