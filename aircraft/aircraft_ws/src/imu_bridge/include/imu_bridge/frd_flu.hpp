// Copyright 2026 TianShu UAV Team
// Pure-function conversion from PX4's Forward-Right-Down body frame to ROS
// REP-103 Forward-Left-Up body frame. Header-only so gtest targets can
// include without linking the node executable.
//
// FRD -> FLU: keep forward axis (x), flip right->left (y), flip down->up (z).
// Gravity handling: for a level, static drone, PX4 publishes +9.81 m/s² in
// accelerometer_m_s2[2] (down). This function returns -9.81 in z_up. We do
// NOT subtract gravity here — robot_localization removes it via the
// imu0_remove_gravitational_acceleration config flag.
#pragma once

#include <array>

namespace imu_bridge {

inline std::array<double, 3> frd_to_flu(const std::array<double, 3>& frd) {
  return {frd[0], -frd[1], -frd[2]};
}

}  // namespace imu_bridge
