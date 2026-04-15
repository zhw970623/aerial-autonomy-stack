#pragma once
// ENU <-> NED conversions for PX4 external-vision bridge.
//
// Context: ROS REP-103 defines the world frame as ENU (x=east, y=north, z=up)
// and the body frame as FLU (x=forward, y=left, z=up). PX4 internally uses
// NED (x=north, y=east, z=down) for the world and FRD (x=forward, y=right,
// z=down) for the body.  When publishing to /fmu/in/vehicle_visual_odometry
// we must translate:
//   * position ENU (x,y,z) -> NED (y, x, -z)
//   * orientation q_enu_flu (FLU body -> ENU earth) ->
//                 q_ned_frd (FRD body -> NED earth)
//
// The canonical quaternion sandwich (see plan 02-04 <context>, PX4
// documentation https://docs.px4.io/v1.15/en/ros2/external_vision.html and
// RESEARCH.md §External-Vision Integration §213) is:
//
//   q_ned_frd = q_aux_enu2ned  q_enu_flu  q_aux_flu2frd
//
// with the two fixed 180-like auxiliary quaternions:
//
//   q_aux_enu2ned = [w=0, x=2/2, y=2/2, z=0]
//   q_aux_flu2frd = [w=0, x=1,       y=0,       z=0]
//
// Header-only so the gtests can link against the same translation code the
// node uses without depending on the ROS2 node target itself.

#include <Eigen/Geometry>
#include <array>
#include <cmath>

namespace ekf_to_px4_bridge {

// Convert an ENU position (x=east, y=north, z=up) to NED (x=north, y=east,
// z=down).  Axis permutation only: no scaling, no translation.
inline std::array<double, 3> enu_to_ned_position(double x_enu,
                                                 double y_enu,
                                                 double z_enu) {
  return {y_enu, x_enu, -z_enu};
}

// Convert a ROS FLU-to-ENU orientation quaternion to a PX4 FRD-to-NED
// orientation quaternion using the canonical sandwich described above.
// Input / output use the Eigen convention (w, x, y, z) for construction.
inline Eigen::Quaterniond enu_quat_to_ned_quat(
    const Eigen::Quaterniond & q_enu_flu) {
  // Eigen::Quaterniond(w, x, y, z)
  const double k = std::sqrt(2.0) / 2.0;
  const Eigen::Quaterniond q_aux_enu2ned(0.0, k, k, 0.0);
  const Eigen::Quaterniond q_aux_flu2frd(0.0, 1.0, 0.0, 0.0);
  Eigen::Quaterniond q = q_aux_enu2ned * q_enu_flu * q_aux_flu2frd;
  q.normalize();
  return q;
}

}  // namespace ekf_to_px4_bridge
