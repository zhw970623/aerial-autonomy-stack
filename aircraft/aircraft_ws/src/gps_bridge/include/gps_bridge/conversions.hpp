// Copyright 2026 TianShu UAV Team
// Pure-function conversions for PX4 SensorGps -> sensor_msgs/NavSatFix.
// Header-only so gtest targets can include without linking the node executable.
#pragma once

#include <array>
#include <cstdint>

#include <sensor_msgs/msg/nav_sat_status.hpp>

namespace gps_bridge {

// eph, epv in meters (1σ). Returns a 9-element row-major position covariance
// matrix with variance on the diagonal (horizontal east, horizontal north,
// vertical up). Paired with NavSatFix::position_covariance_type =
// COVARIANCE_TYPE_DIAGONAL_KNOWN (=2). Degenerate inputs (0,0) return all
// zeros which is still accepted by navsat_transform (it will fall back to its
// configured noise).
inline std::array<double, 9> eph_epv_to_cov(float eph, float epv) {
  const double vh = static_cast<double>(eph) * static_cast<double>(eph);
  const double vv = static_cast<double>(epv) * static_cast<double>(epv);
  return {vh, 0.0, 0.0,
          0.0, vh, 0.0,
          0.0, 0.0, vv};
}

// Maps PX4 SensorGps.fix_type to sensor_msgs/NavSatStatus.status.
//   0, 1 -> NO_FIX  (-1)
//   2, 3 -> FIX      (0)
//   4    -> SBAS_FIX (1)
//   5, 6 -> GBAS_FIX (2)  (5=RTK_FLOAT, 6=RTK_FIXED — NavSatStatus has no
//                          distinction; downstream must use /gps/rtk_status
//                          sidecar with raw fix_type to gate RTK-fixed).
//   8    -> FIX      (0)  (extrapolated — treat as basic fix; EKF covariance
//                          will reflect degraded quality via eph/epv growth.)
//   default -> FIX   (0)
inline int8_t fix_type_to_navsat_status(uint8_t fix_type) {
  using NS = sensor_msgs::msg::NavSatStatus;
  switch (fix_type) {
    case 0:
    case 1:
      return NS::STATUS_NO_FIX;
    case 2:
    case 3:
      return NS::STATUS_FIX;
    case 4:
      return NS::STATUS_SBAS_FIX;
    case 5:
    case 6:
      return NS::STATUS_GBAS_FIX;
    default:
      return NS::STATUS_FIX;
  }
}

// GPS + GLONASS + COMPASS (BeiDou) + GALILEO — matches multi-constellation
// receivers declared in PROJECT.md hardware constraints.
// NOTE: sensor_msgs/NavSatStatus uses the legacy `SERVICE_COMPASS` name for
// BeiDou (the NavSatStatus.msg comment explicitly says "includes BeiDou").
// There is no `SERVICE_BEIDOU` constant in ROS 2 Humble's sensor_msgs.
constexpr uint16_t SERVICE_MASK_ALL_GNSS =
    sensor_msgs::msg::NavSatStatus::SERVICE_GPS |
    sensor_msgs::msg::NavSatStatus::SERVICE_GLONASS |
    sensor_msgs::msg::NavSatStatus::SERVICE_COMPASS |
    sensor_msgs::msg::NavSatStatus::SERVICE_GALILEO;

}  // namespace gps_bridge
