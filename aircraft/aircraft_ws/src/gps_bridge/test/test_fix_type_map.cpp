// Copyright 2026 TianShu UAV Team
// Parameterised unit tests for gps_bridge::fix_type_to_navsat_status across
// every PX4 SensorGps.fix_type value the GPS driver emits.
#include <gtest/gtest.h>

#include <cstdint>
#include <tuple>

#include <sensor_msgs/msg/nav_sat_status.hpp>

#include "gps_bridge/conversions.hpp"

using FixCase = std::tuple<uint8_t, int8_t>;

class FixTypeMapTest : public ::testing::TestWithParam<FixCase> {};

TEST_P(FixTypeMapTest, MapsToExpectedStatus) {
  const uint8_t fix_type = std::get<0>(GetParam());
  const int8_t expected = std::get<1>(GetParam());
  EXPECT_EQ(gps_bridge::fix_type_to_navsat_status(fix_type), expected)
      << "PX4 fix_type=" << static_cast<int>(fix_type)
      << " expected NavSatStatus=" << static_cast<int>(expected);
}

// Covers the 8 PX4 v1.15 SensorGps.fix_type values documented in RESEARCH.md.
INSTANTIATE_TEST_SUITE_P(
    AllPx4FixTypes, FixTypeMapTest,
    ::testing::Values(
        FixCase{0u, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX},
        FixCase{1u, sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX},
        FixCase{2u, sensor_msgs::msg::NavSatStatus::STATUS_FIX},
        FixCase{3u, sensor_msgs::msg::NavSatStatus::STATUS_FIX},
        FixCase{4u, sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX},
        FixCase{5u, sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX},
        FixCase{6u, sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX},
        FixCase{8u, sensor_msgs::msg::NavSatStatus::STATUS_FIX}));

TEST(ServiceMask, AllConstellationsCombined) {
  // GPS(1) | GLONASS(2) | GALILEO(8) | BEIDOU(4) = 15 (bitwise).
  EXPECT_EQ(gps_bridge::SERVICE_MASK_ALL_GNSS, 15u);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
