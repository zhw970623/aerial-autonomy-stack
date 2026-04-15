// Copyright 2026 TianShu UAV Team
// gps_bridge_node — subscribes PX4 /fmu/out/vehicle_gps_position (SensorGps)
// and publishes sensor_msgs/NavSatFix on /gps/fix plus a raw fix_type sidecar
// on /gps/rtk_status (std_msgs/UInt8) so downstream gates can distinguish
// RTK-float (5) from RTK-fixed (6) — NavSatStatus alone cannot express that.
//
// Topic choice: `/fmu/out/vehicle_gps_position` with message type
// `px4_msgs::msg::SensorGps` — VERIFIED against px4_msgs release/1.15
// dds_topics.yaml in RESEARCH.md §244-258. The default uXRCE-DDS bridge does
// NOT expose a `/fmu/out/sensor[_]gps` alias; the raw sample topic is named
// vehicle_gps_position even though the underlying message class is SensorGps.
//
// First-fix gating: per CONTEXT D-05 discretion, we publish every sample
// immediately without gating on fix_type>=6. navsat_transform_node needs an
// early datum to anchor map frame; RTK-fixed gating for the D-06 static
// accuracy gate is implemented downstream in test_ekf_static_accuracy.py via
// the /gps/rtk_status filter.

#include <array>
#include <chrono>
#include <cstdint>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include "rclcpp/executors/multi_threaded_executor.hpp"

#include <px4_msgs/msg/sensor_gps.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <std_msgs/msg/u_int8.hpp>

#include "gps_bridge/conversions.hpp"

class GpsBridgeNode : public rclcpp::Node {
 public:
  GpsBridgeNode() : rclcpp::Node("gps_bridge_node") {
    this->declare_parameter<std::string>("gps_topic",
                                         "/fmu/out/vehicle_gps_position");
    this->declare_parameter<std::string>("fix_topic", "/gps/fix");
    this->declare_parameter<std::string>("rtk_status_topic", "/gps/rtk_status");
    this->declare_parameter<std::string>("frame_id", "gps");

    const std::string gps_topic =
        this->get_parameter("gps_topic").as_string();
    const std::string fix_topic =
        this->get_parameter("fix_topic").as_string();
    const std::string rtk_status_topic =
        this->get_parameter("rtk_status_topic").as_string();
    frame_id_ = this->get_parameter("frame_id").as_string();

    // Default publisher QoS (reliable, depth 10) — downstream navsat_transform
    // expects reliable delivery at low 5–10Hz rate.
    fix_pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>(
        fix_topic, rclcpp::QoS(10));
    rtk_status_pub_ = this->create_publisher<std_msgs::msg::UInt8>(
        rtk_status_topic, rclcpp::QoS(10));

    // Reentrant callback group so the single-topic callback can be dispatched
    // on any executor thread without serialising against other nodes hosted
    // under the same MultiThreadedExecutor.
    callback_group_sub_ =
        this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    auto sub_opts = rclcpp::SubscriptionOptions();
    sub_opts.callback_group = callback_group_sub_;

    // QoS copied verbatim from state_sharing_node.cpp:32-34 —
    // PX4 uXRCE-DDS publishers default to BestEffort + keep_last(10).
    rclcpp::QoS qos_sub(
        rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
    qos_sub.keep_last(10);
    qos_sub.reliability(rclcpp::ReliabilityPolicy::BestEffort);

    gps_sub_ = this->create_subscription<px4_msgs::msg::SensorGps>(
        gps_topic, qos_sub,
        std::bind(&GpsBridgeNode::on_gps_sample, this, std::placeholders::_1),
        sub_opts);

    RCLCPP_INFO(this->get_logger(),
                "gps_bridge_node initialized (sub=%s, pub=%s, rtk=%s, frame=%s)",
                gps_topic.c_str(), fix_topic.c_str(), rtk_status_topic.c_str(),
                frame_id_.c_str());
  }

 private:
  void on_gps_sample(const px4_msgs::msg::SensorGps::SharedPtr g) {
    // PX4 timestamp_sample is microseconds since system boot; rclcpp::Time
    // expects nanoseconds. Multiplication by 1000 promotes to int64_t which
    // handles the full uint64 range typical during a flight session.
    const int64_t stamp_ns =
        static_cast<int64_t>(g->timestamp_sample) * 1000LL;

    sensor_msgs::msg::NavSatFix fix;
    fix.header.stamp = rclcpp::Time(stamp_ns);
    fix.header.frame_id = frame_id_;
    fix.latitude = g->latitude_deg;
    fix.longitude = g->longitude_deg;
    fix.altitude = g->altitude_msl_m;  // REP-105: ellipsoidal/MSL altitude.

    const auto cov = gps_bridge::eph_epv_to_cov(g->eph, g->epv);
    for (size_t i = 0; i < 9; ++i) {
      fix.position_covariance[i] = cov[i];
    }
    fix.position_covariance_type =
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;

    fix.status.status = gps_bridge::fix_type_to_navsat_status(g->fix_type);
    fix.status.service = gps_bridge::SERVICE_MASK_ALL_GNSS;

    fix_pub_->publish(fix);

    // Sidecar — raw PX4 fix_type for downstream RTK-fixed (>=6) gating.
    std_msgs::msg::UInt8 rtk;
    rtk.data = g->fix_type;
    rtk_status_pub_->publish(rtk);
  }

  std::string frame_id_;
  rclcpp::CallbackGroup::SharedPtr callback_group_sub_;
  rclcpp::Subscription<px4_msgs::msg::SensorGps>::SharedPtr gps_sub_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr fix_pub_;
  rclcpp::Publisher<std_msgs::msg::UInt8>::SharedPtr rtk_status_pub_;
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;
  auto node = std::make_shared<GpsBridgeNode>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
