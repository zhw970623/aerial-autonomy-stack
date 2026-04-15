// Copyright 2026 TianShu UAV Team
// imu_bridge_node — subscribes /fmu/out/sensor_combined (px4_msgs::msg::
// SensorCombined at ~250 Hz, FRD body frame) and publishes sensor_msgs/Imu on
// /imu/px4 in REP-103 FLU body frame.
//
// Topic choice rationale (RESEARCH.md §477-513, Pitfall #9): PX4 release/1.15
// default dds_topics.yaml exposes sensor_combined as the raw pre-EKF IMU
// sample stream. CONTEXT D-02 was amended away from its original alternative
// because that topic is not exported by the default uXRCE-DDS bridge, and the
// fused-attitude topic would also be unsuitable because it is an EKF output
// — using it here would create circular feedback since both EKFs consume
// /imu/px4. SensorCombined gives raw pre-EKF samples which is exactly what
// robot_localization expects.
//
// Orientation: we deliberately leave Imu.orientation = (0,0,0,0) and set
// orientation_covariance[0] = -1.0 (REP-145: "no orientation provided"), so
// robot_localization integrates gyros on its own.

#include <array>
#include <cstdint>
#include <memory>

#include <rclcpp/rclcpp.hpp>
#include "rclcpp/executors/multi_threaded_executor.hpp"

#include <px4_msgs/msg/sensor_combined.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "imu_bridge/frd_flu.hpp"

class ImuBridgeNode : public rclcpp::Node {
 public:
  ImuBridgeNode() : rclcpp::Node("imu_bridge_node") {
    this->declare_parameter<std::string>("imu_src_topic",
                                         "/fmu/out/sensor_combined");
    this->declare_parameter<std::string>("imu_out_topic", "/imu/px4");
    this->declare_parameter<std::string>("frame_id", "base_link");

    const std::string src_topic =
        this->get_parameter("imu_src_topic").as_string();
    const std::string out_topic =
        this->get_parameter("imu_out_topic").as_string();
    frame_id_ = this->get_parameter("frame_id").as_string();

    // Reliable depth-10 for downstream robot_localization.
    imu_pub_ =
        this->create_publisher<sensor_msgs::msg::Imu>(out_topic, rclcpp::QoS(10));

    callback_group_sub_ =
        this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    auto sub_opts = rclcpp::SubscriptionOptions();
    sub_opts.callback_group = callback_group_sub_;

    // QoS copied verbatim from state_sharing_node.cpp:32-34.
    rclcpp::QoS qos_sub(
        rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
    qos_sub.keep_last(10);
    qos_sub.reliability(rclcpp::ReliabilityPolicy::BestEffort);

    imu_sub_ = this->create_subscription<px4_msgs::msg::SensorCombined>(
        src_topic, qos_sub,
        std::bind(&ImuBridgeNode::on_sample, this, std::placeholders::_1),
        sub_opts);

    RCLCPP_INFO(this->get_logger(),
                "imu_bridge_node initialized (sub=%s, pub=%s, frame=%s)",
                src_topic.c_str(), out_topic.c_str(), frame_id_.c_str());
  }

 private:
  void on_sample(const px4_msgs::msg::SensorCombined::SharedPtr s) {
    // PX4 SensorCombined uses the `timestamp` field (µs since boot) — unlike
    // SensorGps which exposes both `timestamp` and `timestamp_sample`. Convert
    // to rclcpp::Time (ns).
    const int64_t stamp_ns = static_cast<int64_t>(s->timestamp) * 1000LL;

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = rclcpp::Time(stamp_ns);
    imu.header.frame_id = frame_id_;

    const std::array<double, 3> gyro_frd = {
        static_cast<double>(s->gyro_rad[0]),
        static_cast<double>(s->gyro_rad[1]),
        static_cast<double>(s->gyro_rad[2]),
    };
    const std::array<double, 3> accel_frd = {
        static_cast<double>(s->accelerometer_m_s2[0]),
        static_cast<double>(s->accelerometer_m_s2[1]),
        static_cast<double>(s->accelerometer_m_s2[2]),
    };

    const auto gyro_flu = imu_bridge::frd_to_flu(gyro_frd);
    const auto accel_flu = imu_bridge::frd_to_flu(accel_frd);

    imu.angular_velocity.x = gyro_flu[0];
    imu.angular_velocity.y = gyro_flu[1];
    imu.angular_velocity.z = gyro_flu[2];

    imu.linear_acceleration.x = accel_flu[0];
    imu.linear_acceleration.y = accel_flu[1];
    imu.linear_acceleration.z = accel_flu[2];

    // REP-145 orientation-absent convention. robot_localization will integrate
    // gyros into its own orientation estimate.
    imu.orientation.x = 0.0;
    imu.orientation.y = 0.0;
    imu.orientation.z = 0.0;
    imu.orientation.w = 0.0;
    imu.orientation_covariance[0] = -1.0;

    // Leave angular_velocity_covariance and linear_acceleration_covariance at
    // zero — robot_localization will use its configured sensor_noise defaults.

    imu_pub_->publish(imu);
  }

  std::string frame_id_;
  rclcpp::CallbackGroup::SharedPtr callback_group_sub_;
  rclcpp::Subscription<px4_msgs::msg::SensorCombined>::SharedPtr imu_sub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
};

int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor;
  auto node = std::make_shared<ImuBridgeNode>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
