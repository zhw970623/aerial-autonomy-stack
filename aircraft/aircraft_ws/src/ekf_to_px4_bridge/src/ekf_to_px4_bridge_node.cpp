// ekf_to_px4_bridge_node
//
// Bridges robot_localization's `/odometry/global` (nav_msgs/Odometry, ENU)
// onto PX4's `/fmu/in/vehicle_visual_odometry` (px4_msgs/VehicleOdometry,
// NED) so that PX4's EKF2 can fuse the robot_localization pose through the
// external-vision channel.  Plan 02-04 Task 1 / POS-06 / D-03.
//
// Key invariants (see PLAN.md <context> and RESEARCH.md §External Vision):
//   * Publisher QoS = TransientLocal depth 10 (Pitfall #7, mandatory for
//     PX4 to actually receive the samples).
//   * Output `pose_frame = POSE_FRAME_NED` (=1).
//   * Output `velocity_frame = VELOCITY_FRAME_UNKNOWN` (=0) and
//     `velocity = {NaN, NaN, NaN}` — Phase 2 fuses position only
//     (EKF2_EV_CTRL bit 0).  Velocity fusion is Phase-4 work.
//   * `position_variance = {0.01, 0.01, 0.01}` matches EKF2_EVP_NOISE = 0.1 m
//     so PX4 doesn't over-trust or under-trust the sample.
//   * T-02-01 gates: reject non-finite / non-monotonic / stale / oversized-
//     covariance samples before they can poison PX4's estimate.
//   * timestamp / timestamp_sample both in microseconds on the ROS clock
//     (sample = header.stamp mapped to us; timestamp = this->now() mapped
//     to us).  EKF2_EV_DELAY absorbs residual ROS<->PX4 clock skew (T-02-04).

#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/executors/multi_threaded_executor.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/vehicle_odometry.hpp>

#include "ekf_to_px4_bridge/enu_ned.hpp"
#include "ekf_to_px4_bridge/input_gate.hpp"

using nav_msgs::msg::Odometry;
using px4_msgs::msg::VehicleOdometry;
using namespace std::chrono_literals;

namespace {

// Convert a builtin_interfaces::msg::Time to microseconds.
inline std::uint64_t stamp_to_us(const builtin_interfaces::msg::Time & t) {
  return static_cast<std::uint64_t>(t.sec) * 1'000'000ULL +
         static_cast<std::uint64_t>(t.nanosec) / 1000ULL;
}

}  // namespace

class EkfToPx4Bridge : public rclcpp::Node {
 public:
  EkfToPx4Bridge() : rclcpp::Node("ekf_to_px4_bridge") {
    if (this->get_parameter("use_sim_time").as_bool()) {
      RCLCPP_INFO(this->get_logger(), "Simulation time is enabled.");
    }

    // Tunables (defaults match PLAN.md and can be overridden at launch).
    this->declare_parameter<std::string>("input_topic", "/odometry/global");
    this->declare_parameter<std::string>(
        "output_topic", "/fmu/in/vehicle_visual_odometry");
    this->declare_parameter<double>("max_sample_age_ms", 100.0);
    this->declare_parameter<double>("position_variance", 0.01);
    this->declare_parameter<double>("max_position_variance", 100.0);

    input_topic_ = this->get_parameter("input_topic").as_string();
    output_topic_ = this->get_parameter("output_topic").as_string();
    max_sample_age_us_ = static_cast<std::uint64_t>(
        this->get_parameter("max_sample_age_ms").as_double() * 1000.0);
    position_variance_ =
        static_cast<float>(this->get_parameter("position_variance").as_double());
    max_position_variance_ =
        this->get_parameter("max_position_variance").as_double();

    // Publisher: TransientLocal depth 10 (Pitfall #7, matches
    // px4_offboard.cpp pattern).
    rclcpp::QoS qos_pub(10);
    qos_pub.durability(rclcpp::DurabilityPolicy::TransientLocal);
    vo_pub_ = this->create_publisher<VehicleOdometry>(output_topic_, qos_pub);

    // Subscriber: reentrant callback group so the bridge never blocks
    // downstream traffic in flight_container.
    cb_group_sub_ =
        this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    auto sub_opts = rclcpp::SubscriptionOptions();
    sub_opts.callback_group = cb_group_sub_;

    rclcpp::QoS qos_sub(10);
    qos_sub.reliability(rclcpp::ReliabilityPolicy::Reliable);

    odom_sub_ = this->create_subscription<Odometry>(
        input_topic_, qos_sub,
        std::bind(&EkfToPx4Bridge::on_odom, this, std::placeholders::_1),
        sub_opts);

    // Low-rate diagnostic printout (3 s, wall clock) — drops are invisible
    // otherwise in a --ros-args -r console.
    cb_group_timer_ =
        this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    diag_timer_ = this->create_wall_timer(
        3s, std::bind(&EkfToPx4Bridge::log_stats, this), cb_group_timer_);

    RCLCPP_INFO(this->get_logger(),
                "ekf_to_px4_bridge up: subscribing %s -> publishing %s "
                "(TransientLocal depth 10, max_age=%lu us)",
                input_topic_.c_str(), output_topic_.c_str(),
                static_cast<unsigned long>(max_sample_age_us_));
  }

 private:
  void on_odom(const Odometry::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(state_mutex_);

    const auto & p = msg->pose.pose.position;
    const auto & o = msg->pose.pose.orientation;

    // T-02-01 gate A: NaN / Inf guards.
    if (!ekf_to_px4_bridge::position_is_finite(p.x, p.y, p.z)) {
      dropped_nan_pos_++;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "drop: non-finite position (%f, %f, %f)",
                           p.x, p.y, p.z);
      return;
    }
    if (!ekf_to_px4_bridge::quaternion_is_finite(o.w, o.x, o.y, o.z)) {
      dropped_nan_quat_++;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "drop: non-finite quaternion");
      return;
    }

    // T-02-01 gate B: covariance bounds.  pose covariance is a 6x6 row-major
    // array in ROS; diag pos entries live at [0], [7], [14].
    const double var_x = msg->pose.covariance[0];
    const double var_y = msg->pose.covariance[7];
    const double var_z = msg->pose.covariance[14];
    if (!ekf_to_px4_bridge::position_variance_ok(var_x, var_y, var_z,
                                                 max_position_variance_)) {
      dropped_cov_++;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "drop: position covariance out of bounds "
                           "(%f, %f, %f)",
                           var_x, var_y, var_z);
      return;
    }

    // T-02-01 gate C: monotonic + stale.
    const std::uint64_t sample_us = stamp_to_us(msg->header.stamp);
    const std::uint64_t now_us =
        static_cast<std::uint64_t>(this->get_clock()->now().nanoseconds() /
                                   1000);

    if (!ekf_to_px4_bridge::timestamp_is_monotonic(sample_us,
                                                   last_timestamp_us_)) {
      dropped_monotonic_++;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "drop: non-monotonic timestamp sample=%lu "
                           "last=%lu",
                           static_cast<unsigned long>(sample_us),
                           static_cast<unsigned long>(last_timestamp_us_));
      return;
    }
    if (!ekf_to_px4_bridge::timestamp_is_fresh(now_us, sample_us,
                                               max_sample_age_us_)) {
      dropped_stale_++;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                           "drop: stale sample now=%lu sample=%lu",
                           static_cast<unsigned long>(now_us),
                           static_cast<unsigned long>(sample_us));
      return;
    }

    // ENU -> NED conversions.
    const auto ned = ekf_to_px4_bridge::enu_to_ned_position(p.x, p.y, p.z);
    Eigen::Quaterniond q_enu(o.w, o.x, o.y, o.z);
    q_enu.normalize();
    Eigen::Quaterniond q_ned =
        ekf_to_px4_bridge::enu_quat_to_ned_quat(q_enu);

    // Fill VehicleOdometry (field order per px4_msgs release/1.15:
    // timestamp, timestamp_sample, pose_frame, position, q,
    // velocity_frame, velocity, angular_velocity, position_variance,
    // orientation_variance, velocity_variance, reset_counter, quality).
    VehicleOdometry out;
    out.timestamp = now_us;
    out.timestamp_sample = sample_us;
    out.pose_frame = VehicleOdometry::POSE_FRAME_NED;  // = 1
    out.position = {static_cast<float>(ned[0]), static_cast<float>(ned[1]),
                    static_cast<float>(ned[2])};
    out.q = {static_cast<float>(q_ned.w()), static_cast<float>(q_ned.x()),
             static_cast<float>(q_ned.y()), static_cast<float>(q_ned.z())};

    out.velocity_frame = VehicleOdometry::VELOCITY_FRAME_UNKNOWN;  // = 0
    // Phase 2 publishes position-only EV; velocity + angular velocity must
    // be NaN per VehicleOdometry.msg contract so EKF2 does not fuse them
    // (see plan <context> and RESEARCH.md A6).
    const float nanf = std::nanf("");
    out.velocity = {nanf, nanf, nanf};
    out.angular_velocity = {nanf, nanf, nanf};

    out.position_variance = {position_variance_, position_variance_,
                             position_variance_};
    out.orientation_variance = {0.0f, 0.0f, 0.0f};  // attitude bit OFF
    out.velocity_variance = {0.0f, 0.0f, 0.0f};

    out.reset_counter = 0;  // Phase 2: fixed per RESEARCH Open-Q #4
    out.quality = 0;

    vo_pub_->publish(out);

    last_timestamp_us_ = sample_us;
    published_++;
  }

  void log_stats() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    RCLCPP_INFO(this->get_logger(),
                "ekf_to_px4_bridge stats: pub=%lu drop[nan_p=%lu nan_q=%lu "
                "cov=%lu monotonic=%lu stale=%lu]",
                static_cast<unsigned long>(published_),
                static_cast<unsigned long>(dropped_nan_pos_),
                static_cast<unsigned long>(dropped_nan_quat_),
                static_cast<unsigned long>(dropped_cov_),
                static_cast<unsigned long>(dropped_monotonic_),
                static_cast<unsigned long>(dropped_stale_));
  }

  // Config
  std::string input_topic_;
  std::string output_topic_;
  std::uint64_t max_sample_age_us_ = 100'000;
  float position_variance_ = 0.01f;
  double max_position_variance_ = 100.0;

  // Pubs / subs / timers
  rclcpp::CallbackGroup::SharedPtr cb_group_sub_;
  rclcpp::CallbackGroup::SharedPtr cb_group_timer_;
  rclcpp::Publisher<VehicleOdometry>::SharedPtr vo_pub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr diag_timer_;

  // Gate state
  std::mutex state_mutex_;
  std::uint64_t last_timestamp_us_ = 0;

  // Diagnostic counters
  std::uint64_t published_ = 0;
  std::uint64_t dropped_nan_pos_ = 0;
  std::uint64_t dropped_nan_quat_ = 0;
  std::uint64_t dropped_cov_ = 0;
  std::uint64_t dropped_monotonic_ = 0;
  std::uint64_t dropped_stale_ = 0;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<EkfToPx4Bridge>();
  rclcpp::executors::MultiThreadedExecutor exec;
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
