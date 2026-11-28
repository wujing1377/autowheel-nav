#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include <autoware/kalman_filter/time_delay_kalman_filter.hpp>
#include "utils/state_transition.hpp"
#include "utils/state_index.hpp"
#include "utils/mahalanobis.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <tf2_ros/transform_broadcaster.h>

namespace core = autoware::ekf_localizer;
using Filter = autoware::kalman_filter::TimeDelayKalmanFilter;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Twist = geometry_msgs::msg::TwistWithCovarianceStamped;

class CoreEkfNode : public rclcpp::Node {
public:
  CoreEkfNode() : Node("core_ekf") {
    imu_enabled_ = declare_parameter<bool>("sources.imu", true);
    ndt_enabled_ = declare_parameter<bool>("sources.ndt", true);
    gnss_enabled_ = declare_parameter<bool>("sources.gnss", false);
    wheel_enabled_ = declare_parameter<bool>("sources.open_loop", false);
    rate_ = declare_parameter<double>("node.predict_frequency", 50.0);
    steps_ = declare_parameter<int>("node.extend_state_step", 50);
    yaw_bias_ = declare_parameter<bool>("node.enable_yaw_bias_estimation", true);
    pose_smoothing_ = declare_parameter<int>("pose_measurement.pose_smoothing_steps", 5);
    twist_smoothing_ = declare_parameter<int>("twist_measurement.twist_smoothing_steps", 2);
    pose_gate_ = declare_parameter<double>("pose_measurement.pose_gate_dist", 49.5);
    twist_gate_ = declare_parameter<double>("twist_measurement.twist_gate_dist", 46.1);
    pose_delay_ = declare_parameter<double>("pose_measurement.pose_additional_delay", 0.0);
    twist_delay_ = declare_parameter<double>("twist_measurement.twist_additional_delay", 0.0);
    proc_yaw_ = declare_parameter<double>("process_noise.proc_stddev_yaw_c", 0.005);
    proc_vx_ = declare_parameter<double>("process_noise.proc_stddev_vx_c", 2.5);
    proc_wz_ = declare_parameter<double>("process_noise.proc_stddev_wz_c", 1.8);
    stop_vx_thresh_ = declare_parameter<double>("stop_filter.vx_threshold", 0.04);
    stop_wz_thresh_ = declare_parameter<double>("stop_filter.wz_threshold", 0.02);
    imu_variance_ = std::pow(declare_parameter<double>("imu.angular_velocity_stddev", 0.03), 2);
    declare_parameter<bool>("gnss.origin_configured", false);
    declare_parameter<double>("gnss.origin_latitude", 0.0);
    declare_parameter<double>("gnss.origin_longitude", 0.0);
    declare_parameter<double>("gnss.map_x", 0.0);
    declare_parameter<double>("gnss.map_y", 0.0);
    declare_parameter<double>("gnss.map_yaw", 0.0);
    declare_parameter<double>("gnss.antenna_x", 0.0);
    declare_parameter<double>("gnss.antenna_y", 0.0);
    gnss_variance_ = std::pow(declare_parameter<double>("gnss.position_stddev", 2.0), 2);
    if (rate_ <= 0.0 || steps_ < 2 || pose_smoothing_ < 1 || twist_smoothing_ < 1) {
      throw std::invalid_argument("invalid Core EKF frequency, history or smoothing configuration");
    }
    const core::Vector6d zero = core::Vector6d::Zero();
    core::Matrix6d covariance = core::Matrix6d::Identity() * 0.01;
    covariance(3, 3) = yaw_bias_ ? 0.0001 : 0.0;
    local_.init(zero, covariance, steps_);
    if (imu_enabled_) {
      imu_sub_ = create_subscription<sensor_msgs::msg::Imu>("/imu/data", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
          if (msg->angular_velocity_covariance[0] < 0.0 || !std::isfinite(msg->angular_velocity.z)) { return; }
          const double variance = msg->angular_velocity_covariance[8] > 0.0 ?
            msg->angular_velocity_covariance[8] : imu_variance_;
          enqueue(2, msg->header.stamp, {5}, {msg->angular_velocity.z}, {variance}, twist_smoothing_);
        });
    }
    if (wheel_enabled_) {
      wheel_sub_ = create_subscription<Twist>("/open_loop/twist", 10,
        [this](const Twist::SharedPtr msg) {
          if (msg->header.frame_id != "base_link") { return; }
          enqueue(3, msg->header.stamp, {4}, {msg->twist.twist.linear.x},
            {msg->twist.covariance[0]}, twist_smoothing_);
        });
    }
    if (ndt_enabled_) {
      ndt_sub_ = create_subscription<Pose>("/ndt/pose_with_covariance", 10,
        [this](const Pose::SharedPtr msg) { on_ndt(*msg); });
      alignment_sub_ = create_subscription<Pose>("/ndt/initial_alignment", 10,
        [this](const Pose::SharedPtr msg) { on_ndt(*msg, true); });
    }
    if (gnss_enabled_) {
      gnss_sub_ = create_subscription<sensor_msgs::msg::NavSatFix>("/gnss/fix", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::NavSatFix::SharedPtr msg) { on_gnss(*msg); });
    }
    initial_sub_ = create_subscription<Pose>("/initialpose", 10,
      [this](const Pose::SharedPtr msg) { on_initial_pose(*msg); });
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
    global_pub_ = create_publisher<Pose>("/ekf/pose_with_covariance", 10);
    twist_pub_ = create_publisher<Twist>("/ekf/twist_with_covariance", 10);
    global_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/ekf/odom", 10);
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    timer_ = create_timer(std::chrono::duration<double>(1.0 / rate_), [this]() { tick(); });
    RCLCPP_INFO(get_logger(), "Core EKF sources: IMU=%d NDT=%d GNSS=%d open-loop=%d",
      imu_enabled_, ndt_enabled_, gnss_enabled_, wheel_enabled_);
  }

private:
  struct Measurement {
    int source;
    double stamp;
    std::vector<int> indices;
    Eigen::VectorXd values;
    Eigen::MatrixXd covariance;
    int remaining;
    int smoothing;
  };

  static double seconds(const builtin_interfaces::msg::Time & stamp) {
    return stamp.sec + stamp.nanosec * 1e-9;
  }
  static double yaw(const geometry_msgs::msg::Quaternion & q) {
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }
  void enqueue(int source, const builtin_interfaces::msg::Time & stamp,
    std::vector<int> indices, std::vector<double> values, std::vector<double> variances, int smoothing)
  {
    Measurement measurement;
    measurement.source = source;
    measurement.stamp = seconds(stamp);
    measurement.indices = std::move(indices);
    measurement.values = Eigen::Map<Eigen::VectorXd>(values.data(), values.size());
    measurement.covariance = Eigen::MatrixXd::Zero(values.size(), values.size());
    for (size_t i = 0; i < variances.size(); ++i) {
      if (!std::isfinite(values[i]) || !std::isfinite(variances[i]) || variances[i] <= 0.0) {
        ++rejected_[source];
        return;
      }
      measurement.covariance(i, i) = variances[i];
    }
    measurement.remaining = smoothing;
    measurement.smoothing = smoothing;
    measurements_.push_back(std::move(measurement));
    while (measurements_.size() > 500) {
      ++rejected_[measurements_.front().source];
      measurements_.pop_front();
    }
  }

  void on_initial_pose(const Pose & msg) {
    if (!msg.header.frame_id.empty() && msg.header.frame_id != "map") { return; }
    const auto & p = msg.pose.pose.position;
    const auto & q = msg.pose.pose.orientation;
    const double qnorm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(qnorm) || qnorm < 0.5) { return; }
    const double heading = yaw(q);
    measurements_.erase(std::remove_if(measurements_.begin(), measurements_.end(),
      [](const Measurement & measurement) { return measurement.source < 2; }), measurements_.end());
    core::Vector6d state = local_.getLatestX();
    state(0) = p.x;
    state(1) = p.y;
    state(2) = heading;
    state(3) = 0.0;
    core::Matrix6d covariance = core::Matrix6d::Identity() * 0.25;
    if (std::isfinite(msg.pose.covariance[0]) && msg.pose.covariance[0] > 0.0) {
      covariance(0, 0) = msg.pose.covariance[0];
    }
    if (std::isfinite(msg.pose.covariance[7]) && msg.pose.covariance[7] > 0.0) {
      covariance(1, 1) = msg.pose.covariance[7];
    }
    if (std::isfinite(msg.pose.covariance[35]) && msg.pose.covariance[35] > 0.0) {
      covariance(2, 2) = msg.pose.covariance[35];
    }
    covariance(3, 3) = yaw_bias_ ? 0.0001 : 0.0;
    global_.init(state, covariance, steps_);
    global_z_ = std::isfinite(p.z) ? p.z : 0.0;
    global_ready_ = true;
    ndt_converged_ = false;
    last_ndt_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
  }

  void on_ndt(const Pose & msg, bool reseed = false) {
    const rclcpp::Time stamp(msg.header.stamp);
    const double age = (now() - stamp).seconds();
    const double heading = yaw(msg.pose.pose.orientation);
    const auto & covariance_xy = msg.pose.covariance;
    if (msg.header.frame_id != "map" || stamp.nanoseconds() == 0 || age > 1.0 || age < -0.10 ||
        stamp < last_ndt_stamp_ || (!reseed && stamp == last_ndt_stamp_) ||
        !std::isfinite(msg.pose.pose.position.x) || !std::isfinite(msg.pose.pose.position.y) ||
        !std::isfinite(heading) || !(covariance_xy[0] > 0.0 && covariance_xy[0] < 1.0) ||
        !(covariance_xy[7] > 0.0 && covariance_xy[7] < 1.0) ||
        !(covariance_xy[35] > 0.0 && std::isfinite(covariance_xy[35]))) { return; }
    last_ndt_stamp_ = stamp;
    const double obs_z = std::isfinite(msg.pose.pose.position.z) ? msg.pose.pose.position.z : global_z_;
    if (!global_ready_ || !ndt_converged_ || reseed) {
      measurements_.erase(std::remove_if(measurements_.begin(), measurements_.end(),
        [](const Measurement & measurement) { return measurement.source < 2; }), measurements_.end());
      core::Vector6d state = local_.getLatestX();
      state(0) = msg.pose.pose.position.x;
      state(1) = msg.pose.pose.position.y;
      state(2) = heading;
      state(3) = 0.0;
      core::Matrix6d covariance = core::Matrix6d::Identity() * 0.01;
      for (int i = 0; i < 3; ++i) {
        const int index = i == 2 ? 5 : i;
        covariance(i, i) = std::max(1e-8, msg.pose.covariance[index * 7]);
      }
      covariance(3, 3) = yaw_bias_ ? 0.0001 : 0.0;
      global_.init(state, covariance, steps_);
      global_z_ = obs_z;
      global_ready_ = true;
      ndt_converged_ = true;
      ++accepted_[0];
      return;
    }
    // Lightweight 1D smoothing of z (mirroring Autoware Simple1DFilter)
    global_z_ = 0.65 * global_z_ + 0.35 * obs_z;
    enqueue(0, msg.header.stamp, {0, 1, 2},
      {msg.pose.pose.position.x, msg.pose.pose.position.y, yaw(msg.pose.pose.orientation)},
      {msg.pose.covariance[0], msg.pose.covariance[7], msg.pose.covariance[35]}, pose_smoothing_);
  }

  void on_gnss(const sensor_msgs::msg::NavSatFix & msg) {
    if (!get_parameter("gnss.origin_configured").as_bool() || msg.status.status < 0 ||
        !global_ready_ || !ndt_converged_ ||
        !std::isfinite(msg.latitude) || !std::isfinite(msg.longitude)) {
      ++rejected_[1];
      return;
    }
    constexpr double radius = 6378137.0;
    constexpr double radians = 3.14159265358979323846 / 180.0;
    const double origin_lat = get_parameter("gnss.origin_latitude").as_double();
    const double origin_lon = get_parameter("gnss.origin_longitude").as_double();
    const double map_yaw = get_parameter("gnss.map_yaw").as_double();
    const double antenna_x = get_parameter("gnss.antenna_x").as_double();
    const double antenna_y = get_parameter("gnss.antenna_y").as_double();
    const double east = (msg.longitude - origin_lon) * radians * radius * std::cos(origin_lat * radians);
    const double north = (msg.latitude - origin_lat) * radians * radius;
    const double c = std::cos(map_yaw);
    const double s = std::sin(map_yaw);
    const auto state = global_.getLatestX();
    const double heading = state(2) + state(3);
    const double x = get_parameter("gnss.map_x").as_double() + c * east + s * north -
      std::cos(heading) * antenna_x + std::sin(heading) * antenna_y;
    const double y = get_parameter("gnss.map_y").as_double() - s * east + c * north -
      std::sin(heading) * antenna_x - std::cos(heading) * antenna_y;
    const bool known = msg.position_covariance_type != sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_UNKNOWN;
    const double east_variance = known && msg.position_covariance[0] > 0.0 ?
      std::max(gnss_variance_, msg.position_covariance[0]) : gnss_variance_;
    const double north_variance = known && msg.position_covariance[4] > 0.0 ?
      std::max(gnss_variance_, msg.position_covariance[4]) : gnss_variance_;
    enqueue(1, msg.header.stamp, {0, 1}, {x, y},
      {c * c * east_variance + s * s * north_variance,
       s * s * east_variance + c * c * north_variance}, pose_smoothing_);
  }

  bool update(Filter & filter, const Measurement & measurement, double current) {
    const double additional = measurement.source < 2 ? pose_delay_ : twist_delay_;
    const double delay = current - measurement.stamp + additional;
    if (delay < -0.05 || history_.empty() || delay > current - history_.back()) { return false; }
    int slot = 0;
    double best = 1e9;
    for (size_t i = 0; i < history_.size(); ++i) {
      const double error = std::abs(current - history_[i] - std::max(0.0, delay));
      if (error < best) { best = error; slot = static_cast<int>(i); }
    }
    Eigen::MatrixXd h = Eigen::MatrixXd::Zero(measurement.indices.size(), 6);
    Eigen::VectorXd predicted(measurement.indices.size());
    Eigen::VectorXd observed = measurement.values;
    for (size_t i = 0; i < measurement.indices.size(); ++i) {
      const int index = measurement.indices[i];
      h(i, index) = 1.0;
      predicted(i) = filter.getXelement(slot * 6 + index);
      if (index == 2) { observed(i) = predicted(i) + core::normalize_yaw(observed(i) - predicted(i)); }
    }
    Eigen::MatrixXd covariance = h * filter.getLatestP() * h.transpose();
    covariance.diagonal().array() += 1e-10;
    const double distance = core::mahalanobis(predicted, observed, covariance);
    const double gate = measurement.source < 2 ? pose_gate_ : twist_gate_;
    if (!std::isfinite(distance) || distance > gate) { return false; }
    return filter.updateWithDelay(observed, h,
      measurement.covariance * measurement.smoothing, slot);
  }

  void predict(Filter & filter, double dt) {
    const core::Vector6d state = filter.getLatestX();
    filter.predictWithDelay(core::predict_next_state(state, dt),
      core::create_state_transition_matrix(state, dt),
      core::process_noise_covariance(std::pow(proc_yaw_ * dt, 2),
        std::pow(proc_vx_ * dt, 2), std::pow(proc_wz_ * dt, 2)));
  }

  static geometry_msgs::msg::TransformStamped transform(
    const rclcpp::Time & stamp, const std::string & parent, const std::string & child,
    double x, double y, double heading)
  {
    geometry_msgs::msg::TransformStamped result;
    result.header.stamp = stamp;
    result.header.frame_id = parent;
    result.child_frame_id = child;
    result.transform.translation.x = x;
    result.transform.translation.y = y;
    result.transform.rotation.z = std::sin(heading / 2.0);
    result.transform.rotation.w = std::cos(heading / 2.0);
    return result;
  }

  nav_msgs::msg::Odometry odometry(Filter & filter, const rclcpp::Time & stamp, const std::string & frame, double z_val = 0.0) {
    const core::Vector6d state = filter.getLatestX();
    const core::Matrix6d covariance = filter.getLatestP();
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = frame;
    odom.child_frame_id = "base_footprint";
    odom.pose.pose.position.x = state(0);
    odom.pose.pose.position.y = state(1);
    odom.pose.pose.position.z = z_val;
    const double heading = state(2) + state(3);
    odom.pose.pose.orientation.z = std::sin(heading / 2.0);
    odom.pose.pose.orientation.w = std::cos(heading / 2.0);
    const std::array<int, 3> pose_indices{0, 1, 5};
    for (int row = 0; row < 3; ++row) {
      for (int column = 0; column < 3; ++column) {
        odom.pose.covariance[pose_indices[row] * 6 + pose_indices[column]] = covariance(row, column);
      }
    }
    const bool stopped = (std::abs(state(4)) < stop_vx_thresh_ && std::abs(state(5)) < stop_wz_thresh_);
    odom.twist.twist.linear.x = stopped ? 0.0 : state(4);
    odom.twist.twist.angular.z = stopped ? 0.0 : state(5);
    odom.twist.covariance[0] = covariance(4, 4);
    odom.twist.covariance[35] = covariance(5, 5);
    return odom;
  }

  void tick() {
    const auto stamp = now();
    const double current = stamp.seconds();
    if (last_time_ < 0.0) { last_time_ = current; }
    const double dt = current - last_time_;
    last_time_ = current;
    if (dt <= 0.0 || dt > 1.0) {
      if (dt < 0.0 || dt > 1.0) {
        history_.clear();
        measurements_.clear();
        global_ready_ = false;
        ndt_converged_ = false;
        last_ndt_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      }
      return;
    }
    history_.push_front(current);
    while (history_.size() > static_cast<size_t>(steps_)) { history_.pop_back(); }
    predict(local_, dt);
    if (global_ready_) { predict(global_, dt); }
    for (auto iterator = measurements_.begin(); iterator != measurements_.end();) {
      bool success = false;
      if (iterator->source >= 2) {
        success = update(local_, *iterator, current);
        if (global_ready_) { success = update(global_, *iterator, current) && success; }
      } else if (global_ready_) {
        success = update(global_, *iterator, current);
      }
      if (success) { ++accepted_[iterator->source]; } else { ++rejected_[iterator->source]; }
      if (--iterator->remaining <= 0 || !success) { iterator = measurements_.erase(iterator); } else { ++iterator; }
    }
    const auto local_odom = odometry(local_, stamp, "odom");
    odom_pub_->publish(local_odom);
    const double local_yaw = yaw(local_odom.pose.pose.orientation);
    std::vector<geometry_msgs::msg::TransformStamped> transforms;
    transforms.push_back(transform(stamp, "odom", "base_footprint",
      local_odom.pose.pose.position.x, local_odom.pose.pose.position.y, local_yaw));
    if (global_ready_) {
      const auto global_odom = odometry(global_, stamp, "map", global_z_);
      global_odom_pub_->publish(global_odom);
      Pose pose;
      pose.header = global_odom.header;
      pose.pose = global_odom.pose;
      global_pub_->publish(pose);
      Twist twist;
      twist.header.stamp = stamp;
      twist.header.frame_id = "base_link";
      twist.twist = global_odom.twist;
      twist_pub_->publish(twist);
      const double angle = core::normalize_yaw(yaw(global_odom.pose.pose.orientation) - local_yaw);
      const double lx = local_odom.pose.pose.position.x;
      const double ly = local_odom.pose.pose.position.y;
      transforms.push_back(transform(stamp, "map", "odom",
        global_odom.pose.pose.position.x - std::cos(angle) * lx + std::sin(angle) * ly,
        global_odom.pose.pose.position.y - std::sin(angle) * lx - std::cos(angle) * ly, angle));
    }
    broadcaster_->sendTransform(transforms);
    if (++ticks_ % 5 == 0) { diagnostics(stamp); }
  }

  void diagnostics(const rclcpp::Time & stamp) {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = stamp;
    auto & status = array.status.emplace_back();
    status.name = "core_ekf: observations";
    status.hardware_id = "navigation";
    status.level = ndt_converged_ ? 0 : 1;
    status.message = ndt_converged_ ? "initialized" :
      (global_ready_ ? "previewing initial pose (waiting for NDT alignment)" : "waiting for accepted NDT alignment");
    const std::array<std::string, 4> names{"ndt", "gnss", "imu", "open_loop"};
    const std::array<bool, 4> enabled{ndt_enabled_, gnss_enabled_, imu_enabled_, wheel_enabled_};
    for (size_t i = 0; i < 4; ++i) {
      auto add = [&status](const std::string & key, const std::string & value) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = value;
        status.values.push_back(item);
      };
      add(names[i] + ".enabled", enabled[i] ? "true" : "false");
      add(names[i] + ".accepted", std::to_string(accepted_[i]));
      add(names[i] + ".rejected", std::to_string(rejected_[i]));
    }
    diagnostics_pub_->publish(array);
  }

  bool imu_enabled_, ndt_enabled_, gnss_enabled_, wheel_enabled_, yaw_bias_;
  bool global_ready_{false};
  bool ndt_converged_{false};
  double rate_, pose_gate_, twist_gate_, pose_delay_, twist_delay_, proc_yaw_, proc_vx_, proc_wz_;
  double stop_vx_thresh_{0.04}, stop_wz_thresh_{0.02}, global_z_{0.0};
  double imu_variance_, gnss_variance_;
  int steps_, pose_smoothing_, twist_smoothing_, ticks_{0};
  double last_time_{-1.0};
  Filter local_, global_;
  std::deque<double> history_;
  std::deque<Measurement> measurements_;
  std::array<uint64_t, 4> accepted_{};
  std::array<uint64_t, 4> rejected_{};
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gnss_sub_;
  rclcpp::Subscription<Pose>::SharedPtr ndt_sub_, initial_sub_, alignment_sub_;
  rclcpp::Time last_ndt_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<Twist>::SharedPtr wheel_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_, global_odom_pub_;
  rclcpp::Publisher<Pose>::SharedPtr global_pub_;
  rclcpp::Publisher<Twist>::SharedPtr twist_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CoreEkfNode>());
  rclcpp::shutdown();
  return 0;
}
