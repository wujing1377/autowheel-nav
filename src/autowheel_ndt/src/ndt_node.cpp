#include <algorithm>
#include <atomic>
#include <sstream>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#include <utility>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/ndt.h>
#include "autowheel_ndt/matcher.hpp"
#include "autowheel_ndt/prediction_buffer.hpp"
#include <pcl_conversions/pcl_conversions.h>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/int32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

using Cloud = pcl::PointCloud<pcl::PointXYZ>;
enum class LocalizationHealth { WAITING, INITIALIZING, HEALTHY, DEGRADED, LOST, RELOCALIZING };

class NdtNode : public rclcpp::Node {
public:
  NdtNode() : Node("ndt_node") {
    mode_ = declare_parameter<std::string>("mode", "mapping");
    map_path_ = declare_parameter<std::string>("map_path", "/workspace/maps/campus.pcd");
    grid_path_ = declare_parameter<std::string>("grid_path", "/workspace/maps/campus");
    min_range_ = declare_parameter<double>("min_range", 0.45);
    max_range_ = declare_parameter<double>("max_range", 30.0);
    map_voxel_ = declare_parameter<double>("map_voxel", 0.15);
    resolution_ = declare_parameter<double>("ndt_resolution", mode_ == "localization" ? 2.0 : 0.75);
    core_epsilon_ = declare_parameter<double>("ndt.trans_epsilon", 0.01);
    core_step_ = declare_parameter<double>("ndt.step_size", 0.1);
    core_max_iterations_ = declare_parameter<int>("ndt.max_iterations", 30);
    core_particles_ = declare_parameter<int>("initial_pose_estimation.particles_num", 200);
    core_startup_trials_ = declare_parameter<int>("initial_pose_estimation.n_startup_trials", 100);
    init_z_stddev_floor_ = declare_parameter<double>("initial_pose_estimation.z_stddev_floor", 0.15);
    init_rp_stddev_floor_ = declare_parameter<double>("initial_pose_estimation.rp_stddev_floor", 0.05);
    required_distance_ = declare_parameter<double>("sensor_points.required_distance", 3.0);
    tracking_distance_tolerance_ = declare_parameter<double>(
      "validation.initial_to_result_distance_tolerance_m", 1.5);
    core_score_type_ = declare_parameter<int>("score_estimation.converged_param_type", 1);
    core_tp_threshold_ = declare_parameter<double>("score_estimation.converged_param_transform_probability", 3.0);
    core_nvtl_threshold_ = declare_parameter<double>("score_estimation.converged_param_nearest_voxel_transformation_likelihood", 2.3);
    source_voxel_size_ = declare_parameter<double>("source_voxel_size", 0.20);
    max_source_points_ = declare_parameter<int>("max_source_points", 0);
    declare_parameter<int>("ndt_threads", 4);
    target_radius_ = declare_parameter<double>("target_radius", 40.0);
    target_update_distance_ = declare_parameter<double>("target_update_distance", 2.0);
    min_transform_probability_ = declare_parameter<double>("min_transform_probability", 1.0);
    min_mapping_transform_probability_ = declare_parameter<double>(
      "min_mapping_transform_probability", 0.0);
    autosave_interval_ = declare_parameter<double>("autosave_interval", 5.0);
    wait_for_initial_pose_ = declare_parameter<bool>("wait_for_initial_pose", true);
    use_odometry_ = declare_parameter<bool>("use_odometry", true);
    publish_map_tf_ = declare_parameter<bool>("publish_map_tf", true);
    max_consecutive_rejects_ = declare_parameter<int>("max_consecutive_rejects", 5);
    keyframe_distance_ = declare_parameter<double>("keyframe_distance", 1.0);
    keyframe_angle_ = declare_parameter<double>("keyframe_angle", 0.35);
    mapping_ = mode_ != "localization";
    have_pose_ = mapping_ || !wait_for_initial_pose_;
    health_ = have_pose_ ? LocalizationHealth::INITIALIZING : LocalizationHealth::WAITING;

    ndt_.setMapping(mapping_);
    ndt_.setTransformationEpsilon(mapping_ ? 0.01 : core_epsilon_);
    ndt_.setStepSize(mapping_ ? 0.1 : core_step_);
    ndt_.setResolution(static_cast<float>(resolution_));
    ndt_.setMaximumIterations(mapping_ ? 30 : core_max_iterations_);
    ndt_.setNeighborhoodSearchMethod(pclomp::DIRECT7);
    ndt_.setNumThreads(static_cast<int>(get_parameter("ndt_threads").as_int()));
    if (core_score_type_ != 0 && core_score_type_ != 1) {
      throw std::invalid_argument("Core NDT score type must be 0 (TP) or 1 (NVTL)");
    }

    auto sensor_qos = rclcpp::SensorDataQoS();
    auto cloud_qos = rclcpp::SensorDataQoS();
    cloud_qos.keep_last(1);
    cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lidar_16/points", cloud_qos,
      std::bind(&NdtNode::on_cloud, this, std::placeholders::_1));
    rclcpp::SubscriptionOptions sensor_options;
    sensor_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sensor_options.callback_group = sensor_group_;
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", sensor_qos,
      std::bind(&NdtNode::on_imu, this, std::placeholders::_1), sensor_options);
    rclcpp::SubscriptionOptions initial_options;
    initial_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    initial_options.callback_group = initial_group_;
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      std::bind(&NdtNode::queue_initial_pose, this, std::placeholders::_1), initial_options);
    use_ekf_prediction_ = declare_parameter<bool>("use_ekf_prediction", false);
    if (use_ekf_prediction_) {
      prediction_sub_ = create_subscription<nav_msgs::msg::Odometry>("/ekf/odom", 10,
        [this](const nav_msgs::msg::Odometry::SharedPtr msg) { prediction_buffer_.push(*msg); },
        sensor_options);
    }
    survey_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/survey_pose", 10,
      std::bind(&NdtNode::on_survey, this, std::placeholders::_1));

    rclcpp::QoS map_qos{rclcpp::KeepLast(1)};
    map_qos.reliable().transient_local();
    map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_map", map_qos);
    if (declare_parameter<bool>("publish_grid", false)) {
      grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>("/map", map_qos);
    }
    grid_min_height_ = declare_parameter<double>("grid.min_obstacle_height", 0.15);
    grid_max_height_ = declare_parameter<double>("grid.max_obstacle_height", 1.40);
    grid_base_height_ = declare_parameter<double>("grid.base_height", 0.13);
    grid_obstacle_max_range_ = declare_parameter<double>("grid.obstacle_max_range", 8.0);
    grid_free_max_range_ = declare_parameter<double>("grid.free_max_range", 12.0);
    grid_update_distance_ = declare_parameter<double>("grid.update_distance", 0.08);
    grid_update_angle_ = declare_parameter<double>("grid.update_angle", 0.05);
    if (mapping_) {
      obstacle_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lidar_16/obstacle_points", cloud_qos,
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
          Cloud::Ptr cloud(new Cloud);
          pcl::fromROSMsg(*msg, *cloud);
          std::lock_guard<std::mutex> lock(seg_mutex_);
          latest_obstacles_ = cloud;
          latest_obstacles_stamp_ = rclcpp::Time(msg->header.stamp);
        }, sensor_options);
      ground_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "/lidar_16/ground_points", cloud_qos,
        [this](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
          Cloud::Ptr cloud(new Cloud);
          pcl::fromROSMsg(*msg, *cloud);
          std::lock_guard<std::mutex> lock(seg_mutex_);
          latest_ground_ = cloud;
          latest_ground_stamp_ = rclcpp::Time(msg->header.stamp);
        }, sensor_options);
    }
    scan_timeout_ = declare_parameter<double>("tracking.scan_timeout", 0.75);
    tracking_warn_age_ = declare_parameter<double>("tracking.warn_age", 0.65);
    tracking_lost_age_ = declare_parameter<double>("tracking.lost_age", 1.50);
    if (!(grid_update_distance_ >= 0.0 && grid_update_angle_ >= 0.0 &&
          grid_max_height_ > grid_min_height_ && scan_timeout_ > 0.0 &&
          tracking_warn_age_ > 0.0 && tracking_lost_age_ > tracking_warn_age_)) {
      throw std::invalid_argument("invalid occupancy projection or tracking freshness limits");
    }
    initial_progress_pub_ = create_publisher<std_msgs::msg::String>("/ndt/initialization_progress", 10);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("/ndt/trajectory", 10);
    status_pub_ = create_publisher<visualization_msgs::msg::Marker>("/ndt/status", 10);
    health_pub_ = create_publisher<std_msgs::msg::String>("/ndt/health", 10);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/ndt/pose_with_covariance", 10);
    verified_pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/ndt/initial_alignment", 10);
    aligned_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt/points_aligned", sensor_qos);
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    score_pub_ = create_publisher<std_msgs::msg::Float32>("/ndt/transform_probability", 10);
    time_pub_ = create_publisher<std_msgs::msg::Float32>("/ndt/execution_time_ms", 10);
    correction_pub_ = create_publisher<std_msgs::msg::Float32>("/ndt/correction_distance", 10);
    iterations_pub_ = create_publisher<std_msgs::msg::Int32>("/ndt/iterations", 10);
    debug_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>("/ndt/debug_markers", 10);
    candidates_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(
      "/ndt/monte_carlo_initial_pose_marker", 10);
    quality_pub_ = create_publisher<visualization_msgs::msg::Marker>("/ndt/quality_trajectory", 10);
    map_points_pub_ = create_publisher<std_msgs::msg::Int32>("/ndt/map_points", 10);
    keyframes_pub_ = create_publisher<std_msgs::msg::Int32>("/ndt/keyframes", 10);
    rejected_keyframes_pub_ = create_publisher<std_msgs::msg::Int32>("/ndt/rejected_keyframes", 10);
    keyframes_marker_pub_ = create_publisher<visualization_msgs::msg::Marker>("/ndt/keyframes_marker", 10);
    map_state_pub_ = create_publisher<std_msgs::msg::String>("/ndt/map_state", 10);
    map_save_status_pub_ = create_publisher<std_msgs::msg::String>("/ndt/map_save_status", 10);
    path_.header.frame_id = "map";
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);

    if (!mapping_) {
      Cloud::Ptr raw(new Cloud);
      if (pcl::io::loadPCDFile(map_path_, *raw) < 0 || raw->empty()) {
        RCLCPP_ERROR(get_logger(), "failed to load NDT map %s", map_path_.c_str());
      } else {
        set_map(raw);
        publish_map(now());
        RCLCPP_INFO(get_logger(), "loaded %zu map points from %s", map_->size(), map_path_.c_str());
      }
    }

    if (mode_ != "calibration") {
      service_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
      save_srv_ = create_service<std_srvs::srv::Trigger>(
        "/ndt/save_map",
        std::bind(&NdtNode::on_save, this, std::placeholders::_1, std::placeholders::_2),
        rclcpp::ServicesQoS(), service_group_);
    }
    freeze_srv_ = create_service<std_srvs::srv::SetBool>(
      "/ndt/freeze_map",
      std::bind(&NdtNode::on_freeze, this, std::placeholders::_1, std::placeholders::_2));
    save_worker_ = std::thread(&NdtNode::save_loop, this);
    timer_ = create_timer(
      std::chrono::milliseconds(20), std::bind(&NdtNode::on_timer, this));

    RCLCPP_INFO(
      get_logger(), "%s DIRECT7 %s, resolution %.2f m",
      mapping_ ? "koide3 ndt_omp" : "Autoware Core multigrid_ndt_omp", mode_.c_str(), resolution_);
  }

  ~NdtNode() override {
    {
      std::lock_guard<std::mutex> lock(save_mutex_);
      save_stop_ = true;
    }
    save_cv_.notify_all();
    if (save_worker_.joinable()) {
      save_worker_.join();
    }
  }

private:
  static const char * health_name(LocalizationHealth health) {
    switch (health) {
      case LocalizationHealth::WAITING: return "waiting";
      case LocalizationHealth::INITIALIZING: return "initializing";
      case LocalizationHealth::HEALTHY: return "healthy";
      case LocalizationHealth::DEGRADED: return "degraded";
      case LocalizationHealth::LOST: return "lost";
      case LocalizationHealth::RELOCALIZING: return "relocalizing";
    }
    return "unknown";
  }

  Cloud::Ptr downsample(const Cloud::Ptr & input) const {
    Cloud::Ptr filtered(new Cloud);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setLeafSize(map_voxel_, map_voxel_, map_voxel_);
    voxel.setInputCloud(input);
    voxel.filter(*filtered);
    return filtered;
  }

  bool lookup_odom(double & x, double & y, double & yaw, const rclcpp::Time & stamp) {
    try {
      tf2::TimePoint when = tf2::TimePointZero;
      if (stamp.nanoseconds() > 0) {
        when = tf2::timeFromSec(stamp.seconds());
      }
      const auto tf = tf_buffer_->lookupTransform(
        "odom", "base_link", when, tf2::durationFromSec(0.05));
      x = tf.transform.translation.x;
      y = tf.transform.translation.y;
      const auto & q = tf.transform.rotation;
      yaw = std::atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      return true;
    } catch (const tf2::TransformException &) {
      return false;
    }
  }

  void compose_base(
    double ox, double oy, double oyaw,
    double & mx, double & my, double & myaw) const
  {
    const double c = std::cos(map_tyaw_);
    const double s = std::sin(map_tyaw_);
    mx = map_tx_ + c * ox - s * oy;
    my = map_ty_ + s * ox + c * oy;
    myaw = std::atan2(std::sin(map_tyaw_ + oyaw), std::cos(map_tyaw_ + oyaw));
  }

  void set_map_odom(
    double base_x, double base_y, double base_yaw,
    double ox, double oy, double oyaw)
  {
    map_tyaw_ = std::atan2(std::sin(base_yaw - oyaw), std::cos(base_yaw - oyaw));
    const double c = std::cos(map_tyaw_);
    const double s = std::sin(map_tyaw_);
    map_tx_ = base_x - (c * ox - s * oy);
    map_ty_ = base_y - (s * ox + c * oy);
    have_pose_ = true;
  }

  void set_map(const Cloud::Ptr & raw) {
    map_ = downsample(raw);
    have_map_ = !map_->empty();
    ++map_generation_;
  }

  size_t set_local_target(double x, double y) {
    const bool keep_mapping_target = mapping_ && mode_ != "calibration" && !frozen_;
    if (target_valid_ && (keep_mapping_target || target_generation_ == map_generation_) &&
        std::hypot(x - target_center_x_, y - target_center_y_) < target_update_distance_) {
      return target_size_;
    }
    Cloud::Ptr local(new Cloud);
    local->reserve(4096);
    const double kRadius2 = target_radius_ * target_radius_;
    for (const auto & point : map_->points) {
      const double dx = point.x - x;
      const double dy = point.y - y;
      if (dx * dx + dy * dy <= kRadius2) {
        local->push_back(point);
      }
    }
    if (local->size() < 300) {
      ndt_.setInputTarget(map_);
      target_size_ = map_->size();
    } else {
      ndt_.setInputTarget(local);
      target_size_ = local->size();
    }
    target_center_x_ = x;
    target_center_y_ = y;
    target_generation_ = map_generation_;
    target_valid_ = true;
    return target_size_;
  }

  Cloud::Ptr scan_in_base(const sensor_msgs::msg::PointCloud2 & msg) const {
    Cloud raw;
    pcl::fromROSMsg(msg, raw);
    if (msg.header.frame_id != "base_link") {
      try {
        const auto transform = tf_buffer_->lookupTransform(
          "base_link", msg.header.frame_id, rclcpp::Time(msg.header.stamp)).transform;
        const auto & q = transform.rotation;
        const auto & p = transform.translation;
        Eigen::Isometry3f to_base = Eigen::Isometry3f::Identity();
        to_base.linear() = Eigen::Quaternionf(q.w, q.x, q.y, q.z).normalized().toRotationMatrix();
        to_base.translation() = Eigen::Vector3f(p.x, p.y, p.z);
        pcl::transformPointCloud(raw, raw, to_base);
      } catch (const tf2::TransformException &) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "no stamped transform from cloud frame '%s' to base_link", msg.header.frame_id.c_str());
        return Cloud::Ptr(new Cloud);
      }
    }
    Cloud::Ptr out(new Cloud);
    out->reserve(raw.size());
    for (const auto & p : raw.points) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
        continue;
      }
      const double range = std::hypot(p.x, p.y);
      if (range < min_range_ || range > max_range_) {
        continue;
      }
      out->push_back(p);
    }
    if (source_voxel_size_ > 0.0) {
      Cloud::Ptr filtered(new Cloud);
      pcl::VoxelGrid<pcl::PointXYZ> voxel;
      voxel.setLeafSize(source_voxel_size_, source_voxel_size_, source_voxel_size_);
      voxel.setInputCloud(out);
      voxel.filter(*filtered);
      out = filtered;
    }
    if (max_source_points_ > 0 && static_cast<int>(out->size()) > max_source_points_) {
      Cloud::Ptr capped(new Cloud);
      capped->reserve(static_cast<size_t>(max_source_points_));
      const double step = static_cast<double>(out->size()) / static_cast<double>(max_source_points_);
      for (int i = 0; i < max_source_points_; ++i) {
        const size_t idx = std::min(out->size() - 1, static_cast<size_t>(i * step));
        capped->push_back(out->points[idx]);
      }
      return capped;
    }
    return out;
  }

  static double wrap_angle(double a) {
    return std::atan2(std::sin(a), std::cos(a));
  }

  static void quat_to_rpy(
    const geometry_msgs::msg::Quaternion & q,
    double & roll, double & pitch, double & yaw)
  {
    const double n = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!std::isfinite(n) || n < 0.5) {
      roll = pitch = yaw = 0.0;
      return;
    }
    tf2::Quaternion tq(q.x / n, q.y / n, q.z / n, q.w / n);
    tf2::Matrix3x3(tq).getRPY(roll, pitch, yaw);
  }

  static void matrix_to_xyzrpy(
    const Eigen::Matrix4f & t,
    double & x, double & y, double & z,
    double & roll, double & pitch, double & yaw)
  {
    x = static_cast<double>(t(0, 3));
    y = static_cast<double>(t(1, 3));
    z = static_cast<double>(t(2, 3));
    tf2::Matrix3x3 rot(
      t(0, 0), t(0, 1), t(0, 2),
      t(1, 0), t(1, 1), t(1, 2),
      t(2, 0), t(2, 1), t(2, 2));
    rot.getRPY(roll, pitch, yaw);
  }

  Eigen::Matrix4f guess_matrix(
    double x, double y, double z,
    double roll, double pitch, double yaw) const
  {
    Eigen::Affine3f tf = Eigen::Affine3f::Identity();
    tf.translation() << static_cast<float>(x), static_cast<float>(y), static_cast<float>(z);
    tf.linear() = (
      Eigen::AngleAxisf(static_cast<float>(yaw), Eigen::Vector3f::UnitZ()) *
      Eigen::AngleAxisf(static_cast<float>(pitch), Eigen::Vector3f::UnitY()) *
      Eigen::AngleAxisf(static_cast<float>(roll), Eigen::Vector3f::UnitX())
    ).toRotationMatrix();
    return tf.matrix();
  }

  bool core_score_valid(double probability, double likelihood) const {
    const double score = core_score_type_ == 0 ? probability : likelihood;
    const double threshold = core_score_type_ == 0 ? core_tp_threshold_ : core_nvtl_threshold_;
    return std::isfinite(score) && score > threshold;
  }

  void publish_likelihood(double likelihood) {
    if (!likelihood_pub_) {
      likelihood_pub_ = create_publisher<std_msgs::msg::Float32>(
        "/ndt/nearest_voxel_transformation_likelihood", 10);
    }
    std_msgs::msg::Float32 msg;
    msg.data = static_cast<float>(likelihood);
    likelihood_pub_->publish(msg);
  }

  void publish_pose_with_covariance(const rclcpp::Time & stamp, double covariance_scale, bool verified = false) {
    geometry_msgs::msg::PoseWithCovarianceStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = "map";
    pose.pose.pose.position.x = x_;
    pose.pose.pose.position.y = y_;
    pose.pose.pose.position.z = z_;
    tf2::Quaternion q;
    q.setRPY(roll_, pitch_, yaw_);
    pose.pose.pose.orientation.x = q.x();
    pose.pose.pose.orientation.y = q.y();
    pose.pose.pose.orientation.z = q.z();
    pose.pose.pose.orientation.w = q.w();
    const double scale = !mapping_ && have_pose_ ? 1.0 : std::clamp(covariance_scale, 1.0, 1000.0);
    pose.pose.covariance[0] = 0.0225 * scale;
    pose.pose.covariance[7] = 0.0225 * scale;
    pose.pose.covariance[14] = mapping_ ? 0.04 : 0.0225 * scale;
    pose.pose.covariance[21] = mapping_ ? 0.0025 : 0.000625 * scale;
    pose.pose.covariance[28] = mapping_ ? 0.0025 : 0.000625 * scale;
    pose.pose.covariance[35] = 0.000625 * scale;
    if (verified) { verified_pose_pub_->publish(pose); }
    pose_pub_->publish(pose);
  }

  void publish_diagnostics(
    const rclcpp::Time & stamp, int8_t level, const std::string & message,
    size_t input_size, size_t target_size, double score, double elapsed_ms,
    double correction, int iterations)
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = stamp;
    auto & status = array.status.emplace_back();
    status.name = "ndt_node: scan_matching";
    status.hardware_id = "lidar_16";
    status.level = level;
    status.message = message;
    auto add = [&status](const std::string & key, const std::string & value) {
      auto & item = status.values.emplace_back();
      item.key = key;
      item.value = value;
    };
    add("health", health_name(health_));
    add("input_points", std::to_string(input_size));
    add("target_points", std::to_string(target_size));
    add("transformation_probability", std::to_string(score));
    add("execution_time_ms", std::to_string(elapsed_ms));
    add("correction_distance_m", std::to_string(correction));
    add("iterations", std::to_string(iterations));
    add("consecutive_rejects", std::to_string(consecutive_rejects_));
    add("stale_or_reordered_scans", std::to_string(rejected_timestamps_));
    add("occupancy_scan_updates", std::to_string(grid_updates_));
    add("pose_prediction", prediction_source_);
    add("last_match_age_s", last_match_at_.nanoseconds() == 0 ? "unavailable" :
      std::to_string((now() - last_match_at_).seconds()));
    add("scan_interval_s", std::to_string(last_scan_dt_));
    add("measurement_age_sim_ms", std::to_string(last_measurement_age_ms_));
    add("target_time_ms", std::to_string(target_time_ms_));
    add("alignment_time_ms", std::to_string(alignment_time_ms_));
    add("correction_limit_m", std::to_string(last_correction_limit_));
    add("alignment_z_m", std::to_string(last_alignment_z_));
    add("alignment_roll_deg", std::to_string(roll_ * 180.0 / M_PI));
    add("alignment_pitch_deg", std::to_string(pitch_ * 180.0 / M_PI));
    add("alignment_yaw_correction_rad", std::to_string(last_alignment_yaw_));
    add("converged", last_converged_ ? "true" : "false");
    add("algorithm", mapping_ ? "koide3_ndt_omp" : "autoware_core_multigrid_ndt_omp");
    add("result_usable", last_converged_ ? "true" : "false");
    if (!mapping_) {
      add("nearest_voxel_transformation_likelihood",
        std::to_string(ndt_.getNearestVoxelTransformationLikelihood()));
      add("score_type", core_score_type_ == 0 ? "TP" : "NVTL");
      add("score_threshold", std::to_string(core_score_type_ == 0 ? core_tp_threshold_ : core_nvtl_threshold_));
    }
    add("source_voxel_size_m", std::to_string(source_voxel_size_));
    add("ndt_threads", std::to_string(get_parameter("ndt_threads").as_int()));
    diagnostics_pub_->publish(array);
    std_msgs::msg::String health_msg;
    health_msg.data = health_name(health_);
    health_pub_->publish(health_msg);
  }

  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    imu_wz_ = msg->angular_velocity.z;
    const auto & q = msg->orientation;
    const double qn = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (std::isfinite(qn) && qn > 0.5 && msg->orientation_covariance[0] >= 0.0) {
      double r = 0.0, p = 0.0, y_unused = 0.0;
      quat_to_rpy(q, r, p, y_unused);
      if (std::isfinite(r) && std::isfinite(p) && std::abs(r) < 0.5 && std::abs(p) < 0.5) {
        imu_roll_ = r;
        imu_pitch_ = p;
        have_imu_rp_ = true;
        imu_rp_stamp_ = now();
      }
    }
  }

  static double yaw_of(const geometry_msgs::msg::Quaternion & q) {
    return std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  void on_survey(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    std::lock_guard<std::mutex> lock(mutex_);
    survey_x_ = msg->pose.position.x;
    survey_y_ = msg->pose.position.y;
    survey_yaw_ = yaw_of(msg->pose.orientation);
    survey_stamp_ = rclcpp::Time(msg->header.stamp);
    have_survey_ = true;
  }

  void queue_initial_pose(geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    if (mode_ != "localization") { return; }
    const auto & p = msg->pose.pose;
    const auto & q = p.orientation;
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if ((!msg->header.frame_id.empty() && msg->header.frame_id != "map") ||
        !std::isfinite(p.position.x) || !std::isfinite(p.position.y) ||
        !std::isfinite(norm) || norm < 0.5) { return; }
    for (size_t i = 0; i < 6; ++i) {
      if (!std::isfinite(msg->pose.covariance[i * 7]) || msg->pose.covariance[i * 7] < 0.0) {
        return;
      }
    }
    std::lock_guard<std::mutex> lock(initial_mutex_);
    latest_initial_ = std::move(msg);
    ++initial_generation_;
  }

  void apply_initial_request() {
    geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr request;
    {
      std::lock_guard<std::mutex> lock(initial_mutex_);
      request = std::exchange(latest_initial_, nullptr);
      active_initial_generation_ = initial_generation_.load();
    }
    if (request) {
      initial_request_stamp_ = request->header.stamp;
      on_initial_pose(request);
    }
  }

  void on_initial_pose(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
    if (mapping_) {
      return;
    }
    const auto & p = msg->pose.pose;
    const double quaternion_norm = std::sqrt(
      p.orientation.x * p.orientation.x + p.orientation.y * p.orientation.y +
      p.orientation.z * p.orientation.z + p.orientation.w * p.orientation.w);
    const rclcpp::Time stamp(msg->header.stamp);
    if ((!msg->header.frame_id.empty() && msg->header.frame_id != "map") ||
        !std::isfinite(p.position.x) || !std::isfinite(p.position.y) ||
        quaternion_norm < 0.5 ||
        (stamp.nanoseconds() > 0 && now() - stamp > rclcpp::Duration::from_seconds(2.0))) {
      RCLCPP_WARN(get_logger(), "initial pose rejected: invalid frame, position, orientation or age");
      return;
    }
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    quat_to_rpy(p.orientation, roll, pitch, yaw);
    double ox = 0.0;
    double oy = 0.0;
    double oyaw = 0.0;
    if (use_odometry_ && !lookup_odom(ox, oy, oyaw, stamp) &&
        !lookup_odom(ox, oy, oyaw, rclcpp::Time())) {
      RCLCPP_WARN(get_logger(), "initial pose ignored, odom tf is not ready");
      return;
    }
    {
      std::lock_guard<std::mutex> lock(mutex_);
      initial_covariance_ = msg->pose.covariance;
      for (size_t i = 0; i < 6; ++i) {
        const double variance = initial_covariance_[i * 7];
        if (!std::isfinite(variance) || variance < 0.0) {
          RCLCPP_WARN(get_logger(), "initial pose rejected: invalid covariance");
          return;
        }
      }
      if (initial_covariance_[0] == 0.0) { initial_covariance_[0] = 0.25; }
      if (initial_covariance_[7] == 0.0) { initial_covariance_[7] = 0.25; }
      // Align with Autoware pose_initializer gnss_particle_covariance: ensure non-zero z/roll/pitch
      // sampling spread so TPE tolerates campus slopes and residual tilt.
      initial_covariance_[14] = std::max(initial_covariance_[14], init_z_stddev_floor_ * init_z_stddev_floor_);
      initial_covariance_[21] = std::max(initial_covariance_[21], init_rp_stddev_floor_ * init_rp_stddev_floor_);
      initial_covariance_[28] = std::max(initial_covariance_[28], init_rp_stddev_floor_ * init_rp_stddev_floor_);
      if (std::abs(roll) < 1e-6 && std::abs(pitch) < 1e-6 &&
          have_imu_rp_ && (now() - imu_rp_stamp_).seconds() <= 1.0) {
        roll = imu_roll_;
        pitch = imu_pitch_;
      }
      set_map_odom(p.position.x, p.position.y, yaw, ox, oy, oyaw);
      x_ = p.position.x;
      y_ = p.position.y;
      z_ = std::isfinite(p.position.z) ? p.position.z : 0.0;
      roll_ = roll;
      pitch_ = pitch;
      yaw_ = yaw;
      initial_x_ = x_;
      initial_y_ = y_;
      initial_roll_ = roll_;
      initial_pitch_ = pitch_;
      initial_yaw_ = yaw_;
      prediction_buffer_.clear(stamp.nanoseconds() > 0 ? stamp.seconds() : now().seconds());
      initial_alignment_pending_ = true;
      relocalization_pending_ = false;
      initialization_successes_ = 0;
      last_match_at_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      last_relocalization_attempt_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      have_pose_ = false;
      have_quality_last_ = false;
      vx_ = 0.0;
      vy_ = 0.0;
      have_stamp_ = false;
      consecutive_rejects_ = 0;
      health_ = LocalizationHealth::INITIALIZING;
    }
    std_msgs::msg::String health_msg;
    health_msg.data = "initializing";
    health_pub_->publish(health_msg);
    RCLCPP_INFO(
      get_logger(), "rough initial pose %.2f %.2f yaw %.2f; searching NDT candidates",
      p.position.x, p.position.y, yaw);
  }

  visualization_msgs::msg::Marker pose_marker(
    const std::string & name, int id, double x, double y, double yaw,
    float r, float g, float b, float alpha, double scale,
    const rclcpp::Time & stamp) const
  {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = stamp;
    marker.ns = name;
    marker.id = id;
    marker.type = visualization_msgs::msg::Marker::ARROW;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = x;
    marker.pose.position.y = y;
    marker.pose.position.z = 0.35;
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, yaw);
    marker.pose.orientation.x = q.x();
    marker.pose.orientation.y = q.y();
    marker.pose.orientation.z = q.z();
    marker.pose.orientation.w = q.w();
    marker.scale.x = 0.7 * scale;
    marker.scale.y = 0.12 * scale;
    marker.scale.z = 0.12 * scale;
    marker.color.r = r;
    marker.color.g = g;
    marker.color.b = b;
    marker.color.a = alpha;
    marker.lifetime = rclcpp::Duration::from_seconds(0.8);
    return marker;
  }

  void publish_debug_markers(
    const rclcpp::Time & stamp, double gx, double gy, double gyaw,
    double rx, double ry, double ryaw, bool accepted)
  {
    if (debug_pub_->get_subscription_count() == 0) { return; }
    visualization_msgs::msg::MarkerArray array;
    array.markers.push_back(pose_marker("initial_guess", 0, gx, gy, gyaw,
      0.15F, 0.55F, 1.0F, 0.9F, 1.0, stamp));
    array.markers.push_back(pose_marker("alignment_result", 1, rx, ry, ryaw,
      accepted ? 0.2F : 1.0F, accepted ? 0.95F : 0.25F, 0.25F, 0.95F, 1.0, stamp));
    visualization_msgs::msg::Marker correction;
    correction.header.frame_id = "map";
    correction.header.stamp = stamp;
    correction.ns = "correction";
    correction.id = 2;
    correction.type = visualization_msgs::msg::Marker::LINE_STRIP;
    correction.action = visualization_msgs::msg::Marker::ADD;
    correction.pose.orientation.w = 1.0;
    correction.scale.x = 0.035;
    correction.color.r = 1.0F;
    correction.color.g = 0.85F;
    correction.color.b = 0.15F;
    correction.color.a = 0.9F;
    correction.lifetime = rclcpp::Duration::from_seconds(0.8);
    geometry_msgs::msg::Point point;
    point.x = gx;
    point.y = gy;
    point.z = 0.4;
    correction.points.push_back(point);
    point.x = rx;
    point.y = ry;
    correction.points.push_back(point);
    array.markers.push_back(correction);
    debug_pub_->publish(array);
  }

  void publish_quality_point(double x, double y, double score, const rclcpp::Time & stamp)
  {
    if (quality_pub_->get_subscription_count() == 0) { return; }
    if (have_quality_last_ && std::hypot(x - quality_x_, y - quality_y_) < 2.0) {
      geometry_msgs::msg::Point first;
      first.x = quality_x_;
      first.y = quality_y_;
      first.z = 0.12;
      geometry_msgs::msg::Point second;
      second.x = x;
      second.y = y;
      second.z = 0.12;
      const float good = static_cast<float>(std::clamp(score / 3.0, 0.0, 1.0));
      std_msgs::msg::ColorRGBA color;
      color.r = 1.0F - good;
      color.g = good;
      color.b = 0.25F;
      color.a = 0.9F;
      quality_trajectory_.points.push_back(first);
      quality_trajectory_.points.push_back(second);
      quality_trajectory_.colors.push_back(color);
      quality_trajectory_.colors.push_back(color);
      if (quality_trajectory_.points.size() > 3000) {
        quality_trajectory_.points.erase(quality_trajectory_.points.begin(),
          quality_trajectory_.points.begin() + 2);
        quality_trajectory_.colors.erase(quality_trajectory_.colors.begin(),
          quality_trajectory_.colors.begin() + 2);
      }
    }
    quality_x_ = x;
    quality_y_ = y;
    have_quality_last_ = true;
    quality_trajectory_.header.frame_id = "map";
    quality_trajectory_.header.stamp = stamp;
    quality_trajectory_.ns = "quality_trajectory";
    quality_trajectory_.id = 0;
    quality_trajectory_.type = visualization_msgs::msg::Marker::LINE_LIST;
    quality_trajectory_.action = visualization_msgs::msg::Marker::ADD;
    quality_trajectory_.pose.orientation.w = 1.0;
    quality_trajectory_.scale.x = 0.035;
    quality_pub_->publish(quality_trajectory_);
  }

  struct AlignmentCandidate {
    double x{0.0};
    double y{0.0};
    double z{0.0};
    double roll{0.0};
    double pitch{0.0};
    double yaw{0.0};
    double score{-1.0};
    int iterations{0};
    bool valid{false};
  };

  // Lightweight Autoware map_height_fitter: estimate base_link z on the pointcloud map at (rx, ry).
  // Search radius 7.0 m exceeds C16's ~5.0 m lowest-beam ground blind spot so stationary map origins
  // still capture the ground ring instead of picking wall/tree points.
  double estimate_map_ground_z(double rx, double ry) const
  {
    if (!map_ || map_->empty()) { return 0.0; }
    std::vector<float> zs;
    zs.reserve(512);
    constexpr double kSearchR2 = 7.0 * 7.0;
    for (const auto & p : map_->points) {
      const double dx = p.x - rx;
      const double dy = p.y - ry;
      if (dx * dx + dy * dy <= kSearchR2 && std::isfinite(p.z) && std::abs(p.z) < 4.5f) {
        zs.push_back(p.z);
      }
    }
    if (zs.size() < 20) { return 0.0; }
    const size_t idx = std::min(zs.size() - 1, zs.size() / 20);  // 5th percentile = true ground floor
    std::nth_element(zs.begin(), zs.begin() + static_cast<ptrdiff_t>(idx), zs.end());
    // Map ground sits at -grid_base_height_ when base_link z=0; add grid_base_height_ to recover base_link z.
    return std::clamp(static_cast<double>(zs[idx]) + grid_base_height_, -4.0, 4.0);
  }

  void attempt_initial_alignment(
    const Cloud::Ptr & scan, const rclcpp::Time & stamp,
    double ox, double oy, double oyaw)
  {
    const auto started = std::chrono::steady_clock::now();
    const auto generation = active_initial_generation_;
    if (generation != initial_generation_) { return; }
    const bool relocalizing = relocalization_pending_ && !initial_alignment_pending_;
    if (relocalizing) {
      health_ = LocalizationHealth::RELOCALIZING;
    }
    last_relocalization_attempt_ = stamp;
    std::vector<AlignmentCandidate> candidates;
    Cloud best_aligned;
    const double rough_x = initial_x_;
    const double rough_y = initial_y_;
    const double rough_z = estimate_map_ground_z(rough_x, rough_y);
    double rough_roll = initial_roll_;
    double rough_pitch = initial_pitch_;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (have_imu_rp_ && (now() - imu_rp_stamp_).seconds() <= 1.0) {
        rough_roll = imu_roll_;
        rough_pitch = imu_pitch_;
      }
    }
    const double rough_yaw = initial_yaw_;
    int best_index = -1;
    double best_score = -1.0;
    double best_prob = 0.0;
    set_local_target(rough_x, rough_y);

    // Fast-path: try direct 6-DoF NDT alignment at the provided initial pose first
    // (instant ~50ms on mapping->navigation handoff or accurate clicks) before
    // running the full 200-particle TPE Monte-Carlo search.
    ndt_.setNumThreads(static_cast<int>(std::clamp<int64_t>(
      get_parameter("ndt_threads").as_int(), 1, 8)));
    ndt_.setInputSource(scan);
    Cloud direct_aligned;
    ndt_.align(direct_aligned, guess_matrix(rough_x, rough_y, rough_z, rough_roll, rough_pitch, rough_yaw));
    const Eigen::Matrix4f direct_tf = ndt_.getFinalTransformation();
    const double direct_prob = ndt_.getTransformationProbability();
    const double direct_nvtl = ndt_.getNearestVoxelTransformationLikelihood();
    const int direct_iters = ndt_.getFinalNumIteration();
    double direct_x = 0.0, direct_y = 0.0, direct_z = 0.0;
    double direct_roll = 0.0, direct_pitch = 0.0, direct_yaw = 0.0;
    matrix_to_xyzrpy(direct_tf, direct_x, direct_y, direct_z, direct_roll, direct_pitch, direct_yaw);
    const double direct_dyaw = wrap_angle(direct_yaw - rough_yaw);
    const bool direct_ok = direct_tf.allFinite() &&
      direct_iters > 0 &&
      core_score_valid(direct_prob, direct_nvtl) &&
      std::abs(direct_z - rough_z) < 0.80 && std::abs(direct_z) < 5.0 &&
      std::abs(direct_roll) < 0.45 && std::abs(direct_pitch) < 0.45 &&
      std::hypot(direct_x - rough_x, direct_y - rough_y) < 1.0 &&
      std::abs(direct_dyaw) < 0.35;
    const double sigma_xy = std::sqrt(std::max(initial_covariance_[0], initial_covariance_[7]));
    const double max_search_radius = std::clamp(std::max(3.5, 3.0 * sigma_xy), 3.5, 15.0);
    if (direct_ok) {
      if (generation != initial_generation_) { return; }
      AlignmentCandidate seed_candidate;
      seed_candidate.x = direct_x;
      seed_candidate.y = direct_y;
      seed_candidate.z = direct_z;
      seed_candidate.roll = direct_roll;
      seed_candidate.pitch = direct_pitch;
      seed_candidate.yaw = direct_yaw;
      seed_candidate.score = direct_nvtl;
      seed_candidate.iterations = direct_iters;
      seed_candidate.valid = true;
      candidates.push_back(seed_candidate);
      best_index = 0;
      best_score = direct_nvtl;
      best_prob = direct_prob;
      best_aligned = std::move(direct_aligned);
    } else {
      publish_initial_progress("searching", 0, candidates, -1);
      const auto progress = [&](const autowheel_ndt::CoreNdt::Result & result, size_t count) {
        if (generation != initial_generation_) { return false; }
        AlignmentCandidate candidate;
        matrix_to_xyzrpy(result.transform, candidate.x, candidate.y, candidate.z,
          candidate.roll, candidate.pitch, candidate.yaw);
        candidate.score = result.likelihood;
        candidate.iterations = result.iterations;
        // Align with Autoware ndt_scan_matcher_core: accept any finite candidate passing NVTL
        // threshold (do not discard converged high-NVTL particles at iteration == max_iterations),
        // bounded by campus search radius & ground-z guards against distant corridor false peaks.
        candidate.valid = result.transform.allFinite() &&
          result.iterations > 0 &&
          core_score_valid(result.probability, result.likelihood) &&
          std::abs(candidate.z - rough_z) < 1.00 && std::abs(candidate.z) < 5.0 &&
          std::abs(candidate.roll) < 0.45 && std::abs(candidate.pitch) < 0.45 &&
          std::hypot(candidate.x - rough_x, candidate.y - rough_y) < max_search_radius;
        candidates.push_back(candidate);
        if (candidate.valid && candidate.score > best_score) {
          best_score = candidate.score;
          best_prob = result.probability;
          best_index = static_cast<int>(candidates.size()) - 1;
          pcl::transformPointCloud(*scan, best_aligned, result.transform);
        }
        if (count % std::max(1, core_particles_ / 20) == 0 || count == static_cast<size_t>(core_particles_)) {
          publish_initial_progress("searching", count, candidates, best_index);
          publish_candidates(stamp, relocalizing, candidates, best_index);
          if (best_index >= 0 && aligned_pub_->get_subscription_count() > 0) {
            sensor_msgs::msg::PointCloud2 aligned_msg;
            pcl::toROSMsg(best_aligned, aligned_msg);
            aligned_msg.header.stamp = stamp;
            aligned_msg.header.frame_id = "map";
            aligned_pub_->publish(aligned_msg);
          }
        }
        return true;
      };
      ndt_.initialize(scan,
        {rough_x, rough_y, rough_z, rough_roll, rough_pitch, rough_yaw}, initial_covariance_,
        core_particles_, core_startup_trials_, progress);
    }
    std::lock_guard<std::mutex> initial_lock(initial_mutex_);
    if (generation != initial_generation_) { return; }
    publish_initial_progress(best_index >= 0 ? "verifying" : "failed",
      candidates.size(), candidates, best_index);

    const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
    std_msgs::msg::Float32 score_msg;
    score_msg.data = best_index >= 0 ? static_cast<float>(best_prob) : 0.0F;
    score_pub_->publish(score_msg);
    publish_likelihood(std::max(0.0, best_score));
    std_msgs::msg::Float32 time_msg;
    time_msg.data = static_cast<float>(elapsed_ms);
    time_pub_->publish(time_msg);
    if (best_index < 0) {
      health_ = relocalizing ? LocalizationHealth::LOST : LocalizationHealth::INITIALIZING;
      publish_diagnostics(stamp, diagnostic_msgs::msg::DiagnosticStatus::WARN,
        relocalizing ? "local relocalization failed" : "initial alignment failed",
        scan->size(), map_ ? map_->size() : 0, best_score, elapsed_ms, 0.0, 0);
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "%s failed; best score %.2f", relocalizing ? "relocalization" : "initial alignment", best_score);
      return;
    }

    const auto & best = candidates[static_cast<size_t>(best_index)];
    {
      std::lock_guard<std::mutex> lock(mutex_);
      set_map_odom(best.x, best.y, best.yaw, ox, oy, oyaw);
      x_ = best.x;
      y_ = best.y;
      z_ = best.z;
      roll_ = best.roll;
      pitch_ = best.pitch;
      yaw_ = best.yaw;
      initial_x_ = x_;
      initial_y_ = y_;
      initial_roll_ = roll_;
      initial_pitch_ = pitch_;
      initial_yaw_ = yaw_;
      vx_ = 0.0;
      vy_ = 0.0;
      have_stamp_ = true;
      last_stamp_ = stamp;
      have_pose_ = true;
      initial_alignment_pending_ = false;
      relocalization_pending_ = false;
      initialization_successes_ = 1;
      consecutive_rejects_ = 0;
      health_ = LocalizationHealth::INITIALIZING;
    }
    publish_debug_markers(stamp, rough_x, rough_y, rough_yaw, best.x, best.y, best.yaw, true);
    // Keep the particle result as an internal seed until subsequent scans confirm it.
    last_match_at_ = now();
    publish_quality_point(best.x, best.y, best_score, stamp);
    if (aligned_pub_->get_subscription_count() > 0) {
      sensor_msgs::msg::PointCloud2 aligned_msg;
      pcl::toROSMsg(best_aligned, aligned_msg);
      aligned_msg.header.stamp = stamp;
      aligned_msg.header.frame_id = "map";
      aligned_pub_->publish(aligned_msg);
    }
  }

  void publish_candidates(const rclcpp::Time & stamp, bool relocalizing,
    const std::vector<AlignmentCandidate> & candidates, int best_index)
  {
    if (candidates_pub_->get_subscription_count() == 0) { return; }
    visualization_msgs::msg::MarkerArray candidate_markers;
    for (size_t i = 0; i < candidates.size(); ++i) {
      const auto & candidate = candidates[i];
      const bool best = static_cast<int>(i) == best_index;
      candidate_markers.markers.push_back(pose_marker(
        relocalizing ? "relocalization_candidates" : "initialization_candidates",
        static_cast<int>(i), candidate.x, candidate.y, candidate.yaw,
        best ? 0.2F : (candidate.valid ? 0.1F : 1.0F),
        best ? 0.95F : (candidate.valid ? 0.65F : 0.25F),
        best ? 0.3F : (candidate.valid ? 0.95F : 0.25F),
        best ? 1.0F : 0.45F, best ? 1.1 : 0.65, stamp));
    }
    candidates_pub_->publish(candidate_markers);
  }

  void publish_initial_progress(const char * phase, size_t count,
    const std::vector<AlignmentCandidate> & candidates, int best_index)
  {
    std::ostringstream json;
    json << "{\"stamp\":[" << initial_request_stamp_.sec << ',' << initial_request_stamp_.nanosec
         << "],\"phase\":\"" << phase << "\",\"count\":" << count
         << ",\"total\":" << core_particles_ << ",\"candidates\":[";
    bool comma = false;
    for (const auto & p : candidates) {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.yaw)) { continue; }
      if (comma) { json << ','; }
      json << '[' << p.x << ',' << p.y << ',' << p.yaw << ',' << (p.valid ? 1 : 0) << ']';
      comma = true;
    }
    json << "],\"best\":";
    if (best_index >= 0) {
      const auto & best = candidates[best_index];
      json << '[' << best.x << ',' << best.y << ',' << best.yaw << ',' << best.score << ']';
    } else {
      json << "null";
    }
    json << '}';
    std_msgs::msg::String message;
    message.data = json.str();
    initial_progress_pub_->publish(message);
  }

  bool keyframe_due(double x, double y, double yaw) const
  {
    const double moved = std::hypot(x - insert_x_, y - insert_y_);
    const double turned = std::abs(std::atan2(
      std::sin(yaw - insert_yaw_), std::cos(yaw - insert_yaw_)));
    return moved >= keyframe_distance_ || turned >= keyframe_angle_;
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    apply_initial_request();
    const auto started = std::chrono::steady_clock::now();
    const rclcpp::Time stamp(msg->header.stamp);
    const double age = (now() - stamp).seconds();
    if (stamp.nanoseconds() == 0 || age > scan_timeout_ || age < -0.10 ||
        stamp <= last_cloud_stamp_) {
      ++rejected_timestamps_;
      return;
    }
    last_cloud_stamp_ = stamp;
    auto scan = scan_in_base(*msg);
    if (scan->size() < 50) { return; }
    if (!mapping_ && required_distance_ > 0.0) {
      double max_dist = 0.0;
      for (const auto & pt : scan->points) {
        max_dist = std::max(max_dist, static_cast<double>(std::hypot(pt.x, pt.y)));
      }
      if (max_dist < required_distance_) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
          "scan max distance %.2f m < required %.2f m; skipping NDT", max_dist, required_distance_);
        return;
      }
    }

    double ox = 0.0;
    double oy = 0.0;
    double oyaw = 0.0;
    if (use_odometry_ && !lookup_odom(ox, oy, oyaw, stamp)) {
      return;
    }
    if (!mapping_ && !have_map_) {
      return;
    }
    if (!mapping_ && (initial_alignment_pending_ || relocalization_pending_)) {
      if (last_relocalization_attempt_.nanoseconds() == 0 ||
          stamp - last_relocalization_attempt_ >= rclcpp::Duration::from_seconds(0.5)) {
        if (relocalization_pending_ && !initial_alignment_pending_ && use_odometry_) {
          compose_base(ox, oy, oyaw, initial_x_, initial_y_, initial_yaw_);
        }
        attempt_initial_alignment(scan, stamp, ox, oy, oyaw);
      }
      return;
    }
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    double x_prev = 0.0;
    double y_prev = 0.0;
    double dt = 0.0;
    bool have_map = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (use_odometry_) {
        compose_base(ox, oy, oyaw, x, y, yaw);
      } else {
        x = x_;
        y = y_;
        yaw = yaw_;
      }
      z = z_;
      roll = roll_;
      pitch = pitch_;
      have_map = have_map_;
      if (have_stamp_) {
        dt = (stamp - last_stamp_).seconds();
      }
    }
    bool ekf_predicted = false;
    if (use_ekf_prediction_ && initialization_successes_ >= 3) {
      ekf_predicted = prediction_buffer_.lookup(stamp.seconds(), x, y, z, roll, pitch, yaw);
    }
    prediction_source_ = ekf_predicted ? "global_ekf" : (use_odometry_ ? "local_odometry" : "scan_motion");
    x_prev = x;
    y_prev = y;
    const double prediction_dt = dt > 0.02 ? std::min(dt, 0.5) : 0.0;
    if (!ekf_predicted && (mapping_ || !use_odometry_)) {
      x += vx_ * prediction_dt;
      y += vy_ * prediction_dt;
    }

    if (mapping_ && !frozen_ && !have_map) {
      // Gravity-align the very first map keyframe using initial IMU roll/pitch so map +Z is
      // strictly vertical even when mapping starts on a sloped surface.
      double seed_roll = 0.0;
      double seed_pitch = 0.0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (have_imu_rp_ && (now() - imu_rp_stamp_).seconds() <= 1.0) {
          seed_roll = imu_roll_;
          seed_pitch = imu_pitch_;
        }
      }
      Cloud::Ptr seeded(new Cloud);
      pcl::transformPointCloud(*scan, *seeded, guess_matrix(0, 0, 0, seed_roll, seed_pitch, 0));
      {
        std::lock_guard<std::mutex> lock(mutex_);
        set_map(seeded);
        ++map_revision_;
        set_map_odom(0.0, 0.0, 0.0, ox, oy, oyaw);
        x_ = 0.0;
        y_ = 0.0;
        z_ = 0.0;
        roll_ = seed_roll;
        pitch_ = seed_pitch;
        yaw_ = 0.0;
        have_pose_ = true;
        have_stamp_ = true;
        initialization_successes_ = 3;
        have_quality_last_ = false;
        last_stamp_ = stamp;
        health_ = LocalizationHealth::HEALTHY;
        last_match_at_ = now();
        mark_grid(*scan, stamp, 0.0, 0.0, 0.0);
      }
      publish_pose_with_covariance(stamp, 1.0);
      publish_pose_tf(stamp);
      set_map_state(
        mode_ == "calibration" ? "session" : "dirty",
        mode_ == "calibration" ? "session seed keyframe (unsaved)" : "unsaved seed keyframe");
      append_keyframe(0.0, 0.0, stamp);
      publish_map(stamp);
      RCLCPP_INFO(get_logger(), "NDT 6-DoF map seeded with %zu points (roll=%.2f deg, pitch=%.2f deg)",
        map_->size(), seed_roll * 180.0 / M_PI, seed_pitch * 180.0 / M_PI);
      return;
    }
    if (!have_map || !have_pose_) {
      return;
    }

    Cloud aligned;
    const auto target_started = std::chrono::steady_clock::now();
    const size_t target_size = set_local_target(x, y);
    target_time_ms_ = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - target_started).count();
    const auto alignment_started = std::chrono::steady_clock::now();
    ndt_.setNumThreads(static_cast<int>(std::clamp<int64_t>(
      get_parameter("ndt_threads").as_int(), 1, 8)));
    ndt_.setInputSource(scan);
    ndt_.align(aligned, guess_matrix(x, y, z, roll, pitch, yaw));
    alignment_time_ms_ = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - alignment_started).count();
    last_scan_dt_ = dt;
    last_measurement_age_ms_ = (now() - stamp).seconds() * 1000.0;
    last_converged_ = ndt_.resultUsable();
    const Eigen::Matrix4f t = ndt_.getFinalTransformation();
    double nx = 0.0, ny = 0.0, nz = 0.0, nroll = 0.0, npitch = 0.0, nyaw = 0.0;
    matrix_to_xyzrpy(t, nx, ny, nz, nroll, npitch, nyaw);
    const double droll = wrap_angle(nroll - roll);
    const double dpitch = wrap_angle(npitch - pitch);
    const double dyaw = wrap_angle(nyaw - yaw);
    const double correction = std::hypot(nx - x, ny - y);
    const double score = ndt_.getTransformationProbability();
    const int iterations = ndt_.getFinalNumIteration();
    const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
    const double correction_limit = tracking_distance_tolerance_;
    last_correction_limit_ = correction_limit;
    last_alignment_z_ = nz;
    last_alignment_yaw_ = dyaw;
    const double likelihood = ndt_.getNearestVoxelTransformationLikelihood();
    if (!mapping_) { publish_likelihood(likelihood); }
    const bool aligned_ok = ndt_.resultUsable() && std::isfinite(score) &&
      t.allFinite() &&
      (mapping_ ? score >= min_mapping_transform_probability_ : core_score_valid(score, likelihood)) &&
      std::abs(nz - z) < 0.35 && std::abs(nz) < 5.0 &&
      std::abs(droll) < 0.25 && std::abs(dpitch) < 0.25 &&
      std::abs(nroll) < 0.45 && std::abs(npitch) < 0.45 &&
      correction < correction_limit && std::abs(dyaw) < 0.25 &&
      last_measurement_age_ms_ <= 1000.0 * scan_timeout_;
    publish_debug_markers(stamp, x, y, yaw, nx, ny, nyaw, aligned_ok);

    std_msgs::msg::Float32 score_msg;
    score_msg.data = static_cast<float>(score);
    score_pub_->publish(score_msg);
    std_msgs::msg::Float32 time_msg;
    time_msg.data = static_cast<float>(elapsed_ms);
    time_pub_->publish(time_msg);
    std_msgs::msg::Float32 correction_msg;
    correction_msg.data = static_cast<float>(correction);
    correction_pub_->publish(correction_msg);
    std_msgs::msg::Int32 iterations_msg;
    iterations_msg.data = iterations;
    iterations_pub_->publish(iterations_msg);

    if (aligned_pub_->get_subscription_count() > 0) {
      sensor_msgs::msg::PointCloud2 aligned_msg;
      pcl::toROSMsg(aligned, aligned_msg);
      aligned_msg.header.stamp = stamp;
      aligned_msg.header.frame_id = "map";
      aligned_pub_->publish(aligned_msg);
    }

    if (!aligned_ok) {
      ++consecutive_rejects_;
      if (!mapping_ && health_ == LocalizationHealth::INITIALIZING &&
          initialization_successes_ < 3 && consecutive_rejects_ >= 2) {
        initial_x_ = x_;
        initial_y_ = y_;
        initial_yaw_ = yaw_;
        initial_alignment_pending_ = true;
        initialization_successes_ = 0;
        have_pose_ = false;
      } else {
        health_ = !mapping_ && consecutive_rejects_ >= max_consecutive_rejects_ ?
          LocalizationHealth::LOST : LocalizationHealth::DEGRADED;
      }
      if (health_ == LocalizationHealth::LOST) {
        initial_x_ = x_;
        initial_y_ = y_;
        initial_yaw_ = yaw_;
        relocalization_pending_ = true;
        have_pose_ = false;
      }
      publish_diagnostics(
        stamp, health_ == LocalizationHealth::LOST ?
          diagnostic_msgs::msg::DiagnosticStatus::ERROR : diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "scan match rejected", scan->size(), target_size, score, elapsed_ms, correction, iterations);
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "NDT match rejected dxy %.2f dyaw %.2f score %.2f (%s)",
        correction, dyaw, score, health_name(health_));
      if (mapping_ && !frozen_ && keyframe_due(nx, ny, nyaw)) {
        ++rejected_keyframes_;
        publish_map_stats(stamp);
      }
      return;
    }
    consecutive_rejects_ = 0;
    last_match_at_ = now();
    const bool completes_initialization = !mapping_ && initialization_successes_ == 2;
    if (!mapping_ && initialization_successes_ < 3) {
      ++initialization_successes_;
      health_ = initialization_successes_ >= 3 ?
        LocalizationHealth::HEALTHY : LocalizationHealth::INITIALIZING;
    } else {
      health_ = LocalizationHealth::HEALTHY;
    }
    const double covariance_scale = score > 0.001 ? 3.0 / score : 1000.0;
    const double px = nx;
    const double py = ny;
    const double pyaw = nyaw;

    {
      std::lock_guard<std::mutex> lock(mutex_);
      set_map_odom(px, py, pyaw, ox, oy, oyaw);
      if (dt > 0.02 && dt <= 1.0) {
        vx_ = std::clamp((px - x_prev) / dt, -4.5, 4.5);
        vy_ = std::clamp((py - y_prev) / dt, -4.5, 4.5);
      } else if (dt > 1.0) {
        vx_ = 0.0;
        vy_ = 0.0;
      }
      x_ = px;
      y_ = py;
      z_ = nz;
      roll_ = nroll;
      pitch_ = npitch;
      yaw_ = pyaw;
      have_pose_ = true;
      have_stamp_ = true;
      last_stamp_ = stamp;
    }
    if (completes_initialization) {
      prediction_buffer_.clear(stamp.seconds());
    }
    if (mapping_ || health_ == LocalizationHealth::HEALTHY) {
      publish_pose_with_covariance(stamp, covariance_scale, completes_initialization);
      publish_pose_tf(stamp);
    }
    publish_diagnostics(stamp, diagnostic_msgs::msg::DiagnosticStatus::OK, "ok",
      scan->size(), target_size, score, elapsed_ms, correction, iterations);
    publish_quality_point(px, py, score, stamp);
    if (mapping_ && !frozen_ && (grid_updates_ < 3 ||
        std::hypot(px - grid_scan_x_, py - grid_scan_y_) >= grid_update_distance_ ||
        std::abs(std::atan2(std::sin(pyaw - grid_scan_yaw_), std::cos(pyaw - grid_scan_yaw_))) >= grid_update_angle_)) {
      std::lock_guard<std::mutex> lock(mutex_);
      mark_grid(*scan, stamp, px, py, pyaw);
    }

    if (!mapping_ || frozen_) {
      return;
    }
    if (!keyframe_due(px, py, pyaw)) {
      return;
    }
    Cloud::Ptr world(new Cloud);
    pcl::transformPointCloud(*scan, *world, guess_matrix(px, py, nz, nroll, npitch, pyaw));
    {
      std::lock_guard<std::mutex> lock(mutex_);
      *map_ += *world;
      insert_x_ = px;
      insert_y_ = py;
      insert_yaw_ = pyaw;
      ++inserts_;
      ++map_generation_;
      ++map_revision_;
      if (inserts_ % 10 == 0) {
        set_map(map_);
      }
    }
    set_map_state(
      mode_ == "calibration" ? "session" : "dirty",
      (mode_ == "calibration" ? "session keyframe " : "unsaved keyframe ") +
        std::to_string(inserts_ + 1));
    append_keyframe(px, py, stamp);
    publish_map(stamp);
  }

  void publish_status(const rclcpp::Time & stamp) {
    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = "map";
    marker.header.stamp = stamp;
    marker.ns = "ndt_status";
    marker.id = 0;
    marker.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.position.x = x_;
    marker.pose.position.y = y_;
    marker.pose.position.z = 1.0;
    marker.pose.orientation.w = 1.0;
    marker.scale.z = 0.35;
    marker.color.r = health_ == LocalizationHealth::LOST ? 1.0 :
      (health_ == LocalizationHealth::DEGRADED ? 1.0 : 0.45);
    marker.color.g = health_ == LocalizationHealth::LOST ? 0.25 : 0.90;
    marker.color.b = health_ == LocalizationHealth::DEGRADED ? 0.20 : 1.0;
    marker.color.a = 1.0;
    marker.lifetime = rclcpp::Duration::from_seconds(0.5);
    char text[192];
    if (health_ == LocalizationHealth::LOST) {
      std::snprintf(text, sizeof(text), "NDT LOST | set 2D Pose Estimate");
    } else if (!have_pose_) {
      std::snprintf(text, sizeof(text), "NDT | set 2D Pose Estimate");
    } else {
      std::snprintf(
        text, sizeof(text), "NDT %s %s | %zu pts | %.2f m/s",
        frozen_ ? "frozen-local" : (mapping_ ? "mapping" : "localization"), health_name(health_),
        map_ ? map_->size() : 0, std::hypot(vx_, vy_));
    }
    marker.text = text;
    status_pub_->publish(marker);
  }

  void publish_status_and_path(const rclcpp::Time & stamp) {
    if (last_path_stamp_.nanoseconds() > 0 && stamp - last_path_stamp_ < rclcpp::Duration::from_seconds(0.2)) {
      return;
    }
    last_path_stamp_ = stamp;
    path_.header.stamp = stamp;
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = stamp;
    pose.header.frame_id = "map";
    pose.pose.position.x = x_;
    pose.pose.position.y = y_;
    pose.pose.position.z = z_;
    tf2::Quaternion q;
    q.setRPY(roll_, pitch_, yaw_);
    pose.pose.orientation.x = q.x();
    pose.pose.orientation.y = q.y();
    pose.pose.orientation.z = q.z();
    pose.pose.orientation.w = q.w();
    path_.poses.push_back(pose);
    if (path_.poses.size() > 1500) {
      path_.poses.erase(path_.poses.begin());
    }
    path_pub_->publish(path_);
  }

  void publish_pose_tf(const rclcpp::Time & measurement) {
    const rclcpp::Time current = now();
    rclcpp::Time stamp = measurement;
    if (stamp.nanoseconds() <= 0 || stamp > current) {
      stamp = current;
    }
    if (last_tf_stamp_.nanoseconds() <= 0 || stamp > last_tf_stamp_) {
      publish_map_odom(stamp);
      last_tf_stamp_ = stamp;
    }
    if (current > last_tf_stamp_) {
      publish_map_odom(current);
      last_tf_stamp_ = current;
    }
    publish_status_and_path(stamp);
  }

  void publish_map_odom(const rclcpp::Time & stamp) {
    if (!publish_map_tf_ || !have_pose_) {
      return;
    }
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, map_tyaw_);
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = stamp;
    tf.header.frame_id = "map";
    tf.child_frame_id = "odom";
    tf.transform.translation.x = map_tx_;
    tf.transform.translation.y = map_ty_;
    tf.transform.rotation.x = q.x();
    tf.transform.rotation.y = q.y();
    tf.transform.rotation.z = q.z();
    tf.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf);
  }

  void publish_map(const rclcpp::Time & stamp) {
    if (!map_ || map_->empty()) {
      return;
    }
    sensor_msgs::msg::PointCloud2 msg;
    pcl::toROSMsg(*map_, msg);
    msg.header.stamp = stamp;
    msg.header.frame_id = "map";
    map_pub_->publish(msg);
  }

  void set_map_state(const std::string & state, const std::string & status)
  {
    {
      std::lock_guard<std::mutex> lock(save_mutex_);
      map_state_ = state;
      map_save_status_ = status;
    }
    std_msgs::msg::String state_msg;
    state_msg.data = state;
    map_state_pub_->publish(state_msg);
    std_msgs::msg::String status_msg;
    status_msg.data = status;
    map_save_status_pub_->publish(status_msg);
  }

  void publish_map_stats(const rclcpp::Time & stamp)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std_msgs::msg::Int32 points_msg;
    points_msg.data = map_ ? static_cast<int32_t>(map_->size()) : 0;
    map_points_pub_->publish(points_msg);
    std_msgs::msg::Int32 keyframes_msg;
    keyframes_msg.data = mapping_ && map_ && !map_->empty() ? inserts_ + 1 : 0;
    keyframes_pub_->publish(keyframes_msg);
    std_msgs::msg::Int32 rejected_msg;
    rejected_msg.data = rejected_keyframes_;
    rejected_keyframes_pub_->publish(rejected_msg);
    keyframe_marker_.header.frame_id = "map";
    keyframe_marker_.header.stamp = stamp;
    keyframe_marker_.ns = "mapping_keyframes";
    keyframe_marker_.id = 0;
    keyframe_marker_.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    keyframe_marker_.action = visualization_msgs::msg::Marker::ADD;
    keyframe_marker_.pose.orientation.w = 1.0;
    keyframe_marker_.scale.x = 0.18;
    keyframe_marker_.scale.y = 0.18;
    keyframe_marker_.scale.z = 0.18;
    keyframe_marker_.color.r = 0.65F;
    keyframe_marker_.color.g = 0.35F;
    keyframe_marker_.color.b = 0.95F;
    keyframe_marker_.color.a = 0.85F;
    keyframes_marker_pub_->publish(keyframe_marker_);
  }

  void append_keyframe(double x, double y, const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::Point point;
    point.x = x;
    point.y = y;
    point.z = 0.25;
    keyframe_marker_.points.push_back(point);
    publish_map_stats(stamp);
  }

  uint64_t request_save()
  {
    uint64_t request_id;
    {
      std::lock_guard<std::mutex> lock(save_mutex_);
      save_queued_ = true;
      request_id = ++save_requested_;
    }
    save_cv_.notify_one();
    return request_id;
  }

  void save_loop()
  {
    while (true) {
      uint64_t request_id;
      {
        std::unique_lock<std::mutex> lock(save_mutex_);
        save_cv_.wait(lock, [this]() { return save_queued_ || save_stop_; });
        if (save_stop_) {
          return;
        }
        save_queued_ = false;
        save_running_ = true;
        request_id = save_requested_;
      }
      set_map_state("saving", "writing PCD/PGM/YAML");
      uint64_t revision;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        revision = map_revision_;
      }
      const auto started = std::chrono::steady_clock::now();
      const bool success = save_map();
      const double elapsed_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
      bool clean;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        clean = revision == map_revision_;
      }
      {
        std::lock_guard<std::mutex> lock(save_mutex_);
        save_running_ = false;
        save_completed_request_ = request_id;
        last_save_success_ = success;
      }
      save_cv_.notify_all();
      if (!success) {
        set_map_state("error", "save failed; mapping continues");
        RCLCPP_WARN(get_logger(), "asynchronous map save failed; mapping continues");
      } else if (clean) {
        set_map_state("saved", "saved " + map_path_ + " in " +
          std::to_string(static_cast<int>(elapsed_ms)) + " ms");
        RCLCPP_INFO(get_logger(), "asynchronous map saved: %s", map_path_.c_str());
      } else {
        set_map_state("dirty", "snapshot saved; newer map changes pending");
      }
    }
  }

  void check_tracking_age(const rclcpp::Time & stamp) {
    if (stamp < last_health_check_) {
      last_cloud_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      last_relocalization_attempt_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      last_tf_stamp_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
      have_stamp_ = false;
      prediction_buffer_.clear(0.0);
    }
    last_health_check_ = stamp;
    if (last_match_at_.nanoseconds() == 0 || initial_alignment_pending_ || relocalization_pending_) {
      return;
    }
    const double age = (stamp - last_match_at_).seconds();
    if ((age < 0.0 || age >= tracking_lost_age_) && health_ != LocalizationHealth::LOST) {
      health_ = LocalizationHealth::LOST;
      if (!mapping_) {
        initial_x_ = x_;
        initial_y_ = y_;
        initial_yaw_ = yaw_;
        relocalization_pending_ = true;
        have_pose_ = false;
      }
      publish_diagnostics(stamp, diagnostic_msgs::msg::DiagnosticStatus::ERROR,
        "no recent accepted scan match", 0, target_size_, 0.0, 0.0, 0.0, 0);
    } else if (age >= tracking_warn_age_ && health_ == LocalizationHealth::HEALTHY) {
      health_ = LocalizationHealth::DEGRADED;
      publish_diagnostics(stamp, diagnostic_msgs::msg::DiagnosticStatus::WARN,
        "accepted scan match is aging", 0, target_size_, 0.0, 0.0, 0.0, 0);
    }
  }

  void on_timer() {
    apply_initial_request();
    const rclcpp::Time stamp = now();
    check_tracking_age(stamp);
    bool autosave = false;
    bool status_due = false;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (mode_ == "mapping" && !frozen_ && autosave_interval_ > 0.0 && map_ && !map_->empty() &&
          stamp - last_autosave_ >= rclcpp::Duration::from_seconds(autosave_interval_)) {
        last_autosave_ = stamp;
        autosave = true;
      }
      if (last_status_stamp_.nanoseconds() == 0 ||
          stamp - last_status_stamp_ >= rclcpp::Duration::from_seconds(0.2)) {
        last_status_stamp_ = stamp;
        status_due = true;
      }
    }
    if (autosave) {
      request_save();
    }
    if (status_due) {
      publish_status(stamp);
      std_msgs::msg::String health_msg;
      health_msg.data = health_name(health_);
      health_pub_->publish(health_msg);
      publish_map_stats(stamp);
      publish_grid(stamp);
      bool map_state_empty;
      {
        std::lock_guard<std::mutex> save_lock(save_mutex_);
        map_state_empty = map_state_.empty();
      }
      if (mapping_ && map_state_empty) {
        set_map_state(map_ && !map_->empty() ? "dirty" : "empty", "no saved map yet");
      } else if (!mapping_ && map_state_empty) {
        set_map_state(have_map_ ? "loaded" : "error", map_path_);
      }
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!have_pose_ || health_ == LocalizationHealth::LOST ||
        (!mapping_ && initialization_successes_ < 3) ||
        (last_tf_stamp_.nanoseconds() > 0 && stamp <= last_tf_stamp_)) {
      return;
    }
    publish_map_odom(stamp);
    last_tf_stamp_ = stamp;
  }

  bool save_map() {
    Cloud::Ptr snapshot;
    std::vector<int8_t> grid_snapshot;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!map_ || map_->empty()) {
        return false;
      }
      snapshot = std::make_shared<Cloud>(*map_);
      grid_snapshot = grid_;
    }
    snapshot = downsample(snapshot);
    const std::string temporary_pcd = map_path_ + ".tmp";
    const std::string temporary_grid = grid_path_ + ".tmp";
    if (pcl::io::savePCDFileBinary(temporary_pcd, *snapshot) != 0 ||
        !write_grid(temporary_grid, grid_snapshot, snapshot)) {
      return false;
    }
    return std::rename(temporary_pcd.c_str(), map_path_.c_str()) == 0 &&
      std::rename((temporary_grid + ".pgm").c_str(), (grid_path_ + ".pgm").c_str()) == 0 &&
      std::rename((temporary_grid + ".yaml").c_str(), (grid_path_ + ".yaml").c_str()) == 0;
  }

  void on_freeze(
    const std_srvs::srv::SetBool::Request::SharedPtr req,
    std_srvs::srv::SetBool::Response::SharedPtr res)
  {
    if (req->data) {
      int keyframes = 0;
      size_t points = 0;
      {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!have_map_ || !map_ || map_->empty() || !have_pose_) {
          res->success = false;
          res->message = "local map or pose is not ready";
          return;
        }
        ndt_.setResolution(2.0F);
        target_update_distance_ = std::max(target_update_distance_, 2.0);
        set_map(map_);
        target_valid_ = false;
        frozen_ = true;
        consecutive_rejects_ = 0;
        initialization_successes_ = 3;
        initial_alignment_pending_ = false;
        relocalization_pending_ = false;
        health_ = LocalizationHealth::HEALTHY;
        keyframes = inserts_ + 1;
        points = map_->size();
      }
      if (map_pub_->get_subscription_count() > 0) {
        publish_map(now());
      }
      const std::string summary =
        "locked " + std::to_string(keyframes) + " keyframes (" + std::to_string(points) + " pts)";
      set_map_state("frozen", summary);
      RCLCPP_INFO(get_logger(), "NDT session map frozen (localization mode): %s", summary.c_str());
      res->success = true;
      res->message = summary;
      return;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (!mapping_) {
        res->success = false;
        res->message = "cannot unfreeze a static localization map";
        return;
      }
      ndt_.setResolution(static_cast<float>(resolution_));
      frozen_ = false;
      target_valid_ = false;
    }
    set_map_state(mode_ == "calibration" ? "session" : "dirty", "local mapping resumed");
    RCLCPP_INFO(get_logger(), "NDT session map unfrozen");
    res->success = true;
    res->message = "local mapping resumed";
  }

  void on_save(
    const std_srvs::srv::Trigger::Request::SharedPtr,
    std_srvs::srv::Trigger::Response::SharedPtr res)
  {
    const uint64_t request_id = request_save();
    bool success = false;
    {
      std::unique_lock<std::mutex> lock(save_mutex_);
      save_cv_.wait(lock, [this, request_id]() {
        return save_completed_request_ >= request_id || save_stop_;
      });
      success = save_completed_request_ >= request_id && last_save_success_;
    }
    res->success = success;
    res->message = success ? map_path_ : "failed to write map";
    if (success) {
      std::lock_guard<std::mutex> lock(mutex_);
      last_autosave_ = now();
    }
  }

  void mark_grid(const Cloud & scan, const rclcpp::Time & stamp, double px, double py, double pyaw) {
    grid_scan_x_ = px;
    grid_scan_y_ = py;
    grid_scan_yaw_ = pyaw;
    ++grid_updates_;
    const double c = std::cos(pyaw);
    const double s = std::sin(pyaw);
    double sensor_x = 0.0;
    double sensor_y = 0.0;
    double sensor_height = 1.32 + grid_base_height_;
    try {
      const auto origin = tf_buffer_->lookupTransform(
        "base_link", "lidar_16_link", tf2::TimePointZero).transform.translation;
      sensor_x = origin.x;
      sensor_y = origin.y;
      sensor_height = origin.z + grid_base_height_;
    } catch (const tf2::TransformException &) {
      // A standalone scan in base_link may have no separate sensor transform.
    }
    const int start_x = grid_index(px + c * sensor_x - s * sensor_y);
    const int start_y = grid_index(py + s * sensor_x + c * sensor_y);
    if (!inside_grid(start_x, start_y)) { return; }

    // Prefer Autoware CZM ground-segmented obstacle & ground clouds when fresh.
    Cloud::Ptr seg_obs;
    Cloud::Ptr seg_gnd;
    {
      std::lock_guard<std::mutex> lock(seg_mutex_);
      if (latest_obstacles_ && std::abs((stamp - latest_obstacles_stamp_).seconds()) <= 0.35) {
        seg_obs = latest_obstacles_;
      }
      if (latest_ground_ && std::abs((stamp - latest_ground_stamp_).seconds()) <= 0.35) {
        seg_gnd = latest_ground_;
      }
    }

    // Reversible log-odds static grid: requires 3 hits (+6 each -> >=18) to confirm an obstacle
    // and allows low-grazing ground rays (-2 each) to wash out departed dynamic obstacles / noise.
    constexpr int kHitDelta = 6;
    if (seg_obs) {
      // 1. Mark verified structural obstacles strictly inside the vehicle height band [min, max]
      //    (ignores low grass/micro-bumps below min and tree canopies/pergola beams above max).
      for (const auto & p : seg_obs->points) {
        const double height = p.z + grid_base_height_;
        if (height < grid_min_height_ || height > grid_max_height_) { continue; }
        const double dist = std::hypot(p.x - sensor_x, p.y - sensor_y);
        if (dist > grid_obstacle_max_range_) { continue; }
        update_cell_log_odds(grid_index(px + c * p.x - s * p.y), grid_index(py + s * p.x + c * p.y), kHitDelta, false);
      }
      // 2. Raytrace free space along verified ground returns and low-level obstacles only
      //    (3D ray-height guard in trace_ray ensures overhead rays never erase low curbs/flowerbeds).
      if (seg_gnd) {
        for (const auto & p : seg_gnd->points) {
          const double dist = std::hypot(p.x - sensor_x, p.y - sensor_y);
          if (dist < 0.05 || dist > grid_free_max_range_) { continue; }
          trace_ray(start_x, start_y, grid_index(px + c * p.x - s * p.y),
            grid_index(py + s * p.x + c * p.y), true, sensor_height, 0.0);
        }
      }
      for (const auto & p : seg_obs->points) {
        const double height = p.z + grid_base_height_;
        const double dist = std::hypot(p.x - sensor_x, p.y - sensor_y);
        if (height > 0.38 || dist < 0.05 || dist > grid_obstacle_max_range_) { continue; }
        trace_ray(start_x, start_y, grid_index(px + c * p.x - s * p.y),
          grid_index(py + s * p.x + c * p.y), false, sensor_height, std::max(0.0, height));
      }
    } else {
      // Fallback when segmented clouds are unavailable (still bounded by height band + reversible log-odds)
      for (const auto & p : scan.points) {
        const double height = p.z + grid_base_height_;
        if (height < grid_min_height_ || height > grid_max_height_ ||
            std::hypot(p.x - sensor_x, p.y - sensor_y) > grid_obstacle_max_range_) { continue; }
        update_cell_log_odds(grid_index(px + c * p.x - s * p.y), grid_index(py + s * p.x + c * p.y), kHitDelta, false);
      }
      for (const auto & p : scan.points) {
        const double height = p.z + grid_base_height_;
        const double distance = std::hypot(p.x - sensor_x, p.y - sensor_y);
        if (height < -0.15 || height > 0.38 || distance < 0.05 || distance > grid_free_max_range_) { continue; }
        trace_ray(start_x, start_y, grid_index(px + c * p.x - s * p.y),
          grid_index(py + s * p.x + c * p.y), height < grid_min_height_, sensor_height, std::max(0.0, height));
      }
    }
  }

  static int grid_index(double coordinate) {
    return static_cast<int>(std::floor((coordinate - kGridOrigin) / kGridRes));
  }

  static bool inside_grid(int x, int y) {
    return x >= 0 && y >= 0 && x < kGridN && y < kGridN;
  }

  void trace_ray(
    int x, int y, int end_x, int end_y, bool free_endpoint,
    double sensor_height_above_ground, double end_height_above_ground)
  {
    const int start_x = x;
    const int start_y = y;
    const double total_dist = std::hypot(
      static_cast<double>(end_x - start_x), static_cast<double>(end_y - start_y));
    const int dx = std::abs(end_x - x);
    const int dy = -std::abs(end_y - y);
    const int sx = x < end_x ? 1 : -1;
    const int sy = y < end_y ? 1 : -1;
    int error = dx + dy;
    while (inside_grid(x, y)) {
      const size_t idx = static_cast<size_t>(y) * kGridN + x;
      if (x == end_x && y == end_y) {
        if (free_endpoint) { update_cell_log_odds(x, y, -2, true); }
        return;
      }
      const double frac = total_dist > 1e-3 ?
        std::clamp(std::hypot(static_cast<double>(x - start_x), static_cast<double>(y - start_y)) / total_dist, 0.0, 1.0) : 1.0;
      const double z_ray = sensor_height_above_ground + frac * (end_height_above_ground - sensor_height_above_ground);
      const bool can_erode_occupied = (z_ray <= 0.35);
      if (grid_[idx] == 100 && !can_erode_occupied) { return; }
      update_cell_log_odds(x, y, -2, can_erode_occupied);
      const int e2 = 2 * error;
      if (e2 >= dy) { error += dy; x += sx; }
      if (e2 <= dx) { error += dx; y += sy; }
    }
  }

  void update_cell_log_odds(int ix, int iy, int delta, bool can_erode_occupied) {
    if (!inside_grid(ix, iy)) { return; }
    const size_t index = static_cast<size_t>(iy) * kGridN + ix;
    if (delta < 0 && grid_[index] == 100 && !can_erode_occupied) { return; }
    const int next_lo = std::clamp(static_cast<int>(grid_log_odds_[index]) + delta, -24, 42);
    grid_log_odds_[index] = static_cast<int8_t>(next_lo);
    int8_t value = grid_[index];
    if (next_lo >= 18) {
      value = 100;
    } else if (next_lo <= 0) {
      value = 0;
    }
    if (grid_[index] == value) { return; }
    grid_[index] = value;
    grid_dirty_ = true;
    grid_left_ = std::min(grid_left_, ix);
    grid_right_ = std::max(grid_right_, ix);
    grid_bottom_ = std::min(grid_bottom_, iy);
    grid_top_ = std::max(grid_top_, iy);
  }

  void publish_grid(const rclcpp::Time & stamp) {
    if (!grid_pub_ || !grid_dirty_) { return; }
    nav_msgs::msg::OccupancyGrid message;
    message.header.frame_id = "map";
    message.header.stamp = stamp;
    message.info.resolution = kGridRes;
    message.info.width = grid_right_ - grid_left_ + 1;
    message.info.height = grid_top_ - grid_bottom_ + 1;
    message.info.origin.position.x = kGridOrigin + grid_left_ * kGridRes;
    message.info.origin.position.y = kGridOrigin + grid_bottom_ * kGridRes;
    message.info.origin.orientation.w = 1.0;
    message.data.reserve(message.info.width * message.info.height);
    for (int y = grid_bottom_; y <= grid_top_; ++y) {
      const auto row = grid_.begin() + static_cast<size_t>(y) * kGridN;
      message.data.insert(message.data.end(), row + grid_left_, row + grid_right_ + 1);
    }
    grid_pub_->publish(message);
    grid_dirty_ = false;
  }

  bool write_grid(
    const std::string & base_path,
    const std::vector<int8_t> & grid_snapshot,
    const Cloud::ConstPtr & map_cloud = nullptr)
  {
    int min_x = kGridN;
    int min_y = kGridN;
    int max_x = -1;
    int max_y = -1;
    for (int iy = 0; iy < kGridN; ++iy) {
      for (int ix = 0; ix < kGridN; ++ix) {
        if (grid_snapshot[static_cast<size_t>(iy) * kGridN + ix] < 0) {
          continue;
        }
        min_x = std::min(min_x, ix);
        min_y = std::min(min_y, iy);
        max_x = std::max(max_x, ix);
        max_y = std::max(max_y, iy);
      }
    }
    if (max_x < min_x) {
      return false;
    }
    const int width = max_x - min_x + 1;
    const int height = max_y - min_y + 1;
    // Remove isolated 1-pixel (5 cm) speckle noise that has zero occupied 8-neighbors
    // and at least one free neighbor, avoiding stray dots inflating into corridor blockages.
    std::vector<int8_t> clean = grid_snapshot;
    for (int iy = min_y + 1; iy < max_y; ++iy) {
      for (int ix = min_x + 1; ix < max_x; ++ix) {
        const size_t idx = static_cast<size_t>(iy) * kGridN + ix;
        if (grid_snapshot[idx] != 100) { continue; }
        int occ_neighbors = 0;
        int free_neighbors = 0;
        for (int dy = -1; dy <= 1; ++dy) {
          for (int dx = -1; dx <= 1; ++dx) {
            if (dx == 0 && dy == 0) { continue; }
            const int8_t nv = grid_snapshot[static_cast<size_t>(iy + dy) * kGridN + (ix + dx)];
            if (nv == 100) { ++occ_neighbors; }
            else if (nv == 0) { ++free_neighbors; }
          }
        }
        if (occ_neighbors == 0 && free_neighbors > 0) {
          clean[idx] = 0;
        }
      }
    }

    // Static 2.5D edge-preserving Sobel gradient & step soft-cost overlay from 3D map cloud
    // (pure relative local slope/edge geometry; NEVER uses a fixed Z height threshold).
    int soft_cells_marked = 0;
    if (map_cloud && !map_cloud->empty()) {
      constexpr double kElevCell = 0.20;
      const double ox = kGridOrigin + min_x * kGridRes;
      const double oy = kGridOrigin + min_y * kGridRes;
      const int gw = std::max(1, static_cast<int>(std::ceil(width * kGridRes / kElevCell)));
      const int gh = std::max(1, static_cast<int>(std::ceil(height * kGridRes / kElevCell)));

      // Sample ground points on free cells AND within 3 pixels (0.15 m) of free road so
      // real steep curb/lip edges right at the road boundary are cleanly captured.
      std::vector<uint8_t> free_dil(static_cast<size_t>(width) * height, 0);
      for (int row = 0; row < height; ++row) {
        const int iy = min_y + row;
        for (int col = 0; col < width; ++col) {
          const int ix = min_x + col;
          if (clean[static_cast<size_t>(iy) * kGridN + ix] != 0) { continue; }
          const int r0 = std::max(0, row - 3);
          const int r1 = std::min(height - 1, row + 3);
          const int c0 = std::max(0, col - 3);
          const int c1 = std::min(width - 1, col + 3);
          for (int rr = r0; rr <= r1; ++rr) {
            for (int cc = c0; cc <= c1; ++cc) {
              free_dil[static_cast<size_t>(rr) * width + cc] = 1;
            }
          }
        }
      }

      std::vector<std::vector<float>> bins(static_cast<size_t>(gw) * gh);
      for (const auto & pt : map_cloud->points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) { continue; }
        const int ix = static_cast<int>(std::floor((pt.x - kGridOrigin) / kGridRes));
        const int iy = static_cast<int>(std::floor((pt.y - kGridOrigin) / kGridRes));
        if (ix < min_x || ix > max_x || iy < min_y || iy > max_y) { continue; }
        if (!free_dil[static_cast<size_t>(iy - min_y) * width + (ix - min_x)]) { continue; }
        const int cx = std::clamp(static_cast<int>(std::floor((pt.x - ox) / kElevCell)), 0, gw - 1);
        const int cy = std::clamp(static_cast<int>(std::floor((pt.y - oy) / kElevCell)), 0, gh - 1);
        bins[static_cast<size_t>(cy) * gw + cx].push_back(pt.z);
      }

      const float kNaN = std::numeric_limits<float>::quiet_NaN();
      std::vector<float> z_raw(static_cast<size_t>(gw) * gh, kNaN);
      for (size_t i = 0; i < bins.size(); ++i) {
        auto & zs = bins[i];
        if (zs.size() < 2) { continue; }
        std::sort(zs.begin(), zs.end());
        const float z_low = zs[std::min(zs.size() - 1, static_cast<size_t>(0.15 * zs.size()))];
        std::vector<float> ground;
        ground.reserve(zs.size());
        for (float z : zs) {
          if (z <= z_low + 0.20F) { ground.push_back(z); }
        }
        if (ground.size() >= 2) {
          z_raw[i] = ground[ground.size() / 2];
        }
      }

      // Edge-preserving 3x3 median filter (eliminates single-cell grazing noise while preserving sharp curb steps)
      std::vector<float> z_med(static_cast<size_t>(gw) * gh, kNaN);
      for (int cy = 1; cy < gh - 1; ++cy) {
        for (int cx = 1; cx < gw - 1; ++cx) {
          std::array<float, 9> vals;
          int n_val = 0;
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              const float zv = z_raw[static_cast<size_t>(cy + dy) * gw + (cx + dx)];
              if (std::isfinite(zv)) { vals[n_val++] = zv; }
            }
          }
          const float zc = z_raw[static_cast<size_t>(cy) * gw + cx];
          if (std::isfinite(zc)) {
            if (n_val >= 4) {
              std::sort(vals.begin(), vals.begin() + n_val);
              z_med[static_cast<size_t>(cy) * gw + cx] = vals[n_val / 2];
            } else {
              z_med[static_cast<size_t>(cy) * gw + cx] = zc;
            }
          } else if (n_val >= 5) {
            std::sort(vals.begin(), vals.begin() + n_val);
            z_med[static_cast<size_t>(cy) * gw + cx] = vals[n_val / 2];
          }
        }
      }

      // 3x3 Sobel gradient + 4-connected step height on edge-preserved elevation field
      std::vector<float> soft_raw(static_cast<size_t>(gw) * gh, 0.0F);
      for (int cy = 1; cy < gh - 1; ++cy) {
        for (int cx = 1; cx < gw - 1; ++cx) {
          const float zc = z_med[static_cast<size_t>(cy) * gw + cx];
          if (!std::isfinite(zc)) { continue; }
          float p[3][3];
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              const float zn = z_med[static_cast<size_t>(cy + dy) * gw + (cx + dx)];
              const float d = std::isfinite(zn) ? std::clamp(zn - zc, -0.35F, 0.35F) : 0.0F;
              p[dy + 1][dx + 1] = zc + d;
            }
          }
          const double dz_dx = ((p[0][2] + 2.0 * p[1][2] + p[2][2]) -
                                (p[0][0] + 2.0 * p[1][0] + p[2][0])) / (8.0 * kElevCell);
          const double dz_dy = ((p[2][0] + 2.0 * p[2][1] + p[2][2]) -
                                (p[0][0] + 2.0 * p[0][1] + p[0][2])) / (8.0 * kElevCell);
          const double slope_deg = std::atan(std::hypot(dz_dx, dz_dy)) * 180.0 / M_PI;
          const double step4 = std::max({
            std::abs(static_cast<double>(p[1][2] - zc)),
            std::abs(static_cast<double>(p[1][0] - zc)),
            std::abs(static_cast<double>(p[2][1] - zc)),
            std::abs(static_cast<double>(p[0][1] - zc))
          });
          const double c_grad = std::clamp((slope_deg - 9.0) / 13.0, 0.0, 1.0) * 65.0;
          const double c_step = std::clamp((step4 - 0.045) / 0.075, 0.0, 1.0) * 65.0;
          soft_raw[static_cast<size_t>(cy) * gw + cx] = static_cast<float>(std::max(c_grad, c_step));
        }
      }

      // Spatial coherence filter: drop isolated speckles, smooth along continuous steep edges
      std::vector<float> soft_clean(static_cast<size_t>(gw) * gh, 0.0F);
      for (int cy = 1; cy < gh - 1; ++cy) {
        for (int cx = 1; cx < gw - 1; ++cx) {
          const float v = soft_raw[static_cast<size_t>(cy) * gw + cx];
          if (v < 10.0F) { continue; }
          int n_active = 0;
          float sum_pos = 0.0F;
          int n_pos = 0;
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
              const float nv = soft_raw[static_cast<size_t>(cy + dy) * gw + (cx + dx)];
              if (nv > 0.0F) { sum_pos += nv; ++n_pos; }
              if ((dx != 0 || dy != 0) && nv >= 12.0F) { ++n_active; }
            }
          }
          if (n_active >= 2 || (v >= 45.0F && n_active >= 1)) {
            soft_clean[static_cast<size_t>(cy) * gw + cx] = 0.5F * v + 0.5F * (sum_pos / std::max(1, n_pos));
          }
        }
      }

      // Bilinear upsample 0.20 m coherent edge soft-cost onto 0.05 m free road pixels
      for (int iy = min_y; iy <= max_y; ++iy) {
        const double fy = (static_cast<double>(iy - min_y) + 0.5) * kGridRes / kElevCell - 0.5;
        const int y0 = std::clamp(static_cast<int>(std::floor(fy)), 0, gh - 1);
        const int y1 = std::min(y0 + 1, gh - 1);
        const double wy = std::clamp(fy - y0, 0.0, 1.0);
        for (int ix = min_x; ix <= max_x; ++ix) {
          const size_t idx = static_cast<size_t>(iy) * kGridN + ix;
          if (clean[idx] != 0) { continue; }
          const double fx = (static_cast<double>(ix - min_x) + 0.5) * kGridRes / kElevCell - 0.5;
          const int x0 = std::clamp(static_cast<int>(std::floor(fx)), 0, gw - 1);
          const int x1 = std::min(x0 + 1, gw - 1);
          const double wx = std::clamp(fx - x0, 0.0, 1.0);
          const double val =
            (1.0 - wy) * (1.0 - wx) * soft_clean[static_cast<size_t>(y0) * gw + x0] +
            (1.0 - wy) * wx * soft_clean[static_cast<size_t>(y0) * gw + x1] +
            wy * (1.0 - wx) * soft_clean[static_cast<size_t>(y1) * gw + x0] +
            wy * wx * soft_clean[static_cast<size_t>(y1) * gw + x1];
          if (val >= 10.0) {
            clean[idx] = static_cast<int8_t>(std::clamp<int>(static_cast<int>(std::lround(val)), 10, 65));
            ++soft_cells_marked;
          }
        }
      }
    }

    std::ofstream pgm(base_path + ".pgm", std::ios::binary);
    if (!pgm) {
      return false;
    }
    pgm << "P5\n" << width << " " << height << "\n255\n";
    for (int row = 0; row < height; ++row) {
      const int iy = max_y - row;
      for (int col = 0; col < width; ++col) {
        const int8_t value = clean[static_cast<size_t>(iy) * kGridN + (min_x + col)];
        // Nav2 mode: raw -> 0=free, 1..99=soft traversability cost, 100=lethal obstacle, 255=unknown(-1)
        const uint8_t pixel = value < 0 ? 255 : static_cast<uint8_t>(std::clamp<int>(value, 0, 100));
        pgm.put(static_cast<char>(pixel));
      }
    }
    pgm.close();
    std::ofstream yaml(base_path + ".yaml");
    if (!yaml) {
      return false;
    }
    yaml << "image: " << grid_path_.substr(grid_path_.find_last_of('/') + 1) << ".pgm\n"
         << "mode: raw\n"
         << "resolution: " << kGridRes << "\n"
         << "origin: [" << (kGridOrigin + min_x * kGridRes) << ", "
         << (kGridOrigin + min_y * kGridRes) << ", 0]\n"
         << "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
    RCLCPP_INFO(get_logger(), "save grid %s (%d x %d, 2.5D soft_cells=%d)",
      grid_path_.c_str(), width, height, soft_cells_marked);
    return true;
  }

  static constexpr double kGridRes = 0.05;
  static constexpr double kGridOrigin = -60.0;
  static constexpr int kGridN = 2400;

  std::string mode_;
  std::string map_path_;
  std::string grid_path_;
  double min_range_{0.45};
  double max_range_{30.0};
  double map_voxel_{0.15};
  double resolution_{0.75};
  double source_voxel_size_{0.20};
  int max_source_points_{0};
  double last_scan_dt_{0.0};
  double last_measurement_age_ms_{0.0};
  double target_time_ms_{0.0};
  double alignment_time_ms_{0.0};
  double last_correction_limit_{0.0};
  double last_alignment_z_{0.0};
  double last_alignment_yaw_{0.0};
  bool last_converged_{false};
  double target_radius_{40.0};
  double target_update_distance_{2.0};
  double min_transform_probability_{1.0};
  double min_mapping_transform_probability_{0.0};
  double autosave_interval_{5.0};
  bool mapping_{true};
  bool frozen_{false};
  bool wait_for_initial_pose_{true};
  bool use_odometry_{true};
  bool publish_map_tf_{true};
  int max_consecutive_rejects_{5};
  int consecutive_rejects_{0};
  double keyframe_distance_{1.0};
  double keyframe_angle_{0.35};
  int rejected_keyframes_{0};
  LocalizationHealth health_{LocalizationHealth::WAITING};
  bool have_map_{false};
  bool have_pose_{false};
  bool have_stamp_{false};
  bool initial_alignment_pending_{false};
  bool relocalization_pending_{false};
  int initialization_successes_{0};
  double initial_x_{0.0};
  double initial_y_{0.0};
  double initial_roll_{0.0};
  double initial_pitch_{0.0};
  double initial_yaw_{0.0};
  rclcpp::Time last_relocalization_attempt_{0, 0, RCL_ROS_TIME};
  bool have_survey_{false};
  double survey_x_{0};
  double survey_y_{0};
  double survey_yaw_{0};
  rclcpp::Time survey_stamp_{0, 0, RCL_ROS_TIME};
  double map_tx_{0};
  double map_ty_{0};
  double map_tyaw_{0};
  double x_{0}, y_{0}, z_{0}, roll_{0}, pitch_{0}, yaw_{0}, vx_{0}, vy_{0}, imu_wz_{0};
  double imu_roll_{0.0}, imu_pitch_{0.0};
  bool have_imu_rp_{false};
  rclcpp::Time imu_rp_stamp_{0, 0, RCL_ROS_TIME};
  double insert_x_{0}, insert_y_{0}, insert_yaw_{0};
  int inserts_{0};
  rclcpp::Time last_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_tf_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_autosave_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_path_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_status_stamp_{0, 0, RCL_ROS_TIME};
  nav_msgs::msg::Path path_;
  visualization_msgs::msg::Marker quality_trajectory_;
  visualization_msgs::msg::Marker keyframe_marker_;
  bool have_quality_last_{false};
  double quality_x_{0.0};
  double quality_y_{0.0};

  std::vector<int8_t> grid_ = std::vector<int8_t>(static_cast<size_t>(kGridN) * kGridN, -1);
  std::vector<int8_t> grid_log_odds_ = std::vector<int8_t>(static_cast<size_t>(kGridN) * kGridN, 0);
  int grid_left_{kGridN}, grid_right_{-1}, grid_bottom_{kGridN}, grid_top_{-1};
  bool grid_dirty_{false};
  double grid_min_height_, grid_max_height_, grid_base_height_;
  double grid_obstacle_max_range_{6.0}, grid_free_max_range_{10.0};
  double grid_update_distance_, grid_update_angle_;
  std::mutex seg_mutex_;
  Cloud::Ptr latest_obstacles_;
  Cloud::Ptr latest_ground_;
  rclcpp::Time latest_obstacles_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time latest_ground_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr ground_sub_;
  double grid_scan_x_{0.0}, grid_scan_y_{0.0}, grid_scan_yaw_{0.0};
  uint64_t grid_updates_{0};
  double scan_timeout_, tracking_warn_age_, tracking_lost_age_;
  rclcpp::Time last_cloud_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_match_at_{0, 0, RCL_ROS_TIME};
  rclcpp::Time last_health_check_{0, 0, RCL_ROS_TIME};
  uint64_t rejected_timestamps_{0};
  std::string prediction_source_{"waiting"};
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr initial_progress_pub_;
  rclcpp::CallbackGroup::SharedPtr initial_group_;
  rclcpp::CallbackGroup::SharedPtr sensor_group_;
  rclcpp::CallbackGroup::SharedPtr service_group_;
  std::mutex initial_mutex_;
  std::atomic<uint64_t> initial_generation_{0};
  uint64_t active_initial_generation_{0};
  geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr latest_initial_;
  builtin_interfaces::msg::Time initial_request_stamp_;
  Cloud::Ptr map_;
  uint64_t map_generation_{0};
  uint64_t map_revision_{0};
  uint64_t target_generation_{0};
  double target_center_x_{0.0};
  double target_center_y_{0.0};
  size_t target_size_{0};
  bool target_valid_{false};
  autowheel_ndt::Matcher ndt_;
  double core_epsilon_{0.01};
  double core_step_{0.1};
  int core_max_iterations_{30};
  int core_particles_{200};
  int core_startup_trials_{100};
  double init_z_stddev_floor_{0.15};
  double init_rp_stddev_floor_{0.05};
  double required_distance_{3.0};
  double tracking_distance_tolerance_{1.5};
  int core_score_type_{1};
  double core_tp_threshold_{3.0};
  double core_nvtl_threshold_{2.3};
  std::array<double, 36> initial_covariance_{};
  bool use_ekf_prediction_{false};
  autowheel_ndt::PredictionBuffer prediction_buffer_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr prediction_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr likelihood_pub_;
  std::mutex mutex_;
  std::mutex save_mutex_;
  std::condition_variable save_cv_;
  std::thread save_worker_;
  bool save_queued_{false};
  bool save_running_{false};
  bool save_stop_{false};
  uint64_t save_requested_{0};
  uint64_t save_completed_request_{0};
  bool last_save_success_{false};
  std::string map_state_;
  std::string map_save_status_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr survey_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr status_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr pose_pub_, verified_pose_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr aligned_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr score_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr time_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr correction_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr iterations_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr debug_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr candidates_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr quality_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr map_points_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr keyframes_pub_;
  rclcpp::Publisher<std_msgs::msg::Int32>::SharedPtr rejected_keyframes_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr keyframes_marker_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr map_state_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr map_save_status_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr save_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr freeze_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  auto node = std::make_shared<NdtNode>();
  executor.add_node(node);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
