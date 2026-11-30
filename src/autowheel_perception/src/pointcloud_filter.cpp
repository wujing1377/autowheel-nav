#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

#include "autowheel_perception/autoware_ground_filter.hpp"

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

class PointcloudFilter : public rclcpp::Node {
public:
  PointcloudFilter() : Node("pointcloud_filter") {
    min_range_ = declare_parameter<double>("min_range", 0.45);
    max_range_ = declare_parameter<double>("max_range", 30.0);
    voxel_size_ = declare_parameter<double>("voxel_size", 0.12);
    obstacle_voxel_size_ = declare_parameter<double>("obstacle_voxel_size", 0.10);
    self_x_ = declare_parameter<double>("self_x", 0.32);
    declare_parameter<double>("self_center_x", 0.0);
    self_y_ = declare_parameter<double>("self_y", 0.23);
    self_z_min_ = declare_parameter<double>("self_z_min", -0.10);
    self_z_max_ = declare_parameter<double>("self_z_max", 0.35);
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");
    timeout_ = declare_parameter<double>("timeout", 0.5);
    imu_leveling_ = declare_parameter<bool>("imu_leveling", true);
    imu_max_tilt_rad_ = declare_parameter<double>("imu_max_tilt_deg", 25.0) * (M_PI / 180.0);

    autowheel_perception::GroundFilterParam gf_param;
    gf_param.elevation_grid_mode = declare_parameter<bool>("ground_filter.elevation_grid_mode", true);
    gf_param.global_slope_max_angle_deg =
      static_cast<float>(declare_parameter<double>("ground_filter.global_slope_max_angle_deg", 10.0));
    gf_param.local_slope_max_angle_deg =
      static_cast<float>(declare_parameter<double>("ground_filter.local_slope_max_angle_deg", 12.0));
    gf_param.radial_divider_angle_deg =
      static_cast<float>(declare_parameter<double>("ground_filter.radial_divider_angle_deg", 1.5));
    gf_param.non_ground_height_threshold =
      static_cast<float>(declare_parameter<double>("ground_filter.non_ground_height_threshold", 0.09));
    gf_param.split_height_distance =
      static_cast<float>(declare_parameter<double>("ground_filter.split_height_distance", 0.09));
    gf_param.detection_range_z_max =
      static_cast<float>(declare_parameter<double>("ground_filter.detection_range_z_max", 1.80));
    gf_param.grid_size_m =
      static_cast<float>(declare_parameter<double>("ground_filter.grid_size_m", 0.30));
    gf_param.grid_mode_switch_radius =
      static_cast<float>(declare_parameter<double>("ground_filter.grid_mode_switch_radius", 15.0));
    gf_param.ground_grid_buffer_size =
      declare_parameter<int>("ground_filter.ground_grid_buffer_size", 4);
    gf_param.use_recheck_ground_cluster =
      declare_parameter<bool>("ground_filter.use_recheck_ground_cluster", true);
    gf_param.use_lowest_point =
      declare_parameter<bool>("ground_filter.use_lowest_point", true);
    gf_param.wheel_base_m =
      static_cast<float>(declare_parameter<double>("ground_filter.wheel_base_m", 0.50));
    gf_param.vehicle_height_m =
      static_cast<float>(declare_parameter<double>("ground_filter.vehicle_height_m", 1.35));
    gf_param.base_height_m =
      static_cast<float>(declare_parameter<double>("ground_filter.base_height_m", 0.13));
    ground_filter_ = std::make_unique<autowheel_perception::AutowareGroundFilter>(gf_param);

    // Localization / 3D mapping branch (ground preserved, Autoware-aligned)
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lidar_16/filtered_points", rclcpp::SensorDataQoS());
    self_filtered_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lidar_16/points/self_filtered", rclcpp::SensorDataQoS());
    // Perception / obstacle-avoidance / 2D-grid branch (ground removed via Autoware CZM ground filter)
    obstacle_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lidar_16/obstacle_points", rclcpp::SensorDataQoS());
    ground_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lidar_16/ground_points", rclcpp::SensorDataQoS());
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);

    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lidar_16/points", rclcpp::SensorDataQoS(),
      std::bind(&PointcloudFilter::on_cloud, this, std::placeholders::_1));
    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/imu/data", rclcpp::SensorDataQoS(),
      std::bind(&PointcloudFilter::on_imu, this, std::placeholders::_1));

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    timer_ = create_timer(std::chrono::seconds(1), [this]() {
      if (last_input_stamp_.nanoseconds() > 0 &&
          now() - last_input_stamp_ > rclcpp::Duration::from_seconds(timeout_)) {
        publish_diagnostics(now(), diagnostic_msgs::msg::DiagnosticStatus::STALE, "point cloud timeout");
      }
    });
  }

private:
  void on_imu(const sensor_msgs::msg::Imu::SharedPtr msg) {
    const auto & q = msg->orientation;
    const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
    if (!std::isfinite(norm) || norm < 0.5 || msg->orientation_covariance[0] < 0.0) {
      return;
    }
    tf2::Quaternion tq(q.x / norm, q.y / norm, q.z / norm, q.w / norm);
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    tf2::Matrix3x3(tq).getRPY(roll, pitch, yaw);
    if (!std::isfinite(roll) || !std::isfinite(pitch)) { return; }
    if (std::abs(roll) > imu_max_tilt_rad_ || std::abs(pitch) > imu_max_tilt_rad_) { return; }
    std::lock_guard<std::mutex> lock(imu_mutex_);
    imu_roll_ = roll;
    imu_pitch_ = pitch;
    imu_stamp_ = now();
    have_imu_ = true;
  }

  void publish_diagnostics(
    const rclcpp::Time & stamp, int8_t level, const std::string & message,
    size_t input_size = 0, size_t output_size = 0, double elapsed_ms = 0.0,
    size_t cropped_size = 0, size_t obstacle_size = 0, size_t ground_size = 0,
    double roll_deg = 0.0, double pitch_deg = 0.0, bool has_point_time = false)
  {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = stamp;
    auto & status = array.status.emplace_back();
    status.name = "pointcloud_filter: preprocessing";
    status.hardware_id = "lidar_16";
    status.level = level;
    status.message = message;
    auto add = [&status](const std::string & key, const std::string & value) {
      auto & item = status.values.emplace_back();
      item.key = key;
      item.value = value;
    };
    add("input_points", std::to_string(input_size));
    add("cropped_points", std::to_string(cropped_size));
    add("output_points", std::to_string(output_size));
    add("obstacle_points", std::to_string(obstacle_size));
    add("ground_points", std::to_string(ground_size));
    add("imu_roll_deg", std::to_string(roll_deg));
    add("imu_pitch_deg", std::to_string(pitch_deg));
    add("processing_time_ms", std::to_string(elapsed_ms));
    add("input_age_ms", std::to_string((now() - stamp).seconds() * 1000.0));
    const double removed = input_size > 0 ?
      1.0 - static_cast<double>(output_size) / input_size : 0.0;
    add("total_removed_ratio", std::to_string(removed));
    add("point_time_field", has_point_time ? "present" : "absent");
    add("ground_filter", "autoware_core_czm");
    diagnostics_pub_->publish(array);
  }

  static Cloud::Ptr voxel_filter(const Cloud::Ptr & input, double leaf) {
    if (leaf <= 0.0 || input->empty()) { return input; }
    Cloud::Ptr out(new Cloud);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setLeafSize(static_cast<float>(leaf), static_cast<float>(leaf), static_cast<float>(leaf));
    voxel.setInputCloud(input);
    voxel.filter(*out);
    return out;
  }

  void on_cloud(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    const auto started = std::chrono::steady_clock::now();
    last_input_stamp_ = now();
    sensor_msgs::msg::PointCloud2 transformed;
    try {
      const auto transform = tf_buffer_->lookupTransform(
        target_frame_, msg->header.frame_id, rclcpp::Time(msg->header.stamp),
        rclcpp::Duration::from_seconds(0.1));
      tf2::doTransform(*msg, transformed, transform);
    } catch (const tf2::TransformException & exc) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "point cloud transform failed: %s", exc.what());
      publish_diagnostics(
        msg->header.stamp, diagnostic_msgs::msg::DiagnosticStatus::WARN, exc.what(), msg->width * msg->height);
      return;
    }

    Cloud::Ptr raw(new Cloud);
    pcl::fromROSMsg(transformed, *raw);
    Cloud::Ptr cropped(new Cloud);
    cropped->reserve(raw->size());
    const double self_center_x = get_parameter("self_center_x").as_double();
    for (const auto & point : raw->points) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
        continue;
      }
      const double range = std::hypot(point.x, point.y);
      if (range < min_range_ || range > max_range_) {
        continue;
      }
      if (std::abs(point.x - self_center_x) < self_x_ && std::abs(point.y) < self_y_ &&
          point.z > self_z_min_ && point.z < self_z_max_) {
        continue;
      }
      cropped->push_back(point);
    }

    // Autoware-aligned frame separation:
    // - `cropped` stays strictly in raw `base_link` for 6-DoF NDT localization & 3D mapping.
    // - `leveled` applies IMU gravity roll/pitch leveling ONLY for the CZM ground filter and
    //   planar Nav2 obstacle/ground perception branches.
    double roll = 0.0, pitch = 0.0;
    bool apply_level = false;
    if (imu_leveling_) {
      std::lock_guard<std::mutex> lock(imu_mutex_);
      if (have_imu_ && (now() - imu_stamp_).seconds() <= 1.0) {
        roll = imu_roll_;
        pitch = imu_pitch_;
        apply_level = (std::abs(roll) > 1e-4 || std::abs(pitch) > 1e-4);
      }
    }
    Cloud::Ptr perception_cloud = cropped;
    if (apply_level) {
      Cloud::Ptr leveled(new Cloud);
      Eigen::Affine3f level_tf = Eigen::Affine3f::Identity();
      level_tf.rotate(Eigen::AngleAxisf(static_cast<float>(pitch), Eigen::Vector3f::UnitY()));
      level_tf.rotate(Eigen::AngleAxisf(static_cast<float>(roll), Eigen::Vector3f::UnitX()));
      pcl::transformPointCloud(*cropped, *leveled, level_tf);
      perception_cloud = leveled;
    }

    if (self_filtered_pub_->get_subscription_count() > 0) {
      sensor_msgs::msg::PointCloud2 self_filtered;
      pcl::toROSMsg(*cropped, self_filtered);
      self_filtered.header = transformed.header;
      self_filtered_pub_->publish(self_filtered);
    }

    // Autoware Core CZM ground segmentation on gravity-leveled dense cloud
    std::vector<size_t> obs_idx;
    std::vector<size_t> gnd_idx;
    ground_filter_->segment(*perception_cloud, obs_idx, gnd_idx);

    Cloud::Ptr obstacles(new Cloud);
    obstacles->reserve(obs_idx.size());
    for (size_t i : obs_idx) { obstacles->push_back(perception_cloud->points[i]); }
    Cloud::Ptr ground(new Cloud);
    ground->reserve(gnd_idx.size());
    for (size_t i : gnd_idx) { ground->push_back(perception_cloud->points[i]); }

    // Publish segmented perception branches BEFORE filtered_points so ndt_node mapping sees them first
    Cloud::Ptr obs_vox = voxel_filter(obstacles, obstacle_voxel_size_);
    {
      sensor_msgs::msg::PointCloud2 obs_msg;
      pcl::toROSMsg(*obs_vox, obs_msg);
      obs_msg.header = transformed.header;
      obstacle_pub_->publish(obs_msg);
    }
    if (ground_pub_->get_subscription_count() > 0) {
      Cloud::Ptr gnd_vox = voxel_filter(ground, voxel_size_);
      sensor_msgs::msg::PointCloud2 gnd_msg;
      pcl::toROSMsg(*gnd_vox, gnd_msg);
      gnd_msg.header = transformed.header;
      ground_pub_->publish(gnd_msg);
    }

    // Localization / 3D mapping branch: full cropped cloud (ground kept)
    Cloud::Ptr filtered = voxel_filter(cropped, voxel_size_);
    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*filtered, output);
    output.header = transformed.header;
    pub_->publish(output);

    const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
    bool has_point_time = false;
    for (const auto & field : msg->fields) {
      if (field.name == "time" || field.name == "timestamp" || field.name == "t") {
        has_point_time = true;
        break;
      }
    }
    publish_diagnostics(
      msg->header.stamp, diagnostic_msgs::msg::DiagnosticStatus::OK, "ok",
      raw->size(), filtered->size(), elapsed_ms, cropped->size(),
      obs_vox->size(), ground->size(), roll * 180.0 / M_PI, pitch * 180.0 / M_PI, has_point_time);
  }

  double min_range_{0.45};
  double max_range_{30.0};
  double voxel_size_{0.12};
  double obstacle_voxel_size_{0.10};
  double self_x_{0.32};
  double self_y_{0.23};
  double self_z_min_{-0.10};
  double self_z_max_{0.35};
  double timeout_{0.5};
  bool imu_leveling_{true};
  double imu_max_tilt_rad_{0.436};
  std::string target_frame_{"base_link"};
  rclcpp::Time last_input_stamp_{0, 0, RCL_ROS_TIME};
  std::mutex imu_mutex_;
  double imu_roll_{0.0};
  double imu_pitch_{0.0};
  bool have_imu_{false};
  rclcpp::Time imu_stamp_{0, 0, RCL_ROS_TIME};
  std::unique_ptr<autowheel_perception::AutowareGroundFilter> ground_filter_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr self_filtered_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr obstacle_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ground_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointcloudFilter>());
  rclcpp::shutdown();
  return 0;
}
