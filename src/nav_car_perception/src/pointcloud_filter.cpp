#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

class PointcloudFilter : public rclcpp::Node {
public:
  PointcloudFilter() : Node("pointcloud_filter") {
    min_range_ = declare_parameter<double>("min_range", 0.45);
    max_range_ = declare_parameter<double>("max_range", 30.0);
    voxel_size_ = declare_parameter<double>("voxel_size", 0.10);
    self_x_ = declare_parameter<double>("self_x", 0.32);
    declare_parameter<double>("self_center_x", 0.0);
    self_y_ = declare_parameter<double>("self_y", 0.23);
    self_z_min_ = declare_parameter<double>("self_z_min", -0.10);
    self_z_max_ = declare_parameter<double>("self_z_max", 0.35);
    target_frame_ = declare_parameter<std::string>("target_frame", "base_link");
    timeout_ = declare_parameter<double>("timeout", 0.5);

    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lidar_16/filtered_points", rclcpp::SensorDataQoS());
    self_filtered_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
      "/lidar_16/points/self_filtered", rclcpp::SensorDataQoS());
    diagnostics_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lidar_16/points", rclcpp::SensorDataQoS(),
      std::bind(&PointcloudFilter::on_cloud, this, std::placeholders::_1));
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
  void publish_diagnostics(
    const rclcpp::Time & stamp, int8_t level, const std::string & message,
    size_t input_size = 0, size_t output_size = 0, double elapsed_ms = 0.0,
    size_t cropped_size = 0, bool has_point_time = false)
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
    add("processing_time_ms", std::to_string(elapsed_ms));
    add("input_age_ms", std::to_string((now() - stamp).seconds() * 1000.0));
    const double removed = input_size > 0 ?
      1.0 - static_cast<double>(output_size) / input_size : 0.0;
    add("total_removed_ratio", std::to_string(removed));
    add("point_time_field", has_point_time ? "present" : "absent");
    add("deskew_status", "disabled: requires point time and independent translation velocity");
    diagnostics_pub_->publish(array);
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
    if (self_filtered_pub_->get_subscription_count() > 0) {
      sensor_msgs::msg::PointCloud2 self_filtered;
      pcl::toROSMsg(*cropped, self_filtered);
      self_filtered.header = transformed.header;
      self_filtered_pub_->publish(self_filtered);
    }
    Cloud::Ptr filtered(new Cloud);
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setLeafSize(voxel_size_, voxel_size_, voxel_size_);
    voxel.setInputCloud(cropped);
    voxel.filter(*filtered);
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
      raw->size(), filtered->size(), elapsed_ms, cropped->size(), has_point_time);
  }

  double min_range_{0.45};
  double max_range_{30.0};
  double voxel_size_{0.10};
  double self_x_{0.32};
  double self_y_{0.23};
  double self_z_min_{-0.10};
  double self_z_max_{0.35};
  double timeout_{0.5};
  std::string target_frame_{"base_link"};
  rclcpp::Time last_input_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr self_filtered_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointcloudFilter>());
  rclcpp::shutdown();
  return 0;
}
