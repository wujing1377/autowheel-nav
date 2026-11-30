#include <rclcpp/rclcpp.hpp>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <unordered_map>
#include <vector>

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;
constexpr double kGravity = 9.80665;
constexpr int kC16Rings = 16;
constexpr int kC16Cols = 900;
constexpr int kN10Beams = 360;

double wrap_angle(double a) {
  return std::atan2(std::sin(a), std::cos(a));
}

int64_t pack_cell(int32_t ix, int32_t iy) {
  return (static_cast<int64_t>(ix) << 32) | static_cast<uint32_t>(iy);
}

Eigen::Quaterniond rpy_to_quat(double roll, double pitch, double yaw) {
  return Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
}

Eigen::Isometry3d make_isometry(
  const std::vector<double> & xyz,
  const std::vector<double> & rpy)
{
  Eigen::Isometry3d tf = Eigen::Isometry3d::Identity();
  if (xyz.size() >= 3) {
    tf.translation() = Eigen::Vector3d(xyz[0], xyz[1], xyz[2]);
  }
  if (rpy.size() >= 3) {
    tf.linear() = rpy_to_quat(rpy[0], rpy[1], rpy[2]).toRotationMatrix();
  }
  return tf;
}

struct VirtualObstacle {
  double x{0.0};
  double y{0.0};
  double z_base{0.0};
  double radius{0.30};
  double height{1.20};
};

class KinematicSimNode : public rclcpp::Node {
public:
  KinematicSimNode() : Node("kinematic_sim_node") {
    map_pcd_ = declare_parameter<std::string>("map_pcd", "");
    x_ = declare_parameter<double>("spawn_x", 0.0);
    y_ = declare_parameter<double>("spawn_y", 0.0);
    z_ = declare_parameter<double>("spawn_z", 0.0);
    yaw_ = declare_parameter<double>("spawn_yaw", 0.0);
    base_height_m_ = declare_parameter<double>("base_height_m", 0.13);

    rate_hz_ = declare_parameter<double>("rate_hz", 50.0);
    sensor_rate_hz_ = declare_parameter<double>("sensor_rate_hz", 10.0);
    cmd_timeout_ = declare_parameter<double>("cmd_timeout", 0.5);
    tau_linear_ = declare_parameter<double>("tau_linear", 0.12);
    tau_angular_ = declare_parameter<double>("tau_angular", 0.10);
    max_linear_vel_ = declare_parameter<double>("max_linear_vel", 1.2);
    max_angular_vel_ = declare_parameter<double>("max_angular_vel", 1.2);

    terrain_radius_m_ = declare_parameter<double>("terrain_radius_m", 0.85);
    terrain_band_down_m_ = declare_parameter<double>("terrain_band_down_m", 0.18);
    terrain_band_up_m_ = declare_parameter<double>("terrain_band_up_m", 0.18);
    terrain_tau_s_ = declare_parameter<double>("terrain_tau_s", 0.08);
    max_tilt_rad_ = declare_parameter<double>("max_tilt_deg", 24.0) * kPi / 180.0;

    c16_min_range_ = declare_parameter<double>("c16_min_range", 0.50);
    c16_max_range_ = declare_parameter<double>("c16_max_range", 30.0);
    n10_min_range_ = declare_parameter<double>("n10_min_range", 0.25);
    n10_max_range_ = declare_parameter<double>("n10_max_range", 12.0);
    n10_slice_half_z_ = declare_parameter<double>("n10_slice_half_z", 0.14);
    publish_virtual_sensors_ = declare_parameter<bool>("publish_virtual_sensors", true);
    publish_ndt_map_ = declare_parameter<bool>("publish_ndt_map", true);

    auto lidar_xyz = declare_parameter<std::vector<double>>("lidar_16_xyz", {-0.163677, 0.0, 1.31846});
    auto lidar_rpy = declare_parameter<std::vector<double>>("lidar_16_rpy", {0.0085521, 0.0005236, -0.0106465});
    auto left_xyz = declare_parameter<std::vector<double>>("scan_left_xyz", {0.566922, 0.247, 0.412229});
    auto left_rpy = declare_parameter<std::vector<double>>("scan_left_rpy", {0.0, 0.0, 1.4730579});
    auto right_xyz = declare_parameter<std::vector<double>>("scan_right_xyz", {0.566922, -0.272, 0.412229});
    auto right_rpy = declare_parameter<std::vector<double>>("scan_right_rpy", {0.0, 0.0, -1.6755161});
    auto imu_xyz = declare_parameter<std::vector<double>>("imu_xyz", {-0.16, 0.16, 1.23});
    auto imu_rpy = declare_parameter<std::vector<double>>("imu_rpy", {0.0, 0.0, 0.0});
    auto crop_min = declare_parameter<std::vector<double>>("self_crop_min", {-0.45, -0.42, -0.18});
    auto crop_max = declare_parameter<std::vector<double>>("self_crop_max", {0.92, 0.42, 1.55});

    t_base_lidar16_ = make_isometry(lidar_xyz, lidar_rpy);
    t_base_left_ = make_isometry(left_xyz, left_rpy);
    t_base_right_ = make_isometry(right_xyz, right_rpy);
    t_base_imu_ = make_isometry(imu_xyz, imu_rpy);
    if (crop_min.size() >= 3 && crop_max.size() >= 3) {
      for (int i = 0; i < 3; ++i) {
        self_crop_min_[i] = crop_min[i];
        self_crop_max_[i] = crop_max[i];
      }
    }

    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

    auto sensor_qos = rclcpp::SensorDataQoS();
    auto map_qos = rclcpp::QoS(1).reliable().transient_local();

    ekf_odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/ekf/odom", 20);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 20);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/imu/data", sensor_qos);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/ndt/pose", 10);
    traj_pub_ = create_publisher<nav_msgs::msg::Path>("/ndt/trajectory", 10);
    health_pub_ = create_publisher<std_msgs::msg::String>("/ndt/health", 10);
    stop_latched_pub_ = create_publisher<std_msgs::msg::Bool>("/vehicle/stop_latched", 10);

    c16_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/lidar_16/points", sensor_qos);
    scan_left_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/scan_left", sensor_qos);
    scan_right_pub_ = create_publisher<sensor_msgs::msg::LaserScan>("/scan_right", sensor_qos);
    ndt_map_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("/ndt_map", map_qos);

    cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) {
        std::lock_guard<std::mutex> lock(state_mtx_);
        cmd_v_ = std::clamp(msg->linear.x, -max_linear_vel_, max_linear_vel_);
        cmd_w_ = std::clamp(msg->angular.z, -max_angular_vel_, max_angular_vel_);
        last_cmd_time_ = now();
      });

    init_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
      "/initialpose", 10,
      [this](const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg) {
        const auto & p = msg->pose.pose.position;
        const auto & q = msg->pose.pose.orientation;
        const double nyaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        teleport_pose(p.x, p.y, nyaw);
      });

    obstacles_sub_ = create_subscription<std_msgs::msg::String>(
      "/sim/obstacles", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) {
        parse_obstacles(msg->data);
      });

    stop_srv_ = create_service<std_srvs::srv::SetBool>(
      "/vehicle/stop",
      [this](
        const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
        std::shared_ptr<std_srvs::srv::SetBool::Response> res)
      {
        std::lock_guard<std::mutex> lock(state_mtx_);
        stop_latched_ = req->data;
        if (stop_latched_) {
          cmd_v_ = 0.0;
          cmd_w_ = 0.0;
          vx_ = 0.0;
          wz_ = 0.0;
        }
        res->success = true;
        res->message = stop_latched_ ? "stopped" : "released";
      });

    publish_static_transforms(lidar_xyz, lidar_rpy, left_xyz, left_rpy, right_xyz, right_rpy, imu_xyz, imu_rpy);
    load_map_cloud();
    snap_pose_to_ground(x_, y_, yaw_);
    trajectory_.header.frame_id = "map";
    append_trajectory_point(now());

    last_step_time_ = now();
    last_cmd_time_ = rclcpp::Time(0, 0, get_clock()->get_clock_type());

    sim_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    sensor_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    const auto step_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / std::max(10.0, rate_hz_)));
    sim_timer_ = create_wall_timer(step_period, [this]() { step_kinematics(); }, sim_group_);

    const auto sensor_period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / std::max(1.0, sensor_rate_hz_)));
    sensor_timer_ = create_wall_timer(sensor_period, [this]() { publish_sensors(); }, sensor_group_);

    health_timer_ = create_wall_timer(
      std::chrono::milliseconds(200),
      [this]() {
        std_msgs::msg::String h;
        h.data = "healthy";
        health_pub_->publish(h);
        std_msgs::msg::Bool s;
        {
          std::lock_guard<std::mutex> lock(state_mtx_);
          s.data = stop_latched_;
        }
        stop_latched_pub_->publish(s);
      },
      sim_group_);

    RCLCPP_INFO(
      get_logger(),
      "Kinematic sim ready (Autoware-style, online local terrain-following): map_points=%zu pose=(%.2f, %.2f, z=%.3f, roll=%.1f deg, pitch=%.1f deg, yaw=%.1f deg)",
      map_points_.size(), x_, y_, z_,
      roll_ * 180.0 / kPi, pitch_ * 180.0 / kPi, yaw_ * 180.0 / kPi);
  }

private:
  void publish_static_transforms(
    const std::vector<double> & lidar_xyz, const std::vector<double> & lidar_rpy,
    const std::vector<double> & left_xyz, const std::vector<double> & left_rpy,
    const std::vector<double> & right_xyz, const std::vector<double> & right_rpy,
    const std::vector<double> & imu_xyz, const std::vector<double> & imu_rpy)
  {
    std::vector<geometry_msgs::msg::TransformStamped> tfs;
    const auto stamp = now();
    auto add_tf = [&](const std::string & parent, const std::string & child,
                      const std::vector<double> & xyz, const std::vector<double> & rpy) {
      geometry_msgs::msg::TransformStamped tf;
      tf.header.stamp = stamp;
      tf.header.frame_id = parent;
      tf.child_frame_id = child;
      tf.transform.translation.x = xyz.size() >= 1 ? xyz[0] : 0.0;
      tf.transform.translation.y = xyz.size() >= 2 ? xyz[1] : 0.0;
      tf.transform.translation.z = xyz.size() >= 3 ? xyz[2] : 0.0;
      const auto q = rpy_to_quat(
        rpy.size() >= 1 ? rpy[0] : 0.0,
        rpy.size() >= 2 ? rpy[1] : 0.0,
        rpy.size() >= 3 ? rpy[2] : 0.0);
      tf.transform.rotation.x = q.x();
      tf.transform.rotation.y = q.y();
      tf.transform.rotation.z = q.z();
      tf.transform.rotation.w = q.w();
      tfs.push_back(tf);
    };

    add_tf("map", "odom", {0.0, 0.0, 0.0}, {0.0, 0.0, 0.0});
    add_tf("base_footprint", "base_link", {0.0, 0.0, base_height_m_}, {0.0, 0.0, 0.0});
    add_tf("base_link", "lidar_16_link", lidar_xyz, lidar_rpy);
    add_tf("base_link", "scan_left_link", left_xyz, left_rpy);
    add_tf("base_link", "scan_right_link", right_xyz, right_rpy);
    add_tf("base_link", "imu_link", imu_xyz, imu_rpy);
    static_tf_broadcaster_->sendTransform(tfs);
  }

  void load_map_cloud() {
    if (map_pcd_.empty()) {
      RCLCPP_WARN(get_logger(), "No map_pcd provided; running on flat z=%.2f plane without virtual map points.", z_);
      return;
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>());
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(map_pcd_, *raw) != 0) {
      RCLCPP_ERROR(get_logger(), "Failed to load map_pcd: %s", map_pcd_.c_str());
      return;
    }

    map_points_.reserve(raw->size());
    for (const auto & pt : raw->points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z)) {
        continue;
      }
      const uint32_t idx = static_cast<uint32_t>(map_points_.size());
      map_points_.emplace_back(pt.x, pt.y, pt.z);
      const int32_t gx = static_cast<int32_t>(std::floor(pt.x / kSpatialCellM));
      const int32_t gy = static_cast<int32_t>(std::floor(pt.y / kSpatialCellM));
      spatial_grid_[pack_cell(gx, gy)].push_back(idx);
    }

    if (publish_ndt_map_ && !raw->empty()) {
      pcl::PointCloud<pcl::PointXYZ> viz;
      pcl::VoxelGrid<pcl::PointXYZ> vg;
      vg.setInputCloud(raw);
      vg.setLeafSize(0.35F, 0.35F, 0.35F);
      vg.filter(viz);
      sensor_msgs::msg::PointCloud2 msg;
      pcl::toROSMsg(viz, msg);
      msg.header.stamp = now();
      msg.header.frame_id = "map";
      ndt_map_pub_->publish(msg);
    }
  }

  double estimate_local_ground_mode(double x, double y, double fallback_z) const {
    if (map_points_.empty()) {
      return fallback_z;
    }
    std::vector<double> zs;
    for (double radius : {1.0, 2.0}) {
      zs.clear();
      const double r2 = radius * radius;
      const int32_t gx_min = static_cast<int32_t>(std::floor((x - radius) / kSpatialCellM));
      const int32_t gx_max = static_cast<int32_t>(std::floor((x + radius) / kSpatialCellM));
      const int32_t gy_min = static_cast<int32_t>(std::floor((y - radius) / kSpatialCellM));
      const int32_t gy_max = static_cast<int32_t>(std::floor((y + radius) / kSpatialCellM));
      for (int32_t gx = gx_min; gx <= gx_max; ++gx) {
        for (int32_t gy = gy_min; gy <= gy_max; ++gy) {
          auto it = spatial_grid_.find(pack_cell(gx, gy));
          if (it == spatial_grid_.end()) { continue; }
          for (uint32_t idx : it->second) {
            const auto & p = map_points_[idx];
            const double dx = p.x() - x;
            const double dy = p.y() - y;
            if (dx * dx + dy * dy <= r2) {
              zs.push_back(static_cast<double>(p.z()));
            }
          }
        }
      }
      if (zs.size() >= 10) { break; }
    }
    if (zs.empty()) {
      return fallback_z;
    }

    // Build 0.05 m Z histogram and pick the lowest dense horizontal cluster (rejecting underground noise and canopies)
    constexpr double kBinM = 0.05;
    std::unordered_map<int, int> hist;
    int min_bin = std::numeric_limits<int>::max();
    int max_bin = std::numeric_limits<int>::min();
    for (double zv : zs) {
      const int b = static_cast<int>(std::floor(zv / kBinM));
      hist[b]++;
      min_bin = std::min(min_bin, b);
      max_bin = std::max(max_bin, b);
    }
    int peak_support = 0;
    for (int b = min_bin; b <= max_bin; ++b) {
      int sup = hist[b] + hist[b - 1] + hist[b + 1];
      peak_support = std::max(peak_support, sup);
    }
    const int min_support = std::max(4, static_cast<int>(std::ceil(0.20 * peak_support)));
    int ground_bin = min_bin;
    for (int b = min_bin; b <= max_bin; ++b) {
      int sup = hist[b] + hist[b - 1] + hist[b + 1];
      if (sup >= min_support) {
        ground_bin = b;
        break;
      }
    }
    const double mode_z = (ground_bin + 0.5) * kBinM;
    std::vector<double> cluster;
    for (double zv : zs) {
      if (std::abs(zv - mode_z) <= 0.14) {
        cluster.push_back(zv);
      }
    }
    if (cluster.empty()) {
      return fallback_z;
    }
    std::sort(cluster.begin(), cluster.end());
    return cluster[cluster.size() / 2];
  }

  bool fit_terrain_plane(
    double x, double y, double yaw, double z_ref,
    double & z_out, double & roll_out, double & pitch_out) const
  {
    if (map_points_.empty()) {
      z_out = z_ref;
      roll_out = 0.0;
      pitch_out = 0.0;
      return false;
    }

    struct RawPt {
      double dx;
      double dy;
      double z;
    };
    std::vector<RawPt> cands;
    cands.reserve(256);

    const double r_sq = terrain_radius_m_ * terrain_radius_m_;
    const double z_min = z_ref - terrain_band_down_m_;
    const double z_max = z_ref + terrain_band_up_m_;

    const int32_t gx_min = static_cast<int32_t>(std::floor((x - terrain_radius_m_) / kSpatialCellM));
    const int32_t gx_max = static_cast<int32_t>(std::floor((x + terrain_radius_m_) / kSpatialCellM));
    const int32_t gy_min = static_cast<int32_t>(std::floor((y - terrain_radius_m_) / kSpatialCellM));
    const int32_t gy_max = static_cast<int32_t>(std::floor((y + terrain_radius_m_) / kSpatialCellM));

    for (int32_t gx = gx_min; gx <= gx_max; ++gx) {
      for (int32_t gy = gy_min; gy <= gy_max; ++gy) {
        auto it = spatial_grid_.find(pack_cell(gx, gy));
        if (it == spatial_grid_.end()) {
          continue;
        }
        for (uint32_t idx : it->second) {
          const auto & p = map_points_[idx];
          if (p.z() < z_min || p.z() > z_max) {
            continue;
          }
          const double dx = p.x() - x;
          const double dy = p.y() - y;
          if (dx * dx + dy * dy > r_sq) {
            continue;
          }
          cands.push_back({dx, dy, static_cast<double>(p.z())});
        }
      }
    }

    if (cands.empty()) {
      return false;
    }

    // Robust MAD outlier rejection around local median height
    std::vector<double> all_z;
    all_z.reserve(cands.size());
    for (const auto & c : cands) { all_z.push_back(c.z); }
    std::sort(all_z.begin(), all_z.end());
    const double z_med = all_z[all_z.size() / 2];

    std::vector<double> abs_dev;
    abs_dev.reserve(all_z.size());
    for (double zv : all_z) { abs_dev.push_back(std::abs(zv - z_med)); }
    std::sort(abs_dev.begin(), abs_dev.end());
    const double mad = 1.4826 * abs_dev[abs_dev.size() / 2];
    const double mad_thresh = std::clamp(2.5 * mad, 0.05, 0.14);

    constexpr double kSubCell = 0.20;
    constexpr int kHalf = 5;
    constexpr int kDim = 2 * kHalf + 1;
    std::array<std::vector<double>, kDim * kDim> bins;

    for (const auto & c : cands) {
      if (std::abs(c.z - z_med) > mad_thresh) {
        continue;
      }
      const int bx = static_cast<int>(std::floor(c.dx / kSubCell)) + kHalf;
      const int by = static_cast<int>(std::floor(c.dy / kSubCell)) + kHalf;
      if (bx >= 0 && bx < kDim && by >= 0 && by < kDim) {
        bins[bx * kDim + by].push_back(c.z);
      }
    }

    struct Sample {
      double dx;
      double dy;
      double z;
      double w;
    };
    std::vector<Sample> samples;
    samples.reserve(kDim * kDim);
    const double inv_2sigma2 = 1.0 / (2.0 * 0.50 * 0.50);

    for (int bx = 0; bx < kDim; ++bx) {
      for (int by = 0; by < kDim; ++by) {
        auto & zs = bins[bx * kDim + by];
        if (zs.empty()) {
          continue;
        }
        std::sort(zs.begin(), zs.end());
        const double z_cell_med = zs[zs.size() / 2];
        const double dx = (bx - kHalf + 0.5) * kSubCell;
        const double dy = (by - kHalf + 0.5) * kSubCell;
        const double w = std::exp(-(dx * dx + dy * dy) * inv_2sigma2);
        samples.push_back({dx, dy, z_cell_med, w});
      }
    }

    if (samples.empty()) {
      return false;
    }
    if (samples.size() < 4) {
      std::vector<double> zs;
      zs.reserve(samples.size());
      for (const auto & s : samples) {
        zs.push_back(s.z);
      }
      std::sort(zs.begin(), zs.end());
      z_out = zs[zs.size() / 2];
      roll_out = roll_ * 0.9;
      pitch_out = pitch_ * 0.9;
      return true;
    }

    auto solve_plane = [&](const std::vector<Sample> & pts, Eigen::Vector3d & coeff) -> bool {
      Eigen::Matrix3d A = Eigen::Matrix3d::Zero();
      Eigen::Vector3d b = Eigen::Vector3d::Zero();
      for (const auto & s : pts) {
        Eigen::Vector3d v(s.dx, s.dy, 1.0);
        A += s.w * (v * v.transpose());
        b += s.w * s.z * v;
      }
      if (A.determinant() < 1e-7) {
        return false;
      }
      coeff = A.ldlt().solve(b);
      return coeff.allFinite();
    };

    Eigen::Vector3d coeff;
    if (!solve_plane(samples, coeff)) {
      return false;
    }

    // Robust IRLS pass rejecting local curb/step outliers (> 6 cm from fitted plane)
    std::vector<Sample> inliers;
    inliers.reserve(samples.size());
    for (const auto & s : samples) {
      const double pred = coeff.x() * s.dx + coeff.y() * s.dy + coeff.z();
      if (std::abs(s.z - pred) <= 0.06) {
        inliers.push_back(s);
      }
    }
    if (inliers.size() >= 4) {
      Eigen::Vector3d refined;
      if (solve_plane(inliers, refined)) {
        coeff = refined;
      }
    }

    const double a = coeff.x();
    const double b = coeff.y();
    const double c = coeff.z();
    const Eigen::Vector3d n_map = Eigen::Vector3d(-a, -b, 1.0).normalized();
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);
    const double n_bx = cy * n_map.x() + sy * n_map.y();
    const double n_by = -sy * n_map.x() + cy * n_map.y();
    const double n_bz = n_map.z();

    z_out = c;
    pitch_out = std::clamp(std::atan2(n_bx, n_bz), -max_tilt_rad_, max_tilt_rad_);
    roll_out = std::clamp(std::asin(std::clamp(-n_by, -1.0, 1.0)), -max_tilt_rad_, max_tilt_rad_);
    return true;
  }

  void snap_pose_to_ground(double x, double y, double yaw) {
    x_ = x;
    y_ = y;
    yaw_ = wrap_angle(yaw);
    z_ = estimate_local_ground_mode(x_, y_, z_);
    double tz = z_, troll = 0.0, tpitch = 0.0;
    if (fit_terrain_plane(x_, y_, yaw_, z_, tz, troll, tpitch)) {
      z_ = tz;
      roll_ = troll;
      pitch_ = tpitch;
    } else {
      roll_ = 0.0;
      pitch_ = 0.0;
    }
  }

  void teleport_pose(double x, double y, double yaw) {
    std::lock_guard<std::mutex> lock(state_mtx_);
    vx_ = 0.0;
    wz_ = 0.0;
    cmd_v_ = 0.0;
    cmd_w_ = 0.0;
    snap_pose_to_ground(x, y, yaw);
    trajectory_.poses.clear();
    append_trajectory_point(now());
    RCLCPP_INFO(
      get_logger(),
      "Teleported pose via /initialpose to (%.2f, %.2f, z=%.2f, roll=%.1f deg, pitch=%.1f deg, yaw=%.1f deg)",
      x_, y_, z_, roll_ * 180.0 / kPi, pitch_ * 180.0 / kPi, yaw_ * 180.0 / kPi);
  }

  void parse_obstacles(const std::string & spec) {
    std::vector<VirtualObstacle> parsed;
    std::stringstream ss(spec);
    std::string item;
    double fallback_z = 0.0;
    {
      std::lock_guard<std::mutex> lock(state_mtx_);
      fallback_z = z_;
    }
    while (std::getline(ss, item, ';')) {
      std::stringstream ls(item);
      VirtualObstacle ob;
      if (ls >> ob.x >> ob.y) {
        if (!(ls >> ob.radius)) { ob.radius = 0.30; }
        if (!(ls >> ob.height)) { ob.height = 1.20; }
        ob.radius = std::clamp(ob.radius, 0.08, 3.0);
        ob.height = std::clamp(ob.height, 0.15, 3.0);
        ob.z_base = estimate_local_ground_mode(ob.x, ob.y, fallback_z);
        parsed.push_back(ob);
      }
    }
    {
      std::lock_guard<std::mutex> lock(state_mtx_);
      obstacles_ = std::move(parsed);
    }
    RCLCPP_INFO(get_logger(), "Updated %zu virtual obstacles", obstacles_.size());
  }

  void append_trajectory_point(const rclcpp::Time & stamp) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header.stamp = stamp;
    ps.header.frame_id = "map";
    ps.pose.position.x = x_;
    ps.pose.position.y = y_;
    ps.pose.position.z = z_ + base_height_m_;
    const auto q = rpy_to_quat(roll_, pitch_, yaw_);
    ps.pose.orientation.x = q.x();
    ps.pose.orientation.y = q.y();
    ps.pose.orientation.z = q.z();
    ps.pose.orientation.w = q.w();
    trajectory_.header.stamp = stamp;
    trajectory_.poses.push_back(ps);
    if (trajectory_.poses.size() > 2000) {
      trajectory_.poses.erase(trajectory_.poses.begin());
    }
    last_traj_x_ = x_;
    last_traj_y_ = y_;
    traj_pub_->publish(trajectory_);
  }

  void step_kinematics() {
    std::lock_guard<std::mutex> lock(state_mtx_);
    const auto t_now = now();
    double dt = (t_now - last_step_time_).seconds();
    last_step_time_ = t_now;
    if (dt <= 0.0 || dt > 0.2) {
      dt = 1.0 / std::max(10.0, rate_hz_);
    }

    double target_v = cmd_v_;
    double target_w = cmd_w_;
    if (stop_latched_ || last_cmd_time_.nanoseconds() == 0 || (t_now - last_cmd_time_).seconds() > cmd_timeout_) {
      target_v = 0.0;
      target_w = 0.0;
    }

    const double av = dt / (tau_linear_ + dt);
    const double aw = dt / (tau_angular_ + dt);
    vx_ += av * (target_v - vx_);
    wz_ += aw * (target_w - wz_);
    if (std::abs(vx_) < 1e-4 && std::abs(target_v) < 1e-4) { vx_ = 0.0; }
    if (std::abs(wz_) < 1e-4 && std::abs(target_w) < 1e-4) { wz_ = 0.0; }

    // Integrate along sloped ground surface
    const double v_horiz = vx_ * std::cos(pitch_);
    x_ += v_horiz * std::cos(yaw_) * dt;
    y_ += v_horiz * std::sin(yaw_) * dt;
    yaw_ = wrap_angle(yaw_ + wz_ * dt);

    double target_z = z_;
    double target_roll = 0.0;
    double target_pitch = 0.0;
    const double at = dt / (terrain_tau_s_ + dt);
    if (fit_terrain_plane(x_, y_, yaw_, z_, target_z, target_roll, target_pitch)) {
      // Continuity guard: keep height changes bounded near current elevation
      const double max_step_dz = std::max(0.008, std::abs(vx_) * dt * std::tan(max_tilt_rad_) + 0.003);
      const double dz = std::clamp(target_z - z_, -max_step_dz, max_step_dz);
      z_ += at * dz;
      roll_ += at * (target_roll - roll_);
      pitch_ += at * (target_pitch - pitch_);
    } else {
      roll_ += at * (0.0 - roll_);
      pitch_ += at * (0.0 - pitch_);
    }

    const Eigen::Quaterniond q = rpy_to_quat(roll_, pitch_, yaw_);
    const Eigen::Matrix3d R = q.toRotationMatrix();
    const Eigen::Vector3d base_link_pos =
      Eigen::Vector3d(x_, y_, z_) + R * Eigen::Vector3d(0.0, 0.0, base_height_m_);

    // Broadcast odom -> base_footprint (3D uneven terrain pose)
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = t_now;
    tf_msg.header.frame_id = "odom";
    tf_msg.child_frame_id = "base_footprint";
    tf_msg.transform.translation.x = x_;
    tf_msg.transform.translation.y = y_;
    tf_msg.transform.translation.z = z_;
    tf_msg.transform.rotation.x = q.x();
    tf_msg.transform.rotation.y = q.y();
    tf_msg.transform.rotation.z = q.z();
    tf_msg.transform.rotation.w = q.w();
    tf_broadcaster_->sendTransform(tf_msg);

    // Publish /odom (odom -> base_link) and /ekf/odom (map -> base_link)
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = t_now;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = base_link_pos.x();
    odom.pose.pose.position.y = base_link_pos.y();
    odom.pose.pose.position.z = base_link_pos.z();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom.twist.twist.linear.x = vx_;
    odom.twist.twist.angular.z = wz_;
    odom_pub_->publish(odom);

    odom.header.frame_id = "map";
    ekf_odom_pub_->publish(odom);

    // Publish /imu/data with true terrain roll/pitch gravity projection
    sensor_msgs::msg::Imu imu;
    imu.header.stamp = t_now;
    imu.header.frame_id = "imu_link";
    const Eigen::Quaterniond q_imu(R * t_base_imu_.linear());
    imu.orientation.x = q_imu.x();
    imu.orientation.y = q_imu.y();
    imu.orientation.z = q_imu.z();
    imu.orientation.w = q_imu.w();
    imu.angular_velocity.z = wz_;
    const Eigen::Vector3d g_imu = q_imu.toRotationMatrix().transpose() * Eigen::Vector3d(0.0, 0.0, kGravity);
    imu.linear_acceleration.x = g_imu.x();
    imu.linear_acceleration.y = g_imu.y();
    imu.linear_acceleration.z = g_imu.z();
    imu_pub_->publish(imu);

    if (std::hypot(x_ - last_traj_x_, y_ - last_traj_y_) >= 0.20) {
      append_trajectory_point(t_now);
    }
  }

  bool in_self_crop(const Eigen::Vector3d & p_base) const {
    return p_base.x() >= self_crop_min_[0] && p_base.x() <= self_crop_max_[0] &&
           p_base.y() >= self_crop_min_[1] && p_base.y() <= self_crop_max_[1] &&
           p_base.z() >= self_crop_min_[2] && p_base.z() <= self_crop_max_[2];
  }

  void publish_sensors() {
    const auto stamp = now();
    double sx, sy, sz, sroll, spitch, syaw;
    std::vector<VirtualObstacle> local_obs;
    {
      std::lock_guard<std::mutex> lock(state_mtx_);
      sx = x_;
      sy = y_;
      sz = z_;
      sroll = roll_;
      spitch = pitch_;
      syaw = yaw_;
      local_obs = obstacles_;
    }

    const Eigen::Quaterniond q = rpy_to_quat(sroll, spitch, syaw);
    const Eigen::Matrix3d R_map_base = q.toRotationMatrix();

    Eigen::Isometry3d t_map_footprint = Eigen::Isometry3d::Identity();
    t_map_footprint.translation() = Eigen::Vector3d(sx, sy, sz);
    t_map_footprint.linear() = R_map_base;

    Eigen::Isometry3d t_footprint_base = Eigen::Isometry3d::Identity();
    t_footprint_base.translation() = Eigen::Vector3d(0.0, 0.0, base_height_m_);

    const Eigen::Isometry3d t_map_base = t_map_footprint * t_footprint_base;
    const Eigen::Isometry3d t_base_map = t_map_base.inverse();

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = stamp;
    pose_msg.header.frame_id = "map";
    pose_msg.pose.position.x = t_map_base.translation().x();
    pose_msg.pose.position.y = t_map_base.translation().y();
    pose_msg.pose.position.z = t_map_base.translation().z();
    pose_msg.pose.orientation.x = q.x();
    pose_msg.pose.orientation.y = q.y();
    pose_msg.pose.orientation.z = q.z();
    pose_msg.pose.orientation.w = q.w();
    pose_pub_->publish(pose_msg);

    if (!publish_virtual_sensors_) {
      return;
    }

    const Eigen::Affine3f f_base_map = t_base_map.cast<float>();
    const Eigen::Affine3f f_lidar_map = (t_map_base * t_base_lidar16_).inverse().cast<float>();
    const Eigen::Affine3f f_left_map = (t_map_base * t_base_left_).inverse().cast<float>();
    const Eigen::Affine3f f_right_map = (t_map_base * t_base_right_).inverse().cast<float>();

    const float c16_min2 = static_cast<float>(c16_min_range_ * c16_min_range_);
    const float c16_max2 = static_cast<float>(c16_max_range_ * c16_max_range_);
    const float n10_query2 = static_cast<float>((n10_max_range_ + 1.0) * (n10_max_range_ + 1.0));
    const float n10_min_f = static_cast<float>(n10_min_range_);
    const float n10_max_f = static_cast<float>(n10_max_range_);
    const float n10_hz_f = static_cast<float>(n10_slice_half_z_);
    const float sx_f = static_cast<float>(sx);
    const float sy_f = static_cast<float>(sy);
    constexpr float kRadToDeg = static_cast<float>(180.0 / kPi);
    constexpr float kPiF = static_cast<float>(kPi);
    constexpr float kInvTwoPiCols = static_cast<float>(kC16Cols / kTwoPi);
    constexpr float kInvTwoPiBeams = static_cast<float>(kN10Beams / kTwoPi);

    std::vector<float> zbuf_dist(kC16Rings * kC16Cols, std::numeric_limits<float>::infinity());
    std::vector<Eigen::Vector3f> zbuf_pts(kC16Rings * kC16Cols);
    std::vector<float> left_ranges(kN10Beams, std::numeric_limits<float>::infinity());
    std::vector<float> right_ranges(kN10Beams, std::numeric_limits<float>::infinity());

    auto project_point = [&](const Eigen::Vector3f & p_map) {
      const float dx_m = p_map.x() - sx_f;
      const float dy_m = p_map.y() - sy_f;
      const float dxy2 = dx_m * dx_m + dy_m * dy_m;
      if (dxy2 > c16_max2 + 4.0F) {
        return;
      }

      const Eigen::Vector3f p_l = f_lidar_map * p_map;
      const float dist2 = p_l.squaredNorm();
      if (dist2 >= c16_min2 && dist2 <= c16_max2) {
        const float dist = std::sqrt(dist2);
        const float xy = std::hypot(p_l.x(), p_l.y());
        const float elev_deg = std::atan2(p_l.z(), xy) * kRadToDeg;
        const int ring = static_cast<int>(std::lround((elev_deg + 15.0F) * 0.5F));
        if (ring >= 0 && ring < kC16Rings && std::abs(elev_deg - (-15.0F + 2.0F * ring)) <= 1.25F) {
          const float az = std::atan2(p_l.y(), p_l.x());
          int col = static_cast<int>(std::floor((az + kPiF) * kInvTwoPiCols));
          if (col >= kC16Cols || col < 0) { col = 0; }
          const int slot = ring * kC16Cols + col;
          if (dist < zbuf_dist[slot]) {
            zbuf_dist[slot] = dist;
            zbuf_pts[slot] = p_l;
          }
        }
      }

      if (dxy2 <= n10_query2) {
        const Eigen::Vector3f p_base = f_base_map * p_map;
        if (p_base.x() >= self_crop_min_[0] && p_base.x() <= self_crop_max_[0] &&
            p_base.y() >= self_crop_min_[1] && p_base.y() <= self_crop_max_[1] &&
            p_base.z() >= self_crop_min_[2] && p_base.z() <= self_crop_max_[2])
        {
          return;
        }
        auto update_n10 = [&](const Eigen::Affine3f & f_s_map, std::vector<float> & ranges) {
          const Eigen::Vector3f p_s = f_s_map * p_map;
          if (std::abs(p_s.z()) > n10_hz_f) {
            return;
          }
          const float r = std::hypot(p_s.x(), p_s.y());
          if (r < n10_min_f || r > n10_max_f) {
            return;
          }
          const float ang = std::atan2(p_s.y(), p_s.x());
          int bin = static_cast<int>(std::floor((ang + kPiF) * kInvTwoPiBeams));
          if (bin >= kN10Beams || bin < 0) { bin = 0; }
          if (r < ranges[bin]) {
            ranges[bin] = r;
          }
        };
        update_n10(f_left_map, left_ranges);
        update_n10(f_right_map, right_ranges);
      }
    };

    const double query_r = c16_max_range_ + 1.0;
    const int32_t gx_min = static_cast<int32_t>(std::floor((sx - query_r) / kSpatialCellM));
    const int32_t gx_max = static_cast<int32_t>(std::floor((sx + query_r) / kSpatialCellM));
    const int32_t gy_min = static_cast<int32_t>(std::floor((sy - query_r) / kSpatialCellM));
    const int32_t gy_max = static_cast<int32_t>(std::floor((sy + query_r) / kSpatialCellM));

    for (int32_t gx = gx_min; gx <= gx_max; ++gx) {
      for (int32_t gy = gy_min; gy <= gy_max; ++gy) {
        auto it = spatial_grid_.find(pack_cell(gx, gy));
        if (it == spatial_grid_.end()) {
          continue;
        }
        for (uint32_t idx : it->second) {
          project_point(map_points_[idx]);
        }
      }
    }

    for (const auto & ob : local_obs) {
      constexpr int kThetaSteps = 36;
      const int z_steps = std::max(3, static_cast<int>(std::ceil(ob.height / 0.08)));
      for (int it = 0; it < kThetaSteps; ++it) {
        const double th = kTwoPi * it / kThetaSteps;
        const float ox = static_cast<float>(ob.x + ob.radius * std::cos(th));
        const float oy = static_cast<float>(ob.y + ob.radius * std::sin(th));
        for (int iz = 0; iz <= z_steps; ++iz) {
          const float oz = static_cast<float>(ob.z_base + (ob.height * iz) / z_steps);
          project_point(Eigen::Vector3f(ox, oy, oz));
        }
      }
    }

    // Publish virtual C16 PointCloud2
    pcl::PointCloud<pcl::PointXYZ> c16_cloud;
    c16_cloud.reserve(4096);
    for (size_t i = 0; i < zbuf_dist.size(); ++i) {
      if (std::isfinite(zbuf_dist[i])) {
        const auto & p = zbuf_pts[i];
        c16_cloud.emplace_back(p.x(), p.y(), p.z());
      }
    }
    sensor_msgs::msg::PointCloud2 c16_msg;
    pcl::toROSMsg(c16_cloud, c16_msg);
    c16_msg.header.stamp = stamp;
    c16_msg.header.frame_id = "lidar_16_link";
    c16_pub_->publish(c16_msg);

    // Publish virtual N10 LaserScans
    auto publish_scan = [&](const std::string & frame_id,
                            const std::vector<float> & ranges,
                            const rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr & pub) {
      sensor_msgs::msg::LaserScan scan;
      scan.header.stamp = stamp;
      scan.header.frame_id = frame_id;
      scan.angle_min = -static_cast<float>(kPi);
      scan.angle_max = static_cast<float>(kPi - kTwoPi / kN10Beams);
      scan.angle_increment = static_cast<float>(kTwoPi / kN10Beams);
      scan.scan_time = static_cast<float>(1.0 / std::max(1.0, sensor_rate_hz_));
      scan.time_increment = scan.scan_time / kN10Beams;
      scan.range_min = static_cast<float>(n10_min_range_);
      scan.range_max = static_cast<float>(n10_max_range_);
      scan.ranges = ranges;
      pub->publish(scan);
    };
    publish_scan("scan_left_link", left_ranges, scan_left_pub_);
    publish_scan("scan_right_link", right_ranges, scan_right_pub_);
  }

  static constexpr double kSpatialCellM = 2.0;

  std::string map_pcd_;
  double x_{0.0}, y_{0.0}, z_{0.0};
  double roll_{0.0}, pitch_{0.0}, yaw_{0.0};
  double vx_{0.0}, wz_{0.0};
  double cmd_v_{0.0}, cmd_w_{0.0};
  bool stop_latched_{false};
  double base_height_m_{0.13};

  double rate_hz_{50.0};
  double sensor_rate_hz_{10.0};
  double cmd_timeout_{0.5};
  double tau_linear_{0.12};
  double tau_angular_{0.10};
  double max_linear_vel_{1.2};
  double max_angular_vel_{1.2};

  double terrain_radius_m_{0.90};
  double terrain_band_down_m_{0.40};
  double terrain_band_up_m_{0.35};
  double terrain_tau_s_{0.08};
  double max_tilt_rad_{0.42};

  double c16_min_range_{0.50};
  double c16_max_range_{30.0};
  double n10_min_range_{0.25};
  double n10_max_range_{12.0};
  double n10_slice_half_z_{0.14};
  bool publish_virtual_sensors_{true};
  bool publish_ndt_map_{true};

  Eigen::Isometry3d t_base_lidar16_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d t_base_left_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d t_base_right_{Eigen::Isometry3d::Identity()};
  Eigen::Isometry3d t_base_imu_{Eigen::Isometry3d::Identity()};
  std::array<double, 3> self_crop_min_{-0.45, -0.42, -0.18};
  std::array<double, 3> self_crop_max_{0.92, 0.42, 1.55};

  std::vector<Eigen::Vector3f> map_points_;
  std::unordered_map<int64_t, std::vector<uint32_t>> spatial_grid_;
  std::vector<VirtualObstacle> obstacles_;

  nav_msgs::msg::Path trajectory_;
  double last_traj_x_{0.0};
  double last_traj_y_{0.0};

  rclcpp::Time last_step_time_;
  rclcpp::Time last_cmd_time_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;

  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr ekf_odom_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr traj_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr health_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stop_latched_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr c16_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_left_pub_;
  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_right_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr ndt_map_pub_;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr obstacles_sub_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr stop_srv_;

  std::mutex state_mtx_;
  rclcpp::CallbackGroup::SharedPtr sim_group_;
  rclcpp::CallbackGroup::SharedPtr sensor_group_;
  rclcpp::TimerBase::SharedPtr sim_timer_;
  rclcpp::TimerBase::SharedPtr sensor_timer_;
  rclcpp::TimerBase::SharedPtr health_timer_;
};

}  // namespace

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<KinematicSimNode>();
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 2);
  exec.add_node(node);
  exec.spin();
  rclcpp::shutdown();
  return 0;
}
