#pragma once

#include <algorithm>
#include <cmath>
#include <deque>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>

namespace autowheel_ndt {

class PredictionBuffer {
public:
  void push(const nav_msgs::msg::Odometry & msg) {
    if (msg.header.frame_id != "map") { return; }
    const auto & q = msg.pose.pose.orientation;
    const double z = std::isfinite(msg.pose.pose.position.z) ? msg.pose.pose.position.z : 0.0;
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    quat_to_rpy(q.x, q.y, q.z, q.w, roll, pitch, yaw);
    Sample sample{msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
      msg.pose.pose.position.x, msg.pose.pose.position.y, z,
      roll, pitch, yaw,
      msg.twist.twist.linear.x, msg.twist.twist.angular.z};
    if (!std::isfinite(sample.x) || !std::isfinite(sample.y) || !std::isfinite(sample.z) ||
        !std::isfinite(sample.roll) || !std::isfinite(sample.pitch) || !std::isfinite(sample.yaw) ||
        !std::isfinite(sample.vx) || !std::isfinite(sample.wz)) { return; }
    std::lock_guard<std::mutex> lock(mutex_);
    if (sample.stamp < minimum_stamp_) { return; }
    if (!samples_.empty() && sample.stamp <= samples_.back().stamp) { return; }
    samples_.push_back(sample);
    while (samples_.size() > 150) { samples_.pop_front(); }
  }

  void clear(double stamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    samples_.clear();
    minimum_stamp_ = stamp;
  }

  bool lookup(
    double stamp, double & x, double & y, double & z,
    double & roll, double & pitch, double & yaw)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (samples_.empty() || stamp < samples_.front().stamp) { return false; }
    for (size_t i = 1; i < samples_.size(); ++i) {
      const auto & before = samples_[i - 1];
      const auto & after = samples_[i];
      if (after.stamp < stamp) { continue; }
      if (after.stamp - before.stamp > 0.2) { return false; }
      const double ratio = (stamp - before.stamp) / (after.stamp - before.stamp);
      x = before.x + ratio * (after.x - before.x);
      y = before.y + ratio * (after.y - before.y);
      z = before.z + ratio * (after.z - before.z);
      roll = wrap(before.roll + ratio * wrap(after.roll - before.roll));
      pitch = wrap(before.pitch + ratio * wrap(after.pitch - before.pitch));
      yaw = wrap(before.yaw + ratio * wrap(after.yaw - before.yaw));
      return true;
    }
    const auto & latest = samples_.back();
    const double dt = stamp - latest.stamp;
    if (dt < 0.0 || dt > 0.2) { return false; }
    const double turn = latest.wz * dt;
    const double half = turn / 2.0;
    const double distance = latest.vx * dt * (std::abs(half) < 1e-6 ? 1.0 : std::sin(half) / half);
    x = latest.x + distance * std::cos(latest.yaw + half);
    y = latest.y + distance * std::sin(latest.yaw + half);
    // Autoware slope height kinematics: REP-103 pitch < 0 is nose up -> sin(-pitch) > 0
    z = latest.z + distance * std::sin(-latest.pitch);
    roll = latest.roll;
    pitch = latest.pitch;
    yaw = wrap(latest.yaw + turn);
    return true;
  }

private:
  struct Sample { double stamp, x, y, z, roll, pitch, yaw, vx, wz; };
  static double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }
  static void quat_to_rpy(double qx, double qy, double qz, double qw,
    double & roll, double & pitch, double & yaw)
  {
    const double sinr_cosp = 2.0 * (qw * qx + qy * qz);
    const double cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy);
    roll = std::atan2(sinr_cosp, cosr_cosp);
    const double sinp = std::clamp(2.0 * (qw * qy - qz * qx), -1.0, 1.0);
    pitch = std::asin(sinp);
    const double siny_cosp = 2.0 * (qw * qz + qx * qy);
    const double cosy_cosp = 1.0 - 2.0 * (qy * qy + qz * qz);
    yaw = std::atan2(siny_cosp, cosy_cosp);
  }
  std::mutex mutex_;
  std::deque<Sample> samples_;
  double minimum_stamp_{0.0};
};

}
