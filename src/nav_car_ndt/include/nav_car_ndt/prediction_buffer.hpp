#pragma once

#include <cmath>
#include <deque>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>

namespace nav_car_ndt {

class PredictionBuffer {
public:
  void push(const nav_msgs::msg::Odometry & msg) {
    if (msg.header.frame_id != "map") { return; }
    const auto & q = msg.pose.pose.orientation;
    const double z = std::isfinite(msg.pose.pose.position.z) ? msg.pose.pose.position.z : 0.0;
    Sample sample{msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
      msg.pose.pose.position.x, msg.pose.pose.position.y, z,
      std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)),
      msg.twist.twist.linear.x, msg.twist.twist.angular.z};
    if (!std::isfinite(sample.x) || !std::isfinite(sample.y) || !std::isfinite(sample.yaw) ||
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

  bool lookup(double stamp, double & x, double & y, double & z, double & yaw) {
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
      yaw = before.yaw + ratio * wrap(after.yaw - before.yaw);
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
    z = latest.z;
    yaw = wrap(latest.yaw + turn);
    return true;
  }

private:
  struct Sample { double stamp, x, y, z, yaw, vx, wz; };
  static double wrap(double angle) { return std::atan2(std::sin(angle), std::cos(angle)); }
  std::mutex mutex_;
  std::deque<Sample> samples_;
  double minimum_stamp_{0.0};
};

}
