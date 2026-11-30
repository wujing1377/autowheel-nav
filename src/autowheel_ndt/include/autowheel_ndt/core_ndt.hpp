#pragma once

#include <array>
#include <functional>
#include <memory>
#include <vector>
#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace autowheel_ndt {

class CoreNdt {
public:
  using Cloud = pcl::PointCloud<pcl::PointXYZ>;
  struct Result {
    Eigen::Matrix4f transform{Eigen::Matrix4f::Identity()};
    double probability{0.0};
    double likelihood{0.0};
    int iterations{0};
  };

  using Progress = std::function<bool(const Result &, size_t)>;

  CoreNdt();
  ~CoreNdt();
  void configure(double epsilon, double step, double resolution, int iterations, int threads);
  void set_target(const Cloud::ConstPtr & target);
  Result align(Cloud & output, const Eigen::Matrix4f & guess, const Cloud::ConstPtr & source);
  std::vector<Result> initialize(const Cloud::ConstPtr & source,
    const std::array<double, 6> & mean, const std::array<double, 36> & covariance,
    int particles, int startup_trials, const Progress & progress);
  const Result & result() const;

private:
  class Impl;
  std::unique_ptr<Impl> impl_;
};

}
