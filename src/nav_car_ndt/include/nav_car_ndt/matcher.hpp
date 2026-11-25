#pragma once

#include "nav_car_ndt/core_ndt.hpp"
#include <pclomp/ndt_omp.h>
#include <cmath>

namespace nav_car_ndt {

class Matcher {
public:
  using Cloud = CoreNdt::Cloud;
  void setMapping(bool mapping) { mapping_ = mapping; }
  void setTransformationEpsilon(double value) { epsilon_ = value; legacy_.setTransformationEpsilon(value); }
  void setStepSize(double value) { step_ = value; legacy_.setStepSize(value); }
  void setResolution(float value) { resolution_ = value; legacy_.setResolution(value); }
  void setMaximumIterations(int value) { max_iterations_ = value; legacy_.setMaximumIterations(value); }
  void setNeighborhoodSearchMethod(pclomp::NeighborSearchMethod value) { legacy_.setNeighborhoodSearchMethod(value); }
  void setNumThreads(int value) {
    legacy_.setNumThreads(value);
    if (!mapping_) { core_.configure(epsilon_, step_, resolution_, max_iterations_, value); }
  }
  void setInputTarget(const Cloud::ConstPtr & target) {
    if (mapping_) { legacy_.setInputTarget(target); } else { core_.set_target(target); }
  }
  void setInputSource(const Cloud::ConstPtr & source) { source_ = source; }
  void align(Cloud & output, const Eigen::Matrix4f & guess) {
    if (mapping_) {
      legacy_.setInputSource(source_);
      legacy_.align(output, guess);
    } else {
      core_.align(output, guess, source_);
    }
  }
  bool resultUsable() const {
    if (mapping_) { return legacy_.hasConverged(); }
    const auto & result = core_.result();
    return result.transform.allFinite() && result.iterations > 0 && result.iterations < max_iterations_;
  }
  Eigen::Matrix4f getFinalTransformation() {
    return mapping_ ? legacy_.getFinalTransformation() : core_.result().transform;
  }
  double getTransformationProbability() const {
    return mapping_ ? legacy_.getTransformationProbability() : core_.result().probability;
  }
  double getNearestVoxelTransformationLikelihood() const {
    return mapping_ ? 0.0 : core_.result().likelihood;
  }
  int getFinalNumIteration() const {
    return mapping_ ? legacy_.getFinalNumIteration() : core_.result().iterations;
  }
  std::vector<CoreNdt::Result> initialize(const Cloud::ConstPtr & source,
    const std::array<double, 6> & mean, const std::array<double, 36> & covariance,
    int particles, int startup_trials, const CoreNdt::Progress & progress) {
    return core_.initialize(source, mean, covariance, particles, startup_trials, progress);
  }

private:
  bool mapping_{true};
  double epsilon_{0.01};
  double step_{0.1};
  float resolution_{2.0F};
  int max_iterations_{30};
  Cloud::ConstPtr source_;
  pclomp::NormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> legacy_;
  CoreNdt core_;
};

}
