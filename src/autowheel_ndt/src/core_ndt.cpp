#include "autowheel_ndt/core_ndt.hpp"

#include <autoware/ndt_scan_matcher/ndt_omp/multigrid_ndt_omp.h>
#include <autoware/localization_util/tree_structured_parzen_estimator.hpp>
#include <Eigen/Geometry>
#include <cmath>
#include <stdexcept>

namespace autowheel_ndt {

class CoreNdt::Impl {
public:
  pclomp::MultiGridNormalDistributionsTransform<pcl::PointXYZ, pcl::PointXYZ> ndt;
  Result result;
};

CoreNdt::CoreNdt() : impl_(std::make_unique<Impl>()) {}
CoreNdt::~CoreNdt() = default;

void CoreNdt::configure(double epsilon, double step, double resolution, int iterations, int threads) {
  if (epsilon <= 0.0 || step <= 0.0 || resolution <= 0.0 || iterations <= 0 || threads <= 0) {
    throw std::invalid_argument("invalid Core NDT parameters");
  }
  pclomp::NdtParams params;
  params.trans_epsilon = epsilon;
  params.step_size = step;
  params.resolution = static_cast<float>(resolution);
  params.max_iterations = iterations;
  params.search_method = pclomp::DIRECT7;
  params.num_threads = threads;
  params.regularization_scale_factor = 0.0F;
  params.use_line_search = false;
  impl_->ndt.setParams(params);
}

void CoreNdt::set_target(const Cloud::ConstPtr & target) {
  impl_->ndt.setInputTarget(target);
}

CoreNdt::Result CoreNdt::align(
  Cloud & output, const Eigen::Matrix4f & guess, const Cloud::ConstPtr & source)
{
  impl_->ndt.align(output, guess, source);
  const auto result = impl_->ndt.getResult();
  impl_->result = {result.pose, result.transform_probability,
    result.nearest_voxel_transformation_likelihood, result.iteration_num};
  return impl_->result;
}

const CoreNdt::Result & CoreNdt::result() const { return impl_->result; }

std::vector<CoreNdt::Result> CoreNdt::initialize(
  const Cloud::ConstPtr & source, const std::array<double, 6> & mean,
  const std::array<double, 36> & covariance, int particles, int startup_trials, const Progress & progress)
{
  if (particles <= 0 || startup_trials <= 0 || startup_trials > particles) {
    throw std::invalid_argument("invalid Core NDT particle configuration");
  }
  std::vector<double> sample_mean(mean.begin(), mean.begin() + 5);
  std::vector<double> sample_stddev;
  for (size_t i = 0; i < 5; ++i) {
    sample_stddev.push_back(std::sqrt(std::max(1e-12, covariance[i * 7])));
  }
  using Tpe = autoware::localization_util::TreeStructuredParzenEstimator;
  Tpe tpe(Tpe::MAXIMIZE, startup_trials, sample_mean, sample_stddev);
  std::vector<Result> results;
  results.reserve(particles);
  Cloud output;
  for (int i = 0; i < particles; ++i) {
    const auto input = tpe.get_next_input();
    Eigen::Matrix4f guess = Eigen::Matrix4f::Identity();
    guess.block<3, 3>(0, 0) = (Eigen::AngleAxisf(input[5], Eigen::Vector3f::UnitZ()) *
      Eigen::AngleAxisf(input[4], Eigen::Vector3f::UnitY()) *
      Eigen::AngleAxisf(input[3], Eigen::Vector3f::UnitX())).toRotationMatrix();
    guess.block<3, 1>(0, 3) = Eigen::Vector3f(input[0], input[1], input[2]);
    const auto matched = align(output, guess, source);
    results.push_back(matched);
    if (!progress(matched, results.size())) {
      break;
    }
    if (matched.transform.allFinite() && std::isfinite(matched.probability)) {
      const auto & rotation = matched.transform;
      const double roll = std::atan2(rotation(2, 1), rotation(2, 2));
      const double pitch = std::atan2(-rotation(2, 0), std::hypot(rotation(2, 1), rotation(2, 2)));
      const double yaw = std::atan2(rotation(1, 0), rotation(0, 0));
      Tpe::Input trial{rotation(0, 3), rotation(1, 3), rotation(2, 3), roll, pitch, yaw};
      tpe.add_trial({trial, matched.probability});
    } else {
      tpe.add_trial({input, -1e9});
    }
  }
  return results;
}

}
