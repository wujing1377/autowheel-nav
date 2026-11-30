// Adapted from Autoware Core 1.10.1 (autoware_ground_filter) — Apache-2.0 License.
// Concentric Zone Model (CZM) elevation-grid radial ground segmentation for PCL PointXYZ clouds.
#pragma once

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <vector>

namespace autowheel_perception
{

namespace detail
{

inline float pseudo_atan2(const float y, const float x)
{
  constexpr float kPi = 3.14159265358979323846f;
  constexpr float kPi2 = 1.57079632679489661923f;
  constexpr float kPi4 = 0.78539816339744830962f;
  constexpr float k2Pi = 6.28318530717958647692f;
  constexpr float k3Pi2 = 4.71238898038468985769f;

  if (y == 0.0f) {
    return x >= 0.0f ? 0.0f : kPi;
  }
  if (x == 0.0f) {
    return y >= 0.0f ? kPi2 : k3Pi2;
  }
  const float x_abs = std::abs(x);
  const float y_abs = std::abs(y);
  if (x_abs > y_abs) {
    const float angle = (y_abs / x_abs) * kPi4;
    if (y >= 0.0f) {
      return x >= 0.0f ? angle : (kPi - angle);
    }
    return x >= 0.0f ? (k2Pi - angle) : (kPi + angle);
  }
  const float angle = (x_abs / y_abs) * kPi4;
  if (y >= 0.0f) {
    return x >= 0.0f ? (kPi2 - angle) : (kPi2 + angle);
  }
  return x >= 0.0f ? (k3Pi2 + angle) : (k3Pi2 - angle);
}

inline float pseudo_tan(const float theta)
{
  constexpr float kPi = 3.14159265358979323846f;
  constexpr float kPi2 = 1.57079632679489661923f;
  constexpr float kPi4 = 0.78539816339744830962f;
  float t = theta;
  while (t > kPi2) { t -= kPi; }
  while (t < -kPi2) { t += kPi; }
  if (t == 0.0f) { return 0.0f; }
  if (std::abs(t) <= 1.0f) { return t / kPi4; }
  return std::copysign(kPi4 / (kPi2 - std::abs(t)), t);
}

inline float deg2rad(const float deg)
{
  return deg * (3.14159265358979323846f / 180.0f);
}

}  // namespace detail

struct GroundFilterParam
{
  bool elevation_grid_mode{true};
  float global_slope_max_angle_deg{10.0f};
  float local_slope_max_angle_deg{12.0f};
  float radial_divider_angle_deg{1.5f};
  float non_ground_height_threshold{0.09f};
  float split_height_distance{0.09f};
  float split_points_distance_tolerance{0.20f};
  float detection_range_z_max{1.80f};
  float grid_size_m{0.30f};
  float grid_mode_switch_radius{15.0f};
  int ground_grid_buffer_size{4};
  bool use_recheck_ground_cluster{true};
  bool use_lowest_point{true};
  float wheel_base_m{0.50f};
  float vehicle_height_m{1.35f};
  float center_pcl_shift{0.0f};
  float base_height_m{0.13f};  // base_link z above ground (base_footprint)
};

class AutowareGroundFilter
{
public:
  explicit AutowareGroundFilter(const GroundFilterParam & param)
  : param_(param)
  {
    radial_divider_angle_rad_ = detail::deg2rad(std::max(0.25f, param_.radial_divider_angle_deg));
    global_slope_max_ratio_ = std::tan(detail::deg2rad(param_.global_slope_max_angle_deg));
    local_slope_max_ratio_ = std::tan(detail::deg2rad(param_.local_slope_max_angle_deg));
    virtual_lidar_x_ = param_.wheel_base_m * 0.5f + param_.center_pcl_shift;
    virtual_lidar_y_ = 0.0f;
    virtual_lidar_z_ = std::max(0.3f, param_.vehicle_height_m);
    init_grid();
  }

  // Segment cloud (in base_link frame) into obstacle_indices and ground_indices.
  void segment(
    const pcl::PointCloud<pcl::PointXYZ> & cloud,
    std::vector<size_t> & obstacle_indices,
    std::vector<size_t> & ground_indices)
  {
    obstacle_indices.clear();
    ground_indices.clear();
    if (cloud.empty()) {
      return;
    }
    obstacle_indices.reserve(cloud.size() / 2);
    ground_indices.reserve(cloud.size() / 2);

    reset_cells();
    for (size_t i = 0; i < cloud.size(); ++i) {
      const auto & p = cloud.points[i];
      const float x_fixed = p.x - virtual_lidar_x_;
      const float y_fixed = p.y - virtual_lidar_y_;
      const float radius = std::sqrt(x_fixed * x_fixed + y_fixed * y_fixed);
      const float azimuth = detail::pseudo_atan2(y_fixed, x_fixed);
      const int gidx = get_grid_idx(radius, azimuth);
      if (gidx < 0) {
        continue;
      }
      // Shift from base_link z into ground-origin height (z = 0 on flat ground)
      const float height = p.z + param_.base_height_m;
      cells_[static_cast<size_t>(gidx)].points.push_back(CellPoint{i, radius, height});
    }

    set_grid_connections();
    initialize_ground(obstacle_indices, ground_indices);
    classify(obstacle_indices, ground_indices);
  }

private:
  struct CellPoint
  {
    size_t index;
    float distance;
    float height;
  };

  struct PointsCentroid
  {
    float radius_avg{0.0f};
    float height_avg{0.0f};
    float height_max{-10.0f};
    float height_min{10.0f};
    std::vector<size_t> indices;
    std::vector<float> heights;
    std::vector<float> radii;
    std::vector<uint8_t> is_ground;

    void add_point(float r, float h, size_t idx)
    {
      indices.push_back(idx);
      heights.push_back(h);
      radii.push_back(r);
      is_ground.push_back(1);
    }

    int ground_count() const
    {
      int c = 0;
      for (uint8_t g : is_ground) { c += g; }
      return c;
    }

    float min_height_only() const
    {
      float m = 10.0f;
      for (size_t i = 0; i < is_ground.size(); ++i) {
        if (is_ground[i]) { m = std::min(m, heights[i]); }
      }
      return m;
    }

    void process_average()
    {
      const int cnt = ground_count();
      if (cnt == 0) { return; }
      float r_sum = 0.0f;
      float h_sum = 0.0f;
      height_max = -10.0f;
      height_min = 10.0f;
      for (size_t i = 0; i < is_ground.size(); ++i) {
        if (!is_ground[i]) { continue; }
        r_sum += radii[i];
        h_sum += heights[i];
        height_max = std::max(height_max, heights[i]);
        height_min = std::min(height_min, heights[i]);
      }
      radius_avg = r_sum / static_cast<float>(cnt);
      height_avg = h_sum / static_cast<float>(cnt);
    }
  };

  struct Cell
  {
    std::vector<CellPoint> points;
    int grid_idx{-1};
    int radial_idx{0};
    int azimuth_idx{0};
    int next_grid_idx{-1};
    int prev_grid_idx{-1};
    int scan_grid_root_idx{-1};
    float center_radius{0.0f};
    float center_azimuth{0.0f};
    float radial_size{0.0f};
    float azimuth_size{0.0f};
    float avg_height{0.0f};
    float max_height{0.0f};
    float min_height{0.0f};
    float avg_radius{0.0f};
    float gradient{0.0f};
    float intercept{0.0f};
    bool is_processed{false};
    bool is_ground_initialized{false};
    bool has_ground{false};
  };

  void init_grid()
  {
    constexpr float kPi2 = 1.57079632679489661923f;
    constexpr float k2Pi = 6.28318530717958647692f;
    grid_dist_size_ = std::max(0.10f, param_.grid_size_m);
    grid_azimuth_size_ = radial_divider_angle_rad_;
    grid_linearity_switch_num_ = std::max(1, static_cast<int>(param_.grid_mode_switch_radius / grid_dist_size_));
    grid_linearity_switch_radius_ = static_cast<float>(grid_linearity_switch_num_) * grid_dist_size_;
    grid_dist_size_inv_ = 1.0f / grid_dist_size_;

    grid_radial_boundaries_.clear();
    for (int i = 0; i < grid_linearity_switch_num_; ++i) {
      grid_radial_boundaries_.push_back(static_cast<float>(i) * grid_dist_size_);
    }
    grid_linearity_switch_angle_ = detail::pseudo_atan2(grid_linearity_switch_radius_, virtual_lidar_z_);
    float angle = grid_linearity_switch_angle_;
    const float grid_angle_interval = std::max(
      1e-4f, detail::pseudo_atan2(grid_linearity_switch_radius_ + grid_dist_size_, virtual_lidar_z_) - angle);
    grid_size_rad_inv_ = 1.0f / grid_angle_interval;
    while (angle < kPi2) {
      const float dist = detail::pseudo_tan(angle) * virtual_lidar_z_;
      grid_radial_boundaries_.push_back(dist);
      if (dist > grid_radial_limit_) { break; }
      angle += grid_angle_interval;
    }

    const size_t radial_grid_num = grid_radial_boundaries_.size();
    azimuth_grids_per_radial_.resize(radial_grid_num);
    azimuth_interval_per_radial_.resize(radial_grid_num);
    azimuth_grids_per_radial_[0] = 1;
    azimuth_interval_per_radial_[0] = k2Pi;

    const int max_az = std::max(1, static_cast<int>(k2Pi / grid_azimuth_size_));
    int divider = 1;
    for (size_t i = radial_grid_num - 1; i > 0; --i) {
      const float radius = std::max(0.05f, grid_radial_boundaries_[i]);
      const int divider_next = static_cast<int>(std::ceil(grid_linearity_switch_radius_ / radius));
      if (divider_next > 0 && divider_next % divider == 0 && max_az % divider_next == 0) {
        divider = divider_next;
      }
      const int az_num = std::max(std::min(max_az / divider, max_az), 1);
      azimuth_grids_per_radial_[i] = az_num;
      azimuth_interval_per_radial_[i] = k2Pi / static_cast<float>(az_num);
    }

    radial_idx_offsets_.resize(radial_grid_num);
    radial_idx_offsets_[0] = 0;
    for (size_t i = 1; i < radial_grid_num; ++i) {
      radial_idx_offsets_[i] = radial_idx_offsets_[i - 1] + azimuth_grids_per_radial_[i - 1];
    }

    cells_.clear();
    cells_.resize(static_cast<size_t>(radial_idx_offsets_.back() + azimuth_grids_per_radial_.back()));
    const int last_radial = static_cast<int>(radial_grid_num) - 1;
    for (size_t idx = 0; idx < cells_.size(); ++idx) {
      Cell & cell = cells_[idx];
      int r_idx = 0;
      int a_idx = 0;
      for (size_t i = 0; i < radial_idx_offsets_.size(); ++i) {
        if (static_cast<int>(idx) < radial_idx_offsets_[i]) {
          r_idx = static_cast<int>(i) - 1;
          a_idx = static_cast<int>(idx) - radial_idx_offsets_[i - 1];
          break;
        }
        if (i + 1 == radial_idx_offsets_.size()) {
          r_idx = static_cast<int>(i);
          a_idx = static_cast<int>(idx) - radial_idx_offsets_[i];
        }
      }
      cell.grid_idx = static_cast<int>(idx);
      cell.radial_idx = r_idx;
      cell.azimuth_idx = a_idx;
      cell.radial_size = r_idx < last_radial ?
        (grid_radial_boundaries_[r_idx + 1] - grid_radial_boundaries_[r_idx]) :
        (grid_radial_limit_ - grid_radial_boundaries_[r_idx]);
      cell.azimuth_size = azimuth_interval_per_radial_[r_idx];
      cell.center_radius = grid_radial_boundaries_[r_idx] + cell.radial_size * 0.5f;
      cell.center_azimuth = (static_cast<float>(a_idx) + 0.5f) * cell.azimuth_size;
      if (r_idx < last_radial) {
        const int next_az = get_azimuth_idx(r_idx + 1, cell.center_azimuth);
        cell.next_grid_idx = radial_idx_offsets_[r_idx + 1] + next_az;
      }
      if (r_idx > 0) {
        const int prev_az = get_azimuth_idx(r_idx - 1, cell.center_azimuth);
        cell.prev_grid_idx = radial_idx_offsets_[r_idx - 1] + prev_az;
      }
      cell.scan_grid_root_idx = -1;
    }
  }

  int get_azimuth_idx(int r_idx, float azimuth) const
  {
    const int n = azimuth_grids_per_radial_[r_idx];
    int idx = static_cast<int>(std::floor(azimuth / azimuth_interval_per_radial_[r_idx]));
    if (idx >= n) { idx = 0; }
    if (idx < 0) { idx = 0; }
    return idx;
  }

  int get_radial_idx(float radius) const
  {
    if (radius < 0.0f || radius > grid_radial_limit_) { return -1; }
    int r_idx = -1;
    if (radius < grid_linearity_switch_radius_) {
      r_idx = static_cast<int>(radius * grid_dist_size_inv_);
    } else {
      const float angle = detail::pseudo_atan2(radius, virtual_lidar_z_);
      r_idx = grid_linearity_switch_num_ +
        static_cast<int>((angle - grid_linearity_switch_angle_) * grid_size_rad_inv_);
    }
    if (r_idx < 0 || r_idx >= static_cast<int>(grid_radial_boundaries_.size())) { return -1; }
    return r_idx;
  }

  int get_grid_idx(float radius, float azimuth) const
  {
    const int r_idx = get_radial_idx(radius);
    if (r_idx < 0) { return -1; }
    const int a_idx = get_azimuth_idx(r_idx, azimuth);
    return radial_idx_offsets_[r_idx] + a_idx;
  }

  void reset_cells()
  {
    for (auto & cell : cells_) {
      cell.points.clear();
      cell.is_processed = false;
      cell.is_ground_initialized = false;
      cell.has_ground = false;
    }
  }

  void set_grid_connections()
  {
    for (auto & cell : cells_) {
      cell.scan_grid_root_idx = cell.prev_grid_idx;
      while (cell.scan_grid_root_idx >= 0) {
        const auto & prev = cells_[cell.scan_grid_root_idx];
        if (!prev.points.empty()) { break; }
        cell.scan_grid_root_idx = prev.scan_grid_root_idx;
      }
    }
  }

  bool recursive_search(int check_idx, int search_cnt, std::vector<int> & idx, size_t limit = 512) const
  {
    if (limit == 0 || check_idx < 0) { return false; }
    if (search_cnt == 0) { return true; }
    const auto & cell = cells_[check_idx];
    if (cell.has_ground) {
      idx.push_back(check_idx);
      return recursive_search(cell.scan_grid_root_idx, search_cnt - 1, idx, limit - 1);
    }
    return recursive_search(cell.scan_grid_root_idx, search_cnt, idx, limit - 1);
  }

  void fit_line_from_ground_grid(const std::vector<int> & idx, float & a, float & b) const
  {
    if (idx.empty()) { a = 0.0f; b = 0.0f; return; }
    if (idx.size() == 1) {
      const auto & cell = cells_[idx.front()];
      a = cell.avg_radius > 1e-3f ?
        std::clamp(cell.avg_height / cell.avg_radius, -global_slope_max_ratio_, global_slope_max_ratio_) : 0.0f;
      b = 0.0f;
      return;
    }
    float sx = 0.0f, sy = 0.0f, sxy = 0.0f, sx2 = 0.0f;
    for (int i : idx) {
      const auto & c = cells_[i];
      sx += c.avg_radius;
      sy += c.avg_height;
      sxy += c.avg_radius * c.avg_height;
      sx2 += c.avg_radius * c.avg_radius;
    }
    const float n = static_cast<float>(idx.size());
    const float denom = n * sx2 - sx * sx;
    if (std::abs(denom) > 1e-6f) {
      a = std::clamp((n * sxy - sx * sy) / denom, -global_slope_max_ratio_, global_slope_max_ratio_);
      b = (sy - a * sx) / n;
    } else {
      const auto & c = cells_[idx.front()];
      a = c.avg_radius > 1e-3f ?
        std::clamp(c.avg_height / c.avg_radius, -global_slope_max_ratio_, global_slope_max_ratio_) : 0.0f;
      b = 0.0f;
    }
  }

  void initialize_ground(std::vector<size_t> & obstacle_indices, std::vector<size_t> & ground_indices)
  {
    for (size_t idx = 0; idx < cells_.size(); ++idx) {
      Cell & cell = cells_[idx];
      if (cell.is_ground_initialized || cell.points.empty()) { continue; }
      if (cell.scan_grid_root_idx >= 0 && cells_[cell.scan_grid_root_idx].is_ground_initialized) {
        cell.is_ground_initialized = true;
        continue;
      }

      // Seed ground only from low terrain near the wheel plane (<= min(global_slope*r, 0.22m)),
      // so low walls/curbs/fountain rims (e.g. 0.25-0.55m at r=3-5m) are immediately classified as
      // obstacles rather than seeding ground, while gentle ramps (<=2.5 deg at 5m) still seed cleanly.
      constexpr float kMaxSeedGroundHeight = 0.22f;
      float cell_min_z = 10.0f;
      for (const auto & pt : cell.points) {
        cell_min_z = std::min(cell_min_z, pt.height);
      }

      bool ground_found = false;
      PointsCentroid ground_bin;
      for (const auto & pt : cell.points) {
        if (pt.height > param_.detection_range_z_max) { continue; }
        const float global_thresh = global_slope_max_ratio_ * pt.distance;
        const float seed_limit = std::min(global_thresh, kMaxSeedGroundHeight);
        if (pt.height > seed_limit && pt.height > param_.non_ground_height_threshold) {
          obstacle_indices.push_back(pt.index);
        } else if (pt.height > cell_min_z + param_.non_ground_height_threshold &&
                   pt.height > param_.non_ground_height_threshold) {
          obstacle_indices.push_back(pt.index);
        } else if (std::abs(pt.height) <= std::max(seed_limit, param_.non_ground_height_threshold) &&
                   pt.height <= cell_min_z + param_.non_ground_height_threshold) {
          ground_bin.add_point(pt.distance, pt.height, pt.index);
          ground_found = true;
        }
      }
      cell.is_processed = true;
      cell.has_ground = ground_found;
      if (ground_found) {
        cell.is_ground_initialized = true;
        ground_bin.process_average();
        cell.avg_height = ground_bin.height_avg;
        cell.avg_radius = ground_bin.radius_avg;
        cell.max_height = ground_bin.height_max;
        cell.min_height = ground_bin.height_min;
        cell.gradient = cell.avg_radius > 1e-3f ?
          std::clamp(cell.avg_height / cell.avg_radius, -global_slope_max_ratio_, global_slope_max_ratio_) : 0.0f;
        cell.intercept = 0.0f;
        for (size_t i = 0; i < ground_bin.indices.size(); ++i) {
          if (ground_bin.is_ground[i]) { ground_indices.push_back(ground_bin.indices[i]); }
        }
      } else {
        cell.is_ground_initialized = false;
      }
    }
  }

  void segment_continuous(const Cell & cell, PointsCentroid & ground_bin, std::vector<size_t> & obstacles) const
  {
    const Cell & prev = cells_[cell.scan_grid_root_idx];
    const float local_thresh_ratio = detail::deg2rad(5.0f);
    for (const auto & pt : cell.points) {
      const float dz = pt.height - prev.avg_height;
      if (dz > param_.detection_range_z_max) { continue; }
      if (pt.height > global_slope_max_ratio_ * pt.distance && pt.height > param_.non_ground_height_threshold) {
        obstacles.push_back(pt.index);
        continue;
      }
      const float dr = std::max(0.0f, pt.distance - prev.avg_radius);
      const float next_gnd_z = cell.gradient * pt.distance + cell.intercept;
      const float delta_gnd_z = pt.height - next_gnd_z;
      const float gnd_z_thresh = param_.non_ground_height_threshold + local_thresh_ratio * dr;
      if (delta_gnd_z > gnd_z_thresh) {
        obstacles.push_back(pt.index);
        continue;
      }
      if (std::abs(dz) <= local_slope_max_ratio_ * dr || std::abs(delta_gnd_z) <= gnd_z_thresh) {
        ground_bin.add_point(pt.distance, pt.height, pt.index);
      }
    }
  }

  void segment_discontinuous(const Cell & cell, PointsCentroid & ground_bin, std::vector<size_t> & obstacles) const
  {
    const Cell & prev = cells_[cell.scan_grid_root_idx];
    for (const auto & pt : cell.points) {
      const float dz = pt.height - prev.avg_height;
      if (dz > param_.detection_range_z_max) { continue; }
      if (pt.height > global_slope_max_ratio_ * pt.distance && pt.height > param_.non_ground_height_threshold) {
        obstacles.push_back(pt.index);
        continue;
      }
      const float dr = std::max(0.0f, pt.distance - prev.avg_radius);
      const float slope_thresh = local_slope_max_ratio_ * dr;
      if (std::abs(dz) <= slope_thresh ||
          std::abs(dz) < param_.non_ground_height_threshold ||
          std::abs(pt.height - prev.max_height) < param_.non_ground_height_threshold) {
        ground_bin.add_point(pt.distance, pt.height, pt.index);
        continue;
      }
      if (dz > slope_thresh && dz > param_.non_ground_height_threshold) {
        obstacles.push_back(pt.index);
      }
    }
  }

  void segment_break(const Cell & cell, PointsCentroid & ground_bin, std::vector<size_t> & obstacles) const
  {
    const Cell & prev = cells_[cell.scan_grid_root_idx];
    for (const auto & pt : cell.points) {
      const float dz = pt.height - prev.avg_height;
      if (dz > param_.detection_range_z_max) { continue; }
      if (pt.height > global_slope_max_ratio_ * pt.distance && pt.height > param_.non_ground_height_threshold) {
        obstacles.push_back(pt.index);
        continue;
      }
      const float dr = std::max(0.0f, pt.distance - prev.avg_radius);
      const float slope_thresh = global_slope_max_ratio_ * dr;
      if (std::abs(dz) <= slope_thresh) {
        ground_bin.add_point(pt.distance, pt.height, pt.index);
      } else if (dz > slope_thresh && dz > param_.non_ground_height_threshold) {
        obstacles.push_back(pt.index);
      }
    }
  }

  void classify(std::vector<size_t> & obstacle_indices, std::vector<size_t> & ground_indices)
  {
    constexpr int kContinualThresh = 3;
    for (size_t idx = 0; idx < cells_.size(); ++idx) {
      Cell & cell = cells_[idx];
      if (cell.points.empty() || cell.is_processed || cell.scan_grid_root_idx < 0) { continue; }
      const Cell & prev = cells_[cell.scan_grid_root_idx];
      if (!prev.is_ground_initialized) { continue; }

      std::vector<int> grid_idcs;
      recursive_search(cell.scan_grid_root_idx, param_.ground_grid_buffer_size, grid_idcs);
      if (grid_idcs.empty()) { continue; }

      const int front_radial_id = cells_[grid_idcs.back()].radial_idx + static_cast<int>(grid_idcs.size());
      const float radial_diff = cell.center_radius - prev.center_radius;

      PointsCentroid ground_bin;
      if (radial_diff < static_cast<float>(kContinualThresh) * cell.radial_size) {
        if (cell.radial_idx - front_radial_id < kContinualThresh) {
          float a = 0.0f, b = 0.0f;
          fit_line_from_ground_grid(grid_idcs, a, b);
          cell.gradient = a;
          cell.intercept = b;
          segment_continuous(cell, ground_bin, obstacle_indices);
        } else {
          segment_discontinuous(cell, ground_bin, obstacle_indices);
        }
      } else {
        segment_break(cell, ground_bin, obstacle_indices);
      }

      if (param_.use_recheck_ground_cluster && ground_bin.ground_count() > 0) {
        float ref_h = 0.0f;
        if (param_.use_lowest_point) {
          ref_h = ground_bin.min_height_only();
        } else {
          ground_bin.process_average();
          ref_h = ground_bin.height_avg;
        }
        const float thresh = ref_h + param_.non_ground_height_threshold;
        for (size_t j = 0; j < ground_bin.heights.size(); ++j) {
          if (ground_bin.is_ground[j] && ground_bin.heights[j] >= thresh) {
            obstacle_indices.push_back(ground_bin.indices[j]);
            ground_bin.is_ground[j] = 0;
          }
        }
      }

      if (ground_bin.ground_count() > 0) {
        ground_bin.process_average();
        cell.avg_height = ground_bin.height_avg;
        cell.avg_radius = ground_bin.radius_avg;
        cell.max_height = ground_bin.height_max;
        cell.min_height = ground_bin.height_min;
        cell.has_ground = true;
        for (size_t j = 0; j < ground_bin.indices.size(); ++j) {
          if (ground_bin.is_ground[j]) { ground_indices.push_back(ground_bin.indices[j]); }
        }
      } else {
        cell.avg_radius = prev.avg_radius;
        cell.avg_height = prev.avg_height;
        cell.max_height = prev.max_height;
        cell.min_height = prev.min_height;
        cell.has_ground = false;
      }
      cell.is_processed = true;
    }
  }

  GroundFilterParam param_;
  float radial_divider_angle_rad_{0.026f};
  float global_slope_max_ratio_{0.176f};
  float local_slope_max_ratio_{0.213f};
  float virtual_lidar_x_{0.25f};
  float virtual_lidar_y_{0.0f};
  float virtual_lidar_z_{1.35f};

  float grid_dist_size_{0.30f};
  float grid_azimuth_size_{0.026f};
  float grid_linearity_switch_radius_{15.0f};
  float grid_dist_size_inv_{3.333f};
  int grid_linearity_switch_num_{50};
  float grid_linearity_switch_angle_{0.0f};
  float grid_size_rad_inv_{0.0f};
  float grid_radial_limit_{40.0f};

  std::vector<float> grid_radial_boundaries_;
  std::vector<int> azimuth_grids_per_radial_;
  std::vector<float> azimuth_interval_per_radial_;
  std::vector<int> radial_idx_offsets_;
  std::vector<Cell> cells_;
};

}  // namespace autowheel_perception
