// SPDX-License-Identifier: LGPL-3.0-or-later
#pragma once

#include <cstdint>
#include <vector>
#include <Eigen/Geometry>
#include <rog_map/prob_map.h>

namespace esdf_work {
struct MappingConfig {
  double resolution{0.05}, grid_size{8.0}, visibility_ttl{5.0};
  // Numerical/ray bounds only; the input producer controls actual coverage.
  double min_range{0.0}, max_range{20.0};
  double min_obstacle_height{0.03}, max_obstacle_height{0.30};
  bool decay_enable{true};
  double decay_keep_time{0.5}, decay_clear_time{1.2};
};

struct GridPair {
  int width{};
  double resolution{}, origin_x{}, origin_y{}, plane_z{};
  std::vector<int8_t> visibility, field;
  std::vector<float> distance_m;
};

class MappingCore final : private rog_map::ProbMap {
public:
  explicit MappingCore(const MappingConfig &config);
  bool integrate(const std::vector<Eigen::Vector3d> &endpoints,
                 const Eigen::Isometry3d &world_from_cloud,
                 const Eigen::Vector3d &laser_origin_in_cloud, const Eigen::Vector3d &base,
                 double stamp, GridPair &grid);
  // Reevaluate without sensor input; never advances observation acquisition time.
  bool advance_time(double stamp, GridPair &grid);
  double source_stamp() const { return last_stamp_; }
  void clear();
  std::vector<Eigen::Vector3f> occupied_voxel_centers() const;

private:
  GridPair project(double stamp, const Eigen::Vector3i &base_id) const;
  MappingConfig config_;
  int width_, margin_, min_z_, max_z_;
  double last_stamp_{-1.0};
  double time_origin_{-1.0}, evaluation_stamp_{-1.0};
  Eigen::Vector3i base_id_{Eigen::Vector3i::Zero()};
  // Separate from vendor last_update_time_, which applyDecay deliberately modifies.
  std::vector<double> free_evidence_time_;
  void resetCell(const int &hash_id) override;
  void resetLocalMap() override;
};
}  // namespace esdf_work
