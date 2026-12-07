// SPDX-License-Identifier: LGPL-3.0-or-later
#include "mapping_core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <rog_map/esdf_utils.hpp>

namespace esdf_work {
namespace {
float probability_log_odds(double probability) { return std::log(probability / (1.0 - probability)); }

// Upstream's DDA breaks simultaneous boundary crossings one axis at a time. Reject a
// zero-length corner/edge touch as free evidence, and clip to the physical height band.
bool crosses_voxel(const Eigen::Vector3d &start, const Eigen::Vector3d &end,
                   const Eigen::Vector3d &center, double resolution, double z_min, double z_max) {
  double enter = 0.0, leave = 1.0;
  const double half = 0.5 * resolution;
  for (int axis = 0; axis < 3; ++axis) {
    double lower = center[axis] - half, upper = center[axis] + half;
    if (axis == 2) {
      lower = std::max(lower, z_min);
      upper = std::min(upper, z_max);
      if (upper < lower) return false;
    }
    const double delta = end[axis] - start[axis];
    if (std::abs(delta) < 1e-12) {
      if (start[axis] < lower - 1e-10 || start[axis] > upper + 1e-10) return false;
      continue;
    }
    const double a = (lower - start[axis]) / delta, b = (upper - start[axis]) / delta;
    enter = std::max(enter, std::min(a, b));
    leave = std::min(leave, std::max(a, b));
    if (leave - enter <= 1e-9) return false;
  }
  return true;
}
}  // namespace

MappingCore::MappingCore(const MappingConfig &config) : config_(config) {
  for (double value : {config.resolution, config.grid_size, config.visibility_ttl, config.min_range,
                       config.max_range, config.min_obstacle_height, config.max_obstacle_height,
                       config.decay_keep_time, config.decay_clear_time}) {
    if (!std::isfinite(value)) throw std::invalid_argument("non-finite mapping parameter");
  }
  if (config.resolution < 0.025 || config.resolution > 0.25 || config.grid_size < 1.0 ||
      config.grid_size > 12.0 || config.grid_size / config.resolution > 320 ||
      config.min_range < 0.0 || config.max_range <= config.min_range || config.max_range > 50.0 ||
      config.visibility_ttl <= 0.0 ||
      config.min_obstacle_height < -1.0 || config.max_obstacle_height > 3.0 ||
      config.max_obstacle_height <= config.min_obstacle_height || config.decay_keep_time < 0.0 ||
       config.decay_clear_time <= config.decay_keep_time) {
    throw std::invalid_argument("invalid mapping geometry, height gate, or TTL");
  }
  width_ = static_cast<int>(std::lround(config.grid_size / config.resolution));
  margin_ = static_cast<int>(std::ceil(1.0 / config.resolution));
  // Sampling and obstacles live in a fixed-height planar-ground band about base_footprint.
  min_z_ = static_cast<int>(std::floor(config.min_obstacle_height / config.resolution));
  max_z_ = static_cast<int>(std::floor(config.max_obstacle_height / config.resolution)) + 1;
  cfg_.resolution = cfg_.inflation_resolution = config.resolution;
  cfg_.fix_map_origin.setZero();
  cfg_.map_sliding_en = true;
  cfg_.map_sliding_thresh = config.resolution;
  cfg_.inflation_step = 0;  // Project raw occupancy; consumers apply their BW footprint.
  cfg_.inf_spherical_neighbor = {rog_map::Vec3i::Zero()};
  cfg_.unk_thresh = 1.0;
  cfg_.virtual_ground_height = -5.0;
  cfg_.virtual_ceil_height = 5.0;
  cfg_.half_map_size_i = Eigen::Vector3i(width_ / 2 + margin_ + 1, width_ / 2 + margin_ + 1,
                                       std::max(std::abs(min_z_), std::abs(max_z_)) + 1);
  // A single real return dominates any accumulated misses. Several fresh misses clear a wall.
  cfg_.l_min = probability_log_odds(0.20);
  cfg_.l_max = probability_log_odds(0.97);
  cfg_.l_hit = probability_log_odds(0.92);
  cfg_.l_miss = probability_log_odds(0.26);
  cfg_.l_free = probability_log_odds(0.43);
  cfg_.l_occ = probability_log_odds(0.68);
  cfg_.decay_en = cfg_.decay_active_list_en = config.decay_enable;
  cfg_.keep_time = config.decay_keep_time;
  cfg_.decay_clear_time = config.decay_clear_time;
  initProbMap();
  free_evidence_time_.assign(sc_.map_vox_num, 0.0);
  // Upstream defers sliding-bound initialization until first updateProbMap().
  // Use its underlying cache API to suppress upstream synthetic startup clearing.
  updateLocalMapOriginAndBound(Eigen::Vector3d::Zero(), Eigen::Vector3i::Zero());
}

void MappingCore::clear() {
  resetLocalMap();
  inf_map_->resetLocalMap();
  time_origin_ = last_stamp_ = evaluation_stamp_ = -1.0;
  std::fill(free_evidence_time_.begin(), free_evidence_time_.end(), 0.0);
}

void MappingCore::resetLocalMap() {
  rog_map::ProbMap::resetLocalMap();
  // Large slides reset the entire buffer rather than calling resetCell.
  std::fill(free_evidence_time_.begin(), free_evidence_time_.end(), 0.0);
}

void MappingCore::resetCell(const int &hash_id) {
  rog_map::ProbMap::resetCell(hash_id);
  // SlidingMap resets recycled slots through this virtual hook.
  if (hash_id >= 0 && hash_id < static_cast<int>(free_evidence_time_.size()))
    free_evidence_time_[hash_id] = 0.0;
}

bool MappingCore::advance_time(double stamp, GridPair &grid) {
  if (!std::isfinite(stamp) || last_stamp_ < 0.0 || stamp <= evaluation_stamp_) return false;
  const double relative_stamp = stamp - time_origin_;
  applyDecay(relative_stamp);
  evaluation_stamp_ = stamp;
  grid = project(relative_stamp, base_id_);
  return true;
}

bool MappingCore::integrate(const std::vector<Eigen::Vector3d> &endpoints,
                            const Eigen::Isometry3d &world_from_cloud,
                            const Eigen::Vector3d &laser_origin_in_cloud,
                            const Eigen::Vector3d &base, double stamp, GridPair &grid) {
  const Eigen::Vector3d sensor = world_from_cloud * laser_origin_in_cloud;
  if (!std::isfinite(stamp) || stamp <= 0.0 || stamp <= last_stamp_ ||
      !world_from_cloud.matrix().allFinite() || !sensor.allFinite() || !base.allFinite() ||
      base.cwiseAbs().maxCoeff() > 100000.0 || (sensor - base).norm() > 3.0) return false;

  std::vector<Eigen::Vector3d> accepted;
  accepted.reserve(endpoints.size());
  for (const auto &p : endpoints) {
    if (!p.allFinite()) continue;
    const double range = (p - laser_origin_in_cloud).norm();
    if (range <= std::max(config_.min_range, 1e-8) || range > config_.max_range) continue;
    accepted.push_back(world_from_cloud * p);
  }
  if (accepted.empty()) return false;

  Eigen::Vector3i base_id;
  posToGlobalIndex(base, base_id);
  // Keep bounds cell-locked and slide using upstream circular voxel storage.
  slideAllMap(base);
  clearDirtyColumns();
  if (last_stamp_ < 0.0) time_origin_ = stamp - 1.0;
  const double relative_stamp = stamp - time_origin_;
  setUpdateTime(relative_stamp);
  std::vector<int> touched;
  auto enqueue = [&](const Eigen::Vector3i &id, bool hit) {
    if (!insideLocalMap(id)) return;
    const int hash = getHashIndexFromGlobalIndex(id);
    if (raycast_data_.operation_cnt[hash] == 0U) {
      insertUpdateCandidate(id, hit);
      // A hit invalidates old free evidence; only a real miss can re-establish it.
      free_evidence_time_[hash] = hit ? 0.0 : relative_stamp;
      touched.push_back(hash);
    }
  };
  auto in_band = [&](double z) {
    return z >= base.z() + config_.min_obstacle_height &&
           z <= base.z() + config_.max_obstacle_height;
  };
  // Batch all hits first: rays sharing a voxel cannot clear it in the same scan.
  for (const auto &beam : accepted) {
    if (!in_band(beam.z())) continue;
    Eigen::Vector3i id;
    posToGlobalIndex(beam, id);
    enqueue(id, true);
  }
  for (const auto &beam : accepted) {
    const Eigen::Vector3d direction = (beam - sensor).normalized();
    const Eigen::Vector3d start = sensor + config_.min_range * direction;
    const Eigen::Vector3d &end = beam;
    if (!raycast_data_.raycaster.setInput(start, end)) continue;
    Eigen::Vector3i start_id, end_id;
    posToGlobalIndex(start, start_id);
    posToGlobalIndex(end, end_id);
    // Protect against floating-point boundary ties at the exact ray endpoint:
    // an axis overshoot in the vendor DDA must not create an unbounded walk.
    const int max_steps = (end_id - start_id).cwiseAbs().sum() + 1;
    Eigen::Vector3d center;
    for (int step = 0; step < max_steps && raycast_data_.raycaster.step(center); ++step) {
      Eigen::Vector3i id;
      posToGlobalIndex(center, id);
      if (id == end_id) break;
      // Test the vertical voxel band, not a nominal azimuth sector or polygon fill.
      if (id.z() < base_id.z() + min_z_ || id.z() > base_id.z() + max_z_) continue;
      if (!insideLocalMap(id)) continue;
      const int hash = getHashIndexFromGlobalIndex(id);
      if (raycast_data_.hit_cnt[hash] > 0U) break;
      if (crosses_voxel(start, end, center, config_.resolution,
                        base.z() + config_.min_obstacle_height, base.z() + config_.max_obstacle_height)) {
        enqueue(id, false);
      }
    }
  }
  probabilisticMapFromCache();
  for (const int hash : touched) {
    // A miss which has not actually cleared occupancy is not free evidence.
    if (!rog_map::ProbMap::isKnownFree(occupancy_buffer_[hash])) free_evidence_time_[hash] = 0.0;
  }
  last_stamp_ = stamp;
  base_id_ = base_id;
  evaluation_stamp_ = std::max(evaluation_stamp_, stamp);
  applyDecay(evaluation_stamp_ - time_origin_);
  grid = project(evaluation_stamp_ - time_origin_, base_id);
  return true;
}

std::vector<Eigen::Vector3f> MappingCore::occupied_voxel_centers() const {
  std::vector<Eigen::Vector3f> centers;
  // Each slot represents exactly one voxel in the current rolling window. Decode its
  // position with ROGMap's current origin, not with the projected 2-D field.
  for (int hash = 0; hash < sc_.map_vox_num; ++hash) {
    if (!rog_map::ProbMap::isOccupied(occupancy_buffer_[hash])) continue;
    Eigen::Vector3d center;
    hashIdToPos(hash, center);
    centers.push_back(center.cast<float>());
  }
  return centers;
}

GridPair MappingCore::project(double stamp, const Eigen::Vector3i &base_id) const {
  const int size = width_ + 2 * margin_;
  const Eigen::Vector2i origin_id = base_id.head<2>().array() - width_ / 2;
  std::vector<uint8_t> obstacles(size * size, 1), background(size * size, 0);
  GridPair result;
  result.width = width_;
  result.resolution = config_.resolution;
  result.origin_x = origin_id.x() * config_.resolution;
  result.origin_y = origin_id.y() * config_.resolution;
  result.plane_z = base_id.z() * config_.resolution;
  result.visibility.assign(width_ * width_, -1);
  result.field.resize(width_ * width_);
  result.distance_m.resize(width_ * width_);
  for (int y = 0; y < size; ++y) {
    for (int x = 0; x < size; ++x) {
      bool occupied = false, observed_free = false;
      for (int z = min_z_; z <= max_z_; ++z) {
        const Eigen::Vector3i id(origin_id.x() + x - margin_, origin_id.y() + y - margin_, base_id.z() + z);
        if (!insideLocalMap(id)) continue;
        const int hash = getHashIndexFromGlobalIndex(id);
        const float log_odds = occupancy_buffer_[hash];
        if (rog_map::ProbMap::isOccupied(log_odds)) {
          occupied = true;
          break;
        }
        if (!observed_free && rog_map::ProbMap::isKnownFree(log_odds)) {
          const double update = free_evidence_time_[hash];
          // Independent acquisition evidence: upstream decay writes last_update_time_.
          observed_free = update > 0.0 && update <= stamp + 1e-4 && stamp - update <= config_.visibility_ttl;
        }
      }
      if (occupied) {
        obstacles[y * size + x] = 0;
        background[y * size + x] = 1;
      }
      if (x >= margin_ && x < margin_ + width_ && y >= margin_ && y < margin_ + width_) {
        result.visibility[(y - margin_) * width_ + x - margin_] = occupied ? 100 : observed_free ? 0 : -1;
      }
    }
  }
  std::vector<double> distance_outside, distance_inside;
  rog_map::ESDFUtils::computeEDT2D(size, size, obstacles, distance_outside);
  rog_map::ESDFUtils::computeEDT2D(size, size, background, distance_inside);
  for (int y = 0; y < width_; ++y) {
    for (int x = 0; x < width_; ++x) {
      const int i = (y + margin_) * size + x + margin_;
      const bool occupied = obstacles[i] == 0;
      const double distance = std::sqrt(occupied ? distance_inside[i] : distance_outside[i]);
      // Cell centers to first opposite class, shifted by half a cell towards the interface.
      const double magnitude = std::clamp((distance - 0.5) * config_.resolution, 0.0, 1.0);
      const double meters = occupied ? -magnitude : magnitude;
      result.distance_m[y * width_ + x] = static_cast<float>(meters);
      result.field[y * width_ + x] = static_cast<int8_t>(std::lround(meters * 100.0));
    }
  }
  return result;
}
}  // namespace esdf_work
