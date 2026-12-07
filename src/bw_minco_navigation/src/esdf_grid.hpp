// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <vector>

#include <Eigen/Core>
#include "nav_msgs/msg/occupancy_grid.hpp"

namespace bw_minco_navigation
{

struct EsdfSample
{
  double distance;
  Eigen::Vector2d gradient;
};

// Immutable signed distance field. Visibility is a separate recovery input,
// not a prerequisite for a valid navigation distance query.
class EsdfGrid
{
public:
  using Grid = nav_msgs::msg::OccupancyGrid;
  using Ptr = std::shared_ptr<const EsdfGrid>;
  static Ptr make(Grid::ConstSharedPtr field);

  bool contains(const Eigen::Vector2d & p) const;
  std::optional<EsdfSample> query(const Eigen::Vector2d & p) const;
  double resolution() const {return resolution_;}
  std::int64_t evaluation() const {return evaluation_;}

private:
  explicit EsdfGrid(Grid::ConstSharedPtr field);
  Eigen::Vector2d index(const Eigen::Vector2d & p) const;

  Grid::ConstSharedPtr field_;
  Eigen::Vector2d origin_;
  int width_, height_;
  double resolution_;
  std::int64_t evaluation_;
};

// Bound a long route to the rolling field's interpolation domain. Clearance is
// checked on the optimized trajectory, not on this unoptimized global guide.
struct EsdfPrefix
{
  std::vector<Eigen::Vector2d> points;
  std::size_t next{};  // First unreached waypoint in the input (size if complete).
};
EsdfPrefix esdfGuidePrefix(const EsdfGrid & field, const std::vector<Eigen::Vector2d> & guide);

class EsdfInput
{
public:
  using Steady = std::chrono::steady_clock;
  using Grid = EsdfGrid::Grid;
  void pushGrid(Grid::ConstSharedPtr msg, Steady::time_point receipt, std::int64_t ros_now);
  EsdfGrid::Ptr fresh(std::int64_t ros_now, Steady::time_point now, std::int64_t max_age);

private:
  bool observeClock(std::int64_t ros_now, Steady::time_point sampled_at);

  std::mutex mutex_;
  EsdfGrid::Ptr field_;
  Steady::time_point receipt_{};
  Steady::time_point clock_sample_{};
  std::int64_t ros_seen_{}, latest_evaluation_{};
};

}  // namespace bw_minco_navigation
