#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <cstdint>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_msgs/msg/costmap.hpp"
#include "nav_msgs/msg/path.hpp"

namespace bw_fastlio_nav2
{

// Check the centerline from the closest point on the polyline, not from the
// start of the original plan. Grid traversal also checks between sparse poses.
inline bool remaining_path_valid(
  const nav_msgs::msg::Path & path, const geometry_msgs::msg::Point & robot,
  const nav2_msgs::msg::Costmap & map, bool allow_unknown)
{
  const auto & meta = map.metadata;
  const auto & origin = meta.origin.position;
  if (path.poses.empty() || path.header.frame_id != map.header.frame_id ||
    !std::isfinite(robot.x) || !std::isfinite(robot.y) ||
    !std::isfinite(origin.x) || !std::isfinite(origin.y) ||
    !std::isfinite(meta.resolution) || meta.resolution <= 0.0 ||
    map.data.size() != static_cast<size_t>(meta.size_x) * meta.size_y)
  {
    return false;
  }

  auto clear = [&](int64_t x, int64_t y) {
      if (x < 0 || y < 0 || x >= meta.size_x || y >= meta.size_y) {
        return false;
      }
      const auto cost = map.data[static_cast<size_t>(y) * meta.size_x + x];
      if (cost == nav2_costmap_2d::NO_INFORMATION) {
        return allow_unknown;
      }
      return cost < nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE;
    };

  auto segment_clear = [&](const auto & start, const auto & end) {
      const double ax = (start.x - origin.x) / meta.resolution;
      const double ay = (start.y - origin.y) / meta.resolution;
      const double bx = (end.x - origin.x) / meta.resolution;
      const double by = (end.y - origin.y) / meta.resolution;
      auto in_bounds = [&](double x, double y) {
          return x >= 0.0 && y >= 0.0 && x < meta.size_x && y < meta.size_y;
        };
      if (!in_bounds(ax, ay) || !in_bounds(bx, by)) {
        return false;
      }
      int64_t x = static_cast<int64_t>(ax), y = static_cast<int64_t>(ay);
      const auto end_x = static_cast<int64_t>(bx), end_y = static_cast<int64_t>(by);
      const double dx = bx - ax, dy = by - ay;
      const int step_x = dx < 0 ? -1 : 1, step_y = dy < 0 ? -1 : 1;
      while (clear(x, y)) {
        if (x == end_x && y == end_y) {
          return true;
        }
        const double infinity = std::numeric_limits<double>::infinity();
        const double tx = x == end_x ? infinity : (x + (step_x > 0) - ax) / dx;
        const double ty = y == end_y ? infinity : (y + (step_y > 0) - ay) / dy;
        if (tx <= ty) {
          x += step_x;
        }
        if (ty <= tx) {
          y += step_y;
        }
      }
      return false;
    };

  for (const auto & stamped : path.poses) {
    const auto & p = stamped.pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) ||
      (!stamped.header.frame_id.empty() && stamped.header.frame_id != path.header.frame_id))
    {
      return false;
    }
  }
  auto start = path.poses.front().pose.position;
  size_t next = 0;
  double best = std::numeric_limits<double>::infinity();
  for (size_t i = 1; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i - 1].pose.position;
    const auto & b = path.poses[i].pose.position;
    const double dx = b.x - a.x, dy = b.y - a.y;
    const double length_sq = dx * dx + dy * dy;
    const double t = length_sq > 0.0 ?
      std::clamp(((robot.x - a.x) * dx + (robot.y - a.y) * dy) / length_sq, 0.0, 1.0) : 0.0;
    auto closest = a;
    closest.x += t * dx;
    closest.y += t * dy;
    const double distance = std::hypot(closest.x - robot.x, closest.y - robot.y);
    if (distance < best) {
      best = distance;
      start = closest;
      next = i;
    }
  }
  for (; next < path.poses.size(); ++next) {
    const auto & end = path.poses[next].pose.position;
    if (!segment_clear(start, end)) {
      return false;
    }
    start = end;
  }
  return true;
}

}  // namespace bw_fastlio_nav2
