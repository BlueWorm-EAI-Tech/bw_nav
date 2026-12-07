#include "esdf_forward_recovery/planner.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace esdf_forward_recovery
{
namespace
{
constexpr double eps = 1.e-10;
constexpr double pi = 3.141592653589793;

double cross(Vec a, Vec b) {return a.x * b.y - a.y * b.x;}

bool contains(const Polygon & poly, Vec p)
{
  if (poly.size() < 3) {return false;}
  for (std::size_t i = 0; i < poly.size(); ++i) {
    const Vec a = poly[i], b = poly[(i + 1) % poly.size()];
    if (cross(b - a, p - a) < -eps) {return false;}
  }
  return true;
}

bool hitCell(const Polygon & p, double x, double y, double r)
{
  // Axis-aligned separating axes were already tested by the candidate-cell bounds.
  for (std::size_t i = 0; i < p.size(); ++i) {
    const Vec a = p[i], e = p[(i + 1) % p.size()] - a;
    const Vec far{x + (e.y < 0.0 ? r : 0.0), y + (e.x >= 0.0 ? r : 0.0)};
    if (cross(e, far - a) < -eps) {return false;}
  }
  return true;
}
}  // namespace

double dot(Vec a, Vec b) {return a.x * b.x + a.y * b.y;}
double norm(Vec a) {return std::hypot(a.x, a.y);}

Vec rotate(Vec p, double yaw)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c * p.x - s * p.y, s * p.x + c * p.y};
}

Polygon hull(Polygon points)
{
  std::sort(points.begin(), points.end(), [](Vec a, Vec b) {
    return a.x != b.x ? a.x < b.x : a.y < b.y;
  });
  points.erase(std::unique(points.begin(), points.end(), [](Vec a, Vec b) {
      return a.x == b.x && a.y == b.y;
    }), points.end());
  if (points.size() < 3) {return points;}
  Polygon result;
  const auto append = [&result](Vec p, std::size_t min_size) {
      while (result.size() >= min_size && cross(
          result.back() - result[result.size() - 2], p - result.back()) <= eps)
      {
        result.pop_back();
      }
      result.push_back(p);
    };
  for (const Vec p : points) {append(p, 2);}
  const std::size_t min_size = result.size() + 1;
  for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {append(*it, min_size);}
  result.pop_back();
  return result;
}

Polygon footprintAt(const Polygon & footprint, Vec position, double yaw)
{
  Polygon result;
  result.reserve(footprint.size());
  for (const Vec p : footprint) {result.push_back(position + rotate(p, yaw));}
  return result;
}

Polygon intersection(Polygon subject, const Polygon & clip)
{
  if (clip.size() < 3) {return {};}
  if (subject.empty()) {return subject;}
  Polygon next;
  next.reserve(subject.size() + clip.size());
  for (std::size_t i = 0; i < clip.size() && !subject.empty(); ++i) {
    const Vec a = clip[i], e = clip[(i + 1) % clip.size()] - a;
    Vec p = subject.back();
    double prev = cross(e, p - a);
    next.clear();
    for (const Vec q : subject) {
      const double cur = cross(e, q - a);
      if ((prev >= -eps) != (cur >= -eps)) {
        next.push_back(p + (q - p) * std::clamp(prev / (prev - cur), 0.0, 1.0));
      }
      if (cur >= -eps) {next.push_back(q);}
      p = q;
      prev = cur;
    }
    subject.swap(next);
  }
  return subject;
}

bool View::allows(Vec direction) const
{
  const double x = dot(forward, direction), y = dot(left, direction);
  return x > eps && std::abs(std::atan2(y, x)) <= half_angle + eps;
}

const char * blockName(Block block)
{
  switch (block) {
    case Block::None: return "none";
    case Block::Unknown: return "unknown sweep cell";
    case Block::Obstacle: return "obstacle or insufficient ESDF clearance";
    case Block::GridBoundary: return "grid boundary or invalid grid";
    case Block::WorkLimit: return "search budget/deadline exhausted";
    case Block::NoDirection: return "no non-reversing direction within sensor FoV";
  }
  return "invalid block";
}

Sweep sweep(
  const Grid & grid, const Polygon & actual_footprint, const Polygon & continuously_covered,
  const Polygon & offsets, double padding, double min_clearance, std::size_t cell_limit)
{
  if (grid.resolution <= 0.0 || !std::isfinite(grid.resolution) || actual_footprint.size() < 3 ||
    grid.signed_cm.size() != static_cast<std::size_t>(grid.width) * grid.height ||
    grid.signed_cm.size() != grid.visibility.size() || offsets.empty())
  {
    return {Block::GridBoundary};
  }
  Polygon points;
  points.reserve(actual_footprint.size() * offsets.size() * (padding > 0.0 ? 4 : 1));
  for (const Vec offset : offsets) {
    for (const Vec p : actual_footprint) {
      // Yaw/tracking uncertainty is conservatively covered by a square Minkowski sum.
      if (padding > 0.0) {
        for (const double x : {-padding, padding}) {
          for (const double y : {-padding, padding}) {
            points.push_back(rotate(p + offset + Vec{x, y} - grid.origin, -grid.yaw));
          }
        }
      } else {
        points.push_back(rotate(p + offset - grid.origin, -grid.yaw));
      }
    }
  }
  const Polygon swept = hull(std::move(points));
  Polygon covered;
  covered.reserve(continuously_covered.size());
  for (const Vec p : continuously_covered) {
    covered.push_back(rotate(p - grid.origin, -grid.yaw));
  }
  double xmin = std::numeric_limits<double>::infinity(), ymin = xmin;
  double xmax = -xmin, ymax = -xmin;
  for (const Vec p : swept) {
    xmin = std::min(xmin, p.x); xmax = std::max(xmax, p.x);
    ymin = std::min(ymin, p.y); ymax = std::max(ymax, p.y);
  }
  const double r = grid.resolution;
  // Touching an unrepresented cell is likewise rejected.
  if (swept.size() < 3 || xmin <= eps || ymin <= eps ||
    xmax >= r * grid.width - eps || ymax >= r * grid.height - eps)
  {
    return {Block::GridBoundary};
  }
  const auto lo_x = static_cast<unsigned int>(std::floor((xmin - eps) / r));
  const auto lo_y = static_cast<unsigned int>(std::floor((ymin - eps) / r));
  const auto hi_x = static_cast<unsigned int>(std::floor((xmax + eps) / r));
  const auto hi_y = static_cast<unsigned int>(std::floor((ymax + eps) / r));
  if (static_cast<std::size_t>(hi_x - lo_x + 1) * (hi_y - lo_y + 1) > cell_limit) {
    return {Block::WorkLimit};
  }
  double total = 0.0, minimum = std::numeric_limits<double>::infinity();
  std::size_t count = 0;
  for (auto iy = lo_y; iy <= hi_y; ++iy) {
    for (auto ix = lo_x; ix <= hi_x; ++ix) {
      const double x = ix * r, y = iy * r;
      if (!hitCell(swept, x, y, r)) {continue;}
      const auto idx = static_cast<std::size_t>(iy) * grid.width + ix;
      const int mask = grid.visibility[idx], cm = grid.signed_cm[idx];
      if (cm < 0 || cm > 100 || (mask != -1 && mask != 0)) {return {Block::Obstacle};}
      if (mask == -1) {
        // A boundary cell can overlap the original chassis AND new space. Clip the actual
        // sweep to the cell, then prove all of that overlap was continuously underbody.
        const auto overlap = intersection(swept, {{x, y}, {x + r, y}, {x + r, y + r}, {x, y + r}});
        if (overlap.empty() || !std::all_of(overlap.begin(), overlap.end(), [&covered](Vec p) {
            return contains(covered, p);
          }))
        {
          return {Block::Unknown};
        }
        continue;
      }
      const double clearance = cm * 0.01;
      if (clearance + eps < min_clearance) {return {Block::Obstacle};}
      total += clearance;
      minimum = std::min(minimum, clearance);
      ++count;
    }
  }
  return {Block::None, count ? total / static_cast<double>(count) : 0.0, count ? minimum : 0.0};
}

Route search(
  const Grid & grid, const Polygon & actual_footprint, const Polygon & continuously_covered,
  const View & view, double base_yaw, double distance, int angle_samples, double min_clearance,
  std::size_t cell_limit, const std::function<bool()> & expired)
{
  Route best, timeout;
  timeout.block = Block::WorkLimit;
  if (angle_samples < 3 || angle_samples % 2 == 0 || distance <= 0.0) {return best;}
  const int half = angle_samples / 2;
  std::vector<std::pair<Vec, double>> directions;
  const auto clearance = [](const Sweep & checked) {
      return 0.8 * checked.mean_clearance + 0.2 * checked.min_clearance;
    };
  for (int i = 0; i <= 2 * half; ++i) {
    if (expired()) {return timeout;}
    // Start on centerline then alternate left/right. The body heading never changes.
    const int index = ((i + 1) / 2) * (i % 2 ? 1 : -1);
    const double angle = (pi / 2.0) * index / half;
    const Vec world = rotate({std::max(0.0, std::cos(angle)), std::sin(angle)}, base_yaw);
    if (!view.allows(world)) {continue;}
    directions.emplace_back(world, angle);
    const auto checked = sweep(
      grid, actual_footprint, continuously_covered, {{}, world * distance}, 0.0,
      min_clearance, cell_limit);
    if (!checked) {
      if (best.block == Block::NoDirection) {best.block = checked.block;}
      continue;
    }
    const double score = clearance(checked) + 0.06 * std::cos(angle);
    if (!best || score > best.score + eps) {
      best = {world, angle, score, Block::None, distance, {}, 0.0, 0.0};
    }
  }
  if (expired()) {return timeout;}
  if (best || distance < 0.28) {return best;}

  // A bounded local lattice of stop-and-go doglegs, only when no straight ray fits.
  // A convex hull of both complete route legs would incorrectly fill inside corners.
  for (const double fraction : {0.5, 0.33, 0.67}) {
    const double first_distance = distance * fraction;
    const double second_distance = distance - first_distance;
    for (const auto & [first, first_angle] : directions) {
      if (expired()) {return timeout;}
      const Vec offset = first * first_distance;
      const Vec stop_slack = first * 0.02;
      const auto first_check = sweep(grid, actual_footprint, continuously_covered,
        {{}, offset + stop_slack}, 0.0, min_clearance, cell_limit);
      if (!first_check) {continue;}
      Polygon corner = actual_footprint;
      for (Vec & p : corner) {p = p + offset;}
      // The second leg must work across the planned longitudinal stopping band,
      // not just at an ideal point. Any portion that may have been vacated by
      // the far end of that band is excluded from the underbody exception.
      const auto covered = intersection(continuously_covered, footprintAt(corner, stop_slack, 0.0));
      for (const auto & [second, second_angle] : directions) {
        if (expired()) {return timeout;}
        if (std::abs(first_angle - second_angle) < pi / 16.0) {continue;}
        const Vec second_offset = second * second_distance;
        const auto second_check = sweep(grid, corner, covered,
          {stop_slack * -1.0, stop_slack, second_offset - stop_slack, second_offset + stop_slack},
          0.0, min_clearance, cell_limit);
        if (!second_check) {continue;}
        const double score = fraction * clearance(first_check) +
          (1.0 - fraction) * clearance(second_check) +
          0.06 * (fraction * std::cos(first_angle) + (1.0 - fraction) * std::cos(second_angle));
        if (!best || score > best.score + eps) {
          best = {first, first_angle, score, Block::None, first_distance,
            second, second_angle, second_distance};
        }
      }
    }
  }
  return expired() ? timeout : best;
}

Polygon brakingOffsets(Vec measured, Vec previous, Vec requested, double reaction, double decel)
{
  const double peak = std::max({norm(measured), norm(previous), norm(requested)});
  // Bound the result of independently slowing the robot's command components.
  // The axes are aligned with measured/base-frame velocity (caller rotates the
  // resulting box into odom). Per-axis distance uses the worst possible ramp.
  const auto bounds = [reaction, decel, peak](double a, double b, double c) {
      const auto distance = [reaction, decel, peak](double v) {
          return v * (reaction + peak / (2.0 * decel));
        };
      return std::pair<double, double>{distance(std::min({0.0, a, b, c})),
        distance(std::max({0.0, a, b, c}))};
    };
  const auto [min_x, max_x] = bounds(measured.x, previous.x, requested.x);
  const auto [min_y, max_y] = bounds(measured.y, previous.y, requested.y);
  return {{min_x, min_y}, {max_x, min_y}, {max_x, max_y}, {min_x, max_y}};
}
}  // namespace esdf_forward_recovery
