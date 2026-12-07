// SPDX-License-Identifier: Apache-2.0
#include "esdf_grid.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <utility>

namespace bw_minco_navigation
{
namespace
{
constexpr char frame[] = "camera_init";
constexpr std::int64_t ns_per_sec = 1000000000;
constexpr unsigned max_grid_side = 320;

std::int64_t stamp(const builtin_interfaces::msg::Time & t)
{
  return t.sec >= 0 && t.nanosec < ns_per_sec ?
         static_cast<std::int64_t>(t.sec) * ns_per_sec + t.nanosec : 0;
}
}  // namespace

EsdfGrid::EsdfGrid(Grid::ConstSharedPtr field)
: field_(std::move(field)),
  origin_(field_->info.origin.position.x, field_->info.origin.position.y),
  width_(field_->info.width), height_(field_->info.height), resolution_(field_->info.resolution),
  evaluation_(stamp(field_->header.stamp))
{
}

EsdfGrid::Ptr EsdfGrid::make(Grid::ConstSharedPtr field)
{
  if (!field || field->header.frame_id != frame || stamp(field->header.stamp) <= 0) {
    return {};
  }
  const auto & info = field->info;
  const auto & p = info.origin.position;
  const auto & q = info.origin.orientation;
  if (info.width < 2 || info.width > max_grid_side || info.height < 2 ||
    info.height > max_grid_side || !(info.resolution >= 0.02499 && info.resolution <= 0.25) ||
    !std::isfinite(p.x) || !std::isfinite(p.y) || std::abs(p.x) > 1e9 || std::abs(p.y) > 1e9 ||
    !std::isfinite(p.z) || q.x != 0.0 || q.y != 0.0 || q.z != 0.0 || std::abs(q.w) != 1.0 ||
    field->data.size() != static_cast<std::size_t>(info.width) * info.height ||
    std::any_of(field->data.begin(), field->data.end(), [](int d) {return d < -100 || d > 100;}))
  {
    return {};
  }
  return Ptr(new EsdfGrid(std::move(field)));
}

Eigen::Vector2d EsdfGrid::index(const Eigen::Vector2d & p) const
{
  return (p - origin_) / resolution_ - Eigen::Vector2d::Constant(0.5);
}

bool EsdfGrid::contains(const Eigen::Vector2d & p) const
{
  const auto g = index(p);
  return g.allFinite() && g.x() >= 0.0 && g.y() >= 0.0 && g.x() < width_ - 1 && g.y() < height_ - 1;
}

std::optional<EsdfSample> EsdfGrid::query(const Eigen::Vector2d & p) const
{
  if (!contains(p)) {
    return {};
  }
  const auto g = index(p);
  const auto x = static_cast<int>(g.x()), y = static_cast<int>(g.y());
  const auto i = y * width_ + x;
  const std::array<double, 4> d{0.01 * field_->data[i], 0.01 * field_->data[i + 1],
    0.01 * field_->data[i + width_], 0.01 * field_->data[i + width_ + 1]};
  const double u = g.x() - x, v = g.y() - y;
  const double bottom = (1.0 - u) * d[0] + u * d[1];
  const double top = (1.0 - u) * d[2] + u * d[3];
  return EsdfSample{(1.0 - v) * bottom + v * top,
    Eigen::Vector2d((1.0 - v) * (d[1] - d[0]) + v * (d[3] - d[2]), top - bottom) /
    resolution_};
}

EsdfPrefix esdfGuidePrefix(const EsdfGrid & field, const std::vector<Eigen::Vector2d> & guide)
{
  EsdfPrefix prefix;
  if (guide.size() < 2 || !field.contains(guide.front())) {
    return prefix;
  }
  prefix.points.push_back(guide.front());
  for (prefix.next = 1; prefix.next < guide.size(); ++prefix.next) {
    const auto & start = guide[prefix.next - 1];
    const auto & end = guide[prefix.next];
    if (!end.allFinite()) {
      return {};
    }
    if (field.contains(end)) {
      prefix.points.push_back(end);
      continue;
    }
    // The interpolation domain is convex. Stop a cell short of the boundary
    // to leave room for interpolation and rounding the endpoint.
    const Eigen::Vector2d delta = end - start;
    const double length = delta.norm();
    if (!std::isfinite(length) || length <= 0.0) {
      return {};
    }
    double lo = 0.0, hi = length;
    const Eigen::Vector2d direction = delta / length;
    for (int i = 0; i < 48; ++i) {
      const double mid = lo + 0.5 * (hi - lo);
      if (field.contains(start + mid * direction)) {lo = mid;} else {hi = mid;}
    }
    const double clipped = lo - field.resolution();
    if (clipped > 0.0) {
      prefix.points.push_back(start + clipped * direction);
    }
    break;
  }
  if (prefix.points.size() < 2 ||
    (prefix.next < guide.size() && (prefix.points.back() - guide.front()).norm() < 0.04))
  {
    return {};
  }
  return prefix;
}

bool EsdfInput::observeClock(std::int64_t ros_now, Steady::time_point sampled_at)
{
  if (sampled_at < clock_sample_) {
    return false;
  }
  if (ros_now < ros_seen_) {
    field_.reset();
    latest_evaluation_ = 0;
  }
  clock_sample_ = sampled_at;
  ros_seen_ = ros_now;
  return true;
}

void EsdfInput::pushGrid(Grid::ConstSharedPtr msg, Steady::time_point receipt, std::int64_t ros_now)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!observeClock(ros_now, receipt)) {
    return;
  }
  const auto evaluation = msg ? stamp(msg->header.stamp) : 0;
  if (evaluation <= 0 || evaluation > ros_now) {
    field_.reset();
    return;
  }
  if (evaluation <= latest_evaluation_) {
    return;  // Duplicate or reordered deliveries never renew the watchdog.
  }
  field_ = EsdfGrid::make(std::move(msg));
  latest_evaluation_ = evaluation;
  receipt_ = receipt;
}

EsdfGrid::Ptr EsdfInput::fresh(std::int64_t ros_now, Steady::time_point now, std::int64_t max_age)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (!observeClock(ros_now, now) || !field_ || ros_now < field_->evaluation() ||
    ros_now - field_->evaluation() > max_age || now - receipt_ > std::chrono::nanoseconds(max_age))
  {
    return {};
  }
  return field_;
}
}  // namespace bw_minco_navigation
