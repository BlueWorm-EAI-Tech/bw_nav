// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <array>
#include <vector>

#include <Eigen/Core>

namespace bw_minco_navigation
{

class EsdfGrid;

struct EsdfPenalty
{
  double margin = 0.30;
  double weight = 20.0;
  double min_clearance = 0.20;  // Hard centerline distance, distinct from the soft margin.
};

namespace detail
{
// Evaluate the time-weighted ESDF term and its derivative through the inner MINCO solve.
bool esdfKnotCost(const EsdfGrid & field, const EsdfPenalty & penalty,
  const std::vector<Eigen::Vector2d> & knots, const std::vector<double> & time,
  const Eigen::Vector2d & origin, double & cost, std::vector<Eigen::Vector2d> & gradient);
}

struct TrajectorySample
{
  Eigen::Vector2d position;
  Eigen::Vector2d velocity;
  Eigen::Vector2d acceleration;
  Eigen::Vector2d jerk;
};

class MincoTrajectory
{
public:
  // Fit a forward, rest-to-rest trajectory in SI units. Throws std::invalid_argument for
  // invalid input and std::runtime_error if no feasible trajectory is certified within budget.
  static MincoTrajectory fit(
    const std::vector<Eigen::Vector2d> & guide, double cruise_speed,
    double max_speed, double max_accel, double max_yaw_rate,
    const EsdfGrid * field = nullptr, const EsdfPenalty & penalty = {});

  // Sample the requested time interval at <= 50 ms and <= one grid cell of travel.
  bool esdfClear(const EsdfGrid & field, double from, double to, double min_clearance) const;

  double duration() const;
  // Times outside [0, duration()] are clamped; NaN is rejected.
  TrajectorySample sample(double t) const;
  // At a rest endpoint, use the one-sided tangent. NaN returns fallback.
  double heading(double t, double fallback) const;

private:
  struct Segment
  {
    double begin;
    double end;
    Eigen::Vector2d start;
    Eigen::Vector2d finish;
    std::array<Eigen::Vector2d, 6> position;
    std::array<Eigen::Vector2d, 5> velocity;
    std::array<Eigen::Vector2d, 4> acceleration;
    std::array<Eigen::Vector2d, 3> jerk;
    std::array<Eigen::Vector2d, 5> tangent;
    int tangent_size;
  };

  explicit MincoTrajectory(std::vector<Segment> segments);
  const Segment & segment(double t) const;

  std::vector<Segment> segments_;
};

}  // namespace bw_minco_navigation
