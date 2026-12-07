// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

#include "differential_mpc.hpp"

namespace bw_minco_navigation
{
// Adaptive first-order observer in SE(2). Uses sensor stamp intervals, not
// arrival time. A residual bound prevents a stale estimate from hiding motion.
class PoseSmoother
{
public:
  void reset() {stamp_.reset();}

  Pose2 update(const Pose2 & raw, std::int64_t stamp)
  {
    if (stamp_ && stamp == *stamp_) {
      return estimate_;
    }
    const double dt = stamp_ ? (stamp - *stamp_) * 1e-9 : 0.0;
    stamp_ = stamp;
    if (dt <= 0.0 || dt > 0.25) {
      return estimate_ = raw;
    }
    const Eigen::Vector2d residual = raw.head<2>() - estimate_.head<2>();
    const double position_residual = residual.norm();
    const double yaw_residual = angle(raw.z() - estimate_.z());
    // React quickly to genuine changes; a jump is passed through, not smeared.
    if (position_residual > 0.08 || std::abs(yaw_residual) > 0.20) {
      return estimate_ = raw;
    }
    const Eigen::Vector2d remainder = residual *
      (1.0 - gain(dt, position_residual, 0.008, 0.025));
    const double norm = remainder.norm();
    constexpr double max_position_lag = 0.008;
    constexpr double max_yaw_lag = 0.014;  // about 0.8 degrees
    estimate_.head<2>() = raw.head<2>() - remainder *
      (norm > max_position_lag ? max_position_lag / norm : 1.0);
    estimate_.z() = angle(raw.z() - std::clamp(
      yaw_residual * (1.0 - gain(dt, std::abs(yaw_residual), 0.012, 0.045)),
      -max_yaw_lag, max_yaw_lag));
    return estimate_;
  }

private:
  static double angle(double x) {return std::remainder(x, 6.283185307179586);}

  static double gain(double dt, double residual, double slow, double fast)
  {
    double mix = std::clamp((residual - slow) / (fast - slow), 0.0, 1.0);
    mix = mix * mix * (3.0 - 2.0 * mix);
    const double tau = 0.22 + (0.035 - 0.22) * mix;
    return -std::expm1(-dt / tau);
  }

  std::optional<std::int64_t> stamp_;
  Pose2 estimate_{Pose2::Zero()};
};
}  // namespace bw_minco_navigation
