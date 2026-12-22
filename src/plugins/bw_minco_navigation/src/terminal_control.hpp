// SPDX-License-Identifier: Apache-2.0
#ifndef BW_MINCO_NAVIGATION__TERMINAL_CONTROL_HPP_
#define BW_MINCO_NAVIGATION__TERMINAL_CONTROL_HPP_

#include <algorithm>
#include <array>
#include <cmath>

#include <Eigen/Core>

namespace bw_minco_navigation
{
namespace terminal_control_detail
{
inline double wrapYaw(double angle)
{
  return std::remainder(angle, 6.28318530717958647692);
}

inline Eigen::Vector2d rotate(const Eigen::Vector2d & v, double yaw)
{
  const double c = std::cos(yaw), s = std::sin(yaw);
  return {c * v.x() - s * v.y(), s * v.x() + c * v.y()};
}
}  // namespace terminal_control_detail

// Exact SE(2) propagation over t seconds: world pose [x, y, yaw], constant
// body twist [vx, vy, wz]. Integrating R(yaw + wz*s)*v over s gives
// t*sinc(wz*t/2)*R(yaw + wz*t/2)*v, including the straight-line limit.
inline Eigen::Vector3d integrateBodyTwist(
  const Eigen::Vector3d & pose, const Eigen::Vector3d & command, double t)
{
  const double half_turn = 0.5 * (command.z() * t);
  const double sinc = std::abs(half_turn) < 1e-4 ?
    1.0 - half_turn * half_turn / 6.0 : std::sin(half_turn) / half_turn;
  Eigen::Vector3d next;
  next.head<2>() = pose.head<2>() + (t * sinc) *
    terminal_control_detail::rotate(command.head<2>(), pose.z() + half_turn);
  next.z() = terminal_control_detail::wrapYaw(pose.z() + 2.0 * half_turn);
  return next;
}

class TerminalControl
{
public:
  static constexpr double radius_m = 0.20;

  void reset() {aligning_ = true;}
  bool aligning() const {return aligning_;}

  // All poses are [world x (m), world y (m), yaw (rad)] in the same frame.
  // raw owns the geometric guards; feedback may be a filtered version used
  // to compute the corrections. Returns [body vx, body vy, wz] in SI units.
  // The caller owns goal changes (reset), collision checks and failure/replan
  // handling. Guard failures return zero without changing the alignment mode.
  Eigen::Vector3d step(
    const Eigen::Vector3d & raw, const Eigen::Vector3d & feedback,
    const Eigen::Vector3d & goal, double xy_tol, double yaw_tol, double dt,
    double linear_cap, double angular_cap, bool yaw_settled = true,
    double allowed_radius = radius_m)
  {
    if (!raw.allFinite() || !feedback.allFinite() || !goal.allFinite() ||
      !std::isfinite(xy_tol) || xy_tol < 0.0 || !std::isfinite(yaw_tol) || yaw_tol < 0.0 ||
      !std::isfinite(dt) || dt <= 0.0 || !std::isfinite(linear_cap) || linear_cap < 0.0 ||
      !std::isfinite(angular_cap) || angular_cap < 0.0 ||
      !std::isfinite(allowed_radius) || allowed_radius < 0.0)
    {
      return Eigen::Vector3d::Zero();
    }

    const Eigen::Vector2d raw_error = goal.head<2>() - raw.head<2>();
    const double raw_distance = std::hypot(raw_error.x(), raw_error.y());
    if (raw_distance > allowed_radius) {
      return Eigen::Vector3d::Zero();
    }

    const double raw_yaw = terminal_control_detail::wrapYaw(goal.z() - raw.z());
    const double feedback_yaw = terminal_control_detail::wrapYaw(goal.z() - feedback.z());
    if (!std::isfinite(raw_yaw) || !std::isfinite(feedback_yaw)) {
      return Eigen::Vector3d::Zero();
    }
    const double yaw_in = 0.60 * yaw_tol;
    // Initially, and after violating yaw_tol, rotate in place until within
    // the inner band. Translation never asks to face the line to the goal.
    const double abs_yaw = std::abs(raw_yaw);
    if (aligning_ && abs_yaw <= yaw_in && !yaw_settled) {
      // Stop the turn and stay in heading-only mode until angular feedback settles.
      return Eigen::Vector3d::Zero();
    }
    aligning_ = abs_yaw > (aligning_ ? yaw_in : yaw_tol);

    // Filter lag must not reverse a correction, hide it, or overshoot the
    // measured heading under the one-tick constant-twist model.
    const double yaw_error = (raw_yaw > 0.0) == (feedback_yaw > 0.0) &&
      std::abs(feedback_yaw) >= 0.5 * std::abs(raw_yaw) ? feedback_yaw : raw_yaw;
    const double yaw_cap = std::min(aligning_ ? angular_cap : std::min(angular_cap, 0.12),
      std::abs(raw_yaw) / dt);
    Eigen::Vector3d command(0.0, 0.0,
      std::clamp((aligning_ ? 2.5 : 1.5) * yaw_error, -yaw_cap, yaw_cap));
    if (aligning_ || raw_distance <= xy_tol || linear_cap == 0.0) {
      if (!aligning_ && raw_distance <= xy_tol && std::abs(raw_yaw) <= yaw_in) {
        command.z() = 0.0;
      }
      return command;
    }

    const Eigen::Vector2d raw_direction = raw_error / raw_distance;
    Eigen::Vector2d error = goal.head<2>() - feedback.head<2>();
    double distance = std::hypot(error.x(), error.y());
    if (!std::isfinite(distance) || error.dot(raw_direction) < 0.5 * raw_distance) {
      error = raw_error;
      distance = raw_distance;
    }
    const Eigen::Vector2d direction = error / distance;
    // Bound the first modeled step by the raw goal's projection as well, so
    // a lagging position estimate cannot command past it in a single tick.
    const double first_cap = std::min(linear_cap, std::max(0.0, raw_error.dot(direction)) / dt);
    const double speed = translationSpeed(distance, dt, linear_cap, first_cap);
    command.head<2>() = speed * terminal_control_detail::rotate(direction, -raw.z());
    return command;
  }

private:
  static double translationSpeed(double distance, double dt, double cap, double first_cap)
  {
    // Linear model in the current fixed-heading plane, with angular hold
    // handled separately. With isotropic planar tracking/effort costs and a
    // Euclidean speed bound, projecting all predicted moves onto the line
    // of the initial position error cannot increase cost. Only the scalar
    // motion along that line is needed. Normalize positions by distance:
    // e[0] = 1, e[k+1] = e[k] - d[k], where d[k] = dt * speed[k] / distance.
    // Minimize sum(q[k]*e[k+1]^2 + R*d[k]^2), q=1 except q_final=4,
    // R=(0.30 s / dt)^2, subject to 0 <= d[k] <= dt*cap/distance.
    constexpr int horizon = 6;
    constexpr int sweeps = 8;
    const double max_move = std::min(1.0, (cap * dt) / distance);
    const double max_first = std::min(max_move, (first_cap * dt) / distance);
    const double effort_scale = 0.30 / dt;
    const double effort = effort_scale * effort_scale;
    std::array<double, horizon> move{};
    std::array<double, horizon> residual;  // e[1] through e[horizon]
    residual.fill(1.0);
    // Box-constrained coordinate minimization: each update is the exact
    // minimum in that coordinate. Fixed work budget, no allocations or
    // external solver. Only the first move is applied before re-solving.
    for (int sweep = 0; sweep < sweeps; ++sweep) {
      for (int i = 0; i < horizon; ++i) {
        const int k = sweep % 2 == 0 ? i : horizon - 1 - i;
        double weighted_error = 4.0 * residual.back();
        for (int j = k; j < horizon - 1; ++j) {
          weighted_error += residual[j];
        }
        const double weight = 4.0 + (horizon - 1 - k);
        const double update = std::clamp((weighted_error + weight * move[k]) / (weight + effort),
          0.0, k == 0 ? max_first : max_move);
        const double delta = update - move[k];
        move[k] = update;
        for (int j = k; j < horizon; ++j) {
          residual[j] -= delta;
        }
      }
    }
    return std::min(first_cap, (move.front() * distance) / dt);
  }

  bool aligning_{true};
};

}  // namespace bw_minco_navigation

#endif  // BW_MINCO_NAVIGATION__TERMINAL_CONTROL_HPP_
