// SPDX-License-Identifier: Apache-2.0
#include "differential_mpc.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace bw_minco_navigation
{
namespace
{
constexpr double two_pi = 6.28318530717958647692;
constexpr int max_horizon = 128;
constexpr int max_iterations = 32;
constexpr int max_projection_sweeps = 10;
constexpr int max_backtracks = 8;
constexpr auto solve_budget = std::chrono::milliseconds(3);

bool positive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

Control2 checkedDelta(double dt, double max_accel, double max_yaw_accel)
{
  const Control2 rate(dt * max_accel, dt * max_yaw_accel);
  if (!positive(dt) || !positive(rate.x()) || !positive(rate.y())) {
    throw std::invalid_argument("MPC time step and per-step slew limits must be finite and positive");
  }
  return rate;
}
}  // namespace

DifferentialMpc::DifferentialMpc(
  double dt, int horizon, double max_speed, double max_yaw_rate, double max_accel,
  double max_yaw_accel)
: dt_(dt), horizon_(horizon), lower_(0.0, -max_yaw_rate), upper_(max_speed, max_yaw_rate),
  max_delta_(checkedDelta(dt, max_accel, max_yaw_accel))
{
  if (horizon < 1 || horizon > max_horizon || !positive(max_speed) || !positive(max_yaw_rate)) {
    throw std::invalid_argument("MPC requires a horizon in [1, 128] and finite positive speed limits");
  }
  reference_.resize(horizon + 1, 5);
  for (auto * buffer : {
    &solution_, &trial_, &gradient_, &trial_gradient_, &direction_,
    &box_correction_, &slew_correction_})
  {
    buffer->resize(horizon, 2);
  }
  derivatives_.resize(horizon);
}

void DifferentialMpc::reset()
{
  warm_valid_ = false;
}

void DifferentialMpc::clampSequence(Controls & controls, const Control2 & previous) const
{
  // Forward clipping is exactly feasible, but not a Euclidean projection: an
  // early command should be free to move to improve late slew-limited commands.
  Control2 last = previous;
  for (int k = 0; k < horizon_; ++k) {
    const Control2 lo = lower_.cwiseMax(last - max_delta_);
    const Control2 hi = upper_.cwiseMin(last + max_delta_);
    last = controls.row(k).transpose().cwiseMax(lo).cwiseMin(hi);
    controls.row(k) = last.transpose();
  }
}

void DifferentialMpc::project(Controls & controls, const Control2 & previous)
{
  // Dykstra projection onto the input box and the consecutive input-difference
  // strips. Box corrections and each strip's scalar-per-channel correction
  // undo the prior sweep's displacement before reprojecting onto that set.
  const Control2 first_lo = lower_.cwiseMax(previous - max_delta_);
  const Control2 first_hi = upper_.cwiseMin(previous + max_delta_);
  box_correction_.setZero();
  slew_correction_.setZero();
  for (int sweep = 0; sweep < max_projection_sweeps; ++sweep) {
    for (int k = 0; k < horizon_; ++k) {
      const Control2 lo = k == 0 ? first_lo : lower_;
      const Control2 hi = k == 0 ? first_hi : upper_;
      const Control2 unconstrained = (controls.row(k) + box_correction_.row(k)).transpose();
      const Control2 bounded = unconstrained.cwiseMax(lo).cwiseMin(hi);
      controls.row(k) = bounded.transpose();
      box_correction_.row(k) = (unconstrained - bounded).transpose();
    }
    // Alternate the sweep direction to avoid giving one horizon end priority.
    for (int offset = 1; offset < horizon_; ++offset) {
      const int k = (sweep % 2 == 0) ? offset : horizon_ - offset;
      const auto prior = (controls.row(k - 1) - slew_correction_.row(k)).eval();
      const auto current = (controls.row(k) + slew_correction_.row(k)).eval();
      const Control2 diff = (current - prior).transpose();
      const Control2 bounded = diff.cwiseMax(-max_delta_).cwiseMin(max_delta_);
      const Control2 correction = 0.5 * (diff - bounded);
      controls.row(k - 1) = prior + correction.transpose();
      controls.row(k) = current - correction.transpose();
      slew_correction_.row(k) = correction.transpose();
    }
    if (box_correction_.cwiseAbs().maxCoeff() == 0.0 &&
      slew_correction_.cwiseAbs().maxCoeff() == 0.0)
    {
      break;
    }
  }
  // A finite number of projection sweeps is not guaranteed to converge.
  clampSequence(controls, previous);
}

double DifferentialMpc::evaluate(
  const Controls & controls, double initial_yaw, const Control2 & previous, Controls * gradient)
{
  const Pose2 pose_weight(12.0, 12.0, 2.5);
  const Control2 input_weight(1.4, 0.8);
  const Control2 slew_weight(0.14, 0.06);
  const double half_dt = 0.5 * dt_;
  Pose2 state = Pose2::Zero();  // Relative position and unwrapped relative yaw.
  Control2 last = previous;
  double cost = 0.0;
  for (int k = 0; k < horizon_; ++k) {
    const Control2 u = controls.row(k).transpose();
    const double a = half_dt * u.y();
    const double a2 = a * a;
    const double sinc = std::abs(a) < 1e-3 ? 1.0 + a2 * (-1.0 / 6.0 + a2 / 120.0) :
      std::sin(a) / a;
    const double midpoint = initial_yaw + state.z() + a;
    const Control2 heading(std::cos(midpoint), std::sin(midpoint));
    const double distance = dt_ * u.x() * sinc;
    state.head<2>() += distance * heading;
    state.z() += dt_ * u.y();

    const Pose2 pose_error = state - reference_.row(k + 1).head<3>().transpose();
    const Control2 input_error = u - reference_.row(k).tail<2>().transpose();
    const Control2 slew = u - last;
    const double terminal_scale = k == horizon_ - 1 ? 5.0 : 1.0;
    const Pose2 pose_grad = terminal_scale * pose_weight.cwiseProduct(pose_error);
    const Control2 input_grad = input_weight.cwiseProduct(input_error);
    const Control2 slew_grad = slew_weight.cwiseProduct(slew);
    cost += 0.5 * (pose_grad.dot(pose_error) + input_grad.dot(input_error) + slew_grad.dot(slew));
    if (gradient != nullptr) {
      const double sinc_prime = std::abs(a) < 1e-3 ? a * (-1.0 / 3.0 + a2 / 30.0) :
        (std::cos(a) - sinc) / a;
      auto & arc = derivatives_[k];
      arc.state_cost_gradient = pose_grad;
      arc.position_by_heading = distance * Control2(-heading.y(), heading.x());
      arc.position_by_v = (dt_ * sinc) * heading;
      arc.position_by_w = half_dt * (arc.position_by_heading + dt_ * u.x() * sinc_prime * heading);
      gradient->row(k) = (input_grad + slew_grad).transpose();
      if (k > 0) {
        gradient->row(k - 1) -= slew_grad.transpose();
      }
    }
    last = u;
  }

  if (gradient != nullptr) {
    // Backpropagate through the exact constant-input unicycle arcs. Only yaw
    // couples into the next xy, so the adjoint needs three scalar accumulators.
    Pose2 adjoint = Pose2::Zero();
    for (int k = horizon_ - 1; k >= 0; --k) {
      const auto & arc = derivatives_[k];
      adjoint += arc.state_cost_gradient;
      (*gradient)(k, 0) += adjoint.head<2>().dot(arc.position_by_v);
      (*gradient)(k, 1) += adjoint.head<2>().dot(arc.position_by_w) + dt_ * adjoint.z();
      adjoint.z() += adjoint.head<2>().dot(arc.position_by_heading);
    }
  }
  return cost;
}

Control2 DifferentialMpc::solve(
  const Pose2 & pose, const MpcReference & reference, const Control2 & previous)
{
  using Clock = std::chrono::steady_clock;
  const auto deadline = Clock::now() + solve_budget;
  if (reference.rows() != horizon_ + 1 || !reference.allFinite() || !pose.allFinite() ||
    !previous.allFinite())
  {
    reset();
    throw std::invalid_argument("MPC requires a finite pose, command and (horizon+1)x5 reference");
  }
  if ((lower_.cwiseMax(previous - max_delta_).array() >
    upper_.cwiseMin(previous + max_delta_).array()).any())
  {
    reset();
    throw std::invalid_argument("MPC previous input makes the first command infeasible");
  }

  reference_ = reference;
  reference_.leftCols<2>().rowwise() -= pose.head<2>().transpose();
  const double initial_yaw = std::remainder(pose.z(), two_pi);
  double last_yaw = initial_yaw;
  double relative_yaw = 0.0;
  for (int k = 0; k <= horizon_; ++k) {
    const double next_yaw = std::remainder(reference(k, 2), two_pi);
    relative_yaw += std::remainder(next_yaw - last_yaw, two_pi);
    reference_(k, 2) = relative_yaw;
    last_yaw = next_yaw;
  }

  // Compare shifted warm and feedforward seeds, both feasible. This prevents
  // stale warm inputs from winning merely because the budget was exhausted.
  trial_ = reference_.topRows(horizon_).rightCols<2>();
  clampSequence(trial_, previous);
  if (warm_valid_) {
    if (horizon_ > 1) {
      direction_.topRows(horizon_ - 1) = solution_.bottomRows(horizon_ - 1);
    }
    direction_.row(horizon_ - 1) = trial_.row(horizon_ - 1);
    solution_.swap(direction_);
    clampSequence(solution_, previous);
    if (evaluate(trial_, initial_yaw, previous, nullptr) <
      evaluate(solution_, initial_yaw, previous, nullptr))
    {
      solution_.swap(trial_);
    }
  } else {
    solution_.swap(trial_);
  }
  double cost = evaluate(solution_, initial_yaw, previous, &gradient_);
  if (!std::isfinite(cost) || !gradient_.allFinite()) {
    reset();
    throw std::invalid_argument("MPC rollout or cost is not finite");
  }

  // Projected gradient with a spectral (Barzilai-Borwein) step estimate and
  // monotone Armijo backtracking. A line segment between feasible sequences
  // remains feasible; clip once more to remove floating-point roundoff.
  double step = 1.0 / (1.0 + dt_ * dt_ * horizon_ * horizon_ * 12.0);
  for (int iteration = 0; iteration < max_iterations && Clock::now() < deadline; ++iteration) {
    trial_ = solution_ - step * gradient_;
    if (!trial_.allFinite()) {
      break;
    }
    project(trial_, previous);
    direction_ = trial_ - solution_;
    const double slope = (gradient_.array() * direction_.array()).sum();
    if (direction_.cwiseAbs().maxCoeff() <= 1e-9 || !(slope < 0.0)) {
      // A truncated projection need not give a descent direction. Reduce the
      // trial step before concluding that no useful move is available.
      if (step <= 1e-6) {
        break;
      }
      step *= 0.25;
      continue;
    }
    bool accepted = false;
    double fraction = 1.0;
    for (int backtrack = 0; backtrack < max_backtracks && Clock::now() < deadline; ++backtrack) {
      trial_ = solution_ + fraction * direction_;
      clampSequence(trial_, previous);
      const double trial_cost = evaluate(trial_, initial_yaw, previous, &trial_gradient_);
      if (std::isfinite(trial_cost) && trial_cost < cost &&
        trial_cost <= cost + 1e-4 * fraction * slope && trial_gradient_.allFinite())
      {
        direction_ = trial_ - solution_;
        const double curvature =
          (direction_.array() * (trial_gradient_.array() - gradient_.array())).sum();
        step = curvature > 0.0 ?
          std::clamp(direction_.squaredNorm() / curvature, 1e-6, 1.0) : step * fraction;
        solution_.swap(trial_);
        gradient_.swap(trial_gradient_);
        const double improvement = cost - trial_cost;
        cost = trial_cost;
        accepted = true;
        if (improvement <= 1e-10 * (1.0 + cost)) {
          warm_valid_ = true;
          return solution_.row(0).transpose();
        }
        break;
      }
      fraction *= 0.5;
    }
    if (!accepted) {
      if (step <= 1e-6) {
        break;
      }
      step = std::max(1e-6, step * fraction);
    }
  }
  warm_valid_ = true;
  return solution_.row(0).transpose();
}

Control2 terminalApproach(
  const Pose2 & pose, const Pose2 & goal, const Control2 & previous, double dt,
  double max_speed, double max_yaw_rate, double max_accel, double max_yaw_accel,
  double xy_tolerance)
{
  const Control2 delta = checkedDelta(dt, max_accel, max_yaw_accel);
  if (!pose.allFinite() || !goal.allFinite() || !previous.allFinite() || previous.x() < 0.0 ||
    !positive(max_speed) || !positive(max_yaw_rate) || !positive(xy_tolerance))
  {
    throw std::invalid_argument("terminal approach requires finite poses, forward input and positive limits");
  }

  const Control2 offset = goal.head<2>() - pose.head<2>();
  const double distance = std::hypot(offset.x(), offset.y());
  if (!std::isfinite(distance)) {
    throw std::invalid_argument("terminal approach goal offset is not finite");
  }
  Control2 desired = Control2::Zero();
  if (distance > xy_tolerance) {
    const double error = std::remainder(
      std::atan2(offset.y(), offset.x()) - std::remainder(pose.z(), two_pi), two_pi);
    constexpr double forward_heading_limit = 0.35;
    const double align = std::max(0.0, 1.0 - std::abs(error) / forward_heading_limit);
    const double brake_speed = std::sqrt(2.0 * max_accel * (distance - 0.5 * xy_tolerance));
    desired.x() = align * std::min({max_speed, 1.5 * distance, brake_speed});
    desired.y() = std::clamp(2.5 * error, -max_yaw_rate, max_yaw_rate);
  }
  return desired.cwiseMax(previous - delta).cwiseMin(previous + delta);
}

}  // namespace bw_minco_navigation
