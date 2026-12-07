// SPDX-License-Identifier: Apache-2.0
#ifndef BW_MINCO_NAVIGATION__DIFFERENTIAL_MPC_HPP_
#define BW_MINCO_NAVIGATION__DIFFERENTIAL_MPC_HPP_

#include <vector>

#include <Eigen/Core>

namespace bw_minco_navigation
{

using Pose2 = Eigen::Vector3d;     // [x, y, yaw]
using Control2 = Eigen::Vector2d;  // [forward speed, yaw rate]
using MpcReference = Eigen::Matrix<double, Eigen::Dynamic, 5>;

class DifferentialMpc
{
public:
  // SI units; limits must be finite and positive, horizon must be in [1, 128].
  DifferentialMpc(
    double dt, int horizon, double max_speed, double max_yaw_rate, double max_accel,
    double max_yaw_accel);

  // Rows k=0..horizon are [x, y, yaw, v, w] at t+k*dt. The final row has no
  // outgoing input. Use the last applied command for previous. Returns the best
  // feasible first input found within the work budget; invalid/infeasible inputs
  // throw std::invalid_argument. Instances are not safe for concurrent solves.
  Control2 solve(const Pose2 & pose, const MpcReference & reference, const Control2 & previous);
  void reset();

private:
  using Controls = Eigen::Matrix<double, Eigen::Dynamic, 2, Eigen::RowMajor>;

  struct ArcDerivatives
  {
    Pose2 state_cost_gradient;
    Control2 position_by_v;
    Control2 position_by_w;
    Control2 position_by_heading;
  };

  void clampSequence(Controls & controls, const Control2 & previous) const;
  void project(Controls & controls, const Control2 & previous);
  double evaluate(
    const Controls & controls, double initial_yaw, const Control2 & previous,
    Controls * gradient);

  double dt_;
  int horizon_;
  Control2 lower_;
  Control2 upper_;
  Control2 max_delta_;
  bool warm_valid_{false};
  MpcReference reference_;
  Controls solution_, trial_, gradient_, trial_gradient_, direction_;
  Controls box_correction_, slew_correction_;
  std::vector<ArcDerivatives> derivatives_;
};

// Forward-only repositioning, not final yaw alignment. Turns toward the goal
// before advancing and requests a stop inside xy_tolerance. The caller owns
// phase transitions and collision checks. If previous exceeds a correction
// cap, decelerate within slew rather than cutting immediately to the new cap.
Control2 terminalApproach(
  const Pose2 & pose, const Pose2 & goal, const Control2 & previous, double dt,
  double max_speed, double max_yaw_rate, double max_accel, double max_yaw_accel,
  double xy_tolerance);

}  // namespace bw_minco_navigation

#endif  // BW_MINCO_NAVIGATION__DIFFERENTIAL_MPC_HPP_
