"""Time-indexed nonlinear MPC for a forward-only differential drive."""

import operator
import warnings

import numpy as np
from scipy.optimize import minimize


class DifferentialMPC:
    """Track a timed unicycle reference with box and slew constraints.

    The optimization variables are the horizon's (v, w) pairs. Single shooting
    eliminates the equality constraints by integrating the unicycle exactly
    under each constant control. SLSQP is supplied with analytic derivatives.
    """

    def __init__(self, dt=0.08, horizon=12, max_speed=0.9, max_yaw_rate=1.8,
                 max_accel=1.1, max_yaw_accel=5.0):
        self.horizon = operator.index(horizon)
        knobs = np.array([dt, max_speed, max_yaw_rate, max_accel, max_yaw_accel], dtype=float)
        if self.horizon < 1 or not np.all(np.isfinite(knobs) & (knobs > 0)):
            raise ValueError('dt, horizon, and control limits must be positive and finite')
        self.dt = float(dt)
        self._lower = np.array([0.0, -max_yaw_rate])
        self._upper = np.array([max_speed, max_yaw_rate])
        self._max_delta = self.dt * np.array([max_accel, max_yaw_accel])
        if not np.all(np.isfinite(self._max_delta) & (self._max_delta > 0)):
            raise ValueError('per-step control slew limits must be positive and finite')

        self._pose_weight = np.tile([12.0, 12.0, 2.5], (self.horizon + 1, 1))
        self._pose_weight[-1] *= 5.0
        self._input_weight = np.array([1.4, 0.8])
        self._slew_weight = np.array([0.14, 0.06])

        # Difference matrix for consecutive decision pairs. The first-step
        # slew limits are imposed through the box bounds in solve().
        eye = np.eye(2 * self.horizon)
        diff = eye[2:] - eye[:-2]
        jac = np.vstack((diff, -diff))
        limits = np.tile(self._max_delta, 2 * (self.horizon - 1))
        self._slew_constraints = () if self.horizon == 1 else ({
            'type': 'ineq', 'fun': lambda u: limits + jac @ u,
            'jac': lambda u: jac,
        },)
        self.reset()

    def reset(self):
        """Discard the warm start, e.g. when switching goals."""
        self._warm = None

    def _project(self, controls, previous):
        """Make a seed feasible, or remove solver roundoff at active bounds."""
        result = np.empty((self.horizon, 2))
        for k, control in enumerate(controls):
            result[k] = np.clip(control, np.maximum(self._lower, previous - self._max_delta),
                                np.minimum(self._upper, previous + self._max_delta))
            previous = result[k]
        return result

    def _objective(self, flat_controls, initial_yaw, reference, previous):
        u = flat_controls.reshape(self.horizon, 2)
        v, w = u.T
        half_dt = 0.5 * self.dt
        half_turn = half_dt * w
        yaw = np.r_[0.0, np.cumsum(self.dt * w)]
        midpoint = initial_yaw + yaw[:-1] + half_turn
        heading = np.column_stack((np.cos(midpoint), np.sin(midpoint)))
        normal = np.column_stack((-heading[:, 1], heading[:, 0]))

        # Exact arc displacement, including the straight-driving limit.
        sinc = np.sinc(half_turn / np.pi)
        sinc_prime = np.empty_like(half_turn)
        small = np.abs(half_turn) < 1e-3
        a = half_turn[small]
        sinc_prime[small] = a * (-1.0 / 3.0 + a * a / 30.0)
        a = half_turn[~small]
        sinc_prime[~small] = (np.cos(a) - sinc[~small]) / a
        distance = self.dt * v * sinc
        predicted_xy = np.cumsum(distance[:, None] * heading, axis=0)

        # Each input is matched to its own timestamp. Pose at t0 is fixed;
        # pose at tN is terminal and has no additional outgoing input.
        pose_error = np.column_stack((predicted_xy, yaw[1:])) - reference[1:, :3]
        input_error = u - reference[:-1, 3:]
        delta = u - np.vstack((previous, u[:-1]))
        pose_grad = self._pose_weight[1:] * pose_error
        input_grad = self._input_weight * input_error
        slew_grad = self._slew_weight * delta
        cost = (np.sum(pose_error * pose_grad) + np.sum(input_error * input_grad)
                + np.sum(delta * slew_grad))

        # An arc affects every subsequent position. Angular rate also
        # rotates all later arcs; sum those contributions in reverse order.
        xy_adjoint = np.cumsum(pose_grad[::-1, :2], axis=0)[::-1]
        rotation_grad = distance * np.sum(xy_adjoint * normal, axis=1)
        yaw_adjoint = np.cumsum(pose_grad[::-1, 2])[::-1]
        yaw_adjoint[:-1] += np.cumsum(rotation_grad[:0:-1])[::-1]
        input_grad[:, 0] += self.dt * sinc * np.sum(xy_adjoint * heading, axis=1)
        input_grad[:, 1] += self.dt * yaw_adjoint + half_dt * (
            rotation_grad + self.dt * v * sinc_prime * np.sum(xy_adjoint * heading, axis=1))
        input_grad += slew_grad
        input_grad[:-1] -= slew_grad[1:]
        return cost, 2.0 * input_grad.ravel()

    @staticmethod
    def _array(value, shape, name):
        try:
            result = np.asarray(value, dtype=float)
        except (ValueError, TypeError, OverflowError) as exc:
            raise RuntimeError(f'{name} must be a finite array with shape {shape}') from exc
        if result.shape != shape or not np.all(np.isfinite(result)):
            raise RuntimeError(f'{name} must be a finite array with shape {shape}')
        return result

    def solve(self, state, reference, previous_control) -> np.ndarray:
        """Return the first feasible [v, w] command or raise RuntimeError.

        state: current [x, y, yaw].  reference[k]: [x, y, yaw, v, w] at
        t + k*dt for k=0..horizon. After arrival, supply the same final pose
        and zero feedforward in each remaining row. previous_control is the
        last applied [v, w], used to bound the first control change.
        Units are metres, radians and seconds.
        """
        state = self._array(state, (3,), 'state')
        ref = self._array(reference, (self.horizon + 1, 5), 'reference').copy()
        previous = self._array(previous_control, (2,), 'previous_control')
        lower = np.tile(self._lower, (self.horizon, 1))
        upper = np.tile(self._upper, (self.horizon, 1))
        lower[0] = np.maximum(self._lower, previous - self._max_delta)
        upper[0] = np.minimum(self._upper, previous + self._max_delta)
        if np.any(lower[0] > upper[0]):
            self.reset()
            raise RuntimeError('previous_control makes the first input and slew bounds infeasible')

        ref[:, :2] -= state[:2]
        # Use one continuous yaw branch across the preview, anchored at t0.
        ref[:, 2] = np.unwrap(ref[:, 2] - state[2])
        ref[:, 2] -= 2.0 * np.pi * np.floor((ref[0, 2] + np.pi) / (2.0 * np.pi))
        if self._warm is None:
            seed = ref[:-1, 3:]
        else:
            seed = np.vstack((self._warm[1:], ref[-2, 3:]))
        seed = self._project(seed, previous)
        with warnings.catch_warnings():
            # Older SciPy warns about routine trial-step clipping inside SLSQP.
            # Check the returned solution ourselves rather than logging these.
            warnings.filterwarnings(
                'ignore', category=RuntimeWarning,
                message=r'Values in x were outside bounds during a minimize step,.*',
                module=r'scipy\.optimize\._slsqp_py',
            )
            result = minimize(
                self._objective, seed.ravel(), args=(state[2], ref, previous),
                jac=True, method='SLSQP', bounds=list(zip(lower.ravel(), upper.ravel())),
                constraints=self._slew_constraints,
                options={'ftol': 1e-8, 'maxiter': 40, 'disp': False},
            )
        if not result.success or not np.isfinite(result.fun) or not np.all(np.isfinite(result.x)):
            self.reset()
            raise RuntimeError(f'MPC solve failed: {result.message}')

        controls = result.x.reshape(self.horizon, 2)
        feasible = self._project(controls, previous)
        if np.max(np.abs(feasible - controls)) > 1e-7:
            self.reset()
            raise RuntimeError('MPC solver returned an infeasible control sequence')
        self._warm = feasible
        return feasible[0].copy()
