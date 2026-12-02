"""Numerical and closed-loop tests for the timed unicycle controller."""

from types import SimpleNamespace

import numpy as np
import pytest

from bw_minco_navigation import controller
from bw_minco_navigation.controller import DifferentialMPC


def _wrap(angle):
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def _advance(state, command, dt):
    """Integrate a simulated plant independently of the MPC rollout."""
    x, y, yaw = state
    v, w = command
    next_yaw = yaw + w * dt
    if abs(w) < 1e-10:
        dx, dy = dt * v * np.array([np.cos(yaw), np.sin(yaw)])
    else:
        dx = (v / w) * (np.sin(next_yaw) - np.sin(yaw))
        dy = (v / w) * (np.cos(yaw) - np.cos(next_yaw))
    return np.array([x + dx, y + dy, _wrap(next_yaw)])


def test_same_pose_rows_but_different_feedforward_change_control():
    mpc = DifferentialMPC()
    reference = np.zeros((mpc.horizon + 1, 5))
    reference[:, 0] = 0.35 * mpc.dt * np.arange(mpc.horizon + 1)
    reference[:, 3] = 0.35
    previous = np.array([0.35, 0.0])
    baseline = mpc.solve(np.zeros(3), reference, previous)
    np.testing.assert_allclose(baseline, previous, atol=1e-5)

    faster_feedforward = reference.copy()
    faster_feedforward[:, 3:] += [0.25, 0.3]
    mpc.reset()
    faster = mpc.solve(np.zeros(3), faster_feedforward, previous)
    assert faster[0] > baseline[0] + 0.008
    assert faster[1] > baseline[1] + 0.035


def test_hard_speed_and_slew_constraints_include_each_predicted_stage():
    mpc = DifferentialMPC(dt=0.1, max_speed=0.65, max_yaw_rate=1.2,
                          max_accel=0.5, max_yaw_accel=2.0)
    reference = np.tile([5.0, 0.0, 0.0, 5.0, 0.0], (mpc.horizon + 1, 1))
    state = np.zeros(3)
    previous = np.array([0.16, 0.0])
    command = mpc.solve(state, reference, previous)
    assert command.shape == (2,)
    assert command[0] == pytest.approx(0.21, abs=1e-9)
    assert max(mpc._warm[:, 0]) == pytest.approx(0.65, abs=1e-9)
    deltas = np.diff(np.vstack([previous, mpc._warm]), axis=0)
    assert np.all(np.abs(deltas) <= np.array([0.05, 0.2]) + 1e-12)

    reference[:] = [-5.0, 0.0, -1.4, -5.0, -3.0]
    command = mpc.solve(state, reference, np.zeros(2))
    assert command[0] == pytest.approx(0.0, abs=1e-9)
    assert command[1] == pytest.approx(-0.2, abs=1e-9)
    assert min(mpc._warm[:, 1]) == pytest.approx(-1.2, abs=1e-7)
    assert np.all(np.abs(mpc._warm[:, 1]) <= 1.2)


def test_curved_timed_tracking_and_final_pose_hold():
    mpc = DifferentialMPC()
    ramp = np.r_[np.arange(1, 13) / 12, np.ones(28), np.arange(11, -1, -1) / 12]
    controls = np.r_[ramp, np.zeros(45)][:, None] * [0.55, 0.6]
    poses = [np.array([1.2, -0.5, 2.95])]
    for command in controls[:-1]:
        poses.append(_advance(poses[-1], command, mpc.dt))
    reference = np.column_stack((poses, controls))
    assert np.any(np.abs(np.diff(reference[:, 2])) > np.pi)  # yaw crosses the branch cut

    pose = poses[0] + [0.0, -0.13, -0.09]
    previous = np.zeros(2)
    xy_errors, yaw_errors = [], []
    for k in range(len(controls) - mpc.horizon):
        preview = reference[k:k + mpc.horizon + 1]
        command = mpc.solve(pose, preview, previous)
        assert 0.0 <= command[0] <= 0.9
        assert abs(command[1]) <= 1.8
        assert np.all(np.abs(command - previous) <= mpc.dt * np.array([1.1, 5.0]) + 1e-12)
        pose = _advance(pose, command, mpc.dt)
        xy_errors.append(np.linalg.norm(pose[:2] - reference[k + 1, :2]))
        yaw_errors.append(abs(_wrap(pose[2] - reference[k + 1, 2])))
        previous = command

    assert max(xy_errors[30:len(ramp)]) < 0.045
    assert max(yaw_errors[30:len(ramp)]) < 0.065
    assert max(xy_errors[-10:]) < 0.025
    assert max(yaw_errors[-10:]) < 0.01
    np.testing.assert_allclose(previous, 0.0, atol=1e-3)


def test_exact_stationary_hold_and_minimum_horizon():
    mpc = DifferentialMPC(horizon=1)
    pose = np.array([2.0, 3.0, -np.pi])
    reference = np.tile([2.0, 3.0, np.pi, 0.0, 0.0], (2, 1))
    np.testing.assert_allclose(mpc.solve(pose, reference, np.zeros(2)), 0.0, atol=1e-10)


def test_analytic_cost_gradient_at_curved_and_straight_segments():
    mpc = DifferentialMPC(horizon=6)
    rng = np.random.default_rng(21)
    reference = rng.normal(size=(mpc.horizon + 1, 5))
    controls = rng.uniform(-0.9, 0.9, size=2 * mpc.horizon)
    controls[1] = 0.0
    previous = np.array([0.3, -0.4])
    args = (-1.1, reference, previous)
    analytic = mpc._objective(controls, *args)[1]
    directions = 1e-5 * np.eye(len(controls))
    numeric = [(mpc._objective(controls + step, *args)[0]
                - mpc._objective(controls - step, *args)[0]) / 2e-5 for step in directions]
    np.testing.assert_allclose(analytic, numeric, atol=1e-7, rtol=1e-7)


def test_rejects_nonfinite_input_and_inconsistent_previous_control():
    mpc = DifferentialMPC()
    reference = np.zeros((mpc.horizon + 1, 5))
    with pytest.raises(RuntimeError, match='first input and slew bounds infeasible'):
        mpc.solve(np.zeros(3), reference, [0.9, 2.3])
    with pytest.raises(RuntimeError, match='state'):
        mpc.solve([0.0, np.nan, 0.0], reference, np.zeros(2))
    with pytest.raises(RuntimeError, match='reference'):
        mpc.solve(np.zeros(3), reference[:-1], np.zeros(2))
    np.testing.assert_allclose(mpc.solve(np.zeros(3), reference, np.zeros(2)), 0.0, atol=1e-10)


def test_optimizer_failure_raises_and_discards_warm_start(monkeypatch):
    mpc = DifferentialMPC()
    reference = np.zeros((mpc.horizon + 1, 5))
    mpc.solve(np.zeros(3), reference, np.zeros(2))
    assert mpc._warm is not None
    monkeypatch.setattr(controller, 'minimize', lambda *args, **kwargs: SimpleNamespace(
        success=False, message='iteration limit reached',
    ))
    with pytest.raises(RuntimeError, match='iteration limit reached'):
        mpc.solve(np.zeros(3), reference, np.zeros(2))
    assert mpc._warm is None
