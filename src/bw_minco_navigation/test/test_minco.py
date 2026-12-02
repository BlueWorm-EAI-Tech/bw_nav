"""Standalone MINCO tests; no ROS graph or package installation required."""

import numpy as np
from numpy.polynomial import polynomial as poly
import pytest

from bw_minco_navigation.minco import (
    MincoTrajectory,
    _HERMITE,
    _KnotSolve,
    _ReducedProblem,
    _acceptance,
    optimize_minco,
)


def _samples(trajectory, count=1001):
    return np.asarray([
        trajectory.evaluate(t) for t in np.linspace(0., trajectory.duration, count)
    ]).transpose(1, 0, 2)


def _yaw_rate(velocity, acceleration):
    speed_squared = np.sum(velocity ** 2, axis=-1)
    cross = velocity[:, 0] * acceleration[:, 1] - velocity[:, 1] * acceleration[:, 0]
    off_stop = speed_squared > 1.e-15
    return np.abs(cross[off_stop]) / speed_squared[off_stop]


def test_single_quintic_is_minimum_jerk_with_positive_optimized_time():
    start = np.array([2., -1.])
    displacement = np.array([1., .2])
    trajectory = optimize_minco([start, start + displacement])
    assert isinstance(trajectory, MincoTrajectory)
    assert isinstance(trajectory.duration, float)
    assert trajectory.durations.shape == (1,)
    assert trajectory.duration > 0.
    u = .37
    value = trajectory.evaluate(u * trajectory.duration)
    shape = np.array([0., 0., 0., 10., -15., 6.])
    for order, derivative in enumerate(value):
        expected = (poly.polyval(u, poly.polyder(shape, m=order)) * displacement /
                    trajectory.duration ** order)
        if order == 0:
            expected += start
        assert derivative.shape == (2,)
        np.testing.assert_allclose(derivative, expected, atol=1.e-12)

    np.testing.assert_allclose(trajectory.evaluate(-50.), trajectory.evaluate(0.))
    np.testing.assert_allclose(trajectory.evaluate(np.inf), trajectory.evaluate(trajectory.duration))
    with pytest.raises(ValueError, match='NaN'):
        trajectory.evaluate(np.nan)


def test_nonzero_endpoint_pva_and_c4_continuity():
    guide = np.array([[11., -4.], [11.9, -3.8], [12.8, -3.5], [14., -3.6]])
    start_v, start_a = [.20, .04], [.05, .03]
    goal_v, goal_a = [.22, -.04], [-.06, .02]
    trajectory = optimize_minco(guide, start_velocity=start_v, start_acceleration=start_a,
                                goal_velocity=goal_v, goal_acceleration=goal_a)
    np.testing.assert_allclose(trajectory.evaluate(0.)[:3], [guide[0], start_v, start_a],
                               atol=2.e-12)
    np.testing.assert_allclose(trajectory.evaluate(trajectory.duration)[:3],
                               [guide[-1], goal_v, goal_a], atol=2.e-12)
    assert np.all(trajectory.durations > 0.)
    assert trajectory.duration == np.sum(trajectory.durations)
    c = trajectory._coefficients
    times = trajectory.durations
    guide_deviation = np.linalg.norm(c[1:, 0] + guide[0] - guide[1:-1], axis=1)
    np.testing.assert_array_less(1.e-3, guide_deviation)
    for i in range(len(times) - 1):
        for order in range(5):
            left = poly.polyval(1., poly.polyder(c[i], m=order)) / times[i] ** order
            right = poly.polyval(0., poly.polyder(c[i + 1], m=order)) / times[i + 1] ** order
            np.testing.assert_allclose(left, right, atol=3.e-11)


def test_unequal_piece_durations_still_interpolate_fixed_knots_and_are_c4():
    points = np.array([[0., 0.], [.10, .01], [.20, -.10], [.25, .24], [2., .3]])
    times = np.array([.19, .65, 2.8, 1.3])
    boundary = np.array([[[.1, .2], [0., 0.]], [[-.1, .2], [.2, -.2]]])
    c = _HERMITE @ _KnotSolve(points, times, boundary).y
    np.testing.assert_allclose(c[:, 0], points[:-1], atol=2.e-12)
    np.testing.assert_allclose(c.sum(axis=1), points[1:], atol=2.e-12)
    for i in range(len(times) - 1):
        for order in range(1, 5):
            left = poly.polyval(1., poly.polyder(c[i], m=order)) / times[i] ** order
            right = poly.polyval(0., poly.polyder(c[i + 1], m=order)) / times[i + 1] ** order
            np.testing.assert_allclose(left, right, atol=2.e-9)


@pytest.mark.parametrize('boundary', [
    np.array([[[.2, .3], [.1, -.1]], [[.2, .1], [-.1, .1]]]),
    np.array([[[0., 0.], [0., 0.]], [[0., 0.], [-.1, .1]]]),
])
def test_analytic_reduced_gradient_with_active_penalties(boundary):
    guide = np.array([[0., 0.], [.9, 0.], [1.9, .6], [3., .65], [4., 0.], [5., 0.]])
    problem = _ReducedProblem(guide, boundary, np.array([[2.1, .4, .36]]),
                              .65, [.42, .65, .5])
    initial = problem.initial(guide)
    x = initial + np.linspace(-.1, .13, len(initial))
    value, gradient = problem.objective(x, 2.5)
    assert np.isfinite(value)
    eps = 2.e-6
    numeric = np.array([
        (problem.objective(x + step, 2.5)[0] - problem.objective(x - step, 2.5)[0]) / (2 * eps)
        for step in eps * np.eye(len(x))
    ])
    np.testing.assert_allclose(gradient, numeric, atol=2.e-5, rtol=2.e-6)


def test_s_route_with_obstacle_and_default_limits():
    guide = [[0., 0.], [.9, 0.], [1.9, .6], [3., .65], [4., 0.], [5., 0.]]
    obstacle = (2.1, 0., .24)
    trajectory = optimize_minco(guide, obstacles=iter([obstacle]))
    position, velocity, acceleration, _ = _samples(trajectory)
    assert np.all(np.diff(position[:, 0]) > 0.)
    assert .5 < np.max(position[:, 1]) < 1.
    assert 5. < trajectory.duration < 12.
    assert np.min(np.linalg.norm(position - obstacle[:2], axis=1)) > obstacle[2] + .12
    assert np.max(np.linalg.norm(velocity, axis=1)) <= .9
    assert np.max(np.linalg.norm(acceleration, axis=1)) <= 1.1
    assert np.max(_yaw_rate(velocity, acceleration)) <= 1.8


def test_custom_motion_limits_reshape_and_retime_the_path():
    guide = [[0., 0.], [.9, 0.], [1.9, .6], [3., .65], [4., 0.], [5., 0.]]
    speed, acceleration, yaw = .45, .35, .40
    trajectory = optimize_minco(guide, max_speed=speed, max_accel=acceleration, max_yaw_rate=yaw)
    _, v, a, _ = _samples(trajectory)
    assert trajectory.duration >= 5. / speed
    assert np.max(np.linalg.norm(v, axis=1)) <= speed
    assert np.max(np.linalg.norm(a, axis=1)) <= acceleration
    assert np.max(_yaw_rate(v, a)) <= yaw


def test_two_point_guide_can_detour_around_an_obstacle_on_the_chord():
    trajectory = optimize_minco([[0., 0.], [4., 0.]], obstacles=[(2., 0., .38)], clearance=.17)
    position, velocity, acceleration, _ = _samples(trajectory)
    assert len(trajectory.durations) == 2
    assert np.min(np.linalg.norm(position - [2., 0.], axis=1)) >= .55
    assert np.max(np.abs(position[:, 1])) >= .55
    assert np.max(np.linalg.norm(velocity, axis=1)) <= .9
    assert np.max(np.linalg.norm(acceleration, axis=1)) <= 1.1
    assert np.max(_yaw_rate(velocity, acceleration)) <= 1.8


def test_yaw_acceptance_includes_limiting_tangent_rates_at_stops():
    guide = np.array([[0., 0.], [1., .1], [2., -.2]])
    boundary = np.zeros((2, 2, 2))
    problem = _ReducedProblem(guide, boundary, np.empty((0, 3)), .65, [.9, 1.1, 1.8])
    times = np.array([1.5, 1.25])
    c = _HERMITE @ _KnotSolve(guide, times, boundary).y
    maxima, _, tangent_ok = _acceptance(problem, c, times)
    assert tangent_ok
    # For V=A=0 at the endpoint, cross(J, snap)/(3*|J|**2) is the
    # one-sided limit of cross(V, A)/|V|**2. Both signs are covered.
    for i, u in [(0, 0.), (-1, 1.)]:
        jerk = poly.polyval(u, poly.polyder(c[i], m=3)) / times[i] ** 3
        snap = poly.polyval(u, poly.polyder(c[i], m=4)) / times[i] ** 4
        limiting_yaw = abs(jerk[0] * snap[1] - jerk[1] * snap[0]) / (3 * (jerk @ jerk))
        assert limiting_yaw > 1.e-3
        assert maxima[2] >= limiting_yaw - 2.e-12
    trajectory = MincoTrajectory(times, c, guide[0])
    _, velocity, acceleration, _ = _samples(trajectory)
    assert maxima[2] >= np.max(_yaw_rate(velocity, acceleration)) - 2.e-10


@pytest.mark.parametrize(('guide', 'kwargs', 'message'), [
    ([[0., 0.]], {}, 'at least two'),
    ([[0., 0.], [0., 0.]], {}, 'distinct'),
    ([[0., np.nan], [1., 0.]], {}, 'finite XY'),
    ([[0., 0.], [1., 0.]], {'goal_velocity': [1.]}, 'goal_velocity'),
    ([[0., 0.], [1., 0.]], {'start_velocity': [1., 0.]}, 'kinematic limit'),
    ([[0., 0.], [1., 0.]], {'goal_acceleration': [1.2, 0.]}, 'kinematic limit'),
    ([[0., 0.], [1., 0.]], {'start_velocity': [.2, 0.], 'start_acceleration': [0., .7]},
     'kinematic limit'),
    ([[0., 0.], [1., 0.]], {'clearance': -.1}, 'clearance'),
    ([[0., 0.], [1., 0.]], {'max_accel': 0.}, 'must be positive'),
    ([[0., 0.], [1., 0.]], {'obstacles': [(0., 0., -.1)]}, 'radius'),
    ([[0., 0.], [1., 0.]], {'obstacles': [(1., .1, .05)]}, 'fixed endpoint'),
])
def test_invalid_or_statically_infeasible_input_is_rejected(guide, kwargs, message):
    with pytest.raises(ValueError, match=message):
        optimize_minco(guide, **kwargs)


def test_infeasible_candidate_is_not_returned():
    # At the speed limit, a positive outward slope of speed at t=0
    # necessarily violates the limit immediately after the endpoint.
    with pytest.raises(RuntimeError, match='no feasible trajectory'):
        optimize_minco([[0., 0.], [2., 0.]], start_velocity=(.9, 0.),
                       start_acceleration=(.6, 0.))
