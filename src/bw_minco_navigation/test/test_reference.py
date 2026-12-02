import math

import numpy as np
import pytest

from bw_minco_navigation.reference import TimedReference


class AnalyticTrajectory:
    durations = np.array([1.16])

    def evaluate(self, t):
        t = min(max(t, 0.0), self.durations[0])
        return tuple(np.array(row) for row in (
            (t, t * t), (1.0, 2.0 * t), (0.0, 2.0), (0.0, 0.0)))


def test_uses_exact_times_and_analytic_velocities():
    ref = TimedReference.from_minco(AnalyticTrajectory(), 0.05, stop_at_end=False)
    assert ref.times[0] == 0.0
    assert ref.duration == pytest.approx(1.16)
    assert np.all(np.diff(ref.times) <= 0.05 + 1e-9)
    t = 0.3742
    x, y, theta, v, w = ref.horizon(t, 0.08, 1, 0.0)[0]
    np.testing.assert_allclose([x, y, theta, v, w],
                               [t, t*t, math.atan2(2*t, 1), math.hypot(1, 2*t),
                                2/(1 + 4*t*t)], atol=1e-9)


def test_retime_preserves_geometry_and_changes_v_and_omega():
    ref = TimedReference.from_minco(AnalyticTrajectory(), stop_at_end=False)
    slow = ref.retimed(1.6)
    faster_row = ref.horizon(0.73, 0.08, 0, 0.0)[0]
    slower_row = slow.horizon(1.6 * 0.73, 0.08, 0, 0.0)[0]
    np.testing.assert_allclose(faster_row[:3], slower_row[:3], atol=1e-9)
    np.testing.assert_allclose(faster_row[3:] / 1.6, slower_row[3:], atol=1e-9)


def test_stationary_ends_have_finite_heading_and_hold():
    p = [[0.0, 0.0], [-1.0, 0.01]]
    z = np.zeros((2, 2))
    ref = TimedReference([0.0, 2.0], p, z, z, z)
    rows = ref.horizon(0.0, 0.25, 12, -3.12)
    np.testing.assert_allclose(rows[-4:, :2], np.broadcast_to(p[-1], (4, 2)))
    np.testing.assert_allclose(rows[-4:, 3:], 0.0)
    assert np.isfinite(rows).all() and np.max(np.abs(np.diff(rows[:, 2]))) < 0.05
    assert rows[0, 2] < -3.1  # same yaw branch as odometry, not a jump to +pi


def test_rejects_invalid_time_and_terminal_velocity():
    z = np.zeros((2, 2))
    with pytest.raises(ValueError, match='ordered'):
        TimedReference([0.0, 0.0], z, z, z, z)
    with pytest.raises(ValueError, match='terminal hold'):
        TimedReference([0.0, 1.0], z, [[0, 0], [1, 0]], z, z)
