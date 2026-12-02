"""Exact time axis and differential-drive reference derived from MINCO P/V/A."""

import math

import numpy as np
from scipy.interpolate import BPoly


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class TimedReference:
    """Forward-only planar trajectory reconstructed with quintic Hermite interpolation."""

    def __init__(self, times, positions, velocities, accelerations, jerks,
                 *, stop_at_end=True):
        self.times = np.asarray(times, dtype=float).copy()
        if (self.times.ndim != 1 or self.times.size < 2 or
                not np.isfinite(self.times).all() or self.times[0] != 0.0 or
                np.any(np.diff(self.times) <= 0.0)):
            raise ValueError('trajectory needs at least two strictly ordered times starting at zero')
        n = self.times.size
        self.positions, self.velocities, self.accelerations, self.jerks = (
            np.asarray(values, dtype=float).copy()
            for values in (positions, velocities, accelerations, jerks))
        for values in (self.positions, self.velocities, self.accelerations, self.jerks):
            if values.shape != (n, 2) or not np.isfinite(values).all():
                raise ValueError('each trajectory sample must carry finite 2D P/V/A/J')
        self.stop_at_end = bool(stop_at_end)
        if self.stop_at_end and max(np.linalg.norm(self.velocities[-1]),
                                    np.linalg.norm(self.accelerations[-1])) > 1e-5:
            raise ValueError('a terminal hold requires zero terminal velocity and acceleration')
        self.duration = float(self.times[-1])
        self._p = BPoly.from_derivatives(
            # SciPy 1.8's Bernstein evaluator needs a writable knot buffer.
            # Keep it separate from the public read-only timestamps below.
            self.times.copy(),
            np.stack((self.positions, self.velocities, self.accelerations), axis=1),
            extrapolate=False)
        self._v = self._p.derivative(1)
        self._a = self._p.derivative(2)
        for arr in (self.times, self.positions, self.velocities, self.accelerations, self.jerks):
            arr.setflags(write=False)

    @classmethod
    def from_minco(cls, traj, sample_dt=0.05, *, stop_at_end=True):
        if not math.isfinite(sample_dt) or sample_dt <= 1e-3:
            raise ValueError('sample_dt must exceed 1 ms')
        knots = np.r_[0.0, np.cumsum(traj.durations)]
        # Every original piece boundary is preserved. Each Hermite interpolation
        # interval then belongs to one quintic, with no straddling at knots.
        times = np.concatenate([
            np.linspace(a, b, int(math.ceil((b - a) / sample_dt)) + 1)[:-1]
            for a, b in zip(knots[:-1], knots[1:])
        ] + [knots[-1:]])
        times = np.rint(times * 1e9) / 1e9  # same nanosecond resolution as the ROS wire
        p, v, a, j = np.asarray([traj.evaluate(t) for t in times]).transpose(1, 0, 2)
        return cls(times, p, v, a, j, stop_at_end=stop_at_end)

    def retimed(self, scale):
        """Scale execution time, retaining exactly the same spatial curve."""
        if not math.isfinite(scale) or scale <= 0.0:
            raise ValueError('retiming scale must be positive and finite')
        return TimedReference(self.times * scale, self.positions, self.velocities / scale,
                              self.accelerations / scale**2, self.jerks / scale**3,
                              stop_at_end=self.stop_at_end)

    def horizon(self, t, dt, horizon, current_yaw):
        """Rows are [x, y, unwrapped heading, forward speed, angular velocity]."""
        if not (math.isfinite(t) and math.isfinite(dt) and dt > 0 and
                math.isfinite(current_yaw) and isinstance(horizon, int) and horizon >= 0):
            raise ValueError('invalid horizon time, size or heading')
        query = t + np.arange(horizon + 1) * dt
        ts = np.clip(query, 0.0, self.duration)
        pos, vel, acc = self._p(ts), self._v(ts), self._a(ts)
        speed = np.linalg.norm(vel, axis=1)
        ref = np.column_stack((pos, np.zeros((len(ts), 3))))
        yaw = current_yaw
        for k, sample_t in enumerate(ts):
            if speed[k] > 1e-4:
                raw = math.atan2(vel[k, 1], vel[k, 0])
            else:
                # At standing endpoints the tangent is undefined. Sample the
                # limiting direction from within the moving interval; keep the
                # previous branch if this section really is stationary.
                inward = min(0.025, self.duration / 8.0)
                probe = min(self.duration, sample_t + inward)
                if sample_t >= self.duration - inward:
                    probe = max(0.0, sample_t - inward)
                tangent = self._v(probe)
                raw = (math.atan2(tangent[1], tangent[0])
                       if np.linalg.norm(tangent) > 1e-5 else yaw)
            yaw += wrap_angle(raw - yaw)
            ref[k, 2] = yaw
            if query[k] < 0.0 or query[k] > self.duration:
                continue
            ref[k, 3] = speed[k]
            if speed[k] > 1e-4:
                ref[k, 4] = (vel[k, 0] * acc[k, 1] - vel[k, 1] * acc[k, 0]) / speed[k]**2
        return ref
