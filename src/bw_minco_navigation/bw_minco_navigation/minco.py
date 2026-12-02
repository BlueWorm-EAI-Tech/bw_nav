"""Reduced minimum-jerk quintics for a forward differential-drive robot.

This module is independent of ROS. Coordinates and derivative limits are in SI
units; obstacles are discs in the same frame as the guide waypoints.
"""

from dataclasses import dataclass
from math import factorial

import numpy as np
from numpy.polynomial import polynomial as poly
from scipy.linalg import cholesky_banded, cho_solve_banded
from scipy.optimize import minimize


def _basis(u, order):
    """Rows evaluate d**order/du**order of ascending monomials on [0, 1]."""
    u = np.atleast_1d(u)
    out = np.zeros((u.size, 6))
    for k in range(order, 6):
        out[:, k] = factorial(k) / factorial(k - order) * u ** (k - order)
    return out


# A local Hermite vector is (p0, T*v0, T**2*a0, p1, T*v1, T**2*a1).
_POWERS = np.array([0, 1, 2, 0, 1, 2])
_HERMITE = np.linalg.inv(np.vstack([
    _basis(u, order) for u in (0., 1.) for order in range(3)
]))
_GAUSS, _WEIGHTS = np.polynomial.legendre.leggauss(20)
_NODES = (_GAUSS + 1.) / 2.
_WEIGHTS = _WEIGHTS / 2.
_D3 = _basis(_NODES, 3) @ _HERMITE
_JERK = _D3.T @ (_WEIGHTS[:, None] * _D3)


def _cross(a, b):
    return a[..., 0] * b[..., 1] - a[..., 1] * b[..., 0]


@dataclass(frozen=True, eq=False)
class MincoTrajectory:
    """Quintic pieces on normalized time, evaluated in physical time."""

    durations: np.ndarray
    _coefficients: np.ndarray
    _origin: np.ndarray

    def __post_init__(self):
        for name in ('durations', '_coefficients', '_origin'):
            value = np.array(getattr(self, name), dtype=float, copy=True)
            value.setflags(write=False)
            object.__setattr__(self, name, value)
        ends = np.r_[0., np.cumsum(self.durations)]
        ends.setflags(write=False)
        object.__setattr__(self, '_ends', ends)

    @property
    def duration(self):
        """Total duration in seconds."""
        return float(self._ends[-1])

    def evaluate(self, t):
        """Return (position, velocity, acceleration, jerk) at scalar time t.

        Times outside the domain are clamped to an endpoint; derivatives are
        those of the spline at that endpoint, not of a constant extension.
        """
        t = float(t)
        if np.isnan(t):
            raise ValueError('time must not be NaN')
        t = float(np.clip(t, 0., self.duration))
        i = min(np.searchsorted(self._ends, t, side='right') - 1,
                len(self.durations) - 1)
        dt = self.durations[i]
        u = np.clip((t - self._ends[i]) / dt, 0., 1.)
        c = self._coefficients[i]
        return tuple(
            _basis(u, k)[0] @ c / dt ** k + (self._origin if k == 0 else 0.)
            for k in range(4)
        )


class _KnotSolve:
    """Eliminate internal V/A by minimizing integrated squared jerk.

    P/V/A match by construction. Stationarity under arbitrary internal knot
    acceleration and velocity variations gives continuity of jerk and snap,
    respectively (integration by parts). The two DOFs per internal knot only
    couple adjacent knots, giving a symmetric band with half-width three.
    """

    def __init__(self, points, times, boundary):
        n = len(times)
        self.scale = times[:, None] ** _POWERS
        self.inv_t5 = times ** -5
        self.indices = indices = 2 * np.arange(n)[:, None] + np.array([-2, -1, 0, 1])
        self.active = active = (indices >= 0) & (indices < 2 * (n - 1))
        self.slots = slots = np.array([1, 2, 4, 5])
        phys = np.zeros((n, 6, 2))
        phys[:, 0] = points[:-1]
        phys[:, 3] = points[1:]
        phys[0, 1:3] = boundary[0]
        phys[-1, 4:6] = boundary[1]
        y = phys * self.scale[..., None]
        if n > 1:
            scales = self.scale[:, slots]
            h0 = _JERK[np.ix_(slots, slots)]
            local_h = (self.inv_t5[:, None, None] * h0 *
                       scales[:, :, None] * scales[:, None, :])
            band = np.zeros((4, 2 * (n - 1)))
            for row in range(4):
                for col in range(row + 1):
                    keep = active[:, row] & active[:, col]
                    np.add.at(band[row - col], indices[keep, col], local_h[keep, row, col])
            # Symmetric Jacobi scaling reduces unit/duration disparities.
            self.diagonal = diag = 1. / np.sqrt(band[0])
            for k in range(4):
                if k < diag.size:
                    band[k, :diag.size - k] *= diag[:diag.size - k] * diag[k:]
            self.factor = cholesky_banded(band, lower=True, check_finite=False)
            y += self.lift(self.solve(-self.project(self.jerk_gradient(y))))
        self.y = y

    def jerk_gradient(self, y):
        """Half the derivative of the squared-jerk integral w.r.t. y."""
        return self.inv_t5[:, None, None] * (_JERK @ y)

    def project(self, dy):
        """Map normalized Hermite sensitivities to the shared physical V/A."""
        result = np.zeros((2 * (len(self.scale) - 1), 2))
        local = dy[:, self.slots] * self.scale[:, self.slots, None]
        np.add.at(result, self.indices[self.active], local[self.active])
        return result

    def lift(self, w):
        """Perturb each local Hermite vector using its shared physical V/A."""
        local = np.zeros(self.indices.shape + (2,))
        local[self.active] = w[self.indices[self.active]]
        result = np.zeros((len(self.scale), 6, 2))
        result[:, self.slots] = local * self.scale[:, self.slots, None]
        return result

    def solve(self, rhs):
        d = self.diagonal[:, None]
        return d * cho_solve_banded((self.factor, True), d * rhs, check_finite=False)


def _tangent_maps(n, boundary):
    """Linear maps from quintic coefficients to deflated tangent polynomials.

    If an endpoint is at rest, its normalized velocity has a known factor u
    or (1-u), repeated for zero acceleration. Divide it out: the positive
    scalar factor does not affect heading. Unlike an epsilon in the yaw-rate
    denominator, this enforces the one-sided yaw rate right up to a stop.
    """
    maps = []
    for i in range(n):
        left = 0
        right = 0
        if i == 0 and not np.any(boundary[0, 0]):
            left = 2 if not np.any(boundary[0, 1]) else 1
        if i == n - 1 and not np.any(boundary[1, 0]):
            right = 2 if not np.any(boundary[1, 1]) else 1
        mapping = np.eye(6)[1:] * np.arange(1, 6)[:, None]
        for _ in range(right):
            mapping = -np.cumsum(mapping[:0:-1], axis=0)[::-1]
        mapping = mapping[left:]
        maps.append(mapping)
    return maps


def _node_basis(mapping, nodes, order=0):
    powers = np.arange(order, len(mapping))
    values = nodes[:, None] ** (powers - order)
    if order:
        values *= powers
    return values @ mapping[order:]


class _ReducedProblem:
    def __init__(self, guide, boundary, obstacles, cruise, limits):
        self.guide = guide
        self.boundary = boundary
        self.obstacles = obstacles
        self.limits = np.asarray(limits)
        lengths = np.linalg.norm(np.diff(guide, axis=0), axis=1)
        characteristic = max(.04, float(np.median(lengths)))
        self.ref_times = ref = np.maximum(.15, lengths / cruise)
        ref[0] *= 1.45
        ref[-1] *= 1.45 if len(ref) > 1 else 1.18
        lower = min(.2, max(.04, .12 * float(np.median(ref))))
        self.bounds = [(None, None)] * (2 * (len(guide) - 2)) + list(zip(
            np.log(lower / ref), np.log(np.maximum(3., 8. * ref) / ref)
        ))
        self.maps = _tangent_maps(len(ref), boundary)
        self.tangent_floor_sq = (1.e-7 * characteristic) ** 2
        self.pos_basis = _basis(_NODES, 0) @ _HERMITE
        self.vel_basis = _basis(_NODES, 1) @ _HERMITE
        self.acc_basis = _basis(_NODES, 2) @ _HERMITE
        self.tangent_basis = np.array([
            _node_basis(mapping, _NODES) @ _HERMITE for mapping in self.maps
        ])
        self.tangent_derivative_basis = np.array([
            _node_basis(mapping, _NODES, 1) @ _HERMITE for mapping in self.maps
        ])

    def parameters(self, x):
        points = self.guide.copy()
        points[1:-1] = x[:-len(self.ref_times)].reshape(-1, 2)
        return points, self.ref_times * np.exp(x[-len(self.ref_times):])

    def initial(self, points):
        return np.r_[points[1:-1].ravel(), np.zeros(len(self.ref_times))]

    def objective(self, x, stiffness=1.):
        """Value and analytic gradient in internal position / log time."""
        points, times = self.parameters(x)
        ks = _KnotSolve(points, times, self.boundary)
        y = ks.y
        jhalf = ks.jerk_gradient(y)
        jerk = np.sum(y * jhalf, axis=(1, 2))
        jerk_weight, guide_weight, timing_weight = .035, 9., .32
        offset = points[1:-1] - self.guide[1:-1]
        ratio = times / self.ref_times
        value = (jerk_weight * jerk.sum() + times.sum() +
                 timing_weight * np.sum((ratio - 1.) ** 2) + guide_weight * np.sum(offset ** 2))
        # Accumulate penalties separately; the jerk term is already stationary
        # with respect to the eliminated internal velocities/accelerations.
        penalty = np.zeros((len(times), _NODES.size))
        dy = np.zeros_like(y)
        dt = 1. + 2. * timing_weight * (ratio - 1.) / self.ref_times
        dt -= 5. * jerk_weight * jerk / times
        measure = times[:, None] * _WEIGHTS
        for order, basis, limit, weight in zip(
            (1, 2), (self.vel_basis, self.acc_basis), self.limits[:2], (24., 14.)
        ):
            rate_scale = (times ** order * .97 * limit)[:, None, None]
            kinematic = (basis @ y) / rate_scale
            norm_sq = np.sum(kinematic ** 2, axis=2)
            excess = np.maximum(norm_sq - 1., 0.)
            weight *= stiffness
            penalty += weight * excess ** 2
            dkin = 4. * weight * measure * excess
            dy += basis.T @ ((dkin[..., None] * kinematic) / rate_scale)
            dt -= order * np.sum(dkin * norm_sq, axis=1) / times

        tangent = self.tangent_basis @ y
        tangent_u = self.tangent_derivative_basis @ y
        raw_denom = np.sum(tangent ** 2, axis=2)
        denom = np.maximum(raw_denom, self.tangent_floor_sq)
        angular_scale = (.94 * self.limits[2] * times)[:, None]
        yaw = _cross(tangent, tangent_u) / (denom * angular_scale)
        excess_yaw = np.maximum(np.abs(yaw) - 1., 0.)
        weight = 18. * stiffness
        penalty += weight * excess_yaw ** 2
        dyaw = 2. * weight * measure * excess_yaw * np.sign(yaw)
        dcross = dyaw / (denom * angular_scale)
        tangent_grad = dcross[..., None] * tangent_u[..., ::-1] * np.array([1., -1.])
        tangent_grad -= (
            2. * dyaw * yaw * (raw_denom > self.tangent_floor_sq) / denom
        )[..., None] * tangent
        tangent_u_grad = dcross[..., None] * tangent[..., ::-1] * np.array([-1., 1.])
        dy += self.tangent_basis.swapaxes(1, 2) @ tangent_grad
        dy += self.tangent_derivative_basis.swapaxes(1, 2) @ tangent_u_grad
        dt -= np.sum(dyaw * yaw, axis=1) / times

        if len(self.obstacles):
            pos = self.pos_basis @ y
            delta = pos[:, :, None, :] - self.obstacles[:, :2]
            dist = np.sqrt(np.sum(delta ** 2, axis=3) + 1.e-20)
            radii = self.obstacles[:, 2]
            length = np.maximum(.15, radii)
            excess = np.maximum((radii + .035 - dist) / length, 0.)
            weight = 95. * stiffness
            penalty += weight * np.sum(excess ** 2, axis=2)
            dp = -2. * weight * measure[..., None] * excess / (length * dist)
            dy += self.pos_basis.T @ np.sum(dp[..., None] * delta, axis=2)

        value += np.sum(measure * penalty)
        dt += penalty @ _WEIGHTS
        dy += 2. * jerk_weight * jhalf
        if len(times) > 1:
            # Differentiate the eliminated DOFs implicitly. One adjoint solve
            # gives the entire parameter gradient, not one solve per variable.
            adj = ks.lift(ks.solve(ks.project(dy)))
            dy -= ks.jerk_gradient(adj)
            dt += np.sum(jhalf * adj * (5 - _POWERS)[None, :, None], axis=(1, 2)) / times
        dt += np.sum(dy * y * _POWERS[None, :, None], axis=(1, 2)) / times
        dq = dy[:-1, 3] + dy[1:, 0] + 2. * guide_weight * offset
        return float(value), np.r_[dq.ravel(), dt * times]


def _squared_norm(coefficients):
    return poly.polyadd(poly.polymul(coefficients[:, 0], coefficients[:, 0]),
                        poly.polymul(coefficients[:, 1], coefficients[:, 1]))


def _unit_roots(coefficients):
    magnitude = np.max(np.abs(coefficients))
    if magnitude == 0.:
        return np.empty(0)
    normalized = poly.polytrim(coefficients / magnitude, tol=1.e-13)
    roots = poly.polyroots(normalized)
    real = roots.real
    return real[(np.abs(roots.imag) < 1.e-7) & (real > 0.) & (real < 1.)]


def _acceptance(problem, coefficients, times):
    """Dense checks plus real stationary points of the constraint polynomials."""
    maxima = np.zeros(3)
    gap = np.inf
    tangent_ok = True
    dense = np.linspace(0., 1., 257)
    for c, t, tangent_map in zip(coefficients, times, problem.maps):
        for j, rate in enumerate((1, 2)):
            dc = poly.polyder(c, m=rate) / t ** rate
            roots = _unit_roots(poly.polyder(_squared_norm(dc)))
            values = poly.polyval(np.r_[dense, roots], dc).T
            maxima[j] = max(maxima[j], np.max(np.linalg.norm(values, axis=1)))

        tangent = tangent_map @ c
        tangent_u = poly.polyder(tangent)
        s = _squared_norm(tangent)
        num = poly.polysub(poly.polymul(tangent[:, 0], tangent_u[:, 1]),
                          poly.polymul(tangent[:, 1], tangent_u[:, 0]))
        extrema = poly.polysub(poly.polymul(poly.polyder(num), s),
                              poly.polymul(num, poly.polyder(s)))
        # Check even the isolated zero/near-zero tangents between grid points.
        u = np.r_[dense, _unit_roots(poly.polyder(s)), _unit_roots(extrema)]
        w = poly.polyval(u, tangent).T
        wprime = poly.polyval(u, tangent_u).T
        s_val = np.sum(w ** 2, axis=1)
        tangent_ok &= bool(np.all(s_val > problem.tangent_floor_sq))
        yaw = np.abs(_cross(w, wprime)) / (t * np.maximum(s_val, problem.tangent_floor_sq))
        maxima[2] = max(maxima[2], np.max(yaw))

        for cx, cy, radius in problem.obstacles:
            delta = c.copy()
            delta[0] -= (cx, cy)
            roots = _unit_roots(poly.polyder(_squared_norm(delta)))
            values = poly.polyval(np.r_[dense, roots], delta).T
            gap = min(gap, float(np.min(np.linalg.norm(values, axis=1))) - radius)
    return maxima, gap, tangent_ok


def _detour_seed(guide, obstacles, side):
    """Break the symmetry of a straight guess intersecting a disc."""
    seed = guide.copy()
    segments = np.diff(guide, axis=0)
    lengths = np.linalg.norm(segments, axis=1)
    arclength = np.r_[0., np.cumsum(lengths)]
    directions = segments / lengths[:, None]
    for cx, cy, radius in obstacles:
        offset = np.array([cx, cy]) - guide[:-1]
        along = np.clip(np.sum(offset * directions, axis=1), 0., lengths)
        perp = offset - along[:, None] * directions
        distances = np.linalg.norm(perp, axis=1)
        i = int(np.argmin(distances))
        if distances[i] > radius + .15:
            continue
        normal = directions[i, ::-1] * np.array([-1., 1.])
        relative = arclength[1:-1] - (arclength[i] + along[i])
        falloff = np.exp(-.5 * (relative / max(radius + .20, lengths[i] / 2.)) ** 2)
        if falloff.size:
            falloff /= max(np.max(falloff), .01)
        seed[1:-1] += (side * (radius + .20) + perp[i] @ normal) * falloff[:, None] * normal
    return seed


def _finite_array(value, shape, name):
    try:
        out = np.asarray(value, dtype=float)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError(f'{name} must be numeric') from exc
    if out.shape != shape or not np.isfinite(out).all():
        raise ValueError(f'{name} must have shape {shape} and contain finite numbers')
    return out


def optimize_minco(waypoints, *, start_velocity=(0., 0.), goal_velocity=(0., 0.),
                   start_acceleration=(0., 0.), goal_acceleration=(0., 0.),
                   obstacles=(), cruise_speed=0.65, max_speed=0.9, max_accel=1.1,
                   max_yaw_rate=1.8, clearance=0.12):
    """Fit a collision-free, time-parameterized 2-D MINCO trajectory.

    Endpoints and their P/V/A are fixed; internal waypoint positions are soft
    guides, not interpolated inputs. L-BFGS-B optimizes their XY and positive
    segment times, trading squared jerk, traversal time and guide deviation
    against integrated obstacle and kinematic penalties. The limits bound
    forward speed, Cartesian acceleration magnitude (thus longitudinal
    acceleration too), and the heading rate of the velocity tangent, including
    its one-sided limits at stopped endpoints. ``clearance`` inflates each
    obstacle's radius; include the robot footprint radius in it if needed.

    Raises ValueError for invalid inputs or impossible fixed endpoint data,
    RuntimeError if the local optimizer cannot find a trajectory that passes
    the clearance and kinematic checks. This is not a global path search.
    """
    try:
        guide = np.asarray(waypoints, dtype=float)
        obs = np.asarray(tuple(obstacles), dtype=float)
    except (TypeError, ValueError, OverflowError) as exc:
        raise ValueError('waypoints and obstacles must be numeric rows') from exc
    if guide.ndim != 2 or guide.shape[1] != 2 or len(guide) < 2 or not np.isfinite(guide).all():
        raise ValueError('waypoints must be at least two finite XY pairs')
    if not obs.size and obs.shape == (0,):
        obs = np.empty((0, 3))
    if obs.ndim != 2 or obs.shape[1] != 3 or not np.isfinite(obs).all() or np.any(obs[:, 2] < 0.):
        raise ValueError('obstacles must be finite (cx, cy, radius) rows with radius >= 0')
    params = _finite_array((cruise_speed, max_speed, max_accel, max_yaw_rate, clearance),
                           (5,), 'speed, acceleration, yaw-rate and clearance settings')
    cruise, speed, accel, yaw, clearance = params
    if np.any(params[:4] <= 0.) or clearance < 0.:
        raise ValueError('speed, acceleration and yaw-rate must be positive; clearance >= 0')
    limits = np.array([speed, accel, yaw])
    boundary = np.array([
        [_finite_array(start_velocity, (2,), 'start_velocity'),
         _finite_array(start_acceleration, (2,), 'start_acceleration')],
        [_finite_array(goal_velocity, (2,), 'goal_velocity'),
         _finite_array(goal_acceleration, (2,), 'goal_acceleration')],
    ])
    v, a = boundary[:, 0], boundary[:, 1]
    v_sq = np.sum(v ** 2, axis=1)
    boundary_yaw = np.divide(np.abs(_cross(v, a)), v_sq,
                             out=np.zeros(2), where=v_sq > 0.)
    if (np.any(v_sq > speed ** 2 * (1. + 1.e-12)) or
            np.any(np.linalg.norm(a, axis=1) > accel * (1. + 1.e-12)) or
            np.any(boundary_yaw > yaw * (1. + 1.e-12))):
        raise ValueError('fixed endpoint derivatives exceed a kinematic limit')
    origin = guide[0].copy()
    guide = guide - origin
    if np.any(np.linalg.norm(np.diff(guide, axis=0), axis=1) <= 1.e-8):
        raise ValueError('consecutive waypoints must be distinct')
    obs = obs.copy()
    obs[:, :2] -= origin
    obs[:, 2] += clearance
    if np.any(np.linalg.norm(guide[[0, -1], None] - obs[:, :2], axis=2) < obs[:, 2]):
        raise ValueError('a fixed endpoint is inside an inflated obstacle')

    # A single constant-rest quintic is straight. Add a free middle knot if a
    # two-point guide crosses an obstacle, so the optimizer can bend the path.
    if len(guide) == 2 and len(obs):
        line = guide[1] - guide[0]
        u = np.clip((obs[:, :2] @ line) / (line @ line), 0., 1.)
        if np.any(np.linalg.norm(u[:, None] * line - obs[:, :2], axis=1) < obs[:, 2] + .035):
            guide = np.vstack((guide[0], (guide[0] + guide[1]) / 2., guide[1]))

    problem = _ReducedProblem(guide, boundary, obs, min(cruise, speed), limits)
    seeds = [guide]
    if len(obs) and len(guide) > 2:
        alternatives = [_detour_seed(guide, obs, side) for side in (1., -1.)]
        alternatives = [seed for seed in alternatives if not np.allclose(seed, guide)]
        # A laterally offset seed avoids zero lateral gradient at a centered
        # collision; keep the original guide as another local starting point.
        seeds = alternatives + seeds
    best_failure = None
    rest_boundary = not np.any(boundary)
    for seed in seeds:
        x = problem.initial(seed)
        for stiffness in (1., 8.):
            try:
                result = minimize(problem.objective, x, args=(stiffness,), jac=True,
                                  method='L-BFGS-B', bounds=problem.bounds,
                                  options={'maxiter': 250, 'ftol': 1.e-10, 'gtol': 2.e-6})
                x = result.x
                points, times = problem.parameters(x)
                c = _HERMITE @ _KnotSolve(points, times, boundary).y
                maxima, gap, tangent_ok = _acceptance(problem, c, times)
            except (np.linalg.LinAlgError, ValueError, FloatingPointError):
                break  # A numerically bad local solve does not invalidate other seeds.
            feasible_geometry = tangent_ok and gap >= 0.
            if feasible_geometry and np.all(maxima <= limits * (1. + 1.e-7)):
                return MincoTrajectory(times, c, origin)
            score = max(0., float(np.max(maxima / limits)) - 1.) + max(0., -gap) + (not tangent_ok)
            if best_failure is None or score < best_failure[0]:
                best_failure = (score, maxima, gap, tangent_ok)
            if stiffness > 1. and rest_boundary and feasible_geometry:
                # Uniform dilation preserves the minimum-jerk shape with
                # zero fixed V/A. Keep clearance and scale physical rates.
                dilation = max(maxima[0] / speed, np.sqrt(maxima[1] / accel), maxima[2] / yaw)
                return MincoTrajectory(times * (1.00001 * dilation), c, origin)

    if best_failure is None:
        raise RuntimeError('MINCO could not solve a finite minimum-jerk system')
    _, maxima, gap, tangent_ok = best_failure
    raise RuntimeError('MINCO found no feasible trajectory: '
                       f'peak speed/acceleration/yaw-rate {maxima.round(5).tolist()}, '
                       f'clearance margin {gap:.5g} m, defined tangent={tangent_ok}')
