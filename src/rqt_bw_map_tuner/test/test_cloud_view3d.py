"""Tests for the orbit camera / projection math of the 3D preview."""

import math

import numpy as np

from rqt_bw_map_tuner.cloud_view3d import (
    camera_basis, orbit_eye, project_points)

TAN_V = math.tan(math.radians(22.5))


def _project(points, eye=(10.0, 0.0, 0.0), yaw=0.0, pitch=0.0):
    forward, right, up = camera_basis(yaw, pitch)
    return project_points(points, eye, forward, right, up,
                          800.0, 600.0, TAN_V)


def test_orbit_eye_spherical():
    assert np.allclose(orbit_eye((1.0, 2.0, 3.0), 0.0, 0.0, 10.0),
                       (11.0, 2.0, 3.0))
    assert np.allclose(orbit_eye((0.0, 0.0, 0.0), math.pi / 2.0, 0.0, 5.0),
                       (0.0, 5.0, 0.0), atol=1e-9)
    assert np.allclose(orbit_eye((0.0, 0.0, 0.0), 0.0, math.pi / 2.0, 3.0),
                       (0.0, 0.0, 3.0), atol=1e-9)


def test_camera_basis_looks_along_minus_x():
    forward, right, up = camera_basis(0.0, 0.0)
    assert np.allclose(forward, (-1.0, 0.0, 0.0))
    assert np.allclose(right, (0.0, 1.0, 0.0))
    assert np.allclose(up, (0.0, 0.0, 1.0))


def test_target_projects_to_screen_centre():
    px, py, depth, valid = _project(np.array([[0.0, 0.0, 0.0]]))
    assert bool(valid[0])
    assert math.isclose(float(px[0]), 400.0, abs_tol=1e-6)
    assert math.isclose(float(py[0]), 300.0, abs_tol=1e-6)
    assert math.isclose(float(depth[0]), 10.0, abs_tol=1e-6)


def test_right_side_projects_right_of_centre():
    px, py, _, valid = _project(np.array([[0.0, 1.0, 0.0]]))
    assert bool(valid[0])
    assert float(px[0]) > 400.0
    assert math.isclose(float(py[0]), 300.0, abs_tol=1e-6)


def test_up_projects_above_centre():
    _, py, _, valid = _project(np.array([[0.0, 0.0, 1.0]]))
    assert bool(valid[0])
    assert float(py[0]) < 300.0


def test_points_behind_camera_are_invalid():
    px, py, _, valid = _project(np.array([[20.0, 0.0, 0.0]]))
    assert not bool(valid[0])
    assert np.isfinite(px[0])


def test_empty_cloud_projects_to_empty_arrays():
    px, py, depth, valid = _project(np.zeros((0, 3)))
    assert px.size == 0 and py.size == 0
    assert depth.size == 0 and valid.size == 0
