import math

import numpy as np

from bw_minco_navigation.controller_node import terminal_pose_command


def command(state, goal):
    return terminal_pose_command(np.array(state), np.array(goal), 0.05, math.radians(5))


def test_docks_in_both_forward_and_reverse_directions():
    assert command([0., 0., 0.], [.1, 0., 0.])[0] > 0.
    assert command([0., 0., 0.], [-.1, 0., 0.])[0] < 0.
    v, w = command([0., 0., 0.], [0., .1, 0.])
    assert v == 0. and w > 0.


def test_near_goal_trims_yaw_in_place_and_wraps():
    v, w = command([0., 0., -math.pi + .1], [.01, 0., math.pi - .1])
    assert v == 0. and w < 0.
    np.testing.assert_array_equal(command([0., 0., 0.], [.01, 0., .01]), [0., 0.])
