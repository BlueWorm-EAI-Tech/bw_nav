"""Regression checks for the shared wire contract and sim startup gating."""

from types import SimpleNamespace
from unittest.mock import Mock

from bw_interface.msg import TimedTrajectory, TimedTrajectoryPoint
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message, serialize_message

from bw_minco_navigation.planner_node import MincoPlannerNode


def test_trajectory_round_trips_through_shared_interface():
    msg = TimedTrajectory()
    msg.header.frame_id = 'odom'
    msg.header.stamp.sec = 8
    msg.trajectory_id = 17
    msg.stop_at_end = True
    point = TimedTrajectoryPoint()
    point.time_from_start.nanosec = 73_000_000
    point.position.x = 2.4
    point.velocity.y = 0.5
    point.acceleration.x = -0.25
    point.jerk.y = 0.1
    msg.points = [point]
    assert deserialize_message(serialize_message(msg), TimedTrajectory) == msg
    assert TimedTrajectory.__module__.startswith('bw_interface.msg.')


def test_sim_startup_requires_valid_recent_odom_and_clock():
    now = SimpleNamespace(nanoseconds=0)
    planner = SimpleNamespace(
        frame='odom', wait_for_odom=True, _startup_odom_stamp=None,
        _startup_timer=Mock(), _startup_odom_sub=object(), destroy_subscription=Mock(),
        get_array=lambda _: [0., 0., 2., 0.],
        get_clock=lambda: SimpleNamespace(now=lambda: now), plan=Mock(), fail=Mock())
    startup_subscription = planner._startup_odom_sub
    planner.finish_startup = lambda: MincoPlannerNode.finish_startup(planner)
    check = lambda: MincoPlannerNode.on_startup(planner)
    update = lambda msg: MincoPlannerNode.on_startup_odom(planner, msg)
    odom = Odometry()
    odom.header.frame_id = 'odom'
    odom.header.stamp.sec = 1
    odom.pose.pose.orientation.w = 1.
    update(odom)
    check()  # /clock has not arrived yet
    now.nanoseconds = 1_500_000_000
    check()  # stale odometry
    odom.header.stamp.nanosec = 475_000_000
    odom.header.frame_id = 'wrong_frame'
    update(odom)
    check()
    planner.plan.assert_not_called()
    planner._startup_timer.cancel.assert_not_called()

    odom.header.frame_id = 'odom'
    update(odom)
    check()
    planner._startup_timer.cancel.assert_called_once()
    planner.destroy_subscription.assert_called_once_with(startup_subscription)
    assert planner._startup_odom_sub is None
    planner.plan.assert_called_once()
    assert planner.plan.call_args.args[0].tolist() == [[0., 0.], [2., 0.]]
