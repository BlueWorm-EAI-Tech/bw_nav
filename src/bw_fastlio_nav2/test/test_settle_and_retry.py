"""Exercise the real Nav2 navigator with fake planning, tracking, and odometry."""

import os
from pathlib import Path
import random
import subprocess
import time

import pytest
import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import PoseStamped, TransformStamped
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.action import (
    ComputePathThroughPoses, ComputePathToPose, DriveOnHeading, FollowPath, NavigateThroughPoses,
    NavigateToPose, SmoothPath, Wait,
)
from nav2_msgs.srv import IsPathValid
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.task import Future
from tf2_ros import TransformBroadcaster


PACKAGE = Path(__file__).resolve().parents[1]


def pose(x):
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.pose.position.x = x
    msg.pose.orientation.w = 1.0
    return msg


@pytest.fixture
def navigator(monkeypatch, tmp_path):
    monkeypatch.setenv('ROS_DOMAIN_ID', str(random.randrange(110, 200)))
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    rclpy.init()
    node = rclpy.create_node('mock_navigation')
    plans = []
    through_plans = []
    followed = []
    state = {'fail': False, 'track_fail': False, 'recover': False, 'steps': [], 'active_step': None,
             'x': 0.0, 'vx': 0.0, 'odom': True, 'tf': True}
    state.update(detour=False, keep_tracking=False, active_follow=None, track_paths=[])
    odom = node.create_publisher(Odometry, '/nav2_odom', 10)
    tf = TransformBroadcaster(node)

    def publish():
        if state['active_follow'] is not None:
            handle, finished = state['active_follow']
            if handle.is_cancel_requested:
                handle.canceled()
                finished.set_result(FollowPath.Result())
                state['active_follow'] = None
        if state['active_step'] is not None:
            handle, finished = state['active_step']
            if handle.is_cancel_requested:
                handle.canceled()
                finished.set_result(DriveOnHeading.Result())
                state['active_step'] = None
        stamp = node.get_clock().now().to_msg()
        if state['odom']:
            msg = Odometry()
            msg.header.frame_id = 'odom'
            msg.header.stamp = stamp
            msg.child_frame_id = 'base_footprint'
            msg.twist.twist.linear.x = state['vx']
            odom.publish(msg)
        if state['tf']:
            transform = TransformStamped()
            transform.header.frame_id = 'map'
            transform.header.stamp = stamp
            transform.child_frame_id = 'base_footprint'
            transform.transform.translation.x = state['x']
            transform.transform.rotation.w = 1.0
            tf.sendTransform(transform)

    def plan(handle):
        goal = handle.request.goal
        plans.append((time.monotonic(), goal.pose.position.x))
        result = ComputePathToPose.Result()
        if state['fail']:
            handle.abort()
        else:
            result.path.header = goal.header
            result.path.poses = [goal]
            if state['detour']:
                via = pose(goal.pose.position.x * 0.5)
                via.pose.position.y = 0.65
                result.path.poses.insert(0, via)
            handle.succeed()
        return result

    def plan_through(handle):
        goals = handle.request.goals
        through_plans.append([goal.pose.position.x for goal in goals])
        result = ComputePathThroughPoses.Result()
        result.path.header = goals[-1].header
        result.path.poses = goals
        handle.succeed()
        return result

    def smooth(handle):
        result = SmoothPath.Result()
        result.path = handle.request.path
        handle.succeed()
        return result

    async def follow(handle):
        followed.append(handle.request.path.poses[-1].pose.position.x)
        state['track_paths'].append(handle.request.path)
        if state['track_fail']:
            handle.abort()
            return FollowPath.Result()
        if state['keep_tracking']:
            if state['active_follow'] is not None:
                previous, finished = state['active_follow']
                previous.abort()
                finished.set_result(FollowPath.Result())
            finished = Future()
            state['active_follow'] = (handle, finished)
            return await finished
        handle.succeed()
        return FollowPath.Result()

    def wait(handle):
        handle.succeed()
        return Wait.Result()

    async def step_aside(handle):
        state['steps'].append(handle.request)
        if state['recover'] == 'hold':
            finished = Future()
            state['active_step'] = (handle, finished)
            return await finished
        if state['recover']:
            state['track_fail'] = False
            handle.succeed()
        else:
            handle.abort()
        return DriveOnHeading.Result()

    def validate_path(_request, response):
        response.is_valid = True
        return response

    servers = [
        ActionServer(node, ComputePathToPose, 'compute_path_to_pose', plan),
        ActionServer(node, ComputePathThroughPoses, 'compute_path_through_poses', plan_through),
        ActionServer(node, SmoothPath, 'smooth_path', smooth),
        ActionServer(node, FollowPath, 'follow_path', follow,
                     cancel_callback=lambda _: CancelResponse.ACCEPT),
        ActionServer(node, Wait, 'wait', wait),
        ActionServer(node, DriveOnHeading, '/obstacle_step_aside', step_aside,
                     cancel_callback=lambda _: CancelResponse.ACCEPT),
    ]
    node.create_service(IsPathValid, 'is_path_valid', validate_path)
    node.create_timer(0.05, publish)
    lifecycle = node.create_client(ChangeState, '/bt_navigator/change_state')
    nav = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    multi = ActionClient(node, NavigateThroughPoses, '/navigate_through_poses')

    def spin_until(predicate, timeout=5.0):
        end = time.monotonic() + timeout
        while not predicate() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.01)
        return predicate()

    config = PACKAGE / 'config/nav2_omni.yaml'
    trees = PACKAGE / 'behavior_trees'
    arguments = ['--ros-args', '--params-file', str(config)]
    for action in ('to_pose', 'through_poses'):
        arguments += ['-p', f'default_nav_{action}_bt_xml:='
                      f'{trees}/navigate_{action}_forward_only.xml']
    executable = Path(get_package_prefix('nav2_bt_navigator')) / 'lib/nav2_bt_navigator/bt_navigator'
    log = tmp_path / 'navigator.log'
    with log.open('w') as output:
        process = subprocess.Popen([str(executable), *arguments], stdout=output,
                                   stderr=subprocess.STDOUT)
        try:
            assert spin_until(lifecycle.service_is_ready)
            for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
                request = ChangeState.Request()
                request.transition.id = transition
                future = lifecycle.call_async(request)
                assert spin_until(future.done), log.read_text()
                assert future.result().success, log.read_text()
            assert spin_until(lambda: nav.server_is_ready() and multi.server_is_ready())
            yield nav, multi, spin_until, state, plans, through_plans, followed
        finally:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
            for server in servers:
                server.destroy()
            node.destroy_node()
            rclpy.shutdown()


def send(client, goal, spin_until):
    future = client.send_goal_async(goal)
    assert spin_until(future.done)
    assert future.result().accepted
    return future.result()


def test_waits_for_stop_and_replans_from_outside_original_goal(navigator):
    nav, multi, spin, state, plans, through_plans, followed = navigator
    state.update(x=0.92, vx=0.2)
    handle = send(nav, NavigateToPose.Goal(pose=pose(1.0)), spin)
    result = handle.get_result_async()
    assert spin(lambda: followed == [1.0])
    assert not spin(result.done, 0.8)
    assert len(plans) == 1
    state.update(x=0.8, vx=0.0)
    assert not spin(result.done, 0.35)
    assert len(plans) == 1
    assert spin(lambda: len(followed) == 2, 4.0)
    state.update(x=1.0, tf=False)
    assert not spin(result.done, 0.7)
    state['tf'] = True
    assert spin(result.done)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED
    assert not state['steps']
    assert len(followed) == 2

    # A waypoint near the start is removed from the working path only.
    state['odom'] = False
    handle = send(multi, NavigateThroughPoses.Goal(poses=[pose(1.0), pose(2.0)]), spin)
    result = handle.get_result_async()
    assert spin(lambda: followed[-1] == 2.0)
    assert through_plans == [[2.0]]
    state['x'] = 2.0
    assert not spin(result.done, 0.7)
    state['odom'] = True
    assert spin(result.done)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED


def test_keeps_retrying_and_allows_preemption_and_cancel(navigator):
    nav, _, spin, state, plans, _, _ = navigator
    state['fail'] = True
    first = send(nav, NavigateToPose.Goal(pose=pose(1.0)), spin)
    result = first.get_result_async()
    assert spin(lambda: len(plans) >= 5 or result.done(), 6.0)
    assert not result.done()
    assert len(plans) == 5
    assert all(x == 1.0 for _, x in plans)
    assert all(b[0] - a[0] >= 0.45 for a, b in zip(plans, plans[1:]))
    assert not spin(result.done, 0.15)

    replacement = send(nav, NavigateToPose.Goal(pose=pose(2.0)), spin)
    assert spin(lambda: plans[-1][1] == 2.0, 1.5)
    pending = replacement.get_result_async()
    cancel = replacement.cancel_goal_async()
    assert spin(cancel.done) and cancel.result().goals_canceling
    assert spin(pending.done)
    assert pending.result().status == GoalStatus.STATUS_CANCELED


def test_planner_resumes_same_goal_after_temporary_blockage(navigator):
    nav, _, spin, state, plans, _, followed = navigator
    state['fail'] = True
    handle = send(nav, NavigateToPose.Goal(pose=pose(1.0)), spin)
    result = handle.get_result_async()
    assert spin(lambda: len(plans) >= 2)
    assert not followed and not result.done()

    state.update(fail=False, x=1.0)
    assert spin(lambda: followed == [1.0], 1.8)
    assert all(target == 1.0 for _, target in plans)
    assert spin(result.done)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED


def test_replans_for_a_detour_then_keeps_valid_final_approach(navigator):
    nav, _, spin, state, plans, _, followed = navigator
    state['keep_tracking'] = True
    handle = send(nav, NavigateToPose.Goal(pose=pose(2.0)), spin)
    result = handle.get_result_async()
    assert spin(lambda: followed == [2.0])

    # The old path still passes IsPathValid, but fresh planning finds a route
    # with more clearance from an obstacle beside it.
    state['detour'] = True
    assert spin(lambda: len(followed) >= 2, 1.8)
    assert state['track_paths'][-1].poses[0].pose.position.y == pytest.approx(0.65)
    assert not state['steps']

    state['x'] = 1.80
    count = len(plans)
    assert not spin(lambda: len(plans) > count, 1.2)
    assert not result.done()
    cancel = handle.cancel_goal_async()
    assert spin(cancel.done) and cancel.result().goals_canceling
    assert spin(lambda: result.done() and state['active_follow'] is None)
    assert result.result().status == GoalStatus.STATUS_CANCELED


def test_tracking_failure_requests_one_checked_step_and_replans(navigator):
    nav, _, spin, state, plans, _, followed = navigator
    state.update(track_fail=True, recover=True)
    handle = send(nav, NavigateToPose.Goal(pose=pose(1.0)), spin)
    result = handle.get_result_async()
    assert spin(lambda: len(followed) == 2)
    assert [target for _, target in plans] == [1.0, 1.0]
    assert len(state['steps']) == 1
    step = state['steps'][0]
    assert step.target.x == pytest.approx(0.15)
    assert step.target.y == 0.0
    assert step.speed == pytest.approx(0.14)
    state['x'] = 1.0
    assert spin(result.done)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED


def test_cancel_navigation_stops_an_active_step(navigator):
    nav, _, spin, state, plans, _, _ = navigator
    state.update(track_fail=True, recover='hold')
    handle = send(nav, NavigateToPose.Goal(pose=pose(1.0)), spin)
    result = handle.get_result_async()
    assert spin(lambda: state['active_step'] is not None)
    cancel = handle.cancel_goal_async()
    assert spin(cancel.done) and cancel.result().goals_canceling
    assert spin(lambda: state['active_step'] is None and result.done())
    assert result.result().status == GoalStatus.STATUS_CANCELED
    assert len(plans) == 1
