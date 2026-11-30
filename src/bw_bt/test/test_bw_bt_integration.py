"""Run bw_bt against an in-process NavigateToPose server and two DDS domains."""

from contextlib import ExitStack
from dataclasses import dataclass
import math
import os
from pathlib import Path
import random
import subprocess
import time
import uuid

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_to_server.msg import NavToServer
import pytest
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.action.server import ServerGoalHandle
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.task import Future
from std_msgs.msg import Bool
from tf2_msgs.msg import TFMessage


PATROL_A = (1.25, -2.5, 0.4)
PATROL_B = (-3.0, 4.25, -1.2)
STANDBY = (-5.5, -6.75, 1.7)
EXTERNAL = (12.0, 13.5, 0.0)
GLOBAL_FRAME = 'map'
BASE_FRAME = 'base_link'
QUIET_WINDOW = 0.75  # 15 BT ticks and several status publications, with executor spinning.


def _goal_id(handle):
    return bytes(handle.goal_id.uuid)


@dataclass
class _Goal:
    handle: ServerGoalHandle
    release: Future


class _FakeNavigateToPose:
    """Accept concurrent goals and complete each only when the test releases it."""

    def __init__(self, node, name):
        self.goals = []
        self.cancel_requested = set()
        self._by_id = {}
        self.server = ActionServer(
            node, NavigateToPose, name, self._execute,
            handle_accepted_callback=self._accept, cancel_callback=self._cancel,
        )

    def _accept(self, handle):
        goal = _Goal(handle, Future())
        self.goals.append(goal)
        self._by_id[_goal_id(handle)] = goal
        handle.execute()

    def _cancel(self, handle):
        self.cancel_requested.add(_goal_id(handle))
        return CancelResponse.ACCEPT

    async def _execute(self, handle):
        # A suspended rclpy Future leaves the single-threaded executor available
        # for goal, cancellation and result services even with live goals.
        await self._by_id[_goal_id(handle)].release
        return NavigateToPose.Result()

    @staticmethod
    def finish(goal, canceled=False):
        if canceled:
            assert goal.handle.is_cancel_requested
            goal.handle.canceled()
        else:
            assert goal.handle.status == GoalStatus.STATUS_EXECUTING
            goal.handle.succeed()
        goal.release.set_result(None)


def _stop_process(process):
    if process.poll() is None:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)


class _Harness:
    def __init__(self, resources, tmp_path):
        suffix = uuid.uuid4().hex[:12]
        command_topic = f'/bw_bt_test_{suffix}/command'
        status_topic = f'/bw_bt_test_{suffix}/status'
        action = f'/bw_bt_test_{suffix}/navigate_to_pose'
        execution_action = f'/bw_bt_test_{suffix}/execution'
        # Use distinct random domains within the portable DDS port range. Random
        # endpoint names also keep parallel test invocations from matching.
        nav_domain, server_domain = random.SystemRandom().sample(range(20, 100), 2)
        self.statuses = []
        nav_node, self._nav_executor = self._make_node(resources, 'nav', suffix, nav_domain)
        server_node, self._server_executor = self._make_node(
            resources, 'status', suffix, server_domain,
        )
        self._command_pub = server_node.create_publisher(Bool, command_topic, 10)
        self._nav_command_pub = nav_node.create_publisher(Bool, command_topic, 10)
        self._tf_pub = nav_node.create_publisher(TFMessage, '/tf', 10)
        self._nav_node = nav_node
        self.nav_statuses = []
        self._nav_status_sub = nav_node.create_subscription(
            NavToServer, status_topic, self.nav_statuses.append, 10,
        )
        self._status_sub = server_node.create_subscription(
            NavToServer, status_topic, self.statuses.append,
            QoSProfile(depth=20, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.action = _FakeNavigateToPose(nav_node, action)
        self.execution = _FakeNavigateToPose(nav_node, execution_action)
        self.external_client = ActionClient(nav_node, NavigateToPose, action)
        self.execution_client = ActionClient(nav_node, NavigateToPose, execution_action)
        resources.callback(self.action.server.destroy)
        resources.callback(self.execution.server.destroy)
        resources.callback(self.external_client.destroy)
        resources.callback(self.execution_client.destroy)

        config = tmp_path / 'bw_bt.yaml'
        config.write_text(
            f'nav_domain_id: {nav_domain}\n'
            f'server_domain_id: {server_domain}\n'
            f'command_topic: {command_topic}\n'
            f'status_topic: {status_topic}\n'
            f'navigate_action: {action}\n'
            f'mission_actions: [{action}]\n'
            f'execution_actions: [{execution_action}]\n'
            f'global_frame: {GLOBAL_FRAME}\n'
            f'robot_base_frame: {BASE_FRAME}\n'
            f'patrol_a: {list(PATROL_A)}\n'
            f'patrol_b: {list(PATROL_B)}\n'
            f'standby: {list(STANDBY)}\n'
            'tick_hz: 20.0\n'
            'status_hz: 10.0\n'
            'action_timeout_sec: 30.0\n'
            'retry_sec: 0.2\n'
            'pose_max_age_sec: 2.0\n'
            'use_sim_time: false\n'
            'command_transient_local: false\n',
            encoding='utf-8',
        )
        binary = Path(get_package_prefix('bw_bt')) / 'lib' / 'bw_bt' / 'bw_bt_node'
        assert binary.is_file() and os.access(binary, os.X_OK), f'Not executable: {binary}'
        self._log_path = tmp_path / 'bw_bt.log'
        with self._log_path.open('wb') as log:
            self._process = subprocess.Popen([str(binary), str(config)], stdout=log, stderr=log)
        resources.callback(_stop_process, self._process)

    @staticmethod
    def _make_node(resources, role, suffix, domain):
        context = Context()
        context.init(args=[], domain_id=domain)
        resources.callback(context.try_shutdown)
        node = Node(f'bw_bt_test_{role}_{suffix}', context=context)
        resources.callback(node.destroy_node)
        executor = SingleThreadedExecutor(context=context)
        resources.callback(executor.shutdown)
        executor.add_node(node)
        return node, executor

    def _publish_tf(self):
        transform = TransformStamped()
        transform.header.stamp = self._nav_node.get_clock().now().to_msg()
        transform.header.frame_id = GLOBAL_FRAME
        transform.child_frame_id = BASE_FRAME
        transform.transform.translation.x = 0.75
        transform.transform.translation.y = -0.25
        transform.transform.rotation.w = 1.0
        self._tf_pub.publish(TFMessage(transforms=[transform]))

    def start_tf(self):
        self._nav_node.create_timer(0.05, self._publish_tf)

    def ready(self):
        return (
            self._command_pub.get_subscription_count() > 0
            and self.external_client.server_is_ready()
            and self.execution_client.server_is_ready()
        )

    def command(self, enabled):
        self._command_pub.publish(Bool(data=enabled))

    def _diagnostics(self):
        goals = [
            (goal.handle.request.pose.pose.position.x, goal.handle.request.pose.pose.position.y,
             goal.handle.status, _goal_id(goal.handle) in self.action.cancel_requested)
            for goal in self.action.goals
        ]
        return (
            f'Goals (x, y, action status, cancel requested): {goals}\n'
            f'Last statuses: {[msg.status for msg in self.statuses[-10:]]}\n'
            f'bw_bt_node output:\n{self._log_path.read_text(errors="replace")[-6000:]}'
        )

    def _check_process(self):
        code = self._process.poll()
        assert code is None, f'bw_bt_node exited with {code}\n{self._diagnostics()}'

    def _spin(self):
        self._nav_executor.spin_once(timeout_sec=0.02)
        self._server_executor.spin_once(timeout_sec=0.0)

    def wait(self, predicate, description, timeout=10.0):
        deadline = time.monotonic() + timeout
        while True:
            self._check_process()
            if predicate():
                return
            if time.monotonic() >= deadline:
                pytest.fail(f'Timed out waiting for {description}\n{self._diagnostics()}')
            self._spin()

    def hold(self, predicate, description):
        deadline = time.monotonic() + QUIET_WINDOW
        while True:
            self._check_process()
            assert predicate(), f'{description}\n{self._diagnostics()}'
            if time.monotonic() >= deadline:
                return
            self._spin()

    def expect_goal(self, index, xy_yaw):
        self.wait(lambda: len(self.action.goals) > index, f'goal {index + 1}: {xy_yaw}')
        assert len(self.action.goals) == index + 1, self._diagnostics()
        goal = self.action.goals[index]
        pose = goal.handle.request.pose
        assert pose.header.frame_id == GLOBAL_FRAME
        assert (pose.pose.position.x, pose.pose.position.y) == pytest.approx(xy_yaw[:2])
        # Both signs of a unit quaternion describe the same orientation.
        q = pose.pose.orientation
        sign = 1.0 if q.w >= 0.0 else -1.0
        yaw = xy_yaw[2]
        assert (sign * q.x, sign * q.y, sign * q.z, sign * q.w) == pytest.approx(
            (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)),
        )
        return goal

    def expect_status(self, status, *, since=0):
        self.wait(
            lambda: any(msg.status == status for msg in self.statuses[since:]),
            f'{status!r} status on the server domain',
        )


@pytest.fixture
def harness(tmp_path, monkeypatch):
    monkeypatch.setenv('ROS_LOCALHOST_ONLY', '1')
    monkeypatch.setenv('ROS_LOG_DIR', str(tmp_path / 'ros_logs'))
    with ExitStack() as resources:
        yield _Harness(resources, tmp_path)


def test_patrol_cancel_standby_and_resume(harness):
    fake = harness.action
    harness.wait(harness.ready, 'command subscriber and fake action server discovery')
    harness.expect_status('error')  # No command or TF has been published.
    harness.start_tf()
    harness.hold(lambda: not fake.goals, 'A goal was sent before any Bool command')
    # Identical topic names in the navigation domain must not route command or status.
    assert harness._nav_command_pub.get_subscription_count() == 0
    harness._nav_command_pub.publish(Bool(data=True))
    harness.hold(
        lambda: not fake.goals and not harness.nav_statuses,
        'Navigation-domain command was acted on or status leaked into the navigation domain',
    )

    # Keep a goal from a different action client live through patrol startup.
    request = NavigateToPose.Goal()
    request.pose.header.frame_id = GLOBAL_FRAME
    request.pose.pose.position.x, request.pose.pose.position.y, _ = EXTERNAL
    request.pose.pose.orientation.w = 1.0
    sent = harness.external_client.send_goal_async(request)
    external = harness.expect_goal(0, EXTERNAL)
    harness.wait(sent.done, 'external goal acceptance')
    external_handle = sent.result()
    assert external_handle.accepted
    assert _goal_id(external_handle) == _goal_id(external.handle)
    external_result = external_handle.get_result_async()

    start = len(harness.statuses)
    harness.command(True)
    a = harness.expect_goal(1, PATROL_A)
    harness.expect_status('navigating', since=start)
    report = next(msg for msg in harness.statuses[start:] if msg.status == 'navigating')
    assert (report.x, report.y) == pytest.approx((0.75, -0.25))
    q = report.orientation
    assert (q.x, q.y, q.z, q.w) == pytest.approx((0.0, 0.0, 0.0, 1.0))
    assert not fake.cancel_requested
    fake.finish(a)
    b = harness.expect_goal(2, PATROL_B)
    fake.finish(b)
    loop_a = harness.expect_goal(3, PATROL_A)

    # Do not restart the live A, and still advance to B when it finishes.
    harness.command(True)
    harness.hold(
        lambda: len(fake.goals) == 4 and not fake.cancel_requested,
        'Repeated True restarted patrol or canceled a live goal',
    )
    fake.finish(loop_a)
    active_b = harness.expect_goal(4, PATROL_B)

    execution_sent = harness.execution_client.send_goal_async(request)
    harness.wait(execution_sent.done, 'execution goal acceptance')
    assert execution_sent.result().accepted
    harness.wait(lambda: bool(harness.execution.goals), 'execution goal start')
    execution = harness.execution.goals[0]

    before_stop = len(harness.statuses)
    harness.command(False)
    canceled = (external, active_b)
    harness.wait(
        lambda: all(goal.handle.is_cancel_requested for goal in canceled),
        'both the external and patrol goals to enter CANCELING',
    )
    # Complete the node's own cancellation first. The external goal responding
    # to CancelGoal is not sufficient: it is still active until it returns a result.
    fake.finish(active_b, canceled=True)
    harness.hold(
        lambda: len(fake.goals) == 5 and not external_result.done()
        and not execution.handle.is_cancel_requested,
        'Standby was sent before the external goal reached its terminal state',
    )
    fake.finish(external, canceled=True)
    harness.wait(external_result.done, 'external goal result')
    assert external_result.result().status == GoalStatus.STATUS_CANCELED
    harness.wait(lambda: execution.handle.is_cancel_requested, 'execution goal cancellation')
    harness.hold(lambda: len(fake.goals) == 5, 'Standby was sent before execution goal ended')
    harness.execution.finish(execution, canceled=True)
    standby = harness.expect_goal(5, STANDBY)
    harness.expect_status('to_standby', since=before_stop)
    before_success = len(harness.statuses)
    assert all(msg.status != 'standby' for msg in harness.statuses[before_stop:])
    fake.finish(standby)
    harness.expect_status('standby', since=before_success)
    harness.command(False)
    harness.hold(lambda: len(fake.goals) == 6, 'Standby goal was sent more than once')

    start = len(harness.statuses)
    harness.command(True)
    harness.expect_goal(6, PATROL_A)
    harness.expect_status('navigating', since=start)
