"""Exercise the real relay against a fake serial service in an isolated domain."""

from pathlib import Path
import sys
import time
import uuid

import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import JointState
from geometry_msgs.msg import Twist
import yaml

from bw_serial.srv import SetCtrlSrc

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR / "scripts"))
from nav_cmd_relay import ARM_JOINT_NAMES, NavCmdRelay  # noqa: E402


@pytest.fixture
def graph():
    context = Context()
    rclpy.init(context=context, domain_id=219)
    executor = SingleThreadedExecutor(context=context)
    namespace = f"/test_arm_hold_{uuid.uuid4().hex}"
    nodes = []

    def create_relay(**overrides):
        params = yaml.safe_load(
            (PACKAGE_DIR / "config/navigation_arm_hold.yaml").read_text()
        )["/**"]["ros__parameters"]
        params.update(enable_motion=True, arm_hold_enabled=True, bumper_enabled=False,
                      safety_cloud_topic="")
        params.update(overrides)
        node = NavCmdRelay(
            namespace=namespace, context=context,
            parameter_overrides=[Parameter(name, value=value) for name, value in params.items()],
        )
        nodes.append(node)
        executor.add_node(node)
        return node

    peer = Node("fake_serial", namespace=namespace, context=context)
    nodes.append(peer)
    executor.add_node(peer)
    yield create_relay, peer, executor
    executor.shutdown()
    for node in reversed(nodes):
        node.destroy_node()
    context.shutdown()


def spin_until(executor, predicate, timeout=5.0):
    deadline = time.monotonic() + timeout
    while not predicate() and time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)
    assert predicate()


def spin_for(executor, duration):
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        executor.spin_once(timeout_sec=0.02)


@pytest.mark.parametrize("power_value", [1, 5])
def test_pose_is_sent_once_after_enable_and_not_repeated_during_navigation(graph, power_value):
    create_relay, peer, executor = graph
    # Keep the ordering/precision fixture independent of the user's saved pose.
    expected = [
        0.000297171, 0.000004494, -0.078623630, 1.378819942,
        -0.000005992, -0.000047001, -0.000285749,
        -0.000095499, 0.000004494, 0.039487273, 1.378436685,
        0.000013857, -0.000047001, -0.000089507,
    ]
    relay = create_relay(
        left_joint_positions_rad=expected[:7], right_joint_positions_rad=expected[7:],
        power_value=power_value,
    )
    requests, samples = [], []

    def enable(request, response):
        requests.append((request.value, peer.get_clock().now().nanoseconds))
        response.success = True
        response.message = "fake serial accepted"
        return response

    peer.create_subscription(
        JointState, "Teleop/joint_angle_solution/smooth", samples.append, 10
    )
    spin_for(executor, 0.25)
    assert not samples  # No arm target before successful enable.
    peer.create_service(SetCtrlSrc, "set_ctrl_src", enable)
    spin_until(executor, lambda: relay.armed and len(samples) == 1)
    assert [value for value, _ in requests] == [power_value]
    assert any(
        msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec > requests[0][1]
        for msg in samples
    )
    for msg in samples:
        assert msg.name == ARM_JOINT_NAMES
        assert list(msg.position) == expected
        assert list(msg.velocity) == [0.3] * 14
        assert list(msg.effort) == [0.0] * 14
    # Arm targets must not be repeated when base commands arrive or expire.
    for mode in ("moving", "expired"):
        command = Twist()
        command.linear.x = 0.1
        if mode == "moving":
            relay.on_command(command)
        else:
            relay.last_command_monotonic = None
        spin_for(executor, 0.35)
        assert len(samples) == 1
    assert len(requests) == 1  # No repeated enable while holding.


def test_pose_waits_for_subscriber_discovery(graph):
    create_relay, peer, executor = graph
    relay = create_relay()

    def enable(request, response):
        response.success = True
        return response

    peer.create_service(SetCtrlSrc, "set_ctrl_src", enable)
    spin_until(executor, lambda: relay.armed)
    spin_for(executor, 0.2)
    assert not relay.arm_pose_sent
    samples = []
    peer.create_subscription(
        JointState, "Teleop/joint_angle_solution/smooth", samples.append, 10
    )
    spin_until(executor, lambda: len(samples) == 1)
    spin_for(executor, 0.25)
    assert len(samples) == 1


@pytest.mark.parametrize("overrides", [
    {"enable_motion": False}, {"arm_hold_enabled": False},
])
def test_disabled_hold_does_not_publish_or_add_arm_permissions(graph, overrides):
    create_relay, _, _ = graph
    relay = create_relay(**overrides)
    assert relay.arm_publisher is None
    assert relay.power_value == 1
    relay.on_timer()


def test_standard_robot_uses_serial_joint_names(graph):
    create_relay, _, _ = graph
    relay = create_relay(robot_version="standard")
    assert relay.arm_message.name == [
        f"A_{side}_Degree{joint}_joint"
        for side in ("left", "right") for joint in range(1, 8)
    ]
