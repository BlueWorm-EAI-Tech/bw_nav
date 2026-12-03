"""Check the Humble monitor and final relay without connecting any hardware."""

import importlib.util
import math
import os
from pathlib import Path
import subprocess
import sys
import time

from ament_index_python.packages import get_package_prefix
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, Twist
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import DriveOnHeading
import rclpy
from rclpy.context import Context
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

PACKAGE_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PACKAGE_DIR / "scripts"))
from nav_cmd_relay import NavCmdRelay  # noqa: E402


def test_near_field_stops_at_chassis_and_recovers(tmp_path, monkeypatch):
    spec = importlib.util.spec_from_file_location(
        "navigation_launch", PACKAGE_DIR / "launch/mid360_nav2_localization.launch.py"
    )
    launch = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(launch)
    launch_context = LaunchContext()
    for action in launch.generate_launch_description().entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(launch_context)
    polygon = launch._collision_monitor_polygon(launch_context)
    assert polygon is not None and max(polygon[::2]) >= 0.47

    domain = 221
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    context = Context()
    rclpy.init(context=context, domain_id=domain)
    executor = SingleThreadedExecutor(context=context)
    peer = Node("test_near_field_stop", context=context)
    relay = NavCmdRelay(
        context=context,
        parameter_overrides=[
            Parameter("enable_motion", value=False),
            Parameter("bumper_enabled", value=False),
        ],
    )
    executor.add_node(peer)
    executor.add_node(relay)
    log = tmp_path / "collision_monitor.log"
    executable = Path(get_package_prefix("nav2_collision_monitor")) / (
        "lib/nav2_collision_monitor/collision_monitor"
    )
    with log.open("wb") as output:
        process = subprocess.Popen(
            [str(executable), "--ros-args", "--params-file",
             str(PACKAGE_DIR / "config/nav2_omni.yaml"),
             "-p", f"RadarStopZone.points:={polygon}"],
            env={**os.environ, "ROS_DOMAIN_ID": str(domain)},
            stdout=output, stderr=subprocess.STDOUT,
        )

    try:
        lifecycle = peer.create_client(ChangeState, "/collision_monitor/change_state")
        assert lifecycle.wait_for_service(timeout_sec=5.0), log.read_text()
        for transition in (1, 3):  # configure, activate
            request = ChangeState.Request()
            request.transition.id = transition
            future = lifecycle.call_async(request)
            executor.spin_until_future_complete(future, timeout_sec=5.0)
            assert future.done() and future.result().success, log.read_text()

        cloud = peer.create_publisher(PointCloud2, "/obstacle_points_live", qos_profile_sensor_data)
        commands = peer.create_publisher(Twist, "/cmd_vel", 10)
        escape = peer.create_publisher(Twist, "/escape_cmd_vel", 10)
        chassis = []
        peer.create_subscription(Twist, "/Teleop/cmd_vel", chassis.append, 10)
        static_tf = StaticTransformBroadcaster(peer)
        transform = TransformStamped()
        transform.header.frame_id = "base_footprint"
        transform.child_frame_id = "body"
        transform.transform.translation.x = 0.14
        transform.transform.translation.z = 0.18
        transform.transform.rotation.w = 1.0
        static_tf.sendTransform(transform)

        def step(x=None, *, age=0.0, frame="body", yaw=0.0, duration=0.85):
            msg = Twist()
            if yaw:
                msg.angular.z = yaw
            else:
                msg.linear.x = 0.2
            chassis.clear()
            started = time.monotonic()
            while (elapsed := time.monotonic() - started) < duration:
                if x is not None:
                    stamp = peer.get_clock().now() - Duration(seconds=age)
                    cloud.publish(create_cloud_xyz32(
                        Header(stamp=stamp.to_msg(), frame_id=frame),
                        [(x, -0.025, -0.10), (x, 0.025, -0.10)],
                    ))
                commands.publish(msg)
                escape.publish(msg)
                cycle = time.monotonic() + 0.055
                while time.monotonic() < cycle:
                    executor.spin_once(timeout_sec=0.01)
                if elapsed < duration - 0.2:
                    chassis.clear()
            assert chassis, log.read_text()
            return [(msg.linear.x, msg.angular.z) for msg in chassis]

        stopped = [(0.0, 0.0)]
        assert set(step()) == set(stopped)
        assert set(step(x=1.0)) == {(0.2, 0.0)}, log.read_text()
        # Point at x=0.46 m in base_footprint, beyond the previous stop zone.
        assert set(step(x=0.32)) == set(stopped), log.read_text()
        assert set(step(x=0.25, yaw=0.25)) == set(stopped), log.read_text()
        assert set(step(x=1.0)) == {(0.2, 0.0)}, log.read_text()
        assert set(step()) == set(stopped), log.read_text()
        assert set(step(x=1.0, age=0.7)) == set(stopped), log.read_text()
        assert set(step(x=1.0, frame="unknown_sensor")) == set(stopped), log.read_text()
        assert set(step(x=1.0, yaw=0.25)) == {(0.0, 0.25)}, log.read_text()
    finally:
        process.terminate()
        try:
            process.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        executor.shutdown()
        relay.destroy_node()
        peer.destroy_node()
        context.shutdown()


def test_step_aside_checks_direction_visibility_and_cancellation(monkeypatch):
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    context = Context()
    rclpy.init(context=context, domain_id=222)
    executor = SingleThreadedExecutor(context=context)
    peer = Node("test_step_aside", context=context)
    relay = NavCmdRelay(context=context, parameter_overrides=[
        Parameter("bumper_enabled", value=False),
        Parameter("recovery_footprint", value="[[-0.31,-0.31],[0.23,-0.31],"
                                               "[0.23,0.31],[-0.31,0.31]]"),
        Parameter("recovery_stop_zone", value="[[-0.36,-0.36],[0.43,-0.36],"
                                               "[0.43,0.36],[-0.36,0.36]]"),
    ])
    # Simulate an already enabled chassis; the output only reaches the test peer.
    relay.enable_motion = True
    executor.add_node(peer)
    executor.add_node(relay)
    client = ActionClient(peer, DriveOnHeading, "/obstacle_step_aside")
    costmap = peer.create_publisher(OccupancyGrid, "/local_costmap/costmap", 10)
    raw = peer.create_publisher(PointCloud2, "/cloud_registered_body", qos_profile_sensor_data)
    cloud = peer.create_publisher(PointCloud2, "/obstacle_points_live", qos_profile_sensor_data)
    static = StaticTransformBroadcaster(peer)
    dynamic = TransformBroadcaster(peer)
    body = TransformStamped()
    body.header.frame_id = "base_footprint"
    body.child_frame_id = "body"
    body.transform.translation.z = 0.18
    body.transform.rotation.w = 1.0
    static.sendTransform(body)
    chassis = []
    peer.create_subscription(Twist, "/Teleop/cmd_vel", chassis.append, 10)

    def publish(*, obstacles, pose=(0.0, 0.0), site_x=0.0, grid_hits=(), blind=False,
                stale=False, stale_grid=False, missing_tf=False):
        now = peer.get_clock().now()
        old = now - Duration(seconds=1.0)
        transform = TransformStamped()
        transform.header = Header(frame_id="camera_init", stamp=now.to_msg())
        transform.child_frame_id = "base_footprint"
        transform.transform.rotation.w = 1.0
        transform.transform.translation.x = site_x + pose[0]
        transform.transform.translation.y = pose[1]
        dynamic.sendTransform(transform)
        grid = OccupancyGrid(header=Header(
            frame_id="camera_init", stamp=(old if stale_grid else now).to_msg()))
        grid.info.width = grid.info.height = 80
        grid.info.resolution = 0.05
        grid.info.origin.position.x = grid.info.origin.position.y = -2.0
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * 6400
        for x, y, cost in grid_hits:
            grid.data[math.floor((y + 2.0) / .05) * 80 + math.floor((x + site_x + 2.0) / .05)] = cost
        costmap.publish(grid)
        rays = [(2 * math.cos(math.radians(deg)), 2 * math.sin(math.radians(deg)), -0.15)
                for deg in range(0, 360, 2) if not blind or deg in range(350, 360)]
        raw.publish(create_cloud_xyz32(Header(
            frame_id="body", stamp=(old if stale else now).to_msg()), rays))
        cloud.publish(create_cloud_xyz32(Header(
            frame_id="missing_body" if missing_tf else "body", stamp=now.to_msg()),
            [(x - pose[0], y - pose[1], 0.0) for x, y in obstacles]))

    def pump(duration=0.18, **scene):
        end = time.monotonic() + duration
        while time.monotonic() < end:
            publish(**scene)
            cycle = time.monotonic() + 0.030
            while time.monotonic() < cycle:
                executor.spin_once(timeout_sec=0.005)

    def velocities():
        return [(msg.linear.x, msg.linear.y, msg.angular.z) for msg in chassis]

    def start(**scene):
        pump(**scene)
        chassis.clear()
        goal = DriveOnHeading.Goal(speed=0.14)
        goal.target.x = 0.15
        goal.time_allowance = Duration(seconds=2.5).to_msg()
        future = client.send_goal_async(goal)
        pump(**scene)
        assert future.done() and future.result().accepted
        return future.result()

    try:
        assert client.wait_for_server(timeout_sec=3.0)
        left = [(0.0, 0.38)]
        front = [(0.48, 0.0)]
        back_blocked = left + [(-0.46, 0.0)]
        goal = start(obstacles=left)
        result = goal.get_result_async()
        pump(obstacles=left)
        assert any(y < 0 for _, y, _ in velocities())
        assert all(y <= 0 and x == yaw == 0 for x, y, yaw in velocities())
        pump(obstacles=left, pose=(0.0, -0.16))
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED
        assert velocities()[-1] == (0.0, 0.0, 0.0)

        # A retry at the same stall cannot keep inching the chassis away.
        goal = start(obstacles=left)
        result = goal.get_result_async()
        pump(obstacles=left)
        assert result.result().status == GoalStatus.STATUS_ABORTED
        assert set(velocities()) == {(0.0, 0.0, 0.0)}

        goal = start(obstacles=front, site_x=0.5)
        result = goal.get_result_async()
        pump(obstacles=front, site_x=0.5)
        assert any(x < 0 for x, _, _ in velocities())
        assert all(x <= 0 and y == yaw == 0 for x, y, yaw in velocities())
        cancel = goal.cancel_goal_async()
        pump(obstacles=front, site_x=0.5)
        assert cancel.done() and len(cancel.result().goals_canceling) == 1
        assert result.result().status == GoalStatus.STATUS_CANCELED
        assert velocities()[-1] == (0.0, 0.0, 0.0)

        # A newly arrived obstacle must end the action and must not switch its direction.
        goal = start(obstacles=back_blocked, site_x=1.0)
        result = goal.get_result_async()
        pump(obstacles=back_blocked + [(0.0, -0.42)], site_x=1.0)
        assert result.result().status == GoalStatus.STATUS_ABORTED
        assert velocities()[-1] == (0.0, 0.0, 0.0)

        for scene in (
            {"obstacles": []},
            {"obstacles": left + [(0.40, 0.0)]},
            {"obstacles": back_blocked + [(0.0, -0.42)]},
            {"obstacles": back_blocked, "grid_hits": [(0.0, -0.51, 100)]},
            {"obstacles": back_blocked, "grid_hits": [(0.0, -0.51, -1)]},
            {"obstacles": back_blocked, "blind": True},
            {"obstacles": back_blocked, "stale": True},
            {"obstacles": back_blocked, "stale_grid": True},
            {"obstacles": back_blocked, "missing_tf": True},
        ):
            scene.update(site_x=-0.5)
            goal = start(**scene)
            result = goal.get_result_async()
            pump(**scene)
            assert result.result().status == GoalStatus.STATUS_ABORTED, scene
            assert set(velocities()) == {(0.0, 0.0, 0.0)}, scene

        # A person enters the stop zone before the chassis moves. The same
        # position can retry after the cooldown, but only after the zone clears.
        goal = start(obstacles=left)
        result = goal.get_result_async()
        assert any(y < 0 for _, y, _ in velocities())
        occupied = left + [(0.40, 0.0)]
        pump(obstacles=occupied)
        assert result.result().status == GoalStatus.STATUS_ABORTED
        assert velocities()[-1] == (0.0, 0.0, 0.0)

        goal = start(obstacles=left)
        result = goal.get_result_async()
        pump(obstacles=left)
        assert result.result().status == GoalStatus.STATUS_ABORTED
        assert set(velocities()) == {(0.0, 0.0, 0.0)}

        pump(duration=2.0, obstacles=occupied)
        goal = start(obstacles=occupied)
        result = goal.get_result_async()
        pump(obstacles=occupied)
        assert result.result().status == GoalStatus.STATUS_ABORTED
        assert set(velocities()) == {(0.0, 0.0, 0.0)}

        goal = start(obstacles=left)
        result = goal.get_result_async()
        assert any(y < 0 for _, y, _ in velocities())
        pump(obstacles=left, pose=(0.0, -0.16))
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED
        assert velocities()[-1] == (0.0, 0.0, 0.0)
    finally:
        executor.shutdown()
        relay.destroy_node()
        peer.destroy_node()
        context.shutdown()
