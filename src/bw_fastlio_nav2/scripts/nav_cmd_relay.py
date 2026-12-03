#!/usr/bin/env python3
"""Relay checked navigation commands and request the chassis software enable."""

import json
import math
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import Twist
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import DriveOnHeading
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from sensor_msgs.msg import JointState, PointCloud2
from sensor_msgs_py import point_cloud2

import tf2_ros

from bw_serial.srv import SetCtrlSrc
from recovery_sweep import STOP_ZONE_OCCUPIED, RecoveryScene, RecoverySweep, rotation


RECOVERY_SPEED = 0.14
RECOVERY_DISTANCE = 0.15
RECOVERY_TIMEOUT = 2.5
RECOVERY_DATA_AGE = 0.40
RECOVERY_REARM_DISTANCE = 0.40
RECOVERY_NO_MOTION_DISTANCE = 0.015
RECOVERY_STOP_RETRY_DELAY = 2.0


def _apply_transform(points, transform):
    q = transform.rotation
    xyz = (q.x, q.y, q.z)
    cross = 2 * np.cross(xyz, points)
    t = transform.translation
    return points + q.w * cross + np.cross(xyz, cross) + (t.x, t.y, t.z)


ARM_JOINT_NAMES = [
    f"{side}_{joint}_joint"
    for side in ("left", "right")
    for joint in (
        "shoulder_pitch", "shoulder_yaw", "shoulder_roll", "elbow_pitch",
        "wrist_roll", "wrist_pitch", "wrist_yaw",
    )
]


def corridor_clearance(data, width, height, resolution, origin_x, origin_y,
                       pose_x, pose_y, pose_yaw, direction, max_range,
                       blocked, half_width, lateral_step=0.05,
                       self_min_x=-0.48, self_max_x=0.12, self_half_y=0.33):
    """Distance along ``direction`` that a body-wide corridor stays clear.

    Costs use nav2's OccupancyGrid encoding (``253 -> 99``, ``254 -> 100``).
    Only cells at or above ``blocked`` count, so the 253 inscribed band - which
    surrounds every wall of a 1 m corridor - is not treated as an obstacle.

    Cells inside the robot's own footprint box are skipped: the cloud is only
    self-filtered over ``x in [-0.45, 0] y in [-0.25, 0.25]`` of the LiDAR
    frame, so the chassis' own side walls survive as lethal cells about 0.31 m
    away.  An outside obstacle cannot be inside the hull, so this loses
    nothing, and without it the look-ahead would report 0.31 m in every
    direction and hold the base still forever.

    Pure function so it can be tested without ROS.
    """
    cos_yaw = math.cos(pose_yaw)
    sin_yaw = math.sin(pose_yaw)
    cos_dir = math.cos(pose_yaw + direction)
    sin_dir = math.sin(pose_yaw + direction)
    half_steps = max(1, int(round(half_width / lateral_step)))
    offsets = [index * lateral_step
               for index in range(-half_steps, half_steps + 1)]

    steps = max(1, int(round(max_range / resolution)))
    for step in range(1, steps + 1):
        distance = step * resolution
        centre_x = pose_x + distance * cos_dir
        centre_y = pose_y + distance * sin_dir
        for offset in offsets:
            x = centre_x + offset * -sin_dir
            y = centre_y + offset * cos_dir
            delta_x = x - pose_x
            delta_y = y - pose_y
            along = delta_x * cos_yaw + delta_y * sin_yaw
            across = -delta_x * sin_yaw + delta_y * cos_yaw
            if self_min_x <= along <= self_max_x and abs(across) <= self_half_y:
                continue
            column = int((x - origin_x) / resolution)
            row = int((y - origin_y) / resolution)
            if column < 0 or row < 0 or column >= width or row >= height:
                continue
            if data[row * width + column] >= blocked:
                return distance
    return max_range


class NavCmdRelay(Node):
    def __init__(self, **kwargs) -> None:
        super().__init__("nav_cmd_relay", **kwargs)

        self.declare_parameter("input_topic", "/cmd_vel_safe")
        self.declare_parameter("output_topic", "Teleop/cmd_vel")
        self.declare_parameter("safety_cloud_topic", "/obstacle_points_live")
        self.declare_parameter("safety_cloud_timeout_sec", 0.5)
        self.declare_parameter("command_timeout_sec", 0.25)
        # The chassis takes linear.x as a normalised throttle (1.0 = full
        # speed), not as m/s. Measured from the 2026-10-31 bag: 0.30 in ->
        # 0.091 m/s out, i.e. a factor 3.2. MPPI models the command as m/s, so
        # without this factor every predicted arc is 3.2x wider than the one
        # the base actually drives and the controller overshoots every corner.
        self.declare_parameter("linear_scale", 1.0)
        # Sideways speed needs the same m/s -> normalised conversion as forward
        # (the base took ~0.32 of the requested value on x before scaling).
        self.declare_parameter("lateral_scale", 3.0)
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("enable_motion", False)
        self.declare_parameter("power_service", "set_ctrl_src")
        self.declare_parameter("power_value", 1)
        self.declare_parameter("power_retry_period_sec", 2.0)
        self.declare_parameter("arm_hold_enabled", False)
        self.declare_parameter("robot_version", "2.0")
        self.declare_parameter("left_joint_positions_rad", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("right_joint_positions_rad", Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter("arm_velocity_limit_rad_s", 0.3)
        self.declare_parameter("recovery_footprint", "")
        self.declare_parameter("recovery_stop_zone", "")
        self.declare_parameter("recovery_lidar_origin", [0.0, 0.0, 0.0])
        self.declare_parameter("recovery_reverse_scale", 1.0)

        # ------------------------------------------------------- look-ahead bumper
        # The costmap gives an earlier slowdown than the near-field stop zone.
        self.declare_parameter("bumper_enabled", True)
        self.declare_parameter("bumper_costmap_topic", "/local_costmap/costmap")
        self.declare_parameter("bumper_costmap_timeout_sec", 0.60)
        # Only lethal cells block: 99 is the inscribed band, which is everywhere
        # in a narrow corridor.
        self.declare_parameter("bumper_blocked_cost", 100)
        self.declare_parameter("bumper_stop_m", 0.45)
        self.declare_parameter("bumper_slow_m", 0.90)
        self.declare_parameter("bumper_half_width_m", 0.32)
        self.declare_parameter("bumper_stop_log_period_sec", 1.0)
        self.declare_parameter("bumper_base_frame", "base_footprint")
        # The self-filter that runs before the cloud ever reaches a costmap is
        # smaller than the chassis (see corridor_clearance), so the sweep has to
        # ignore the hull's own cells.
        self.declare_parameter("bumper_self_min_x", -0.48)
        self.declare_parameter("bumper_self_max_x", 0.12)
        self.declare_parameter("bumper_self_half_y", 0.33)

        self.command_timeout = float(
            self.get_parameter("command_timeout_sec").value
        )
        self.linear_scale = float(self.get_parameter("linear_scale").value)
        if self.linear_scale <= 0.0:
            raise ValueError("linear_scale must be positive")
        self.lateral_scale = float(self.get_parameter("lateral_scale").value)
        if self.lateral_scale <= 0.0:
            raise ValueError("lateral_scale must be positive")
        self.enable_motion = bool(self.get_parameter("enable_motion").value)
        self.power_value = int(self.get_parameter("power_value").value)
        self.power_retry_period = float(
            self.get_parameter("power_retry_period_sec").value
        )
        self.arm_hold_enabled = self.enable_motion and bool(
            self.get_parameter("arm_hold_enabled").value
        )
        self.arm_publisher = None
        self.arm_pose_sent = False
        if self.arm_hold_enabled:
            positions = []
            for side in ("left", "right"):
                values = self.get_parameter(f"{side}_joint_positions_rad").value
                if (values is None or len(values) != 7
                        or not all(math.isfinite(value) for value in values)):
                    raise ValueError(f"{side}_joint_positions_rad must contain 7 finite angles")
                positions.extend(values)
            velocity = float(self.get_parameter("arm_velocity_limit_rad_s").value)
            if not math.isfinite(velocity) or velocity <= 0.0:
                raise ValueError("arm_velocity_limit_rad_s must be finite and positive")
            self.arm_message = JointState()
            self.arm_message.name = ARM_JOINT_NAMES
            if self.get_parameter("robot_version").value == "standard":
                self.arm_message.name = [
                    f"A_{side}_Degree{joint}_joint"
                    for side in ("left", "right") for joint in range(1, 8)
                ]
            self.arm_message.position = positions
            self.arm_message.velocity = [velocity] * 14
            self.arm_message.effort = [0.0] * 14
            self.arm_publisher = self.create_publisher(
                JointState, "Teleop/joint_angle_solution/smooth", 10
            )
            # Keep the configured enable value unchanged. This robot's V3
            # firmware holds both arms with the original software-power value
            # 1; adding per-arm bits made the left arm lose holding force.

        self.bumper_enabled = bool(self.get_parameter("bumper_enabled").value)
        self.bumper_costmap_timeout = float(
            self.get_parameter("bumper_costmap_timeout_sec").value
        )
        self.bumper_blocked = int(
            self.get_parameter("bumper_blocked_cost").value
        )
        self.bumper_stop = float(self.get_parameter("bumper_stop_m").value)
        self.bumper_slow = float(self.get_parameter("bumper_slow_m").value)
        if self.bumper_slow <= self.bumper_stop:
            raise ValueError("bumper_slow_m must be greater than bumper_stop_m")
        self.bumper_half_width = float(
            self.get_parameter("bumper_half_width_m").value
        )
        self.bumper_base_frame = str(
            self.get_parameter("bumper_base_frame").value
        )
        self.bumper_self_min_x = float(
            self.get_parameter("bumper_self_min_x").value
        )
        self.bumper_self_max_x = float(
            self.get_parameter("bumper_self_max_x").value
        )
        self.bumper_self_half_y = float(
            self.get_parameter("bumper_self_half_y").value
        )
        self.bumper_log_period = float(
            self.get_parameter("bumper_stop_log_period_sec").value
        )
        self.bumper_costmap = None
        self.bumper_costmap_stamp = None
        self.bumper_last_log = 0.0
        self.bumper_last_scale = 1.0

        input_topic = str(self.get_parameter("input_topic").value)
        output_topic = str(self.get_parameter("output_topic").value)
        self.safety_cloud_topic = str(self.get_parameter("safety_cloud_topic").value)
        self.safety_cloud_timeout = float(self.get_parameter("safety_cloud_timeout_sec").value)
        if not math.isfinite(self.safety_cloud_timeout) or self.safety_cloud_timeout <= 0.0:
            raise ValueError("safety_cloud_timeout_sec must be finite and positive")
        self.safety_cloud_header = None
        self.safety_cloud = None
        self.recovery_raw_cloud = None
        self.recovery_goal = None
        self.recovery_pose = None
        self.recovery_interrupted = False
        self.recovery_reserved = False
        self.last_recovery_start = None
        self.recovery_stop_retry_at = None
        self.last_navigation_motion = float("-inf")
        recovery_footprint = self.get_parameter("recovery_footprint").value
        recovery_zone = self.get_parameter("recovery_stop_zone").value
        self.recovery_sweep = (RecoverySweep(json.loads(recovery_footprint),
                                             json.loads(recovery_zone))
                               if recovery_footprint and recovery_zone else None)
        self.recovery_lidar_origin = np.asarray(self.get_parameter("recovery_lidar_origin").value)
        self.recovery_reverse_scale = float(self.get_parameter("recovery_reverse_scale").value)
        if (self.recovery_lidar_origin.shape != (3,)
                or not np.isfinite(self.recovery_lidar_origin).all()
                or not 0.0 < self.recovery_reverse_scale <= 3.0):
            raise ValueError("invalid recovery sensor origin or reverse scale")

        self.publisher = self.create_publisher(Twist, output_topic, 10)
        self.subscription = self.create_subscription(
            Twist, input_topic, self.on_command, 10
        )
        if self.safety_cloud_topic:
            self.safety_cloud_subscription = self.create_subscription(
                PointCloud2, self.safety_cloud_topic, self.on_safety_cloud,
                qos_profile_sensor_data,
            )

        self.tf_buffer = None
        if self.bumper_enabled or self.safety_cloud_topic or self.recovery_sweep:
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        if self.bumper_enabled or self.recovery_sweep:
            self.bumper_subscription = self.create_subscription(
                OccupancyGrid,
                str(self.get_parameter("bumper_costmap_topic").value),
                self.on_costmap,
                5,
            )
        if self.recovery_sweep:
            self.recovery_raw_subscription = self.create_subscription(
                PointCloud2, "/cloud_registered_body", self.on_recovery_raw_cloud,
                qos_profile_sensor_data,
            )
        if recovery_footprint:
            self.recovery_server = ActionServer(
                self, DriveOnHeading, "/obstacle_step_aside", self.execute_recovery,
                goal_callback=self.accept_recovery,
                cancel_callback=lambda _: CancelResponse.ACCEPT,
                result_timeout=10,
            )

        self.last_command = Twist()
        self.last_command_monotonic = None
        self.stale_logged = False
        self.safety_cloud_blocked = False

        self.armed = not self.enable_motion
        self.power_pending = False
        self.last_power_attempt = 0.0
        self.power_client = None
        if self.enable_motion:
            self.power_client = self.create_client(
                SetCtrlSrc, str(self.get_parameter("power_service").value)
            )

        rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self.timer = self.create_timer(1.0 / rate, self.on_timer)

        self.get_logger().info(
            "nav_cmd_relay: %s -> %s, linear.x scaled by %.3f and linear.y by "
            "%.3f, both clamped to [-1, 1], stale after %.2f s, "
            "enable_motion=%s"
            % (input_topic, output_topic, self.linear_scale,
               self.lateral_scale, self.command_timeout, self.enable_motion)
        )
        if self.arm_hold_enabled:
            self.get_logger().info(
                "navigation arm pose: send once after enable request is accepted, "
                f"velocity limit={velocity:.3f} rad/s, control_flag={self.power_value}"
            )

    # ------------------------------------------------------------------ input
    def on_command(self, msg: Twist) -> None:
        if msg.linear.x or msg.linear.y or msg.angular.z:
            self.last_navigation_motion = time.monotonic()
            if self.recovery_reserved:
                self.recovery_interrupted = True
        if self.recovery_reserved:
            return
        self.last_command = msg
        self.last_command_monotonic = time.monotonic()
        if self.stale_logged:
            self.stale_logged = False
            self.get_logger().info("command stream resumed")

    def on_safety_cloud(self, msg: PointCloud2) -> None:
        self.safety_cloud_header = msg.header
        if self.recovery_sweep:
            self.safety_cloud = msg

    def on_recovery_raw_cloud(self, msg: PointCloud2) -> None:
        self.recovery_raw_cloud = msg

    def safety_cloud_ready(self) -> bool:
        header = self.safety_cloud_header
        if header is None or not header.frame_id:
            return False
        now = self.get_clock().now()
        stamp = Time.from_msg(header.stamp, clock_type=now.clock_type)
        age = (now - stamp).nanoseconds * 1e-9
        return (
            stamp.nanoseconds > 0 and 0.0 <= age <= self.safety_cloud_timeout
            and self.tf_buffer.can_transform(self.bumper_base_frame, header.frame_id, stamp)
        )

    # ------------------------------------------------------------------ power
    def request_power(self, now: float) -> None:
        if self.armed or self.power_pending:
            return
        if now - self.last_power_attempt < self.power_retry_period:
            return
        if self.power_client is None or not self.power_client.service_is_ready():
            return

        self.last_power_attempt = now
        self.power_pending = True
        request = SetCtrlSrc.Request()
        request.value = self.power_value
        future = self.power_client.call_async(request)
        future.add_done_callback(self.on_power_done)

    def on_power_done(self, future) -> None:
        self.power_pending = False
        try:
            response = future.result()
        except Exception as exc:  # rclpy service exceptions vary by RMW
            self.get_logger().error(f"power request failed: {exc}")
            return
        if response.success:
            self.armed = True
            self.get_logger().warning(
                f"chassis enable accepted (value={self.power_value}): "
                f"{response.message}"
            )
        else:
            self.get_logger().error(
                f"chassis enable rejected: {response.message}"
            )

    # ------------------------------------------------------------------ bumper
    def on_costmap(self, msg: OccupancyGrid) -> None:
        self.bumper_costmap = msg
        self.bumper_costmap_stamp = time.monotonic()

    def robot_pose_in(self, frame):
        """(x, y, yaw) of the base in ``frame``, or None when the TF is missing."""
        if self.tf_buffer is None:
            return None
        try:
            transform = self.tf_buffer.lookup_transform(
                frame, self.bumper_base_frame, Time()
            )
        except Exception:  # tf2 raises several unrelated types here
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        return translation.x, translation.y, yaw

    def apply_bumper(self, command: Twist) -> Twist:
        """Scale the command down so the base stops before it touches something.

        Works on the direction the command actually points at, so it protects
        the front while driving forwards, the back while backing up and the
        flank while strafing out of a corner.  Nav2 keeps asking for the same
        velocity, so the base simply stands still with the command pinned at
        zero until the path or the obstacle changes - which is the behaviour
        wanted in front of a person in a corridor too narrow to pass.
        """
        if not self.bumper_enabled or self.bumper_costmap is None:
            return command
        if time.monotonic() - self.bumper_costmap_stamp > self.bumper_costmap_timeout:
            return command
        speed = math.hypot(command.linear.x, command.linear.y)
        if speed < 0.02:
            return command
        grid = self.bumper_costmap
        pose = self.robot_pose_in(grid.header.frame_id)
        if pose is None:
            return command
        info = grid.info
        direction = math.atan2(command.linear.y, command.linear.x)
        distance = corridor_clearance(
            grid.data, info.width, info.height, info.resolution,
            info.origin.position.x, info.origin.position.y,
            pose[0], pose[1], pose[2], direction, self.bumper_slow,
            self.bumper_blocked, self.bumper_half_width,
            self_min_x=self.bumper_self_min_x,
            self_max_x=self.bumper_self_max_x,
            self_half_y=self.bumper_self_half_y,
        )
        if distance <= self.bumper_stop:
            scale = 0.0
        elif distance < self.bumper_slow:
            scale = (distance - self.bumper_stop) / (
                self.bumper_slow - self.bumper_stop
            )
        else:
            scale = 1.0

        now = time.monotonic()
        if scale < 0.999 and now - self.bumper_last_log > self.bumper_log_period:
            self.bumper_last_log = now
            self.get_logger().warning(
                "bumper: obstacle at %.2f m towards %+.0f deg, scaling %.2f m/s "
                "to %.0f%%" % (distance, math.degrees(direction), speed,
                               scale * 100.0)
            )
        self.bumper_last_scale = scale
        if scale >= 0.999:
            return command
        out = Twist()
        out.linear.x = command.linear.x * scale
        out.linear.y = command.linear.y * scale
        out.angular.z = command.angular.z
        return out

    # ------------------------------------------------------------- step aside
    def accept_recovery(self, request):
        # DriveOnHeading is the Humble BT transport. Direction and limits are
        # selected here; clients cannot request arbitrary chassis motion.
        if (self.recovery_reserved or not self.recovery_sweep or not self.enable_motion or not self.armed
                or time.monotonic() - self.last_navigation_motion < 0.25
                or request.target.y != 0.0 or request.target.z != 0.0
                or not math.isclose(request.target.x, RECOVERY_DISTANCE, abs_tol=1e-5)
                or not math.isclose(request.speed, RECOVERY_SPEED, abs_tol=1e-5)):
            return GoalResponse.REJECT
        self.recovery_reserved = True
        self.recovery_interrupted = False
        self.last_command = Twist()
        self.last_command_monotonic = None
        return GoalResponse.ACCEPT

    async def execute_recovery(self, handle):
        self.recovery_goal = handle
        self.recovery_started = time.monotonic()
        self.recovery_pose = None
        self.recovery_result = Future()
        return await self.recovery_result

    def _recovery_stamp(self, header, now):
        stamp = Time.from_msg(header.stamp, clock_type=now.clock_type)
        if (not header.frame_id or stamp.nanoseconds <= 0
                or not 0.0 <= (now - stamp).nanoseconds * 1e-9 <= RECOVERY_DATA_AGE):
            raise ValueError("stale or missing sensor/pose stamp")
        return stamp

    def _recovery_scene(self):
        grid, cloud, raw = self.bumper_costmap, self.safety_cloud, self.recovery_raw_cloud
        if grid is None or cloud is None or raw is None:
            raise ValueError("waiting for costmap and both LiDAR streams")
        now = self.get_clock().now()
        self._recovery_stamp(grid.header, now)
        if abs(grid.info.origin.orientation.w) < 0.99999 or grid.info.resolution <= 0.0:
            raise ValueError("unsupported costmap geometry")
        frame = grid.header.frame_id
        base = self.tf_buffer.lookup_transform(frame, self.bumper_base_frame, Time())
        self._recovery_stamp(base.header, now)
        t, q = base.transform.translation, base.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        pose = np.array((t.x, t.y, yaw))
        if not np.isfinite(pose).all():
            raise ValueError("invalid base pose")

        def points_at_stamp(message):
            stamp = self._recovery_stamp(message.header, now)
            fields = point_cloud2.read_points(message, field_names=["x", "y", "z"])
            points = np.column_stack((fields["x"], fields["y"], fields["z"]))
            points = points[np.isfinite(points).all(axis=1)]
            world_tf = self.tf_buffer.lookup_transform(frame, message.header.frame_id, stamp)
            base_tf = self.tf_buffer.lookup_transform(
                self.bumper_base_frame, message.header.frame_id, stamp)
            return points, world_tf.transform, _apply_transform(points, base_tf.transform)[:, 2]

        points, transform, heights = points_at_stamp(cloud)
        obstacles = _apply_transform(points[(heights >= -0.30) & (heights <= 2.0)], transform)
        points, transform, heights = points_at_stamp(raw)
        endpoints = _apply_transform(points[(heights >= -0.35) & (heights <= 0.30)], transform)
        origin = _apply_transform(self.recovery_lidar_origin[None, :], transform)[0, :2]
        return RecoveryScene(pose, grid, obstacles[:, :2], origin, endpoints[:, :2])

    def _finish_recovery(self, now, reason, *, success=False):
        self.publisher.publish(Twist())
        handle = self.recovery_goal
        if handle.is_cancel_requested:
            handle.canceled()
        elif success:
            handle.succeed()
        else:
            handle.abort()
        self.get_logger().info(f"obstacle recovery: {reason}")
        elapsed = now - self.recovery_started
        self.recovery_result.set_result(DriveOnHeading.Result(total_elapsed_time=Duration(
            sec=int(elapsed), nanosec=int((elapsed % 1.0) * 1e9))))
        self.recovery_goal = None
        self.recovery_reserved = False

    def _tick_recovery(self, now):
        handle = self.recovery_goal
        if handle is None:
            self.publisher.publish(Twist())
            return
        if handle.is_cancel_requested or self.recovery_interrupted:
            self._finish_recovery(now, "canceled or superseded by navigation")
            return
        elapsed = now - self.recovery_started
        if elapsed >= RECOVERY_TIMEOUT:
            self._finish_recovery(now, "timed out")
            return
        try:
            scene = self._recovery_scene()
            if self.recovery_pose is None:
                distance = (math.inf if self.last_recovery_start is None else float(
                    np.linalg.norm(scene.pose[:2] - self.last_recovery_start)))
                same_site = distance < RECOVERY_REARM_DISTANCE
                if same_site and (self.recovery_stop_retry_at is None
                                  or distance >= RECOVERY_NO_MOTION_DISTANCE):
                    self._finish_recovery(now, "already tried at this position; waiting to replan")
                    return
                if same_site and now < self.recovery_stop_retry_at:
                    self._finish_recovery(now, "waiting after near-field stop")
                    return
                if not self.recovery_sweep.has_near_obstacle(scene):
                    self._finish_recovery(now, "no nearby obstacle; waiting to replan")
                    return
                blocked = []
                for label, direction in self.recovery_sweep.ranked_directions(scene):
                    reason = self.recovery_sweep.block_reason(scene, direction, RECOVERY_DISTANCE)
                    if reason is None:
                        self.recovery_direction = direction
                        self.recovery_pose = scene.pose
                        # Keep the original anchor across blocked retries so
                        # several tiny steps cannot accumulate unnoticed.
                        if not same_site:
                            self.last_recovery_start = scene.pose[:2].copy()
                        self.recovery_stop_retry_at = None
                        self.get_logger().info(f"obstacle recovery: stepping {label}")
                        break
                    blocked.append(f"{label}: {reason}")
                else:
                    self._finish_recovery(now, "; ".join(blocked))
                    return
            offset = (scene.pose[:2] - self.recovery_pose[:2]) @ rotation(self.recovery_pose[2])
            dx, dy = self.recovery_direction
            progress = float(offset @ (dx, dy))
            drift = float(offset @ (-dy, dx))
            yaw_change = math.remainder(float(scene.pose[2] - self.recovery_pose[2]), 2 * math.pi)
            if abs(drift) > 0.035 or abs(yaw_change) > 0.06 or progress < -0.025:
                self._finish_recovery(now, "unexpected chassis displacement or heading")
                return
            if progress >= RECOVERY_DISTANCE:
                self._finish_recovery(now, "step complete; replanning", success=True)
                return
            reason = self.recovery_sweep.block_reason(
                scene, self.recovery_direction, RECOVERY_DISTANCE - progress)
            if reason is not None:
                if (reason == STOP_ZONE_OCCUPIED and np.linalg.norm(
                        scene.pose[:2] - self.last_recovery_start) < RECOVERY_NO_MOTION_DISTANCE):
                    self.recovery_stop_retry_at = now + RECOVERY_STOP_RETRY_DELAY
                self._finish_recovery(now, f"step stopped: {reason}")
                return
            if elapsed >= 0.9 and progress < RECOVERY_NO_MOTION_DISTANCE:
                self._finish_recovery(now, "chassis did not move")
                return
        except (tf2_ros.TransformException, ValueError, TypeError, AssertionError) as exc:
            self._finish_recovery(now, f"sensor check failed: {exc}")
            return

        handle.publish_feedback(DriveOnHeading.Feedback(distance_traveled=max(0.0, progress)))
        speed = min(RECOVERY_SPEED, 0.55 * elapsed)
        command = Twist()
        command.linear.x = dx * speed
        command.linear.y = dy * speed
        output = self.output_command(command)
        if dx < 0:
            output.linear.x = dx * speed * self.recovery_reverse_scale
        self.publisher.publish(output)

    # ------------------------------------------------------------------ output
    def output_command(self, command: Twist) -> Twist:
        """Copy the command and convert m/s into the chassis' normalised unit."""
        out = Twist()
        out.linear.x = max(-1.0, min(1.0, command.linear.x * self.linear_scale))
        out.linear.y = max(
            -1.0, min(1.0, command.linear.y * self.lateral_scale))
        out.linear.z = command.linear.z
        out.angular.x = command.angular.x
        out.angular.y = command.angular.y
        out.angular.z = command.angular.z
        return out

    # ------------------------------------------------------------------ timer
    def on_timer(self) -> None:
        now = time.monotonic()
        self.request_power(now)
        # The serial service accepts the request before applying software power.
        # Send the pose once the request is staged and the subscriber is ready.
        if (self.arm_publisher is not None and self.armed
                and not self.arm_pose_sent
                and self.arm_publisher.get_subscription_count() > 0):
            self.arm_message.header.stamp = self.get_clock().now().to_msg()
            self.arm_publisher.publish(self.arm_message)
            self.arm_pose_sent = True
            self.get_logger().info("navigation arm target sent to serial node")

        if self.recovery_reserved:
            self._tick_recovery(now)
            return

        fresh = (
            self.last_command_monotonic is not None
            and now - self.last_command_monotonic <= self.command_timeout
        )
        if fresh:
            command = self.last_command
            moving = bool(command.linear.x or command.linear.y or command.angular.z)
            # Humble's monitor can forward a command with no valid source.
            if moving and self.safety_cloud_topic and not self.safety_cloud_ready():
                if not self.safety_cloud_blocked:
                    self.get_logger().warning("obstacle cloud missing, stale or missing TF; stopping chassis")
                self.safety_cloud_blocked = True
                self.last_command = Twist()
                self.publisher.publish(Twist())
                return
            if moving and self.safety_cloud_blocked:
                self.safety_cloud_blocked = False
                self.get_logger().info("obstacle cloud ready; accepting checked velocity")
            self.publisher.publish(
                self.output_command(self.apply_bumper(command)))
            return

        if not self.stale_logged:
            self.stale_logged = True
            self.get_logger().warning(
                "no fresh command for %.2f s, publishing zero velocity"
                % self.command_timeout
            )
        self.publisher.publish(Twist())


def main() -> None:
    rclpy.init()
    node = NavCmdRelay()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
