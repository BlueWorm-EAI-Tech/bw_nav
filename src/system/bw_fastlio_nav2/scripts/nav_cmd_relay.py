#!/usr/bin/env python3
"""Relay fresh commands only while chassis authority and the Action guard agree."""

import signal
import math
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_action_status_default,
)
from rclpy.time import Time
from std_msgs.msg import String, UInt64
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState
from pro_feedback_joint_states import mapped_feedback

import tf2_ros

from bw_serial.srv import SetCtrlSrc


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


_ACTIVE_GOAL = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
                GoalStatus.STATUS_CANCELING)
_TERMINAL_GOAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_CANCELED,
                  GoalStatus.STATUS_ABORTED)
# The single writer may increment equal ROS timestamps by a few nanoseconds
# to order an active zero and its release in the same clock tick.
_LEASE_FUTURE_TOLERANCE_NS = 1_000_000
_NSEC = 1_000_000_000


def stamp_ns(stamp):
    return stamp.sec * _NSEC + stamp.nanosec


def twist_values(twist):
    return (twist.linear.x, twist.linear.y, twist.linear.z,
            twist.angular.x, twist.angular.y, twist.angular.z)


def valid_recovery_twist(twist):
    vx, vy, vz, wx, wy, wz = twist_values(twist)
    return (all(math.isfinite(value) for value in (vx, vy, vz, wx, wy, wz))
            and vz == wx == wy == wz == 0.0
            and (vx > 0.0 or (vx == 0.0 and vy == 0.0)))


class RecoveryLease:
    """An ordered velocity/ownership stream, independently gated by Action status."""

    def __init__(self, frame, timeout):
        self.frame = frame
        self.timeout = timeout
        self.timeout_ns = int(timeout * _NSEC)
        self.goal = None  # (acceptance stamp, UUID, status)
        self.release_required_after = 0
        self.lease_active = False
        self.lease_stamp = 0
        self.release_stamp = 0
        self.recovery_twist = None
        self.recovery_receipt = None
        self.ros_progress_stamp = 0
        self.ros_progress_receipt = None

    @property
    def owned(self):
        return (self.lease_active
                or self.release_stamp < self.release_required_after
                or (self.goal is not None and self.goal[2] in _ACTIVE_GOAL))

    def observe_status(self, statuses):
        candidates = []
        for entry in statuses:
            stamp = stamp_ns(entry.goal_info.stamp)
            if entry.status in _ACTIVE_GOAL + _TERMINAL_GOAL and stamp > 0:
                candidates.append((stamp, bytes(entry.goal_info.goal_id.uuid),
                                   entry.status))
        # An empty or older snapshot never releases ownership. Goal acceptance
        # stamps order goals; within a UUID, only forward transitions are valid.
        if not candidates:
            return False
        latest_stamp = max(goal[0] for goal in candidates)
        if self.goal is not None and latest_stamp < self.goal[0]:
            return False
        latest = [goal for goal in candidates if goal[0] == latest_stamp]
        if len({goal[1] for goal in latest}) > 1 or (
                self.goal is not None and latest_stamp == self.goal[0]
                and self.goal[1] != latest[0][1]):
            # Distinct UUIDs with equal acceptance timestamps cannot be ordered.
            # Don't choose an authority until a newer goal makes it unambiguous.
            new_goal = (latest_stamp, None, GoalStatus.STATUS_ACCEPTED)
        else:
            new_goal = max(latest, key=lambda goal: goal[2])
        if self.goal is not None and new_goal[:2] == self.goal[:2]:
            previous_status = self.goal[2]
            if previous_status in _TERMINAL_GOAL or new_goal[2] <= previous_status:
                return False
        self.goal = new_goal
        if new_goal[2] in _ACTIVE_GOAL:
            self.release_required_after = max(self.release_required_after, new_goal[0])
        self.recovery_twist = None
        return True

    def observe_lease(self, msg, now, ros_now):
        stamp = stamp_ns(msg.header.stamp)
        if (stamp <= self.lease_stamp or ros_now <= 0
                or msg.header.stamp.nanosec >= _NSEC
                or stamp - ros_now > _LEASE_FUTURE_TOLERANCE_NS):
            return False
        is_active = msg.header.frame_id == self.frame
        fresh = self.fresh_stamp(stamp, ros_now)
        is_release = (fresh and not msg.header.frame_id
                      and not any(twist_values(msg.twist)))
        if not (is_active or is_release):
            return False
        was_active = self.lease_active
        self.lease_stamp = stamp
        self.lease_active = is_active
        self.recovery_twist = None
        if is_release:
            self.release_stamp = stamp
        elif (fresh and was_active and self.goal is not None
              and self.goal[2] == GoalStatus.STATUS_EXECUTING
              and self.release_stamp < self.goal[0] <= stamp
              and valid_recovery_twist(msg.twist)):
            self.recovery_twist = msg.twist
            self.recovery_receipt = now
        # Active zero and release both stop immediately. An active lease does
        # not expire into normal motion: it remains an owner until release.
        return (is_release or not was_active or self.recovery_twist is None
                or not any(twist_values(msg.twist)))

    def fresh_stamp(self, stamp, ros_now):
        return (stamp > 0 and ros_now > 0 and
                -_LEASE_FUTURE_TOLERANCE_NS <= ros_now - stamp < self.timeout_ns)

    def command(self, now, ros_now):
        if ros_now > self.ros_progress_stamp:
            self.ros_progress_stamp = ros_now
            self.ros_progress_receipt = now
        if (self.recovery_twist is not None
                and self.ros_progress_receipt is not None
                and now - self.ros_progress_receipt < self.timeout
                and ros_now >= self.ros_progress_stamp
                and 0.0 <= now - self.recovery_receipt < self.timeout
                and self.fresh_stamp(self.lease_stamp, ros_now)):
            return self.recovery_twist
        # A cached sample cannot resume merely because a stopped/jumped clock
        # catches up. Only a new heartbeat can authorize further movement.
        self.recovery_twist = None
        return None


class NavCmdRelay(Node):
    def __init__(self) -> None:
        super().__init__("nav_cmd_relay")

        self.declare_parameter("input_topic", "/cmd_vel")
        self.declare_parameter("output_topic", "Teleop/cmd_vel")
        # escape_node publishes here while it drives the robot out of a corner.
        # It takes priority because it is the only thing that can move the base
        # while the look-ahead bumper pins the relayed command at zero, i.e.
        # exactly while the robot is stuck against whatever it hit.
        self.declare_parameter("escape_topic", "/escape_cmd_vel")
        self.declare_parameter("escape_timeout_sec", 0.30)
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
        self.patrol_guard = self.declare_parameter("patrol_guard", False).value
        self.snapshot_id = self.declare_parameter("patrol_snapshot", "").value
        self.limit = self.limit_seen = self.cloud_seen = 0.
        self.mask = None
        if self.patrol_guard:
            from sensor_msgs.msg import PointCloud2
            from rclpy.qos import qos_profile_sensor_data
            self.guard_pub = self.create_publisher(String, "/patrol/guard", 1)
            self.create_subscription(String, "/patrol/limit", self.on_limit, 1)
            self.create_subscription(PointCloud2, "/cloud_self_filtered", self.on_cloud, qos_profile_sensor_data)
            self.create_subscription(OccupancyGrid, "/planning_zones/mask", self.on_mask,
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.declare_parameter("esdf_recovery_enabled", False)
        self.declare_parameter("esdf_recovery_lease_topic", "/nav/esdf_recovery_lease")
        self.declare_parameter(
            "esdf_recovery_status_topic", "/esdf_forward_recovery/_action/status"
        )
        self.declare_parameter("esdf_recovery_command_timeout_sec", 0.15)
        self.declare_parameter("power_service", "set_ctrl_src")
        self.declare_parameter("power_value", 1)
        self.declare_parameter("power_retry_period_sec", 2.0)
        # Non-empty in the sdk backend: request this control source from the
        # teleop control router before asking for chassis power.
        self.declare_parameter("switch_input_mode", "")
        self.declare_parameter("input_mode_topic", "sys/input_mode")
        self.declare_parameter("input_mode_state_topic", "sys/input_mode_state")
        self.shutdown_mode = self.declare_parameter("shutdown_mode", 0).value
        if self.shutdown_mode not in (0, 1):
            raise ValueError("shutdown_mode must be 0 or 1")
        feedback_topic = self.declare_parameter("feedback_topic", "joint_states_fdb_V3").value

        # ------------------------------------------------------- look-ahead bumper
        # Nothing else in the stack can stop the base *before* contact: RPP's
        # use_collision_detection has to stay off (it tests the padded footprint
        # against lethal+inscribed, and the body already sits inside that band in
        # a 1 m corridor), and collision_monitor only reacts once a point is
        # inside hull+5 cm.  The relay sees the final command, so it can sweep
        # the direction it points at and brake in time.
        self.declare_parameter("bumper_enabled", True)
        self.declare_parameter("bumper_costmap_topic", "/local_costmap/costmap")
        self.declare_parameter("bumper_costmap_timeout_sec", 0.60)
        # Only lethal cells block: 99 is the inscribed band, which is everywhere
        # in a narrow corridor.
        self.declare_parameter("bumper_blocked_cost", 100)
        self.declare_parameter("bumper_stop_m", 0.28)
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
        if not math.isfinite(self.linear_scale) or self.linear_scale <= 0.0:
            raise ValueError("linear_scale must be positive")
        self.lateral_scale = float(self.get_parameter("lateral_scale").value)
        if not math.isfinite(self.lateral_scale) or self.lateral_scale <= 0.0:
            raise ValueError("lateral_scale must be positive")
        self.enable_motion = bool(self.get_parameter("enable_motion").value)
        self.esdf_recovery_enabled = bool(
            self.get_parameter("esdf_recovery_enabled").value
        )
        self.power_value = int(self.get_parameter("power_value").value)
        self.power_retry_period = float(
            self.get_parameter("power_retry_period_sec").value
        )
        self.switch_input_mode = str(
            self.get_parameter("switch_input_mode").value
        ).strip().lower()
        if self.switch_input_mode not in ("", "sdk"):
            raise ValueError("switch_input_mode must be empty or sdk")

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
        escape_topic = str(self.get_parameter("escape_topic").value)
        self.escape_timeout = float(
            self.get_parameter("escape_timeout_sec").value
        )

        self.publisher = self.create_publisher(Twist, output_topic, 10)
        self.subscription = self.create_subscription(
            Twist, input_topic, self.on_command,
            1 if self.esdf_recovery_enabled else 10,
        )

        self.input_mode_state = None
        self.input_mode_pub = None
        self.input_mode_state_subscription = None
        self.stopping = False
        self.may_request_sdk = True
        self.feedback_at = -math.inf
        self.feedback_stamp = 0
        self.feedback_count = 0
        self.token = self.clear_token = 0
        self.clear_at = self.ready_at = -math.inf
        self.forwarding = False
        self.ready_pub = self.create_publisher(UInt64, "/nav/control_ready", 1)
        self.create_subscription(UInt64, "/nav/control_clear", self.on_guard, 1)
        if self.enable_motion and self.switch_input_mode:
            self.create_subscription(JointState, feedback_topic, self.on_feedback,
                                     QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.input_mode_pub = self.create_publisher(
                String, str(self.get_parameter("input_mode_topic").value), 10
            )
            self.input_mode_state_subscription = self.create_subscription(
                String,
                str(self.get_parameter("input_mode_state_topic").value),
                self.on_input_mode_state,
                QoSProfile(
                    depth=1,
                    reliability=ReliabilityPolicy.RELIABLE,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                ),
            )
        self.recovery = None
        self.normal_resume = 0.0
        if self.esdf_recovery_enabled:
            recovery_timeout = float(
                self.get_parameter("esdf_recovery_command_timeout_sec").value
            )
            if not math.isfinite(recovery_timeout) or recovery_timeout <= 0.0:
                raise ValueError("esdf_recovery_command_timeout_sec must be positive and finite")
            if not math.isfinite(self.command_timeout) or self.command_timeout <= 0.0:
                raise ValueError("command_timeout_sec must be positive and finite")
            self.recovery = RecoveryLease(self.bumper_base_frame, recovery_timeout)
            self.recovery_subscription = self.create_subscription(
                TwistStamped,
                str(self.get_parameter("esdf_recovery_lease_topic").value),
                self.on_recovery_lease,
                10,
            )
            self.recovery_status_subscription = self.create_subscription(
                GoalStatusArray,
                str(self.get_parameter("esdf_recovery_status_topic").value),
                self.on_recovery_status,
                qos_profile_action_status_default,
            )
        else:
            self.escape_subscription = self.create_subscription(
                Twist, escape_topic, self.on_escape, 10
            )

        self.tf_buffer = None
        if self.bumper_enabled:
            self.bumper_subscription = self.create_subscription(
                OccupancyGrid,
                str(self.get_parameter("bumper_costmap_topic").value),
                self.on_costmap,
                5,
            )
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.last_command = Twist()
        self.last_command_monotonic = None
        self.last_escape = None
        self.last_escape_monotonic = None
        self.stale_logged = False

        self.armed = False
        self.power_pending = None
        self.last_power_attempt = 0.0
        self.control_epoch = 0
        self.power_request_id = 0
        self.power_client = None
        if self.enable_motion:
            self.power_client = self.create_client(
                SetCtrlSrc, str(self.get_parameter("power_service").value)
            )

        rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self.watchdog_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.timer = self.create_timer(1.0 / rate, self.on_timer, clock=self.watchdog_clock)

        self.get_logger().info(
            "nav_cmd_relay: %s -> %s, linear.x scaled by %.3f and linear.y by "
            "%.3f, both clamped to [-1, 1], stale after %.2f s, "
            "enable_motion=%s"
            % (input_topic, output_topic, self.linear_scale,
               self.lateral_scale, self.command_timeout, self.enable_motion)
        )

    # ------------------------------------------------------------------ input
    def on_command(self, msg: Twist) -> None:
        if not self.forwarding:
            return
        now = time.monotonic()
        if now < self.normal_resume or (self.recovery is not None and self.recovery.owned):
            return
        if not all(math.isfinite(value) for value in twist_values(msg)):
            self.clear_command()
            self.publisher.publish(Twist())
            return
        self.last_command = msg
        self.last_command_monotonic = now
        if self.stale_logged:
            self.stale_logged = False
            self.get_logger().info("command stream resumed")

    def clear_command(self) -> None:
        self.last_command = Twist()
        self.last_command_monotonic = None

    def on_recovery_status(self, msg: GoalStatusArray) -> None:
        if self.recovery.observe_status(msg.status_list):
            self.on_recovery_change()

    def on_recovery_lease(self, msg: TwistStamped) -> None:
        if self.recovery.observe_lease(
                msg, time.monotonic(), self.get_clock().now().nanoseconds):
            self.on_recovery_change()

    def on_recovery_change(self) -> None:
        self.clear_command()
        if self.forwarding:
            self.publisher.publish(Twist())
        if not self.recovery.owned:
            # Humble cannot supply a source stamp for the normal Twist here.
            # Discard callbacks for a full normal watchdog after release; the
            # depth-one subscription drains the retired FollowPath publisher.
            self.normal_resume = time.monotonic() + self.command_timeout

    def on_escape(self, msg: Twist) -> None:
        if not self.forwarding or time.monotonic() < self.normal_resume:
            return
        if not all(math.isfinite(value) for value in twist_values(msg)):
            self.last_escape = None
            return
        # A zero escape command means "I am not driving the base", so it must
        # release control rather than latch it: the relay treats any message on
        # this topic as authoritative for escape_timeout_sec, and an idle node
        # that keeps publishing zeros would out-rank the relay input forever.
        if (abs(msg.linear.x) < 1e-6 and abs(msg.linear.y) < 1e-6
                and abs(msg.angular.z) < 1e-6):
            self.last_escape = None
            return
        self.last_escape = msg
        self.last_escape_monotonic = time.monotonic()

    # ---------------------------------------------------------- input source
    def on_guard(self, msg):
        self.clear_at = time.monotonic()
        self.clear_token = msg.data

    def on_feedback(self, msg):
        stamp = stamp_ns(msg.header.stamp)
        if (stamp <= self.feedback_stamp or not -0.05 <= (time.time_ns() - stamp) / 1e9 < 0.5
                or mapped_feedback(msg, -100.0) is None):
            return
        now = time.monotonic()
        if now - self.feedback_at >= 0.5:
            self.feedback_count = 0
            if self.armed or self.power_pending is not None:
                self.lose_feedback()
        self.feedback_at, self.feedback_stamp = now, stamp
        self.feedback_count += 1

    def fresh(self, now):
        return not self.switch_input_mode or (
            self.feedback_count >= 3 and now - self.feedback_at < 0.5)

    def clear_inputs(self):
        self.clear_command()
        self.last_escape = self.last_escape_monotonic = None
        if self.recovery is not None:
            self.recovery.recovery_twist = None
        self.forwarding = False

    def invalidate(self):
        self.clear_inputs()
        self.armed = False
        self.control_epoch = self.token = self.clear_token = 0
        if self.power_pending is not None:
            pending, self.power_pending = self.power_pending, None
            pending.cancel()
        self.ready_pub.publish(UInt64(data=0))

    def lose_feedback(self):
        if self.forwarding and self.input_mode_state == 'sdk':
            self.publisher.publish(Twist())
        self.may_request_sdk = False
        self.invalidate()
        self.get_logger().error('SDK feedback lost; previous commands and epoch discarded')

    def on_input_mode_state(self, msg: String) -> None:
        state = str(msg.data or '').strip().lower()
        if state == self.input_mode_state:
            return
        self.input_mode_state = state
        if state != 'none':
            self.may_request_sdk = False
        self.invalidate()
        self.get_logger().warning(f'control owner: {state!r}; waiting for SDK authority')

    def make_power_request(self, value):
        self.power_request_id += 1
        return SetCtrlSrc.Request(value=value, source=self.switch_input_mode,
                                  control_epoch=self.control_epoch,
                                  request_id=self.power_request_id)

    def request_power(self, now):
        if not self.enable_motion or self.stopping or self.armed or not self.fresh(now):
            return
        if self.switch_input_mode and self.input_mode_state != 'sdk':
            # One startup request ONLY from idle. Never fight a human operator.
            if (self.may_request_sdk and self.input_mode_state == 'none'
                    and self.input_mode_pub.get_subscription_count() > 0
                    and self.power_client.service_is_ready()):
                self.may_request_sdk = False
                self.input_mode_pub.publish(String(data='sdk'))
                self.get_logger().info('requested SDK ownership once; waiting for confirmation')
            return
        if self.power_pending is not None:
            if now - self.last_power_attempt > 3.0:
                self.get_logger().error('enable response timed out; invalidating epoch')
                self.invalidate()
            return
        if now - self.last_power_attempt < self.power_retry_period or not self.power_client.service_is_ready():
            return
        self.last_power_attempt = now
        request = self.make_power_request(self.power_value)
        self.power_pending = self.power_client.call_async(request)
        self.power_pending.add_done_callback(self.on_power_done)

    def matches_owner(self, response):
        return (self.input_mode_state == 'sdk' and response.source == 'sdk'
                and response.request_id == self.power_request_id and response.authorized
                and response.control_epoch > 0 and self.fresh(time.monotonic()))

    def on_power_done(self, future):
        if future is not self.power_pending or self.stopping:
            return
        self.power_pending = None
        try:
            response = future.result()
        except Exception as exc:
            self.get_logger().error(f'power request failed: {exc}')
            return
        if self.switch_input_mode:
            if not self.matches_owner(response):
                self.get_logger().error(f'SDK enable not authorized: {response.message}')
                return
            if not response.success and response.control_epoch != self.control_epoch:
                self.control_epoch = response.control_epoch
                self.last_power_attempt = -math.inf
                return
            if response.control_epoch != self.control_epoch:
                return
        if not response.success:
            self.get_logger().error(f'chassis enable rejected: {response.message}')
            return
        self.clear_inputs()
        self.armed = True
        self.token = time.monotonic_ns()
        self.get_logger().info(f'chassis enable request accepted: {response.message}')

    def close_chassis(self):
        # Keep the executor alive for the response. A stale SDK epoch is never
        # renegotiated on exit: a new owner must not be powered off.
        self.stopping = True
        self.timer.cancel()
        self.clear_inputs()
        self.ready_pub.publish(UInt64(data=0))
        if not self.enable_motion or not self.armed:
            if self.enable_motion and self.power_pending is not None:
                self.get_logger().warning('Shutdown during enable; no confirmed ownership for power-off')
            return
        if self.switch_input_mode and (self.input_mode_state != 'sdk' or not self.fresh(time.monotonic())):
            return
        self.publisher.publish(Twist())
        if self.shutdown_mode == 1:
            return
        request = self.make_power_request(0)
        future = self.power_client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.8)
        response = future.result() if future.done() else None
        if not response or not response.success:
            self.get_logger().error('power-off not confirmed; no ownership change requested')
            return
        if (self.switch_input_mode and self.armed and self.matches_owner(response)
                and response.control_epoch == self.control_epoch):
            self.input_mode_pub.publish(String(data='none'))
            deadline = time.monotonic() + 0.6
            while self.input_mode_state == 'sdk' and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
            if self.input_mode_state != 'none':
                self.get_logger().warning('SDK release not confirmed')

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
        if self.patrol_guard and not self.recent(transform.header.stamp):
            return None
        translation = transform.transform.translation
        rotation = transform.transform.rotation
        yaw = math.atan2(
            2.0 * (rotation.w * rotation.z + rotation.x * rotation.y),
            1.0 - 2.0 * (rotation.y * rotation.y + rotation.z * rotation.z),
        )
        return translation.x, translation.y, yaw

    def recent(self, stamp):
        return -.05 <= (self.get_clock().now().nanoseconds - stamp_ns(stamp)) / 1e9 <= .6

    def on_cloud(self, msg):
        self.cloud_seen = time.monotonic() if msg.width * msg.height and self.recent(msg.header.stamp) else 0.

    def on_mask(self, msg):
        self.mask = msg if msg.header.frame_id == 'map' and .005 <= msg.info.resolution <= 1 else None

    def on_limit(self, msg):
        import json
        self.limit = 0.
        try:
            value = json.loads(msg.data)
            if (type(value['speed']) in (float, int) and value['snapshot_id'] == self.snapshot_id and 0 <= value['speed'] <= .6
                    and -.05 <= time.time() - value['sent_at'] < .25):
                self.limit, self.limit_seen = value['speed'], time.monotonic()
        except (KeyError, ValueError, TypeError):
            pass

    def permitted(self, now):
        if not self.patrol_guard:
            return True
        from std_msgs.msg import String
        if (not self.snapshot_id or not self.mask or not self.cloud_seen or now - self.cloud_seen > .45 or not self.bumper_costmap
                or now - self.bumper_costmap_stamp > self.bumper_costmap_timeout
                or not self.recent(self.bumper_costmap.header.stamp)
                or self.robot_pose_in(self.bumper_costmap.header.frame_id) is None):
            return False
        pose = self.robot_pose_in("map")
        if pose is None or not all(math.isfinite(x) for x in pose):
            return False
        # Circumscribed footprint + 250 ms watchdog travel + braking margin.
        info = self.mask.info
        radius = math.ceil(.85 / info.resolution)
        x = math.floor((pose[0] - info.origin.position.x) / info.resolution)
        y = math.floor((pose[1] - info.origin.position.y) / info.resolution)
        if (x < radius or y < radius or x+radius >= info.width or y+radius >= info.height
                or len(self.mask.data) != info.width*info.height):
            return False
        for row in range(y-radius, y+radius+1):
            lo = row*info.width+x-radius
            if any(self.mask.data[lo:lo+2*radius+1]):
                return False
        self.guard_pub.publish(String(data=self.snapshot_id))
        return self.limit > 0 and now - self.limit_seen < .25

    def rotation_clear(self, command, grid, pose):
        if abs(command.angular.z) < .01:
            return True
        # Include swept corners for spin-in-place and combined turns.
        info = grid.info
        r = info.resolution
        radius = math.hypot(self.bumper_self_min_x, self.bumper_self_half_y) + r
        cells = math.ceil(radius / r)
        col = math.floor((pose[0] - info.origin.position.x) / r)
        row = math.floor((pose[1] - info.origin.position.y) / r)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        for y in range(row-cells,row+cells+1):
            for x in range(col-cells,col+cells+1):
                if not 0 <= x < info.width or not 0 <= y < info.height:
                    return False
                cost = grid.data[y*info.width+x]
                if 0 <= cost < self.bumper_blocked:
                    continue
                dx = info.origin.position.x+(x+.5)*r-pose[0]
                dy = info.origin.position.y+(y+.5)*r-pose[1]
                if math.hypot(dx,dy) > radius:
                    continue
                if not (self.bumper_self_min_x <= c*dx+s*dy <= self.bumper_self_max_x
                        and abs(c*dy-s*dx) <= self.bumper_self_half_y):
                    return False
        return True

    def apply_bumper(self, command: Twist) -> Twist:
        """Scale the command down so the base stops before it touches something.

        Works on the direction the command actually points at, so it protects
        the front while driving forwards, the back while backing up and the
        flank while strafing out of a corner.  Nav2 keeps asking for the same
        velocity, so the base simply stands still with the command pinned at
        zero until the path or the obstacle changes - which is the behaviour
        wanted in front of a person in a corridor too narrow to pass.
        """
        if self.patrol_guard:
            if (not self.bumper_enabled or self.bumper_costmap is None
                    or time.monotonic() - self.bumper_costmap_stamp > self.bumper_costmap_timeout
                    or not all(math.isfinite(v) for v in twist_values(command))):
                return Twist()
            grid = self.bumper_costmap
            pose = self.robot_pose_in(grid.header.frame_id)
            info = grid.info
            if pose is None or not all(math.isfinite(v) for v in pose) or not .005 <= info.resolution <= 1 or len(grid.data) != info.width * info.height:
                return Twist()
            speed = math.hypot(command.linear.x, command.linear.y)
            if not self.rotation_clear(command, grid, pose):
                return Twist()
            limited = Twist()
            factor = min(1., self.limit / max(speed, .0001))
            limited.linear.x = command.linear.x * factor
            limited.linear.y = command.linear.y * factor
            limited.angular.z = max(-.6, min(.6, command.angular.z))
            command = limited
        else:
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

    def recovery_output(self, command: Twist) -> Twist:
        # Both the bumper and throttle conversion must preserve the heading
        # verified by ESDF. The legacy per-axis gain/clamp can rotate a vector.
        safe = self.apply_bumper(command)
        out = Twist()
        if (not valid_recovery_twist(safe) or safe.linear.x == 0.0
                or safe.linear.x > command.linear.x
                or not math.isclose(math.atan2(safe.linear.y, safe.linear.x),
                                    math.atan2(command.linear.y, command.linear.x),
                                    rel_tol=0.0, abs_tol=1e-12)):
            return out
        largest = max(safe.linear.x, abs(safe.linear.y))
        scale = min(self.linear_scale, 1.0 / largest)
        out.linear.x = safe.linear.x * scale
        out.linear.y = safe.linear.y * scale
        return out

    # ------------------------------------------------------------------ timer
    def on_timer(self) -> None:
        now = time.monotonic()
        if not self.enable_motion or self.stopping:
            return
        if not self.fresh(now) and (self.armed or self.power_pending is not None):
            self.lose_feedback()
        self.request_power(now)
        if now - self.ready_at >= 0.09:
            self.ready_pub.publish(UInt64(data=self.token))
            self.ready_at = now
        if not (self.armed and self.token and self.token == self.clear_token and now - self.clear_at < 0.5):
            if self.forwarding:
                self.publisher.publish(Twist())
                self.clear_inputs()
            return
        if self.patrol_guard and not self.permitted(now):
            self.publisher.publish(Twist())
            self.clear_inputs()
            return
        if not self.forwarding:
            self.clear_inputs()
            self.forwarding = True
            self.normal_resume = now + self.command_timeout
        if now < self.normal_resume:
            if self.recovery is not None:
                self.recovery.recovery_twist = None
            self.publisher.publish(Twist())
            return
        if self.recovery is not None:
            if self.recovery.owned:
                command = self.recovery.command(now, self.get_clock().now().nanoseconds)
                self.publisher.publish(
                    self.recovery_output(command) if command is not None else Twist())
                return

        # In legacy mode an escape command outranks the relayed velocity:
        # when the bumper pins that command at zero, this path can still move.
        if (
            self.recovery is None and self.last_escape is not None
            and now - self.last_escape_monotonic <= self.escape_timeout
        ):
            escape = self.apply_bumper(self.last_escape) if self.patrol_guard else self.last_escape
            self.publisher.publish(self.output_command(escape))
            return

        fresh = (
            self.last_command_monotonic is not None
            and now - self.last_command_monotonic <= self.command_timeout
        )
        if fresh:
            self.publisher.publish(
                self.output_command(self.apply_bumper(self.last_command)))
            return

        if not self.stale_logged:
            self.stale_logged = True
            self.get_logger().warning(
                "no fresh command for %.2f s, publishing zero velocity"
                % self.command_timeout
            )
        self.publisher.publish(Twist())


def main() -> None:
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = NavCmdRelay()
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        try:
            if rclpy.ok():
                node.close_chassis()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == "__main__":
    main()
