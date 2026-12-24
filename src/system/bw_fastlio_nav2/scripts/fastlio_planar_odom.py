#!/usr/bin/env python3
"""Derive planar base velocity from FAST-LIO pose-only odometry."""

from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import math
import signal
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
)
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool
from tf2_ros import TransformBroadcaster


@dataclass(frozen=True)
class PlanarPose:
    stamp_sec: float
    x: float
    y: float
    yaw: float


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class _ChassisOdomTracker:
    """Integrate calibrated V3 chassis feedback into a relative planar pose."""

    def __init__(
        self,
        linear_scale: float,
        angular_scale: float,
        angular_bias_rad_s: float,
        max_dt_sec: float = 0.10,
        buffer_sec: float = 2.0,
        sample_tolerance_sec: float = 0.30,
    ) -> None:
        self.linear_scale = float(linear_scale)
        self.angular_scale = float(angular_scale)
        self.angular_bias = float(angular_bias_rad_s)
        self.max_dt = float(max_dt_sec)
        self.buffer_sec = float(buffer_sec)
        self.sample_tolerance = float(sample_tolerance_sec)
        self._stamp: float | None = None
        self._pose: PlanarPose | None = None
        self._last_velocity = (0.0, 0.0, 0.0)
        self._samples: deque[PlanarPose] = deque()
        self._raw_pose: PlanarPose | None = None
        self._raw_samples: deque[PlanarPose] = deque()
        self.last_receipt = 0.0

    def update(self, msg: JointState) -> bool:
        names = list(msg.name)
        try:
            ix = names.index("odom_x_joint")
            iy = names.index("odom_y_joint")
            ih = names.index("robot_heading_joint")
        except ValueError:
            return False
        if max(ix, iy, ih) >= len(msg.velocity) or max(ix, iy, ih) >= len(msg.position):
            return False
        stamp = (
            float(msg.header.stamp.sec)
            + float(msg.header.stamp.nanosec) * 1.0e-9
        )
        if stamp <= 0.0:
            return False
        try:
            vx = self.linear_scale * float(msg.velocity[ix])
            vy = self.linear_scale * float(msg.velocity[iy])
            wz = (
                float(msg.velocity[ih]) - self.angular_bias
            ) * self.angular_scale
            raw_x = float(msg.position[ix])
            raw_y = float(msg.position[iy])
            raw_yaw = float(msg.position[ih])
        except (TypeError, ValueError):
            return False
        if not all(
            math.isfinite(value) for value in (vx, vy, wz, raw_x, raw_y, raw_yaw)
        ):
            return False
        raw_pose = PlanarPose(stamp, raw_x, raw_y, _normalize_angle(raw_yaw))
        if self._stamp is None or self._pose is None:
            pose = PlanarPose(stamp, 0.0, 0.0, 0.0)
            self._stamp = stamp
            self._pose = pose
            self._raw_pose = raw_pose
            self._last_velocity = (vx, vy, wz)
            self._append(pose)
            self._append_raw(raw_pose)
            self.last_receipt = time.monotonic()
            return True
        dt = stamp - self._stamp
        if dt <= 0.0:
            return False
        previous_vx, previous_vy, previous_wz = self._last_velocity
        if dt <= self.max_dt:
            vx_mid = 0.5 * (previous_vx + vx)
            vy_mid = 0.5 * (previous_vy + vy)
            wz_mid = 0.5 * (previous_wz + wz)
            yaw_mid = self._pose.yaw + 0.5 * wz_mid * dt
            cos_yaw = math.cos(yaw_mid)
            sin_yaw = math.sin(yaw_mid)
            x = self._pose.x + (cos_yaw * vx_mid - sin_yaw * vy_mid) * dt
            y = self._pose.y + (sin_yaw * vx_mid + cos_yaw * vy_mid) * dt
            yaw = _normalize_angle(self._pose.yaw + wz_mid * dt)
        else:
            x, y, yaw = self._pose.x, self._pose.y, self._pose.yaw
        pose = PlanarPose(stamp, x, y, yaw)
        self._stamp = stamp
        self._pose = pose
        self._raw_pose = raw_pose
        self._last_velocity = (vx, vy, wz)
        self._append(pose)
        self._append_raw(raw_pose)
        self.last_receipt = time.monotonic()
        return True

    def _append(self, pose: PlanarPose) -> None:
        self._samples.append(pose)
        while (
            len(self._samples) > 2
            and pose.stamp_sec - self._samples[0].stamp_sec > self.buffer_sec
        ):
            self._samples.popleft()

    def _append_raw(self, pose: PlanarPose) -> None:
        self._raw_samples.append(pose)
        while (
            len(self._raw_samples) > 2
            and pose.stamp_sec - self._raw_samples[0].stamp_sec > self.buffer_sec
        ):
            self._raw_samples.popleft()

    def still(
        self,
        window_sec: float,
        max_translation_m: float,
        max_yaw_rad: float,
    ) -> bool:
        """Long-window chassis stillness from raw V3 odometry positions."""
        if self._raw_pose is None or len(self._raw_samples) < 2:
            return False
        latest = self._raw_samples[-1]
        target_stamp = latest.stamp_sec - float(window_sec)
        anchor = None
        for sample in self._raw_samples:
            if sample.stamp_sec <= target_stamp:
                anchor = sample
            else:
                break
        if anchor is None:
            return False
        for sample in self._raw_samples:
            if sample.stamp_sec < anchor.stamp_sec:
                continue
            translation = math.hypot(sample.x - anchor.x, sample.y - anchor.y)
            yaw = abs(_normalize_angle(sample.yaw - anchor.yaw))
            if translation > max_translation_m or yaw > max_yaw_rad:
                return False
        return True

    def fresh(self, max_age_sec: float) -> bool:
        return (
            self._pose is not None
            and time.monotonic() - self.last_receipt <= max_age_sec
        )

    def latest(self) -> PlanarPose | None:
        return self._pose

    def latest_velocity(self) -> tuple[float, float, float]:
        return self._last_velocity

    def pose_at(self, stamp_sec: float) -> PlanarPose | None:
        if not self._samples:
            return None
        first = self._samples[0]
        last = self._samples[-1]
        if stamp_sec < first.stamp_sec:
            if first.stamp_sec - stamp_sec <= self.sample_tolerance:
                return first
            return None
        if stamp_sec >= last.stamp_sec:
            if stamp_sec - last.stamp_sec <= self.sample_tolerance:
                return last
            return None
        samples = list(self._samples)
        lo, hi = 0, len(samples) - 1
        while lo + 1 < hi:
            mid = (lo + hi) // 2
            if samples[mid].stamp_sec <= stamp_sec:
                lo = mid
            else:
                hi = mid
        left, right = samples[lo], samples[hi]
        span = right.stamp_sec - left.stamp_sec
        ratio = 0.0 if span <= 0.0 else (stamp_sec - left.stamp_sec) / span
        return PlanarPose(
            stamp_sec,
            left.x + ratio * (right.x - left.x),
            left.y + ratio * (right.y - left.y),
            _normalize_angle(
                left.yaw + ratio * _normalize_angle(right.yaw - left.yaw)
            ),
        )


def _predicted_pose_from_chassis(
    anchor: PlanarPose,
    chassis_anchor: PlanarPose,
    chassis_now: PlanarPose,
) -> PlanarPose:
    dx = chassis_now.x - chassis_anchor.x
    dy = chassis_now.y - chassis_anchor.y
    cos_chassis = math.cos(chassis_anchor.yaw)
    sin_chassis = math.sin(chassis_anchor.yaw)
    local_x = cos_chassis * dx + sin_chassis * dy
    local_y = -sin_chassis * dx + cos_chassis * dy
    cos_anchor = math.cos(anchor.yaw)
    sin_anchor = math.sin(anchor.yaw)
    return PlanarPose(
        chassis_now.stamp_sec,
        anchor.x + cos_anchor * local_x - sin_anchor * local_y,
        anchor.y + sin_anchor * local_x + cos_anchor * local_y,
        _normalize_angle(
            anchor.yaw + _normalize_angle(chassis_now.yaw - chassis_anchor.yaw)
        ),
    )


def _quaternion_multiply(
    left: tuple[float, float, float, float],
    right: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    lx, ly, lz, lw = left
    rx, ry, rz, rw = right
    return (
        lw * rx + lx * rw + ly * rz - lz * ry,
        lw * ry - lx * rz + ly * rw + lz * rx,
        lw * rz + lx * ry - ly * rx + lz * rw,
        lw * rw - lx * rx - ly * ry - lz * rz,
    )


def _normalized_quaternion(
    quaternion: tuple[float, float, float, float],
) -> tuple[float, float, float, float]:
    norm = math.sqrt(sum(component * component for component in quaternion))
    if norm <= 1.0e-12:
        raise ValueError("zero-length quaternion")
    return tuple(component / norm for component in quaternion)


def _rotate_vector(
    quaternion: tuple[float, float, float, float],
    vector: tuple[float, float, float],
) -> tuple[float, float, float]:
    qx, qy, qz, qw = _normalized_quaternion(quaternion)
    vx, vy, vz = vector
    # q * v * conjugate(q), expanded to avoid another dependency.
    tx = 2.0 * (qy * vz - qz * vy)
    ty = 2.0 * (qz * vx - qx * vz)
    tz = 2.0 * (qx * vy - qy * vx)
    return (
        vx + qw * tx + qy * tz - qz * ty,
        vy + qw * ty + qz * tx - qx * tz,
        vz + qw * tz + qx * ty - qy * tx,
    )


def _yaw_from_quaternion(
    quaternion: tuple[float, float, float, float],
) -> float:
    x, y, z, w = _normalized_quaternion(quaternion)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _compose_base_pose(
    body_position: tuple[float, float, float],
    body_orientation: tuple[float, float, float, float],
    body_to_base_translation: tuple[float, float, float],
    body_to_base_yaw: float,
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    offset = _rotate_vector(body_orientation, body_to_base_translation)
    base_position = tuple(
        body_position[index] + offset[index] for index in range(3)
    )
    half_yaw = body_to_base_yaw * 0.5
    body_to_base_rotation = (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))
    base_orientation = _normalized_quaternion(
        _quaternion_multiply(body_orientation, body_to_base_rotation)
    )
    return base_position, base_orientation


def _decompose_base_pose(
    base_position: tuple[float, float, float],
    base_orientation: tuple[float, float, float, float],
    body_to_base_translation: tuple[float, float, float],
    body_to_base_yaw: float,
) -> tuple[tuple[float, float, float], tuple[float, float, float, float]]:
    half_yaw = body_to_base_yaw * 0.5
    inverse_rotation = (0.0, 0.0, -math.sin(half_yaw), math.cos(half_yaw))
    body_orientation = _normalized_quaternion(
        _quaternion_multiply(base_orientation, inverse_rotation)
    )
    offset = _rotate_vector(body_orientation, body_to_base_translation)
    body_position = tuple(
        base_position[index] - offset[index] for index in range(3)
    )
    return body_position, body_orientation


def _apply_planar_offset_to_body(
    position: tuple[float, float, float],
    orientation: tuple[float, float, float, float],
    offset_x: float,
    offset_y: float,
    offset_yaw: float,
) -> tuple[
    tuple[float, float, float], tuple[float, float, float, float]
]:
    if offset_x == 0.0 and offset_y == 0.0 and offset_yaw == 0.0:
        return position, orientation
    x, y, z = position
    cos_yaw = math.cos(offset_yaw)
    sin_yaw = math.sin(offset_yaw)
    out_position = (
        cos_yaw * x - sin_yaw * y + offset_x,
        sin_yaw * x + cos_yaw * y + offset_y,
        z,
    )
    if abs(offset_yaw) < 1.0e-12:
        return out_position, orientation
    half_yaw = 0.5 * offset_yaw
    offset_rotation = (
        0.0,
        0.0,
        math.sin(half_yaw),
        math.cos(half_yaw),
    )
    out_orientation = _normalized_quaternion(
        _quaternion_multiply(offset_rotation, orientation)
    )
    return out_position, out_orientation


def _derive_planar_twist(
    previous: PlanarPose,
    current: PlanarPose,
) -> tuple[float, float, float, float]:
    dt = current.stamp_sec - previous.stamp_sec
    if dt <= 0.0:
        raise ValueError("odometry timestamps must increase")
    world_vx = (current.x - previous.x) / dt
    world_vy = (current.y - previous.y) / dt
    cos_yaw = math.cos(current.yaw)
    sin_yaw = math.sin(current.yaw)
    base_vx = cos_yaw * world_vx + sin_yaw * world_vy
    base_vy = -sin_yaw * world_vx + cos_yaw * world_vy
    angular_z = _normalize_angle(current.yaw - previous.yaw) / dt
    return base_vx, base_vy, angular_z, dt


class FastlioPlanarOdom(Node):
    def __init__(self) -> None:
        super().__init__("fastlio_planar_odom")
        self.declare_parameter("input_topic", "/Odometry")
        self.declare_parameter("output_topic", "/nav2_odom")
        self.declare_parameter("base_frame_id", "base_footprint")
        self.declare_parameter("body_to_base_x", -0.111)
        self.declare_parameter("body_to_base_y", -0.023)
        self.declare_parameter("body_to_base_z", -0.18)
        self.declare_parameter("body_to_base_yaw", 0.0)
        self.declare_parameter("min_dt_sec", 0.01)
        self.declare_parameter("max_dt_sec", 0.50)
        self.declare_parameter("max_pose_step_m", 0.40)
        self.declare_parameter("max_yaw_step_rad", 0.60)
        self.declare_parameter("max_linear_speed_mps", 1.0)
        self.declare_parameter("max_angular_speed_rad_s", 1.2)
        self.declare_parameter("filter_alpha", 0.35)
        self.declare_parameter("linear_deadband_mps", 0.015)
        self.declare_parameter("angular_deadband_rad_s", 0.015)
        self.declare_parameter("publish_tf", False)
        self.declare_parameter("tf_parent_frame_id", "camera_init")
        self.declare_parameter("tf_child_frame_id", "body")
        self.declare_parameter("map_pose_topic", "/localization/pose_with_covariance")
        self.declare_parameter("map_pose_gate_enabled", True)
        self.declare_parameter("map_pose_max_covariance_xy", 1.0)
        self.declare_parameter("map_pose_max_age_sec", 0.6)
        self.declare_parameter("map_gate_min_window_sec", 0.12)
        self.declare_parameter("map_gate_max_window_sec", 0.70)
        self.declare_parameter("map_gate_stationary_speed_mps", 0.35)
        self.declare_parameter("map_gate_odom_floor_speed_mps", 0.45)
        self.declare_parameter("map_gate_max_mismatch_mps", 0.80)
        self.declare_parameter("map_gate_sample_tolerance_sec", 0.12)
        self.declare_parameter("chassis_gate_enabled", True)
        self.declare_parameter("chassis_feedback_topic", "joint_states_fdb_V3")
        self.declare_parameter("chassis_feedback_max_age_sec", 0.30)
        self.declare_parameter("chassis_gate_max_translation_m", 0.50)
        self.declare_parameter("chassis_gate_max_yaw_rad", 0.35)
        self.declare_parameter("chassis_odom_linear_scale", 0.5)
        self.declare_parameter("chassis_odom_angular_scale", 1.0)
        self.declare_parameter("chassis_odom_angular_bias_rad_s", 0.001065)
        self.declare_parameter("chassis_still_hold_enabled", True)
        self.declare_parameter("chassis_still_window_sec", 2.0)
        self.declare_parameter("chassis_still_max_translation_m", 0.02)
        self.declare_parameter("chassis_still_max_yaw_rad", 0.02)
        self.declare_parameter(
            "chassis_still_hold_topic", "/localization/chassis_still_hold")
        self.declare_parameter("chassis_still_publish_period_sec", 0.2)
        self.declare_parameter("hold_log_period_sec", 2.0)
        self.declare_parameter("fastlio_reset_enabled", True)
        self.declare_parameter(
            "fastlio_reset_request_topic",
            "/localization/fastlio_reset_request",
        )
        self.declare_parameter("fastlio_reset_reject_count", 15)
        self.declare_parameter("fastlio_reset_gap_sec", 1.0)
        self.declare_parameter("fastlio_reset_cooldown_sec", 5.0)
        self.declare_parameter("fallback_publish_period_sec", 0.05)
        self.declare_parameter("raw_odom_timeout_sec", 0.25)

        self.output_topic = str(self.get_parameter("output_topic").value)
        self.base_frame = str(self.get_parameter("base_frame_id").value)
        self.body_to_base_translation = (
            float(self.get_parameter("body_to_base_x").value),
            float(self.get_parameter("body_to_base_y").value),
            float(self.get_parameter("body_to_base_z").value),
        )
        self.body_to_base_yaw = float(
            self.get_parameter("body_to_base_yaw").value
        )
        self.min_dt = float(self.get_parameter("min_dt_sec").value)
        self.max_dt = float(self.get_parameter("max_dt_sec").value)
        self.max_step = float(self.get_parameter("max_pose_step_m").value)
        self.max_yaw_step = float(self.get_parameter("max_yaw_step_rad").value)
        self.max_linear = float(self.get_parameter("max_linear_speed_mps").value)
        self.max_angular = float(
            self.get_parameter("max_angular_speed_rad_s").value
        )
        self.alpha = float(self.get_parameter("filter_alpha").value)
        self.linear_deadband = float(
            self.get_parameter("linear_deadband_mps").value
        )
        self.angular_deadband = float(
            self.get_parameter("angular_deadband_rad_s").value
        )
        self.publish_tf = bool(self.get_parameter("publish_tf").value)
        self.tf_parent_frame = str(
            self.get_parameter("tf_parent_frame_id").value
        )
        self.tf_child_frame = str(
            self.get_parameter("tf_child_frame_id").value
        )
        self.map_pose_topic = str(
            self.get_parameter("map_pose_topic").value
        )
        self.map_pose_gate_enabled = bool(
            self.get_parameter("map_pose_gate_enabled").value
        )
        self.map_pose_max_covariance = float(
            self.get_parameter("map_pose_max_covariance_xy").value
        )
        self.map_pose_max_age = float(
            self.get_parameter("map_pose_max_age_sec").value
        )
        self.map_gate_min_window = float(
            self.get_parameter("map_gate_min_window_sec").value
        )
        self.map_gate_max_window = float(
            self.get_parameter("map_gate_max_window_sec").value
        )
        self.map_gate_stationary_speed = float(
            self.get_parameter("map_gate_stationary_speed_mps").value
        )
        self.map_gate_odom_floor_speed = float(
            self.get_parameter("map_gate_odom_floor_speed_mps").value
        )
        self.map_gate_max_mismatch = float(
            self.get_parameter("map_gate_max_mismatch_mps").value
        )
        self.map_gate_sample_tolerance = float(
            self.get_parameter("map_gate_sample_tolerance_sec").value
        )
        self.chassis_gate_enabled = bool(
            self.get_parameter("chassis_gate_enabled").value
        )
        self.chassis_feedback_topic = str(
            self.get_parameter("chassis_feedback_topic").value
        )
        self.chassis_feedback_max_age = float(
            self.get_parameter("chassis_feedback_max_age_sec").value
        )
        self.chassis_gate_max_translation = float(
            self.get_parameter("chassis_gate_max_translation_m").value
        )
        self.chassis_gate_max_yaw = float(
            self.get_parameter("chassis_gate_max_yaw_rad").value
        )
        self.chassis_odom_linear_scale = float(
            self.get_parameter("chassis_odom_linear_scale").value
        )
        self.chassis_odom_angular_scale = float(
            self.get_parameter("chassis_odom_angular_scale").value
        )
        self.chassis_odom_angular_bias = float(
            self.get_parameter("chassis_odom_angular_bias_rad_s").value
        )
        self.chassis_still_hold_enabled = bool(
            self.get_parameter("chassis_still_hold_enabled").value
        )
        self.chassis_still_window = float(
            self.get_parameter("chassis_still_window_sec").value
        )
        self.chassis_still_max_translation = float(
            self.get_parameter("chassis_still_max_translation_m").value
        )
        self.chassis_still_max_yaw = float(
            self.get_parameter("chassis_still_max_yaw_rad").value
        )
        self.chassis_still_hold_topic = str(
            self.get_parameter("chassis_still_hold_topic").value
        )
        self.chassis_still_publish_period = float(
            self.get_parameter("chassis_still_publish_period_sec").value
        )
        self.hold_log_period = float(
            self.get_parameter("hold_log_period_sec").value
        )
        self.fastlio_reset_enabled = bool(
            self.get_parameter("fastlio_reset_enabled").value
        )
        self.fastlio_reset_topic = str(
            self.get_parameter("fastlio_reset_request_topic").value
        )
        self.fastlio_reset_reject_count = int(
            self.get_parameter("fastlio_reset_reject_count").value
        )
        self.fastlio_reset_gap = float(
            self.get_parameter("fastlio_reset_gap_sec").value
        )
        self.fastlio_reset_cooldown = float(
            self.get_parameter("fastlio_reset_cooldown_sec").value
        )
        self.fallback_publish_period = float(
            self.get_parameter("fallback_publish_period_sec").value
        )
        self.raw_odom_timeout = float(
            self.get_parameter("raw_odom_timeout_sec").value
        )
        if not 0.0 < self.alpha <= 1.0:
            raise ValueError("filter_alpha must be in (0, 1]")
        if not 0.0 < self.min_dt < self.max_dt:
            raise ValueError("odometry dt limits are invalid")
        if min(self.max_step, self.max_yaw_step, self.max_linear, self.max_angular) <= 0:
            raise ValueError("odometry safety limits must be positive")
        if not 0.0 < self.map_gate_min_window < self.map_gate_max_window:
            raise ValueError("map gate window limits are invalid")
        if (
            self.chassis_gate_max_translation <= 0.0
            or self.chassis_gate_max_yaw <= 0.0
            or self.chassis_feedback_max_age <= 0.0
        ):
            raise ValueError("chassis gate limits are invalid")
        if (
            not math.isfinite(self.chassis_still_window)
            or self.chassis_still_window <= 0.0
            or not math.isfinite(self.chassis_still_max_translation)
            or self.chassis_still_max_translation < 0.0
            or not math.isfinite(self.chassis_still_max_yaw)
            or self.chassis_still_max_yaw < 0.0
            or not math.isfinite(self.chassis_still_publish_period)
            or self.chassis_still_publish_period <= 0.0
        ):
            raise ValueError("chassis still hold limits are invalid")
        if (
            self.fastlio_reset_reject_count <= 0
            or not math.isfinite(self.fastlio_reset_gap)
            or self.fastlio_reset_gap <= 0.0
            or not math.isfinite(self.fastlio_reset_cooldown)
            or self.fastlio_reset_cooldown < 0.0
            or not math.isfinite(self.fallback_publish_period)
            or self.fallback_publish_period <= 0.0
            or not math.isfinite(self.raw_odom_timeout)
            or self.raw_odom_timeout <= 0.0
        ):
            raise ValueError("FAST-LIO reset parameters are invalid")

        qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.publisher = self.create_publisher(Odometry, self.output_topic, 20)
        self.create_subscription(
            Odometry,
            str(self.get_parameter("input_topic").value),
            self._on_odometry,
            qos,
        )
        if self.map_pose_gate_enabled:
            pose_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(
                PoseWithCovarianceStamped,
                self.map_pose_topic,
                self._on_map_pose,
                pose_qos,
            )
        self._chassis_tracker = (
            _ChassisOdomTracker(
                self.chassis_odom_linear_scale,
                self.chassis_odom_angular_scale,
                self.chassis_odom_angular_bias,
                buffer_sec=max(2.0, self.chassis_still_window + 0.5),
            )
            if self.chassis_gate_enabled
            else None
        )
        if self._chassis_tracker is not None:
            self.create_subscription(
                JointState,
                self.chassis_feedback_topic,
                self._on_chassis_feedback,
                QoSProfile(
                    history=HistoryPolicy.KEEP_LAST,
                    depth=50,
                    reliability=ReliabilityPolicy.RELIABLE,
                ),
            )
        self.tf_broadcaster = (
            TransformBroadcaster(self) if self.publish_tf else None
        )
        self._chassis_still_pub = self.create_publisher(
            Bool,
            self.chassis_still_hold_topic,
            QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            ),
        )
        self._chassis_still_active = False
        self.create_timer(
            self.chassis_still_publish_period,
            self._publish_chassis_still_hold,
        )
        self._fastlio_reset_pub = self.create_publisher(
            Bool, self.fastlio_reset_topic, 10
        )
        self.create_timer(
            self.fallback_publish_period, self._publish_fallback_on_timeout
        )
        self._last_odom_receipt_wall = 0.0
        self._fastlio_reject_streak = 0
        self._fastlio_reset_requested = False
        self._last_reset_request_time = -1.0e9
        self._last_raw_stamp: float | None = None
        self._odom_offset_x = 0.0
        self._odom_offset_y = 0.0
        self._odom_offset_yaw = 0.0
        self.previous: PlanarPose | None = None
        self.filtered_twist = (0.0, 0.0, 0.0)
        self.rejected_samples = 0
        self._map_pose_samples: deque[PlanarPose] = deque()
        self._odom_base_samples: deque[PlanarPose] = deque()
        self._last_valid_body_position: tuple[float, float, float] | None = None
        self._last_valid_body_orientation: (
            tuple[float, float, float, float] | None
        ) = None
        self._last_valid_base_position: tuple[float, float, float] | None = None
        self._last_valid_base_orientation: (
            tuple[float, float, float, float] | None
        ) = None
        self._last_valid_pose: PlanarPose | None = None
        self._last_valid_chassis_pose: PlanarPose | None = None
        self._last_hold_log_at = 0.0
        self._last_fallback_log_at = 0.0
        self.get_logger().info(
            f"FAST-LIO reset enabled={self.fastlio_reset_enabled} "
            f"rejects={self.fastlio_reset_reject_count} "
            f"topic={self.fastlio_reset_topic}"
        )
        self.get_logger().info(
            f"FAST-LIO planar odometry: {self.get_parameter('input_topic').value} "
            f"-> {self.output_topic}, child={self.base_frame}, "
            f"publish_tf={self.publish_tf}, "
            f"chassis_gate={self.chassis_gate_enabled} "
            f"topic={self.chassis_feedback_topic}, "
            f"chassis_still_hold={self.chassis_still_hold_enabled} "
            f"window={self.chassis_still_window:.2f}s "
            f"max_t={self.chassis_still_max_translation:.3f}m "
            f"max_yaw={self.chassis_still_max_yaw:.3f}rad "
            f"topic={self.chassis_still_hold_topic}"
        )

    def _zero_filter(self) -> None:
        self.filtered_twist = (0.0, 0.0, 0.0)

    def _on_chassis_feedback(self, msg: JointState) -> None:
        if self._chassis_tracker is not None:
            self._chassis_tracker.update(msg)

    def _chassis_still_now(self) -> bool:
        tracker = self._chassis_tracker
        if (
            not self.chassis_still_hold_enabled
            or tracker is None
            or not tracker.fresh(self.chassis_feedback_max_age)
        ):
            return False
        return tracker.still(
            self.chassis_still_window,
            self.chassis_still_max_translation,
            self.chassis_still_max_yaw,
        )

    def _publish_chassis_still_hold(self) -> None:
        still = self._chassis_still_now()
        if still != self._chassis_still_active:
            self._chassis_still_active = still
            self.get_logger().info(
                "chassis still hold %s (window=%.2fs translation<=%.3fm yaw<=%.3frad)"
                % (
                    "engaged" if still else "released",
                    self.chassis_still_window,
                    self.chassis_still_max_translation,
                    self.chassis_still_max_yaw,
                )
            )
        message = Bool()
        message.data = bool(still)
        self._chassis_still_pub.publish(message)

    def _chassis_jump(self, current: PlanarPose) -> tuple[bool, str]:
        tracker = self._chassis_tracker
        if (
            tracker is None
            or not self.chassis_gate_enabled
            or self._last_valid_pose is None
            or self._last_valid_chassis_pose is None
            or not tracker.fresh(self.chassis_feedback_max_age)
        ):
            return False, ""
        chassis_now = tracker.pose_at(current.stamp_sec)
        if chassis_now is None:
            return False, ""
        predicted = _predicted_pose_from_chassis(
            self._last_valid_pose,
            self._last_valid_chassis_pose,
            chassis_now,
        )
        translation = math.hypot(
            current.x - predicted.x, current.y - predicted.y
        )
        yaw = abs(_normalize_angle(current.yaw - predicted.yaw))
        if (
            translation > self.chassis_gate_max_translation
            or yaw > self.chassis_gate_max_yaw
        ):
            return True, (
                f"chassis translation={translation:.3f}m yaw={yaw:.3f}rad"
            )
        return False, ""

    def _on_map_pose(self, msg: PoseWithCovarianceStamped) -> None:
        if not self.map_pose_gate_enabled:
            return
        covariance = msg.pose.covariance
        if len(covariance) > 0:
            cov_xx = float(covariance[0])
            if (not math.isfinite(cov_xx)
                    or cov_xx > self.map_pose_max_covariance):
                return
        position = msg.pose.pose.position
        orientation = msg.pose.pose.orientation
        try:
            yaw = _yaw_from_quaternion(
                (orientation.x, orientation.y, orientation.z, orientation.w)
            )
        except ValueError:
            return
        stamp = (
            float(msg.header.stamp.sec)
            + float(msg.header.stamp.nanosec) * 1.0e-9
        )
        values = (position.x, position.y, yaw)
        if stamp <= 0.0 or not all(math.isfinite(float(v)) for v in values):
            return
        sample = PlanarPose(stamp, float(position.x), float(position.y), yaw)
        if self._map_pose_samples and stamp <= self._map_pose_samples[-1].stamp_sec:
            return
        self._map_pose_samples.append(sample)
        while (
            len(self._map_pose_samples) > 2
            and stamp - self._map_pose_samples[0].stamp_sec > 2.0
        ):
            self._map_pose_samples.popleft()

    @staticmethod
    def _nearest_sample(
        samples: deque[PlanarPose], stamp_sec: float
    ) -> PlanarPose | None:
        best = None
        best_delta = None
        for sample in samples:
            delta = abs(sample.stamp_sec - stamp_sec)
            if best_delta is None or delta < best_delta:
                best = sample
                best_delta = delta
        return best

    def _map_pose_gate(
        self, stamp_sec: float
    ) -> tuple[bool, bool, str]:
        """Return (diverged, checked, detail) for the FAST-LIO vs map velocity gate."""
        if not self.map_pose_gate_enabled or not self._map_pose_samples:
            return False, False, ""
        latest = self._map_pose_samples[-1]
        if stamp_sec - latest.stamp_sec > self.map_pose_max_age:
            return False, False, ""
        earlier = None
        for candidate in reversed(self._map_pose_samples):
            window = latest.stamp_sec - candidate.stamp_sec
            if self.map_gate_min_window <= window <= self.map_gate_max_window:
                earlier = candidate
                break
        if earlier is None:
            return False, False, ""
        odom_earlier = self._nearest_sample(
            self._odom_base_samples, earlier.stamp_sec
        )
        odom_latest = self._nearest_sample(
            self._odom_base_samples, latest.stamp_sec
        )
        if odom_earlier is None or odom_latest is None:
            return False, False, ""
        if (
            abs(odom_earlier.stamp_sec - earlier.stamp_sec)
            > self.map_gate_sample_tolerance
            or abs(odom_latest.stamp_sec - latest.stamp_sec)
            > self.map_gate_sample_tolerance
        ):
            return False, False, ""
        try:
            map_vx, map_vy, _, _ = _derive_planar_twist(earlier, latest)
            odom_vx, odom_vy, _, _ = _derive_planar_twist(
                odom_earlier, odom_latest
            )
        except ValueError:
            return False, False, ""
        map_speed = math.hypot(map_vx, map_vy)
        odom_speed = math.hypot(odom_vx, odom_vy)
        mismatch = math.hypot(map_vx - odom_vx, map_vy - odom_vy)
        detail = (
            f"map=({map_vx:.2f},{map_vy:.2f}) "
            f"odom=({odom_vx:.2f},{odom_vy:.2f}) "
            f"mismatch={mismatch:.2f}"
        )
        diverged = (
            map_speed < self.map_gate_stationary_speed
            and odom_speed > self.map_gate_odom_floor_speed
        ) or mismatch > self.map_gate_max_mismatch
        return diverged, True, detail

    def _publish_tf_transform(
        self,
        stamp,
        body_position: tuple[float, float, float],
        body_orientation: tuple[float, float, float, float],
    ) -> None:
        if self.tf_broadcaster is None:
            return
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = self.tf_parent_frame
        transform.child_frame_id = self.tf_child_frame
        transform.transform.translation.x = body_position[0]
        transform.transform.translation.y = body_position[1]
        transform.transform.translation.z = body_position[2]
        transform.transform.rotation.x = body_orientation[0]
        transform.transform.rotation.y = body_orientation[1]
        transform.transform.rotation.z = body_orientation[2]
        transform.transform.rotation.w = body_orientation[3]
        self.tf_broadcaster.sendTransform(transform)

    def _publish(
        self,
        source: Odometry,
        base_position: tuple[float, float, float],
        base_orientation: tuple[float, float, float, float],
        twist: tuple[float, float, float],
    ) -> None:
        output = Odometry()
        output.header = source.header
        output.child_frame_id = self.base_frame
        output.pose.pose.position.x = base_position[0]
        output.pose.pose.position.y = base_position[1]
        output.pose.pose.position.z = base_position[2]
        output.pose.pose.orientation.x = base_orientation[0]
        output.pose.pose.orientation.y = base_orientation[1]
        output.pose.pose.orientation.z = base_orientation[2]
        output.pose.pose.orientation.w = base_orientation[3]
        output.pose.covariance = source.pose.covariance
        output.twist.twist.linear.x = twist[0]
        output.twist.twist.linear.y = twist[1]
        output.twist.twist.angular.z = twist[2]
        output.twist.covariance[0] = 0.01
        output.twist.covariance[7] = 0.01
        output.twist.covariance[35] = 0.02
        self.publisher.publish(output)

    def _accept_sample(
        self,
        source: Odometry,
        current: PlanarPose,
        body_position: tuple[float, float, float],
        body_orientation: tuple[float, float, float, float],
        base_position: tuple[float, float, float],
        base_orientation: tuple[float, float, float, float],
        twist: tuple[float, float, float],
    ) -> None:
        self._fastlio_reject_streak = 0
        self.previous = current
        self._last_valid_pose = current
        if self._chassis_tracker is not None and self.chassis_gate_enabled:
            chassis = self._chassis_tracker.pose_at(current.stamp_sec)
            self._last_valid_chassis_pose = chassis
        self._last_valid_body_position = body_position
        self._last_valid_body_orientation = body_orientation
        self._last_valid_base_position = base_position
        self._last_valid_base_orientation = base_orientation
        self._publish(source, base_position, base_orientation, twist)
        self._publish_tf_transform(
            source.header.stamp, body_position, body_orientation
        )

    def _publish_fallback_on_timeout(self) -> None:
        if self.previous is None or self._last_odom_receipt_wall <= 0.0:
            return
        now_wall = time.monotonic()
        if now_wall - self._last_odom_receipt_wall <= self.raw_odom_timeout:
            return
        now = self.get_clock().now()
        stamp_sec = now.nanoseconds * 1.0e-9
        source = Odometry()
        source.header.stamp = now.to_msg()
        source.header.frame_id = self.tf_parent_frame
        source.child_frame_id = self.base_frame
        current = PlanarPose(
            stamp_sec,
            self._last_valid_pose.x if self._last_valid_pose else 0.0,
            self._last_valid_pose.y if self._last_valid_pose else 0.0,
            self._last_valid_pose.yaw if self._last_valid_pose else 0.0,
        )
        if not self._publish_chassis_fallback(
            source, current, "raw odometry timeout"
        ):
            self._hold_last_valid(source, "raw odometry timeout")

    def _note_fastlio_result(self, accepted: bool, reason: str) -> None:
        if accepted:
            self._fastlio_reject_streak = 0
            return
        if not self.fastlio_reset_enabled:
            return
        if "chassis jump" not in reason and "map divergence" not in reason:
            return
        self._fastlio_reject_streak += 1
        if self._fastlio_reject_streak < self.fastlio_reset_reject_count:
            return
        if self._fastlio_reset_requested:
            return
        now_monotonic = time.monotonic()
        if now_monotonic - self._last_reset_request_time < self.fastlio_reset_cooldown:
            return
        self._fastlio_reset_requested = True
        self._last_reset_request_time = now_monotonic
        self._fastlio_reject_streak = 0
        message = Bool()
        message.data = True
        self._fastlio_reset_pub.publish(message)
        self.get_logger().error(
            f"FAST-LIO raw odometry diverged persistently ({reason}); "
            "requested node reset"
        )

    def _reanchor_fastlio_epoch(
        self,
        msg: Odometry,
        raw_body_position: tuple[float, float, float],
        raw_body_orientation: tuple[float, float, float, float],
        raw_base_position: tuple[float, float, float],
        raw_base_yaw: float,
        stamp_sec: float,
    ) -> bool:
        if self._last_valid_pose is None:
            return False
        target = self._last_valid_pose
        tracker = self._chassis_tracker
        if (
            tracker is not None
            and self.chassis_gate_enabled
            and tracker.fresh(self.chassis_feedback_max_age)
            and self._last_valid_chassis_pose is not None
        ):
            chassis_now = tracker.pose_at(stamp_sec)
            if chassis_now is not None:
                target = _predicted_pose_from_chassis(
                    self._last_valid_pose,
                    self._last_valid_chassis_pose,
                    chassis_now,
                )
        offset_yaw = _normalize_angle(target.yaw - raw_base_yaw)
        cos_yaw = math.cos(offset_yaw)
        sin_yaw = math.sin(offset_yaw)
        raw_x = raw_base_position[0]
        raw_y = raw_base_position[1]
        self._odom_offset_x = target.x - (cos_yaw * raw_x - sin_yaw * raw_y)
        self._odom_offset_y = target.y - (sin_yaw * raw_x + cos_yaw * raw_y)
        self._odom_offset_yaw = offset_yaw
        body_position, body_orientation = _apply_planar_offset_to_body(
            raw_body_position,
            raw_body_orientation,
            self._odom_offset_x,
            self._odom_offset_y,
            self._odom_offset_yaw,
        )
        base_position, base_orientation = _compose_base_pose(
            body_position,
            body_orientation,
            self.body_to_base_translation,
            self.body_to_base_yaw,
        )
        base_yaw = _yaw_from_quaternion(base_orientation)
        current = PlanarPose(
            stamp_sec, base_position[0], base_position[1], base_yaw
        )
        self._odom_base_samples.clear()
        self._odom_base_samples.append(current)
        self.previous = current
        self.rejected_samples = 0
        self._fastlio_reject_streak = 0
        self._fastlio_reset_requested = False
        self._zero_filter()
        self._accept_sample(
            msg,
            current,
            body_position,
            body_orientation,
            base_position,
            base_orientation,
            (0.0, 0.0, 0.0),
        )
        self.get_logger().info(
            "FAST-LIO epoch re-anchored without output jump "
            f"offset=({self._odom_offset_x:.3f}, "
            f"{self._odom_offset_y:.3f}, "
            f"{self._odom_offset_yaw:.3f}rad)"
        )
        return True

    def _publish_chassis_fallback(
        self, source: Odometry, current: PlanarPose, reason: str
    ) -> bool:
        tracker = self._chassis_tracker
        if (
            tracker is None
            or not self.chassis_gate_enabled
            or not tracker.fresh(self.chassis_feedback_max_age)
            or self._last_valid_pose is None
            or self._last_valid_chassis_pose is None
            or self._last_valid_base_position is None
            or self._last_valid_base_orientation is None
        ):
            return False
        chassis_now = tracker.pose_at(current.stamp_sec)
        if chassis_now is None:
            return False
        predicted = _predicted_pose_from_chassis(
            self._last_valid_pose,
            self._last_valid_chassis_pose,
            chassis_now,
        )
        delta_yaw = _normalize_angle(predicted.yaw - self._last_valid_pose.yaw)
        half_yaw = 0.5 * delta_yaw
        delta_rotation = (0.0, 0.0, math.sin(half_yaw), math.cos(half_yaw))
        base_orientation = _normalized_quaternion(
            _quaternion_multiply(delta_rotation, self._last_valid_base_orientation)
        )
        base_position = (
            predicted.x,
            predicted.y,
            self._last_valid_base_position[2],
        )
        body_position, body_orientation = _decompose_base_pose(
            base_position,
            base_orientation,
            self.body_to_base_translation,
            self.body_to_base_yaw,
        )
        vx, vy, angular = tracker.latest_velocity()
        if math.hypot(vx, vy) < self.linear_deadband:
            vx = 0.0
            vy = 0.0
        if abs(angular) < self.angular_deadband:
            angular = 0.0
        self.filtered_twist = (vx, vy, angular)
        self._publish(
            source, base_position, base_orientation, self.filtered_twist
        )
        self._publish_tf_transform(
            source.header.stamp, body_position, body_orientation
        )
        self.previous = current
        self._last_valid_pose = PlanarPose(
            current.stamp_sec, predicted.x, predicted.y, predicted.yaw
        )
        self._last_valid_chassis_pose = chassis_now
        self._last_valid_body_position = body_position
        self._last_valid_body_orientation = body_orientation
        self._last_valid_base_position = base_position
        self._last_valid_base_orientation = base_orientation
        now_monotonic = time.monotonic()
        if now_monotonic - self._last_fallback_log_at >= self.hold_log_period:
            self._last_fallback_log_at = now_monotonic
            self.get_logger().warning(
                f"Using chassis odometry fallback ({reason}); "
                f"rejected={self.rejected_samples}"
            )
        return True

    def _hold_last_valid(self, source: Odometry, reason: str) -> None:
        self._zero_filter()
        if (
            self._last_valid_base_position is None
            or self._last_valid_base_orientation is None
        ):
            return
        self._publish(
            source,
            self._last_valid_base_position,
            self._last_valid_base_orientation,
            self.filtered_twist,
        )
        if (
            self._last_valid_body_position is not None
            and self._last_valid_body_orientation is not None
        ):
            self._publish_tf_transform(
                source.header.stamp,
                self._last_valid_body_position,
                self._last_valid_body_orientation,
            )
        now_monotonic = time.monotonic()
        if now_monotonic - self._last_hold_log_at >= self.hold_log_period:
            self._last_hold_log_at = now_monotonic
            self.get_logger().warning(
                f"Holding last valid FAST-LIO pose ({reason}); "
                f"rejected={self.rejected_samples}"
            )

    def _on_odometry(self, msg: Odometry) -> None:
        self._last_odom_receipt_wall = time.monotonic()
        stamp = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1.0e-9
        raw_body_position = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            msg.pose.pose.position.z,
        )
        raw_body_orientation = (
            msg.pose.pose.orientation.x,
            msg.pose.pose.orientation.y,
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        )
        try:
            raw_base_position, raw_base_orientation = _compose_base_pose(
                raw_body_position,
                raw_body_orientation,
                self.body_to_base_translation,
                self.body_to_base_yaw,
            )
            raw_base_yaw = _yaw_from_quaternion(raw_base_orientation)
        except ValueError as exc:
            self.get_logger().error(f"Rejected invalid FAST-LIO orientation: {exc}")
            return

        raw_gap = (
            self._last_raw_stamp is not None
            and stamp - self._last_raw_stamp > self.fastlio_reset_gap
        )
        self._last_raw_stamp = stamp
        if raw_gap and self._reanchor_fastlio_epoch(
            msg,
            raw_body_position,
            raw_body_orientation,
            raw_base_position,
            raw_base_yaw,
            stamp,
        ):
            return

        body_position, body_orientation = _apply_planar_offset_to_body(
            raw_body_position,
            raw_body_orientation,
            self._odom_offset_x,
            self._odom_offset_y,
            self._odom_offset_yaw,
        )
        try:
            base_position, base_orientation = _compose_base_pose(
                body_position,
                body_orientation,
                self.body_to_base_translation,
                self.body_to_base_yaw,
            )
            base_yaw = _yaw_from_quaternion(base_orientation)
        except ValueError as exc:
            self.get_logger().error(f"Rejected invalid FAST-LIO orientation: {exc}")
            return

        current = PlanarPose(stamp, base_position[0], base_position[1], base_yaw)
        self._odom_base_samples.append(current)
        while (
            len(self._odom_base_samples) > 2
            and stamp - self._odom_base_samples[0].stamp_sec > 2.0
        ):
            self._odom_base_samples.popleft()
        if self.previous is None:
            self._accept_sample(
                msg,
                current,
                body_position,
                body_orientation,
                base_position,
                base_orientation,
                (0.0, 0.0, 0.0),
            )
            return

        if self._chassis_still_now():
            self.previous = current
            map_diverged, _, map_detail = self._map_pose_gate(
                current.stamp_sec
            )
            chassis_jump, chassis_detail = self._chassis_jump(current)
            if chassis_jump:
                hold_reason = f"chassis jump {chassis_detail}"
            elif map_diverged:
                hold_reason = f"map divergence {map_detail}"
            else:
                hold_reason = ""
            self._note_fastlio_result(not hold_reason, hold_reason)
            self._hold_last_valid(msg, "chassis still hold")
            return

        dt = current.stamp_sec - self.previous.stamp_sec
        if dt < self.min_dt:
            return
        dx = current.x - self.previous.x
        dy = current.y - self.previous.y
        translation = math.hypot(dx, dy)
        yaw_step = abs(_normalize_angle(current.yaw - self.previous.yaw))
        map_diverged, map_checked, map_detail = self._map_pose_gate(
            current.stamp_sec
        )
        chassis_jump, chassis_detail = self._chassis_jump(current)
        if self._last_valid_pose is not None:
            output_step = math.hypot(
                current.x - self._last_valid_pose.x,
                current.y - self._last_valid_pose.y,
            )
            output_yaw_step = abs(_normalize_angle(
                current.yaw - self._last_valid_pose.yaw
            ))
        else:
            output_step = 0.0
            output_yaw_step = 0.0
        # raw 前一帧必须继续推进, 否则后续正常运动相对旧 raw 会永久超限;
        # 异常时优先用底盘里程计从有效锚点递推输出, 避免里程计冻结.
        if dt > self.max_dt:
            invalid = (
                translation > self.max_step
                or yaw_step > self.max_yaw_step
                or map_diverged
                or chassis_jump
            )
            self.previous = current
            if invalid:
                self.rejected_samples += 1
                if map_diverged:
                    reason = f"map divergence {map_detail}"
                elif chassis_jump:
                    reason = f"chassis jump {chassis_detail}"
                else:
                    reason = f"step={translation:.3f}m yaw={yaw_step:.3f}rad"
                self._note_fastlio_result(False, reason)
                if not self._publish_chassis_fallback(msg, current, reason):
                    self._hold_last_valid(msg, reason)
                return
            self._zero_filter()
            self._accept_sample(
                msg,
                current,
                body_position,
                body_orientation,
                base_position,
                base_orientation,
                self.filtered_twist,
            )
            return

        raw_vx, raw_vy, raw_w, _ = _derive_planar_twist(self.previous, current)
        speed = math.hypot(raw_vx, raw_vy)
        output_too_far = (
            output_step > self.max_step or output_yaw_step > self.max_yaw_step
        )
        invalid = (
            translation > self.max_step
            or yaw_step > self.max_yaw_step
            or speed > self.max_linear
            or abs(raw_w) > self.max_angular
            or map_diverged
            or chassis_jump
            or (output_too_far and not map_checked)
        )
        self.previous = current
        if invalid:
            self.rejected_samples += 1
            if map_diverged:
                reason = f"map divergence {map_detail}"
            elif chassis_jump:
                reason = f"chassis jump {chassis_detail}"
            else:
                reason = (
                    f"step={translation:.3f}m yaw={yaw_step:.3f}rad "
                    f"speed={speed:.3f}m/s omega={raw_w:.3f}rad/s"
                )
            self._note_fastlio_result(False, reason)
            if not self._publish_chassis_fallback(msg, current, reason):
                self._hold_last_valid(msg, reason)
            return

        raw = (raw_vx, raw_vy, raw_w)
        self.filtered_twist = tuple(
            self.alpha * raw[index]
            + (1.0 - self.alpha) * self.filtered_twist[index]
            for index in range(3)
        )
        vx, vy, angular = self.filtered_twist
        if math.hypot(vx, vy) < self.linear_deadband:
            vx = 0.0
            vy = 0.0
        if abs(angular) < self.angular_deadband:
            angular = 0.0
        self.filtered_twist = (vx, vy, angular)
        self._accept_sample(
            msg,
            current,
            body_position,
            body_orientation,
            base_position,
            base_orientation,
            self.filtered_twist,
        )


def main(args=None) -> None:
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = FastlioPlanarOdom()
    shutdown_requested = False

    def request_shutdown(_signum, _frame) -> None:
        nonlocal shutdown_requested
        shutdown_requested = True

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    try:
        while rclpy.ok() and not shutdown_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
