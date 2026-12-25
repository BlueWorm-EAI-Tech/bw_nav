#!/usr/bin/env python3
"""坡道状态估计与 Nav2 SpeedLimit 发布节点.

输入为 /nav2_odom 的车体平面速度和独立 3D 姿态话题 (默认 /fastlio/attitude).
沿实际运动方向计算坡度, 经过低通、滞回和持续时间确认后输出平地/上坡/下坡
三档速度比例, 通过 nav2_msgs/SpeedLimit 交给 controller_server 的 speed_limit_topic.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Optional

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import QuaternionStamped, Twist
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32, String


UNKNOWN = "UNKNOWN"
FLAT = "FLAT"
UPHILL = "UPHILL"
DOWNHILL = "DOWNHILL"


def normalize_quaternion(x: float, y: float, z: float, w: float) -> Optional[tuple]:
    values = (x, y, z, w)
    if not all(math.isfinite(v) for v in values):
        return None
    norm = math.sqrt(sum(v * v for v in values))
    if norm <= 1.0e-9:
        return None
    return tuple(v / norm for v in values)


def slope_along_direction(quaternion: tuple, dx: float, dy: float) -> float:
    """返回车体系水平单位方向 (dx, dy) 在世界竖直方向上的坡度角, 上坡为正."""
    x, y, z, w = quaternion
    # R 的列是车体 x/y 轴在世界系中的方向, 这里直接取单位向量变换结果.
    # body x -> world
    ax = (1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y + z * w), 2.0 * (x * z - y * w))
    # body y -> world
    ay = (2.0 * (x * y - z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z + x * w))
    wx = ax[0] * dx + ay[0] * dy
    wy = ax[1] * dx + ay[1] * dy
    wz = ax[2] * dx + ay[2] * dy
    horizontal = math.hypot(wx, wy)
    if not all(math.isfinite(v) for v in (wx, wy, wz)) or horizontal <= 1.0e-9:
        return 0.0
    return math.atan2(wz, horizontal)


@dataclass(frozen=True)
class TerrainConfig:
    uphill_scale: float = 1.0
    # 上坡保持 1.0 冲坡; 平地当前 0.72 再降低 10% 到 0.648, 下坡保持 0.25,
    # 未知保持 0.40; 按 2.55m/s 基速约为 1.65/0.64/1.02m/s.
    flat_scale: float = 0.648
    downhill_scale: float = 0.25
    unknown_scale: float = 0.40
    # 参考 bw_slam 的 0.03 rad 上坡门限; 采用沿运动方向的有符号坡度, 不沿用其原始 pitch 符号假设.
    uphill_enter_rad: float = 0.030       # ~1.7 deg: 坡底刚开始抬头就获得上坡速度余量
    uphill_exit_rad: float = 0.018        # ~1.0 deg
    downhill_enter_rad: float = 0.050     # ~2.9 deg: 平地不因噪声提前降速
    downhill_exit_rad: float = 0.030      # ~1.7 deg
    filter_tau_sec: float = 0.18
    dwell_sec: float = 0.12
    odom_timeout_sec: float = 0.5
    command_timeout_sec: float = 0.5
    min_motion_speed_mps: float = 0.03
    min_command_speed_mps: float = 0.02
    turn_hold_radps: float = 0.15
    scale_up_rate_per_sec: float = 2.0
    scale_down_rate_per_sec: float = 1.5

    def __post_init__(self) -> None:
        scales = (self.uphill_scale, self.flat_scale,
                  self.downhill_scale, self.unknown_scale)
        if any(not math.isfinite(v) or not 0.0 < v <= 1.0 for v in scales):
            raise ValueError("地形速度比例必须是 (0, 1] 内的有限数")
        for enter_name, exit_name in (
            ("uphill_enter_rad", "uphill_exit_rad"),
            ("downhill_enter_rad", "downhill_exit_rad"),
        ):
            enter = getattr(self, enter_name)
            exit_value = getattr(self, exit_name)
            if (not math.isfinite(enter) or not math.isfinite(exit_value)
                    or not 0.0 < exit_value < enter < math.pi / 2):
                raise ValueError(f"{enter_name}/{exit_name} 必须满足 0 < exit < enter < pi/2")
        for name, value in (
            ("filter_tau_sec", self.filter_tau_sec),
            ("dwell_sec", self.dwell_sec),
            ("odom_timeout_sec", self.odom_timeout_sec),
            ("command_timeout_sec", self.command_timeout_sec),
            ("turn_hold_radps", self.turn_hold_radps),
            ("scale_up_rate_per_sec", self.scale_up_rate_per_sec),
            ("scale_down_rate_per_sec", self.scale_down_rate_per_sec),
        ):
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError(f"{name} 必须为正有限数")
        for name, value in (
            ("min_motion_speed_mps", self.min_motion_speed_mps),
            ("min_command_speed_mps", self.min_command_speed_mps),
        ):
            if not math.isfinite(value) or value < 0.0:
                raise ValueError(f"{name} 必须为非负有限数")

    def scale_for(self, state: str) -> float:
        return {
            UPHILL: self.uphill_scale,
            FLAT: self.flat_scale,
            DOWNHILL: self.downhill_scale,
            UNKNOWN: self.unknown_scale,
        }[state]


class TerrainClassifier:
    """纯逻辑分类器, 不依赖 ROS 消息对象, 便于离线复放同一帧序列."""

    def __init__(self, config: TerrainConfig) -> None:
        self._config = config
        self._state = UNKNOWN
        self._filtered_slope: Optional[float] = None
        self._candidate: Optional[str] = None
        self._candidate_since = 0.0
        self._last_sample_at: Optional[float] = None
        self._last_slew_at: Optional[float] = None
        self._last_odom_at: Optional[float] = None
        self._scale = config.unknown_scale
        self._slope = 0.0
        self._speed = 0.0
        self._command_speed = 0.0
        self._direction = (1.0, 0.0)
        self._direction_source = "forward"

    @property
    def state(self) -> str:
        return self._state

    @property
    def scale(self) -> float:
        return self._scale

    @property
    def slope_rad(self) -> float:
        return self._slope

    @property
    def speed(self) -> float:
        return self._speed

    @property
    def direction(self) -> tuple:
        return self._direction

    @property
    def direction_source(self) -> str:
        return self._direction_source

    @property
    def command_speed(self) -> float:
        return self._command_speed

    def _apply_slew(self, now: float) -> None:
        if self._last_slew_at is None:
            self._last_slew_at = now
            return
        dt = min(0.5, max(0.0, now - self._last_slew_at))
        self._last_slew_at = now
        target = self._config.scale_for(self._state)
        delta = target - self._scale
        if abs(delta) <= 1.0e-9:
            self._scale = target
            return
        rate = (self._config.scale_up_rate_per_sec if delta > 0.0
                else self._config.scale_down_rate_per_sec)
        step = rate * dt
        if abs(delta) <= step:
            self._scale = target
        else:
            self._scale += math.copysign(step, delta)

    def _desired_state(self, slope: float) -> str:
        if self._state == UPHILL:
            if slope >= self._config.uphill_exit_rad:
                return UPHILL
        elif slope >= self._config.uphill_enter_rad:
            return UPHILL
        if self._state == DOWNHILL:
            if slope <= -self._config.downhill_exit_rad:
                return DOWNHILL
        elif slope <= -self._config.downhill_enter_rad:
            return DOWNHILL
        return FLAT

    def update(
        self,
        now: float,
        quaternion: Optional[tuple],
        linear_x: float,
        linear_y: float,
        command_x: float = 0.0,
        command_y: float = 0.0,
        yaw_rate: float = 0.0,
    ) -> bool:
        """吸收一帧里程计, 返回状态是否发生变化."""
        if quaternion is None or not all(math.isfinite(v) for v in
                                         (linear_x, linear_y, command_x, command_y, yaw_rate)):
            return False
        self._last_odom_at = now
        speed = math.hypot(linear_x, linear_y)
        command_speed = math.hypot(command_x, command_y)
        self._speed = speed
        self._command_speed = command_speed
        if command_speed >= self._config.min_command_speed_mps:
            # 爬坡时低速滚退/打滑会让里程计瞬时方向反向, 用控制意图方向判断
            # 坡向, 避免把上坡误判成下坡后进一步压低速度.
            self._direction = (command_x / command_speed, command_y / command_speed)
            self._direction_source = "cmd"
        elif speed >= self._config.min_motion_speed_mps:
            self._direction = (linear_x / speed, linear_y / speed)
            self._direction_source = "odom"
        elif abs(yaw_rate) >= self._config.turn_hold_radps:
            # 原地/低速转向时姿态会混合 roll/pitch, 保持当前状态避免误判.
            self._apply_slew(now)
            return False
        elif self._state == UNKNOWN:
            # 启动尚未有速度时先按车体朝前估计, 防止坡上起步被误降到低速而无法脱困.
            self._direction = (1.0, 0.0)
            self._direction_source = "forward"
        else:
            # 无控制指令且已静止时姿态噪声不应继续刷新坡向状态.
            self._direction_source = "hold"
            self._candidate = None
            self._filtered_slope = None
            self._last_sample_at = None
            self._apply_slew(now)
            return False
        slope = slope_along_direction(quaternion, *self._direction)
        self._slope = slope
        dt = 0.0 if self._last_sample_at is None else now - self._last_sample_at
        self._last_sample_at = now
        if (self._filtered_slope is None or dt <= 0.0
                or dt > self._config.odom_timeout_sec):
            self._filtered_slope = slope
        else:
            alpha = 1.0 - math.exp(-dt / self._config.filter_tau_sec)
            self._filtered_slope += alpha * (slope - self._filtered_slope)
        desired = self._desired_state(self._filtered_slope)
        changed = False
        if desired == self._state:
            self._candidate = None
        else:
            if self._candidate != desired:
                self._candidate = desired
                self._candidate_since = now
            elif now - self._candidate_since >= self._config.dwell_sec:
                self._state = desired
                self._candidate = None
                changed = True
        self._apply_slew(now)
        return changed

    def mark_stale(self, now: float) -> bool:
        """里程计超时: 回到保守的 UNKNOWN 状态."""
        if (self._last_odom_at is not None
                and now - self._last_odom_at <= self._config.odom_timeout_sec):
            self._apply_slew(now)
            return False
        changed = self._state != UNKNOWN
        self._state = UNKNOWN
        self._filtered_slope = None
        self._candidate = None
        self._last_sample_at = None
        self._speed = 0.0
        self._apply_slew(now)
        return changed

    def odom_age_at(self, now: float) -> Optional[float]:
        if self._last_odom_at is None:
            return None
        return max(0.0, now - self._last_odom_at)


class TerrainSpeedNode(Node):
    """订阅 /nav2_odom, 发布地形状态和 Nav2 SpeedLimit."""

    def __init__(self) -> None:
        super().__init__("terrain_speed")
        self._odom_topic = str(self.declare_parameter("odom_topic", "/nav2_odom").value)
        self._attitude_topic = str(
            self.declare_parameter("attitude_topic", "/fastlio/attitude").value)
        self._attitude_timeout = float(
            self.declare_parameter("attitude_timeout_sec", 0.5).value)
        if not math.isfinite(self._attitude_timeout) or self._attitude_timeout <= 0.0:
            raise ValueError("attitude_timeout_sec 必须为正有限数")
        self._base_frame_id = str(
            self.declare_parameter("base_frame_id", "base_footprint").value)
        self._speed_limit_topic = str(
            self.declare_parameter("speed_limit_topic", "/terrain/speed_limit").value)
        self._state_topic = str(
            self.declare_parameter("state_topic", "/terrain/state").value)
        self._slope_topic = str(
            self.declare_parameter("slope_topic", "/terrain/slope_rad").value)
        self._diagnostics_topic = str(
            self.declare_parameter("diagnostics_topic", "/terrain/diagnostics").value)
        self._cmd_vel_topic = str(self.declare_parameter("cmd_vel_topic", "/cmd_vel").value)
        self._publish_period = float(
            self.declare_parameter("publish_period_sec", 0.1).value)
        if not math.isfinite(self._publish_period) or not 0.02 <= self._publish_period <= 1.0:
            raise ValueError("publish_period_sec 必须在 [0.02, 1.0] 内")
        self._config = TerrainConfig(
            uphill_scale=float(self.declare_parameter(
                "uphill_speed_scale", 1.0).value),
            flat_scale=float(self.declare_parameter(
                "flat_speed_scale", 0.648).value),
            downhill_scale=float(self.declare_parameter(
                "downhill_speed_scale", 0.25).value),
            unknown_scale=float(self.declare_parameter(
                "unknown_speed_scale", 0.40).value),
            uphill_enter_rad=float(self.declare_parameter(
                "uphill_slope_enter_rad", 0.030).value),
            uphill_exit_rad=float(self.declare_parameter(
                "uphill_slope_exit_rad", 0.018).value),
            downhill_enter_rad=float(self.declare_parameter(
                "downhill_slope_enter_rad", 0.050).value),
            downhill_exit_rad=float(self.declare_parameter(
                "downhill_slope_exit_rad", 0.030).value),
            filter_tau_sec=float(self.declare_parameter(
                "filter_tau_sec", 0.18).value),
            dwell_sec=float(self.declare_parameter(
                "state_dwell_sec", 0.12).value),
            odom_timeout_sec=float(self.declare_parameter(
                "odom_timeout_sec", 0.5).value),
            command_timeout_sec=float(self.declare_parameter(
                "command_timeout_sec", 0.5).value),
            min_motion_speed_mps=float(self.declare_parameter(
                "min_motion_speed_mps", 0.03).value),
            min_command_speed_mps=float(self.declare_parameter(
                "min_command_speed_mps", 0.02).value),
            turn_hold_radps=float(self.declare_parameter(
                "turn_hold_radps", 0.15).value),
            scale_up_rate_per_sec=float(self.declare_parameter(
                "scale_up_rate_per_sec", 2.0).value),
            scale_down_rate_per_sec=float(self.declare_parameter(
                "scale_down_rate_per_sec", 1.5).value),
        )
        self._classifier = TerrainClassifier(self._config)
        self._last_logged_state = UNKNOWN
        self._last_odom_frame = ""
        self._attitude: Optional[tuple] = None
        self._attitude_at: Optional[float] = None
        self._stale_warned = False
        self._command_x = 0.0
        self._command_y = 0.0
        self._command_at: Optional[float] = None
        self._speed_limit_pub = self.create_publisher(
            SpeedLimit, self._speed_limit_topic, 1)
        self._state_pub = self.create_publisher(String, self._state_topic, 1)
        self._slope_pub = self.create_publisher(Float32, self._slope_topic, 1)
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray, self._diagnostics_topic, 5)
        self.create_subscription(
            Odometry, self._odom_topic, self._on_odom, 10)
        self.create_subscription(
            QuaternionStamped, self._attitude_topic, self._on_attitude, 10)
        self.create_subscription(
            Twist, self._cmd_vel_topic, self._on_command, 10)
        self.create_timer(self._publish_period, self._publish)
        self.get_logger().info(
            f"terrain_speed: {self._odom_topic} + {self._attitude_topic} -> {self._speed_limit_topic} "
            f"(UP={self._config.uphill_scale:.2f}, FLAT={self._config.flat_scale:.2f}, "
            f"DOWN={self._config.downhill_scale:.2f}, UNKNOWN={self._config.unknown_scale:.2f})")

    def _on_command(self, message: Twist) -> None:
        x = float(message.linear.x)
        y = float(message.linear.y)
        if not (math.isfinite(x) and math.isfinite(y)):
            return
        self._command_x = x
        self._command_y = y
        self._command_at = time.monotonic()

    def _on_attitude(self, message: QuaternionStamped) -> None:
        q = message.quaternion
        quaternion = normalize_quaternion(q.x, q.y, q.z, q.w)
        if quaternion is None:
            return
        self._attitude = quaternion
        self._attitude_at = time.monotonic()

    def _on_odom(self, message: Odometry) -> None:
        if message.child_frame_id and message.child_frame_id != self._base_frame_id:
            self.get_logger().warning(
                f"忽略 child_frame_id={message.child_frame_id} 的里程计, 期望 {self._base_frame_id}",
                throttle_duration_sec=5.0)
            return
        now = time.monotonic()
        q = message.pose.pose.orientation
        quaternion = normalize_quaternion(q.x, q.y, q.z, q.w)
        if (self._attitude is not None and self._attitude_at is not None
                and now - self._attitude_at <= self._attitude_timeout):
            quaternion = self._attitude
        else:
            self.get_logger().warning(
                f"3D attitude 不可用或已超时, 回退到 {self._odom_topic} 姿态",
                throttle_duration_sec=5.0)
        command_x = command_y = 0.0
        if (self._command_at is not None
                and now - self._command_at <= self._config.command_timeout_sec):
            command_x, command_y = self._command_x, self._command_y
        changed = self._classifier.update(
            now, quaternion, float(message.twist.twist.linear.x),
            float(message.twist.twist.linear.y), command_x, command_y,
            float(message.twist.twist.angular.z))
        self._last_odom_frame = message.header.frame_id
        self._stale_warned = False
        if changed or self._classifier.state != self._last_logged_state:
            self._last_logged_state = self._classifier.state
            self.get_logger().info(
                f"terrain state -> {self._classifier.state}: "
                f"slope={math.degrees(self._classifier.slope_rad):+.2f} deg, "
                f"speed={self._classifier.speed:.2f} m/s, "
                f"scale={self._classifier.scale:.2f}, "
                f"dir={self._classifier.direction_source}")

    def _publish(self) -> None:
        now = time.monotonic()
        changed = self._classifier.mark_stale(now)
        if changed:
            self._last_logged_state = self._classifier.state
            self.get_logger().warning("terrain state -> UNKNOWN: 里程计超时")
        if (self._classifier.odom_age_at(now) is None and not self._stale_warned):
            self._stale_warned = True
            self.get_logger().warning("terrain_speed 尚未收到里程计, 使用保守速度比例")
        state = self._classifier.state
        scale = self._classifier.scale
        slope = self._classifier.slope_rad
        limit = SpeedLimit()
        limit.header.stamp = self.get_clock().now().to_msg()
        limit.percentage = True
        limit.speed_limit = float(max(0.0, min(100.0, scale * 100.0)))
        self._speed_limit_pub.publish(limit)
        self._state_pub.publish(String(data=state))
        self._slope_pub.publish(Float32(data=float(slope)))
        age = self._classifier.odom_age_at(now)
        status = DiagnosticStatus()
        status.name = "bw_fastlio_nav2/terrain"
        status.hardware_id = self._base_frame_id
        status.level = DiagnosticStatus.OK if state != UNKNOWN else DiagnosticStatus.WARN
        status.message = state
        status.values = [
            KeyValue(key="state", value=state),
            KeyValue(key="slope_rad", value=f"{slope:.6f}"),
            KeyValue(key="slope_deg", value=f"{math.degrees(slope):.3f}"),
            KeyValue(key="grade_percent", value=f"{math.tan(slope) * 100.0:.3f}"),
            KeyValue(key="speed_scale", value=f"{scale:.4f}"),
            KeyValue(key="speed_limit_percent", value=f"{limit.speed_limit:.3f}"),
            KeyValue(key="speed_mps", value=f"{self._classifier.speed:.4f}"),
            KeyValue(key="command_speed_mps", value=f"{self._classifier.command_speed:.4f}"),
            KeyValue(key="direction_x", value=f"{self._classifier.direction[0]:.6f}"),
            KeyValue(key="direction_y", value=f"{self._classifier.direction[1]:.6f}"),
            KeyValue(key="direction_source", value=self._classifier.direction_source),
            KeyValue(key="odom_frame", value=self._last_odom_frame),
            KeyValue(key="odom_age_sec", value="missing" if age is None else f"{age:.4f}"),
        ]
        diagnostics = DiagnosticArray()
        diagnostics.header.stamp = limit.header.stamp
        diagnostics.status = [status]
        self._diagnostics_pub.publish(diagnostics)


def main(args: Optional[list] = None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = TerrainSpeedNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.try_shutdown()


if __name__ == "__main__":
    main()
