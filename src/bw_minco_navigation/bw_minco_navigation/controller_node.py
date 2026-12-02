"""Track a scheduled MINCO trajectory with a differential-drive NMPC."""

import math

import numpy as np
import rclpy
from bw_interface.msg import TimedTrajectory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from std_msgs.msg import Bool, String

from .controller import DifferentialMPC
from .reference import TimedReference, wrap_angle


def terminal_pose_command(state, goal, position_tolerance, yaw_tolerance):
    """Low-speed terminal trim; select forward/reverse to avoid a U-turn."""
    dx, dy = goal[:2] - state[:2]
    distance = math.hypot(dx, dy)
    if distance <= 0.5 * position_tolerance:
        heading_error = wrap_angle(goal[2] - state[2])
        return np.array([0.0, 0.0 if abs(heading_error) <= 0.5 * yaw_tolerance
                         else np.clip(1.8 * heading_error, -0.45, 0.45)])
    heading_error = wrap_angle(math.atan2(dy, dx) - state[2])
    direction = 1.0
    if abs(heading_error) > math.pi / 2.0:
        direction = -1.0
        heading_error = wrap_angle(heading_error + math.pi)
    speed = direction * min(0.10, 1.4 * distance) * max(0.0, math.cos(heading_error))
    if abs(heading_error) > 0.6:
        speed = 0.0
    return np.array([speed, np.clip(2.0 * heading_error, -0.45, 0.45)])


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


class DifferentialControllerNode(Node):
    def __init__(self):
        super().__init__('diffdrive_controller')
        self.frame = self.declare_parameter('frame_id', 'odom').value
        self.dt = self.declare_parameter('dt', 0.08).value
        self.horizon_steps = self.declare_parameter('horizon', 12).value
        self.odom_timeout = self.declare_parameter('odom_timeout', 0.35).value
        self.stop_hold = self.declare_parameter('terminal_hold', 0.8).value
        self.cmd_topic = self.declare_parameter('cmd_vel_topic', 'minco_cmd_vel').value
        self.nav2_gate = self.declare_parameter('nav2_gate', False).value
        self.terminal_xy = self.declare_parameter('terminal_position_tolerance', 0.05).value
        self.terminal_yaw = self.declare_parameter('terminal_yaw_tolerance', math.radians(5)).value
        if (not self.frame or not self.cmd_topic or
                not math.isfinite(self.terminal_xy) or self.terminal_xy <= 0.0 or
                not math.isfinite(self.terminal_yaw) or self.terminal_yaw <= 0.0 or
                not math.isfinite(self.odom_timeout) or self.odom_timeout <= 0.0 or
                not math.isfinite(self.stop_hold) or self.stop_hold < 0.0):
            raise ValueError('invalid frame, command topic, odometry timeout or terminal hold')
        self.mpc = DifferentialMPC(dt=self.dt, horizon=self.horizon_steps, **{
            name: self.declare_parameter(name, default).value for name, default in (
                ('max_speed', 0.9), ('max_yaw_rate', 1.8), ('max_accel', 1.1),
                ('max_yaw_accel', 5.0))})
        self.max_accel = self.get_parameter('max_accel').value
        self.max_yaw_accel = self.get_parameter('max_yaw_accel').value
        self.state = None
        self.odom_ns = None
        self.active = self.pending = None  # tuples of execution epoch, id, and TimedReference
        self.previous = np.zeros(2)
        self.status = None
        self.idle_status = 'NO_TRAJECTORY'
        self.timer_last_ns = None
        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 1)
        self.status_pub = self.create_publisher(
            String, 'nmpc_status' if self.nav2_gate else 'controller_status', 1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.gate_open = not self.nav2_gate
        self.gate_epoch = None
        self.terminal_trim = False
        if self.nav2_gate:
            self.gate_sub = self.create_subscription(Bool, 'nmpc_active', self.on_gate, qos)
        self.traj_sub = self.create_subscription(TimedTrajectory, 'reference_trajectory',
                                                 self.on_trajectory, qos)
        self.odom_sub = self.create_subscription(Odometry, 'odom', self.on_odom,
                                                 qos_profile_sensor_data)
        self.timer = self.create_timer(self.dt, self.tick)

    def set_status(self, label):
        if self.status != label:
            self.get_logger().info(label)
            self.status = label
        self.status_pub.publish(String(data=label))

    def publish_command(self, u):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(u[0]), float(u[1])
        self.cmd_pub.publish(msg)
        self.previous[:] = u

    def clear_trajectory(self):
        self.active = self.pending = None
        self.terminal_trim = False
        self.mpc.reset()

    def on_gate(self, msg):
        if msg.data and not self.gate_open:
            self.gate_epoch = self.get_clock().now().nanoseconds
            self.previous.fill(0.0)
            self.mpc.reset()
        elif not msg.data and self.gate_open:
            self.clear_trajectory()
            self.gate_epoch = None
        self.gate_open = msg.data

    def brake(self, status):
        delta = self.dt * np.array([self.max_accel, self.max_yaw_accel])
        u = np.sign(self.previous) * np.maximum(np.abs(self.previous) - delta, 0.0)
        self.publish_command(u)
        self.set_status(status)

    def on_trajectory(self, msg):
        if msg.stop:
            self.clear_trajectory()
            self.idle_status = 'STOP_REQUESTED'
            self.set_status(self.idle_status)
            return
        try:
            if msg.header.frame_id != self.frame:
                raise ValueError(f'trajectory frame must be {self.frame}, got {msg.header.frame_id!r}')
            times = [stamp_ns(p.time_from_start) * 1e-9 for p in msg.points]
            arrays = [[(getattr(p, name).x, getattr(p, name).y) for p in msg.points]
                      for name in ('position', 'velocity', 'acceleration', 'jerk')]
            ref = TimedReference(times, *arrays, stop_at_end=msg.stop_at_end)
            start = stamp_ns(msg.header.stamp)
            now = self.get_clock().now().nanoseconds
            if (now - start) * 1e-9 >= ref.duration:
                raise ValueError('received trajectory is already past its execution interval')
            if self.active is not None and start <= self.active[0]:
                return  # stale message cannot replace newer active reference
            if self.pending is not None and start <= self.pending[0]:
                return
            self.pending = (start, msg.trajectory_id, ref)
        except (ValueError, FloatingPointError) as exc:
            self.get_logger().warn(f'Unusable trajectory #{msg.trajectory_id}: {exc}')
            self.clear_trajectory()
            self.idle_status = 'TRAJECTORY_REJECTED'
            self.set_status(self.idle_status)

    def on_odom(self, msg):
        if msg.header.frame_id != self.frame:
            self.state = self.odom_ns = None
            return
        pose = msg.pose.pose
        q = np.array([pose.orientation.x, pose.orientation.y,
                      pose.orientation.z, pose.orientation.w])
        norm = np.linalg.norm(q)
        if not np.isfinite(norm) or norm < 1e-9 or not (
                math.isfinite(pose.position.x) and math.isfinite(pose.position.y)):
            self.state = self.odom_ns = None
            return
        x, y, z, w = q / norm
        yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
        self.state = np.array([pose.position.x, pose.position.y, yaw])
        self.odom_ns = stamp_ns(msg.header.stamp)

    def tick(self):
        now = self.get_clock().now().nanoseconds
        if self.timer_last_ns is not None and now < self.timer_last_ns:
            self.clear_trajectory()
            self.idle_status = 'CLOCK_RESET'
        self.timer_last_ns = now
        if not self.gate_open:
            self.brake('WAIT_NAV2')
            return
        age = math.inf if self.odom_ns is None else (now - self.odom_ns) * 1e-9
        if self.state is None or not -self.dt <= age <= self.odom_timeout:
            if self.active is not None or (self.pending is not None and now >= self.pending[0]):
                self.clear_trajectory()
                self.idle_status = 'ODOM_LOST'
            self.brake('ODOM_UNAVAILABLE')
            return
        if self.pending is not None and now >= self.pending[0]:
            start, tid, ref = self.pending
            if self.gate_epoch is not None:
                start = max(start, self.gate_epoch)
            self.active, self.pending = (start, tid, ref), None
            self.mpc.reset()
        if self.active is None:
            self.brake('WAIT_START' if self.pending else self.idle_status)
            return
        start, _, ref = self.active
        t = (now - start) * 1e-9
        if t >= ref.duration + (self.stop_hold if ref.stop_at_end else 0.0):
            if not (self.nav2_gate and ref.stop_at_end):
                self.active = None
                self.mpc.reset()
                self.idle_status = 'STOPPED' if ref.stop_at_end else 'TRAJECTORY_EXPIRED'
                self.brake(self.idle_status)
                return
            self.terminal_trim = True
        try:
            if self.terminal_trim:
                direction = ref.jerks[-1]
                yaw = (math.atan2(direction[1], direction[0]) if np.linalg.norm(direction) > 1e-8
                       else ref.horizon(ref.duration, self.dt, 0, self.state[2])[0, 2])
                goal = np.r_[ref.positions[-1], yaw]
                desired = terminal_pose_command(self.state, goal, self.terminal_xy, self.terminal_yaw)
                delta = self.dt * np.array([self.max_accel, self.max_yaw_accel])
                u = self.previous + np.clip(desired - self.previous, -delta, delta)
            else:
                target = ref.horizon(t, self.dt, self.horizon_steps, self.state[2])
                u = self.mpc.solve(self.state, target, self.previous)
        except (RuntimeError, ValueError, FloatingPointError) as exc:
            self.get_logger().error(f'MPC failed: {exc}')
            self.clear_trajectory()
            self.idle_status = 'SOLVER_FAILED'
            self.brake(self.idle_status)
            return
        self.publish_command(u)
        self.set_status('TERMINAL_TRIM' if self.terminal_trim else
                        ('HOLD_END' if t >= ref.duration else 'TRACKING'))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = DifferentialControllerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish_command(np.zeros(2))
            node.destroy_node()
        rclpy.try_shutdown()
