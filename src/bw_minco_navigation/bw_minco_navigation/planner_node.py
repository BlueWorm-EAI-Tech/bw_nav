"""ROS wrapper for the MINCO planner. Waypoints are in a fixed planning frame."""

import math

import numpy as np
import rclpy
from bw_interface.msg import TimedTrajectory, TimedTrajectoryPoint
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.exceptions import ParameterUninitializedException
from rclpy.executors import ExternalShutdownException
from rclpy.parameter import Parameter

from .minco import optimize_minco
from .reference import TimedReference


class MincoPlannerNode(Node):
    def __init__(self):
        super().__init__('minco_planner')
        self.frame = self.declare_parameter('frame_id', 'odom').value
        self.delay = self.declare_parameter('start_delay', 0.35).value
        self.sample_dt = self.declare_parameter('sample_dt', 0.05).value
        self.settings = {name: self.declare_parameter(name, default).value for name, default in (
            ('cruise_speed', 0.65), ('max_speed', 0.9), ('max_accel', 1.1),
            ('max_yaw_rate', 1.8), ('clearance', 0.12))}
        self.declare_parameter('waypoints', Parameter.Type.DOUBLE_ARRAY)
        self.declare_parameter('obstacles', Parameter.Type.DOUBLE_ARRAY)
        if (not self.frame or not math.isfinite(self.delay) or self.delay < 0.0 or
                not math.isfinite(self.sample_dt) or self.sample_dt <= 0.001):
            raise ValueError('invalid frame_id, start_delay or sample_dt')
        # Late controller discovery receives the latest trajectory/stop; the
        # controller independently rejects reference messages that already expired.
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(TimedTrajectory, 'reference_trajectory', qos)
        self.subscriber = self.create_subscription(Path, 'guide_path', self.on_guide, 1)
        self._id = 0
        self.wait_for_odom = self.declare_parameter('wait_for_odom', False).value
        self._startup_odom_stamp = None
        self._startup_odom_sub = None
        if self.wait_for_odom:
            self._startup_odom_sub = self.create_subscription(
                Odometry, 'odom', self.on_startup_odom, qos_profile_sensor_data)
        self._startup_timer = self.create_timer(0.1, self.on_startup)

    def get_array(self, name):
        try:
            return self.get_parameter(name).value or []
        except ParameterUninitializedException:
            return []

    def on_startup_odom(self, msg):
        pos, rot = msg.pose.pose.position, msg.pose.pose.orientation
        pose = (pos.x, pos.y, rot.x, rot.y, rot.z, rot.w)
        if (msg.header.frame_id != self.frame or not all(map(math.isfinite, pose)) or
                math.hypot(*pose[2:]) < 1e-9):
            self._startup_odom_stamp = None
            return
        stamp = msg.header.stamp
        self._startup_odom_stamp = stamp.sec * 1_000_000_000 + stamp.nanosec

    def on_startup(self):
        values = self.get_array('waypoints')
        if values and self.wait_for_odom:
            now = self.get_clock().now().nanoseconds
            if (now == 0 or not self._startup_odom_stamp or
                    not 0 <= now - self._startup_odom_stamp <= 350_000_000):
                return
        self.finish_startup()
        if values:
            if len(values) % 2:
                self.fail('waypoints must be a flattened array of XY pairs')
            else:
                self.plan(np.asarray(values).reshape(-1, 2))

    def finish_startup(self):
        self._startup_timer.cancel()
        if self._startup_odom_sub is not None:
            self.destroy_subscription(self._startup_odom_sub)
            self._startup_odom_sub = None

    def on_guide(self, path):
        self.finish_startup()
        if path.header.frame_id != self.frame or any(
                pose.header.frame_id not in ('', self.frame) for pose in path.poses):
            self.fail('guide_path and all its poses must use frame ' + self.frame)
            return
        self.plan([(pose.pose.position.x, pose.pose.position.y) for pose in path.poses])

    def make_message(self, stamp):
        self._id = (self._id + 1) % (1 << 32)
        msg = TimedTrajectory()
        msg.header.frame_id = self.frame
        msg.header.stamp = stamp.to_msg()
        msg.trajectory_id = self._id
        return msg

    def fail(self, reason):
        self.get_logger().error(str(reason))
        msg = self.make_message(self.get_clock().now())
        msg.stop = True
        self.publisher.publish(msg)

    def plan(self, points):
        try:
            obstacles = np.asarray(self.get_array('obstacles'), dtype=float).reshape(-1, 3)
            traj = optimize_minco(points, obstacles=obstacles, **self.settings)
            ref = TimedReference.from_minco(traj, self.sample_dt)
            # This wrapper is stop-to-stop. Moving replans need a spliced initial PVA.
            msg = self.make_message(self.get_clock().now() + Duration(seconds=self.delay))
            msg.stop_at_end = True
            for t, p, v, a, j in zip(ref.times, ref.positions, ref.velocities,
                                      ref.accelerations, ref.jerks):
                point = TimedTrajectoryPoint()
                point.time_from_start = Duration(nanoseconds=round(t * 1e9)).to_msg()
                for dst, xy in ((point.position, p), (point.velocity, v),
                                (point.acceleration, a), (point.jerk, j)):
                    dst.x, dst.y = float(xy[0]), float(xy[1])
                msg.points.append(point)
            self.publisher.publish(msg)
            self.get_logger().info(
                f'MINCO #{msg.trajectory_id}: {len(traj.durations)} pieces, '
                f'{ref.duration:.3f} s, {len(ref.times)} timed samples')
        except (ValueError, RuntimeError, FloatingPointError, np.linalg.LinAlgError) as exc:
            self.fail(f'MINCO failed: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MincoPlannerNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()
