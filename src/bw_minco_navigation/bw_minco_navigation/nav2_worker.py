"""Non-blocking MINCO/NMPC worker behind the real Nav2 controller plugin."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
import math
import time

import numpy as np
import rclpy
from bw_interface.msg import TimedTrajectory, TimedTrajectoryPoint
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, Path
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data

from .controller import DifferentialMPC
from .minco import optimize_minco
from .reference import TimedReference, wrap_angle


def stamp_key(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def yaw_of(q):
    norm = math.hypot(q.x, q.y, q.z, q.w)
    if not math.isfinite(norm) or norm <= 1e-9:
        raise ValueError('invalid orientation')
    x, y, z, w = q.x / norm, q.y / norm, q.z / norm, q.w / norm
    return math.atan2(2 * (w*z + x*y), 1 - 2 * (y*y + z*z))


def nearest_distances(points, route):
    segments = np.diff(route, axis=0)
    offsets = points[:, None, :] - route[:-1]
    d2 = np.einsum('ij,ij->i', segments, segments)
    u = np.clip(np.einsum('kij,ij->ki', offsets, segments)/np.maximum(d2, 1e-16), 0, 1)
    return np.linalg.norm(offsets - u[:, :, None] * segments, axis=2).min(axis=1)


def compress_route(route):
    """Keep geometric corners, while bounding the number of polynomial pieces."""
    keep = np.r_[True, np.linalg.norm(np.diff(route, axis=0), axis=1) > 1e-5]
    keep[-1] = True
    route = route[keep]
    if len(route) < 2:
        raise ValueError('guide has no translation')
    if np.linalg.norm(route[-1] - route[-2]) <= 1e-5:
        route = np.delete(route, -2, axis=0)
    if len(route) < 2:
        raise ValueError('guide has no translation')
    # Douglas–Peucker; topology/guide error is checked again after optimizing.
    selected = {0, len(route)-1}
    stack = [(0, len(route)-1)]
    while stack:
        a, b = stack.pop()
        if b <= a+1:
            continue
        delta = route[b] - route[a]
        between = route[a+1:b] - route[a]
        u = np.clip((between @ delta)/max(1e-16, float(delta @ delta)), 0, 1)
        err = np.linalg.norm(between - u[:, None]*delta, axis=1)
        k = int(np.argmax(err))
        if err[k] > .055:
            middle = a+1+k
            selected.add(middle)
            stack.extend(((a, middle), (middle, b)))
    knots = route[sorted(selected)]
    if len(knots) > 21:
        raise ValueError('guide has over 20 significant turns; use a shorter target for this mode')
    return route, knots


@dataclass
class Work:
    msg: Path
    token: int
    received: float
    goal_yaw: float
    start_pose: np.ndarray


def fit_work(work, settings, sample_dt):
    xy = np.array([(p.pose.position.x, p.pose.position.y) for p in work.msg.poses])
    if not np.isfinite(xy).all():
        raise ValueError('non-finite Nav2 route')
    distance = np.linalg.norm(xy[0] - work.start_pose[:2])
    if distance > 0.45:
        raise ValueError(f'Nav2 route starts {distance:.2f} m from current odometry')
    if np.linalg.norm(xy[-1] - work.start_pose[:2]) < .02:
        return None  # Pure final orientation is handled by the worker.
    xy = np.vstack((work.start_pose[:2], xy[1:]))
    original, knots = compress_route(xy)
    trajectory = optimize_minco(knots, **settings)
    ref = TimedReference.from_minco(trajectory, sample_dt)
    # This worker does not hold a map; fail if its continuous XY reference strays
    # from the Nav2 guide. The plugin additionally checks the live footprint.
    gap = max(float(nearest_distances(block, original).max())
              for block in np.array_split(ref.positions, max(1, math.ceil(len(ref.positions)/64))))
    if gap > .18:
        raise ValueError(f'MINCO cuts > 18 cm from Nav2 guide ({gap:.2f} m); choose a wider route')
    return ref


class Nav2Worker(Node):
    def __init__(self):
        super().__init__('minco_nav2_worker')
        param = lambda name, default: self.declare_parameter(name, default).value
        self.frame = param('frame_id', 'camera_init')
        self.base = param('base_frame_id', 'base_footprint')
        self.dt = param('dt', .10)
        self.horizon = param('horizon', 12)
        self.vmax = param('max_speed', .20)
        self.wmax = param('max_yaw_rate', .55)
        self.amax = param('max_accel', .45)
        self.awmax = param('max_yaw_accel', 1.0)
        self.odom_timeout = param('odom_timeout', .35)
        self.sample_dt = param('sample_dt', .075)
        self.goal_xy = param('goal_xy_tolerance', .10)
        self.mpc = DifferentialMPC(dt=self.dt, horizon=self.horizon, max_speed=self.vmax,
                                   max_yaw_rate=self.wmax, max_accel=self.amax,
                                   max_yaw_accel=self.awmax)
        self.delta = self.dt * np.array([self.amax, self.awmax])
        self.settings = dict(cruise_speed=min(.17, self.vmax), max_speed=self.vmax,
                             max_yaw_rate=self.wmax, max_accel=self.amax)
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='minco')
        self.future = self.job = self.latest = self.ref = None
        self.state = None
        self.odom_receipt = None
        self.odom_stamp = None
        self.previous = np.zeros(2)
        self.epoch = None
        self.phase = 'idle'
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.guide = self.create_subscription(Path, 'minco_guide', self.on_guide, qos)
        self.odom = self.create_subscription(Odometry, param('odom_topic', '/nav2_odom'),
                                             self.on_odom, qos_profile_sensor_data)
        self.reference = self.create_publisher(TimedTrajectory, 'minco_reference', qos)
        self.command = self.create_publisher(TwistStamped, 'minco_command', 1)
        self.timer = self.create_timer(self.dt, self.step)

    def on_odom(self, msg):
        if msg.header.frame_id != self.frame or msg.child_frame_id != self.base:
            self.state = self.odom_receipt = None
            return
        stamp = stamp_key(msg.header.stamp)
        if self.odom_stamp is not None and stamp <= self.odom_stamp:
            return
        p = msg.pose.pose.position
        try:
            state = np.array([p.x, p.y, yaw_of(msg.pose.pose.orientation)])
        except ValueError:
            self.state = self.odom_receipt = None
            return
        if not np.isfinite(state).all():
            self.state = self.odom_receipt = None
            return
        # Receipt age, not host-now minus a LiDAR hardware timestamp.
        self.state, self.odom_receipt, self.odom_stamp = state, time.monotonic(), stamp

    def fresh(self):
        return (self.state is not None and self.odom_receipt is not None and
                time.monotonic() - self.odom_receipt <= self.odom_timeout)

    def on_guide(self, msg):
        token = stamp_key(msg.header.stamp)
        if self.latest and token <= self.latest.token:
            return
        # A no-odom plan can wait until a timely packet arrives, without advancing its clock.
        try:
            if token <= 0 or msg.header.frame_id != self.frame or not msg.poses:
                raise ValueError('invalid guide frame, token or length')
            if any(p.header.frame_id not in ('', self.frame) for p in msg.poses):
                raise ValueError('inconsistent guide frame')
            goal_yaw = yaw_of(msg.poses[-1].pose.orientation)
            self.latest = Work(msg, token, time.monotonic(), goal_yaw, np.zeros(3))
        except ValueError as exc:
            self.latest = Work(msg, token, time.monotonic(), 0.0, np.zeros(3))
            self.fail(str(exc))
            return
        self.ref = self.epoch = None
        self.phase = 'pending'
        self.previous.fill(0.0)
        self.mpc.reset()

    def emit_command(self, values):
        msg = TwistStamped()
        msg.header.frame_id = self.base
        msg.header.stamp = self.latest.msg.header.stamp
        msg.twist.linear.x, msg.twist.angular.z = map(float, values)
        self.command.publish(msg)
        self.previous[:] = values

    def emit_reference(self, stop=False):
        msg = TimedTrajectory()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.trajectory_id = self.latest.token & 0xffffffff
        msg.stop = stop
        msg.stop_at_end = not stop
        if not stop:
            ref = self.ref
            if ref is None:
                p = self.latest.msg.poses[-1].pose.position
                ref = TimedReference([0., .2], [[p.x, p.y]]*2, np.zeros((2, 2)),
                                     np.zeros((2, 2)), np.zeros((2, 2)))
            for t, p, v, a, j in zip(ref.times, ref.positions, ref.velocities,
                                     ref.accelerations, ref.jerks):
                point = TimedTrajectoryPoint()
                point.time_from_start = Duration(nanoseconds=round(t*1e9)).to_msg()
                for dst, xy in ((point.position, p), (point.velocity, v),
                                (point.acceleration, a), (point.jerk, j)):
                    dst.x, dst.y = map(float, xy)
                msg.points.append(point)
        self.reference.publish(msg)

    def fail(self, reason):
        self.phase = 'failed'
        self.get_logger().error(f'MINCO rejected plan {self.latest.token}: {reason}')
        self.emit_reference(stop=True)
        self.emit_command((0., 0.))

    def step(self):
        if self.future is not None and self.future.done():
            future, task = self.future, self.job
            self.future = self.job = None
            if self.latest is task and self.phase == 'pending':
                try:
                    self.ref = future.result()
                    if not self.fresh() or np.linalg.norm(self.state[:2]-task.start_pose[:2]) > .12:
                        raise RuntimeError('base moved or odometry became stale during optimization')
                except Exception as exc:
                    self.fail(str(exc))
                else:
                    self.phase = 'align' if self.ref is not None else 'finish'
                    self.emit_reference()
        if self.latest is None or self.phase == 'failed':
            return
        if self.phase == 'pending':
            if time.monotonic() - self.latest.received > 2.7:
                self.fail('planning/odometry deadline exceeded')
            elif self.future is None and self.fresh():
                self.latest.start_pose[:] = self.state
                self.job = self.latest
                self.future = self.pool.submit(fit_work, self.job, self.settings, self.sample_dt)
            return
        if not self.fresh():
            self.fail('odometry stream stale')
            return
        try:
            self.control()
        except (ValueError, RuntimeError, FloatingPointError) as exc:
            self.fail(str(exc))

    def control(self):
        now = self.get_clock().now().nanoseconds
        goal = self.latest.msg.poses[-1].pose.position
        near_goal = math.hypot(goal.x-self.state[0], goal.y-self.state[1]) <= self.goal_xy
        if self.phase == 'align':
            yaw_ref = self.ref.horizon(0., self.dt, 0, self.state[2])[0, 2]
            error = wrap_angle(yaw_ref - self.state[2])
            if abs(error) > .14:
                desired = np.array([0., np.clip(1.5*error, -self.wmax, self.wmax)])
                self.emit_command(self.previous + np.clip(desired-self.previous, -self.delta, self.delta))
                return
            self.phase, self.epoch = 'track', now
        if self.phase == 'track':
            t = (now - self.epoch)*1e-9
            if t < 0.:
                raise RuntimeError('ROS time reset')
            if not near_goal and t <= self.ref.duration + .8:
                target = self.ref.horizon(t, self.dt, self.horizon, self.state[2])
                if np.linalg.norm(self.state[:2] - target[0, :2]) > .35:
                    raise RuntimeError('tracking error exceeds 0.35 m')
                self.emit_command(self.mpc.solve(self.state, target, self.previous))
                return
            self.phase = 'finish'
        if not near_goal:
            raise RuntimeError('terminal position not reached; this mode will not back up to dock')
        error = wrap_angle(self.latest.goal_yaw - self.state[2])
        desired = np.array([0., np.clip(1.8*error, -self.wmax, self.wmax)])
        self.emit_command(self.previous + np.clip(desired-self.previous, -self.delta, self.delta))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = Nav2Worker()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.pool.shutdown(wait=False, cancel_futures=True)
            node.destroy_node()
        rclpy.try_shutdown()
