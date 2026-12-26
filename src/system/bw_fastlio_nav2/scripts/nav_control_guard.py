#!/usr/bin/env python3
"""Observe native Nav2 status and cancel unauthorized UUIDs. Never serve goals."""
from collections import OrderedDict
from dataclasses import dataclass
import time

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_action_status_default
from std_msgs.msg import UInt64


CORE = ('navigate_to_pose', 'navigate_through_poses', 'follow_path')
ACTIONS = CORE + ('follow_waypoints', 'spin', 'backup', 'drive_on_heading',
                  'wait', 'esdf_forward_recovery')
TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)
ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)


@dataclass
class Task:
    retired: bool = False
    retry_at: float = 0.0
    future: object = None


class ControlGuard(Node):
    """A live authorization is echoed only after all old tasks have terminated.

    Status is transient-local but idle servers need not publish an initial array.
    Allow discovery to settle, fence delayed statuses by their acceptance stamps,
    and retain every known active UUID until its own terminal confirmation.
    """
    def __init__(self):
        super().__init__('nav_control_guard')
        self.token = 0
        self.received = self.alarm_at = -float('inf')
        self.alarm_until = 0.0
        self.tasks = {}
        self.terminal = OrderedDict()
        self.discovered = False
        self.settle_until = 0.0
        self.fence_ns = 0
        self.clear = self.create_publisher(UInt64, '/nav/control_clear', 1)
        self.create_subscription(UInt64, '/nav/control_ready', self.receive, 1)
        self.cancel_clients = {}
        for name in ACTIONS:
            prefix = '/' + name + '/_action/'
            self.cancel_clients[name] = self.create_client(CancelGoal, prefix + 'cancel_goal')
            self.create_subscription(GoalStatusArray, prefix + 'status',
                                     self.listener(name), qos_profile_action_status_default)
        self.watchdog = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.1, self.tick, clock=self.watchdog)

    def listener(self, name):
        def receive_status(msg):
            self.observe(name, msg)
        return receive_status

    def receive(self, msg):
        now = time.monotonic()
        if msg.data != self.token or now - self.received >= 0.45:
            self.inhibit()
            self.token = msg.data
        self.received = now

    def inhibit(self):
        self.clear.publish(UInt64(data=0))
        self.fence_ns = self.get_clock().now().nanoseconds
        self.settle_until = time.monotonic() + 0.5
        for key, task in list(self.tasks.items()):
            task.retired = True
            self.cancel(key, task)

    def available(self):
        now = time.monotonic()
        return (self.discovered and self.token != 0 and now - self.received < 0.45
                and now >= self.settle_until and not any(t.retired for t in self.tasks.values()))

    def finish(self, key):
        task = self.tasks.pop(key, None)
        self.terminal[key] = True
        while len(self.terminal) > 2048:
            self.terminal.popitem(last=False)
        if task and task.future is not None and not task.future.done():
            task.future.cancel()
        if task and task.retired:
            # A child status may arrive after the canceled parent disappeared.
            self.fence_ns = self.get_clock().now().nanoseconds
            self.settle_until = time.monotonic() + 0.5

    def observe(self, name, msg):
        for item in msg.status_list:
            key = name, bytes(item.goal_info.goal_id.uuid)
            if item.status in TERMINAL:
                self.finish(key)
                continue
            if item.status not in ACTIVE or key in self.terminal:
                continue
            stamp = item.goal_info.stamp
            accepted = stamp.sec * 10**9 + stamp.nanosec
            if key not in self.tasks:
                unauthorized = not self.available() or accepted <= self.fence_ns
                self.tasks[key] = Task(retired=unauthorized)
                if unauthorized:
                    self.clear.publish(UInt64(data=0))
                    now = time.monotonic()
                    self.alarm_until = now + 4.0
                    self.alarm(now)
            task = self.tasks[key]
            if task.retired and item.status != GoalStatus.STATUS_CANCELING:
                self.cancel(key, task)

    def cancel(self, key, task):
        now = time.monotonic()
        if now < task.retry_at:
            return
        name, uuid = key
        # The ROS service treats an empty UUID as cancel-all and a nonzero
        # stamp as cancel-before. Neither is appropriate for this observer.
        if not any(uuid):
            return
        client = self.cancel_clients[name]
        if not client.service_is_ready():
            return
        task.retry_at = now + 1.0
        if task.future is not None and not task.future.done():
            task.future.cancel()
        request = CancelGoal.Request()
        request.goal_info.goal_id.uuid = list(uuid)
        try:
            task.future = client.call_async(request)
            task.future.add_done_callback(lambda f: self.reply(key, task, f))
        except Exception as exc:
            self.get_logger().error(f'Cancel {name} failed; motion inhibited: {exc}')

    def reply(self, key, task, future):
        if (self.tasks.get(key) is not task or task.future is not future
                or future.cancelled()):
            return
        try:
            # ERROR_NONE only confirms that cancellation was requested, not
            # that motion has ended. Unknown UUID is not terminal proof either.
            if future.result().return_code == CancelGoal.Response.ERROR_GOAL_TERMINATED:
                self.finish(key)
        except Exception as exc:
            self.get_logger().error(f'Unconfirmed cancellation of {key[0]}: {exc}')

    def alarm(self, now):
        if now - self.alarm_at >= 0.24:
            self.alarm_at = now
            self.get_logger().error(
                '\033[1;31m!!! 控制权未就绪或旧任务尚未取消，禁止运动，已请求取消导航任务。'
                '恢复控制后请重新下发目标！ !!!\033[0m')

    def tick(self):
        now = time.monotonic()
        if self.token and now - self.received >= 0.45:
            self.token = 0
            self.inhibit()
        discovered = all(self.count_publishers('/' + name + '/_action/status') == 1
                         and self.cancel_clients[name].service_is_ready() for name in CORE)
        if self.discovered != discovered:
            self.discovered = discovered
            self.inhibit()
        for key, task in list(self.tasks.items()):
            if task.retired:
                self.cancel(key, task)
        ready = self.available()
        self.clear.publish(UInt64(data=self.token if ready else 0))
        if ready:
            self.alarm_until = 0.0
        elif now < self.alarm_until:
            self.alarm(now)


def main():
    rclpy.init()
    node = ControlGuard()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
