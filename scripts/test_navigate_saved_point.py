#!/usr/bin/env python3
"""Exercise the runner on an isolated ROS domain, with no hardware nodes."""
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
import unittest

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location("saved_point_runner", HERE / "navigate_saved_point.py")
runner = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runner)


def fake_stack(mode, event_file):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
    from lifecycle_msgs.msg import State
    from lifecycle_msgs.srv import ChangeState, GetState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionServer, CancelResponse, GoalResponse
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.signals import SignalHandlerOptions
    from tf2_ros import TransformBroadcaster

    def event(kind, **data):
        with open(event_file, "a") as f:
            f.write(json.dumps({"event": kind, **data}) + "\n")

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("mock_navigation_stack")
    serial = rclpy.create_node("mantis_comm_node", namespace="/mock_robot")
    child = subprocess.Popen([sys.executable, "-c", "import time; time.sleep(600)"])
    event("started", pid=os.getpid(), child_pid=child.pid)
    monitor_active = False

    def get_state(name):
        def callback(req, response):
            active = name != "collision_monitor" or monitor_active
            response.current_state.id = State.PRIMARY_STATE_ACTIVE if active else State.PRIMARY_STATE_INACTIVE
            response.current_state.label = "active" if active else "inactive"
            return response
        return callback

    services = [node.create_service(GetState, f"/{name}/get_state", get_state(name))
                for name in runner.LIFECYCLE_NODES]

    def activate(req, response):
        nonlocal monitor_active
        monitor_active = mode != "startup_timeout"
        response.success = monitor_active
        event("activate_monitor", success=monitor_active)
        return response

    services.append(node.create_service(ChangeState, "/collision_monitor/change_state", activate))
    pose_pub = node.create_publisher(PoseWithCovarianceStamped, "/localization/pose_with_covariance", 10)
    broadcaster = TransformBroadcaster(node)

    def publish():
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id = "map"
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.pose.orientation.w = 1.0
        pose_pub.publish(pose)
        tf = TransformStamped()
        tf.header = pose.header
        tf.child_frame_id = "base_footprint"
        tf.transform.rotation.w = 1.0
        broadcaster.sendTransform(tf)

    timer = node.create_timer(0.1, publish)
    zero_seen = False

    def on_stop(msg):
        nonlocal zero_seen
        if not zero_seen and msg.linear.x == msg.linear.y == msg.angular.z == 0:
            zero_seen = True
            event("stop_received")

    stop_sub = serial.create_subscription(Twist, "/mock_robot/Teleop/cmd_vel", on_stop, 10)

    def goal_callback(goal):
        p = goal.pose.pose
        event("goal", frame=goal.pose.header.frame_id, x=p.position.x, y=p.position.y,
              z=p.position.z, qz=p.orientation.z, qw=p.orientation.w)
        return GoalResponse.REJECT if mode == "rejected" else GoalResponse.ACCEPT

    def execute(handle):
        if mode in ("cancel", "navigation_timeout"):
            while rclpy.ok() and not handle.is_cancel_requested:
                time.sleep(0.02)
            if handle.is_cancel_requested:
                handle.canceled()
                event("canceled")
        else:
            time.sleep(0.2)
            if mode == "aborted":
                handle.abort()
            else:
                handle.succeed()
        return NavigateToPose.Result()

    from rclpy.callback_groups import ReentrantCallbackGroup
    server = ActionServer(node, NavigateToPose, "/navigate_to_pose", execute,
                          goal_callback=goal_callback,
                          cancel_callback=lambda req: CancelResponse.ACCEPT,
                          callback_group=ReentrantCallbackGroup())
    stop = False

    def shutdown(sig, frame):
        nonlocal stop
        stop = True

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    executor.add_node(serial)
    try:
        while not stop:
            executor.spin_once(timeout_sec=0.05)
    finally:
        event("shutdown")
        executor.shutdown(timeout_sec=2)
        if child.poll() is None:
            child.terminate()
        child.wait(timeout=2)
        server.destroy()
        node.destroy_node()
        serial.destroy_node()
        rclpy.shutdown()


class RunnerTest(unittest.TestCase):
    def events(self, path):
        return [json.loads(line) for line in path.read_text().splitlines()] if path.exists() else []

    def run_case(self, mode, expected, startup_timeout=10, navigation_timeout=5):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp)
            events = folder / "events.jsonl"
            command = [sys.executable, str(Path(__file__).resolve()), "--fake-stack", mode, str(events)]
            target = {"frame_id": "map", "x": 0.2754675, "y": 0.0746264,
                      "z": 0.0, "yaw_rad": -0.01534025}
            timer_stop = threading.Event()
            thread = None
            if mode == "cancel":
                def interrupt_after_goal():
                    while not timer_stop.wait(0.05):
                        if any(e["event"] == "goal" for e in self.events(events)):
                            time.sleep(0.3)
                            os.kill(os.getpid(), signal.SIGTERM)
                            return
                thread = threading.Thread(target=interrupt_after_goal, daemon=True)
                thread.start()
            try:
                code = runner.run_mission(command, target, startup_timeout, navigation_timeout, folder / "logs")
            finally:
                timer_stop.set()
                if thread:
                    thread.join(timeout=1)
            self.assertEqual(code, expected)
            seen = self.events(events)
            started = next(e for e in seen if e["event"] == "started")
            for pid in (started["pid"], started["child_pid"]):
                self.assertFalse(Path(f"/proc/{pid}").exists(), f"child {pid} survived cleanup")
            self.assertTrue(any(e["event"] == "stop_received" for e in seen))
            result = json.loads((folder / "logs/result.json").read_text())
            self.assertEqual(result["success"], expected == 0)
            if mode != "startup_timeout":
                goal = next(e for e in seen if e["event"] == "goal")
                self.assertEqual(goal["frame"], "map")
                self.assertAlmostEqual(goal["x"], target["x"])
                self.assertAlmostEqual(goal["y"], target["y"])
                self.assertEqual(goal["z"], 0)
                self.assertAlmostEqual(goal["qz"], math.sin(target["yaw_rad"] / 2))
            else:
                self.assertFalse(any(e["event"] == "goal" for e in seen))
            if mode in ("cancel", "navigation_timeout"):
                self.assertTrue(any(e["event"] == "canceled" for e in seen))

    def test_saved_goal_uses_base_frame_and_disables_rviz(self):
        record, target = runner.load_target(runner.DEFAULT_RECORD)
        self.assertAlmostEqual(target["x"], 0.2754675274496694)
        self.assertAlmostEqual(target["y"], 0.0746263623263223)
        self.assertIn("rviz:=false", runner.launch_command(record))
        self.assertNotIn("rviz:=true", runner.launch_command(record))

    def test_success(self):
        self.run_case("success", 0)

    def test_aborted(self):
        self.run_case("aborted", 1)

    def test_rejected(self):
        self.run_case("rejected", 1)

    def test_startup_timeout_never_sends_a_goal(self):
        self.run_case("startup_timeout", 1, startup_timeout=5)

    def test_navigation_timeout_cancels_and_stops(self):
        self.run_case("navigation_timeout", 1, navigation_timeout=0.7)

    def test_signal_cancels_and_stops(self):
        self.run_case("cancel", 130)


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "--fake-stack":
        fake_stack(sys.argv[2], sys.argv[3])
    else:
        # Must be set before rclpy is imported. It cannot reach the live robot.
        os.environ["ROS_DOMAIN_ID"] = "187"
        os.environ["ROS_LOCALHOST_ONLY"] = "1"
        os.environ["FASTDDS_BUILTIN_TRANSPORTS"] = "UDPv4"
        unittest.main(verbosity=2)
