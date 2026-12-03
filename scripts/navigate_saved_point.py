#!/usr/bin/env python3
"""Own one headless MID360 navigation session and exit when its goal finishes."""
from __future__ import annotations

import argparse
import datetime as dt
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time

WORKSPACE = Path(__file__).resolve().parents[1]
DEFAULT_RECORD = WORKSPACE / "maps/localization_records/global_pose_20261105_214008.json"
LIFECYCLE_NODES = (
    "map_server", "planner_server", "controller_server", "bt_navigator",
    "behavior_server", "velocity_smoother", "collision_monitor",
)


def load_target(path: Path):
    record = json.loads(path.read_text())
    base = record["navigation_base_pose"]
    if base["frame_id"] != "map" or base["child_frame_id"] != "base_footprint":
        raise ValueError("保存的目标必须是 map 坐标系中的 base_footprint 位姿")
    p, q = base["position_m"], base["orientation_xyzw"]
    values = [float(p[k]) for k in ("x", "y")] + [float(q[k]) for k in "xyzw"]
    if not all(math.isfinite(v) for v in values):
        raise ValueError("保存的坐标或四元数包含无效数值")
    norm = math.sqrt(sum(v * v for v in values[2:]))
    if norm < 1e-9:
        raise ValueError("保存的四元数长度为零")
    qx, qy, qz, qw = [v / norm for v in values[2:]]
    yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
    target = {"frame_id": "map", "x": values[0], "y": values[1],
              "z": 0.0, "yaw_rad": yaw}
    map_path = Path(record["map_identity"]["path"])
    if hashlib.sha256(map_path.read_bytes()).hexdigest() != record["map_identity"]["sha256"]:
        raise ValueError("当前三维地图与记录点位时的地图不同，请重新记录目标")
    if not Path(record["occupancy_map_yaml"]).is_file():
        raise ValueError("记录中的二维地图 YAML 不存在")
    return record, target


def launch_command(record):
    return ["ros2", "launch", "bw_fastlio_nav2", "mid360_nav2_localization.launch.py",
            "enable_motion:=true", "protocol_version:=v3", "robot_version:=2.0",
            "mantis_protocol_version:=v3", "port_name:=/dev/bw_chassis",
            "baud_rate:=4000000", "serial_frequency:=1000", "rviz:=false",
            "pcd_map:=" + record["map_identity"]["path"],
            "map_yaml:=" + record["occupancy_map_yaml"]]


def existing_navigation_pids():
    found = []
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        try:
            argv = (proc / "cmdline").read_bytes().split(b"\0")
        except (OSError, PermissionError):
            continue
        if b"mid360_nav2_localization.launch.py" in argv and b"launch" in argv:
            found.append(int(proc.name))
    return found


def run_mission(command, target, startup_timeout, navigation_timeout, log_dir):
    # Imported only for a real run, so --dry-run never starts ROS or hardware.
    import rclpy
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from lifecycle_msgs.msg import Transition
    from lifecycle_msgs.srv import ChangeState, GetState
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    os.environ.setdefault("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4")
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("navigate_saved_point")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    action = ActionClient(node, NavigateToPose, "/navigate_to_pose")
    clients = {name: node.create_client(GetState, f"/{name}/get_state")
               for name in LIFECYCLE_NODES}
    activate_client = node.create_client(ChangeState, "/collision_monitor/change_state")
    states, pending = {}, {}
    stopped = False
    goal_handle = None
    send_future = None
    result_future = None
    process = None
    last_pose_at = None
    last_pose_stamp = None
    last_feedback_at = 0.0
    old_handlers = {}
    stop_publishers = {}

    def request_stop(_signum, _frame):
        nonlocal stopped
        stopped = True

    for sig in (signal.SIGINT, signal.SIGTERM):
        old_handlers[sig] = signal.signal(sig, request_stop)

    def on_pose(msg):
        nonlocal last_pose_at, last_pose_stamp
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        norm = sum(v * v for v in values[3:])
        if (msg.header.frame_id == "map" and all(math.isfinite(v) for v in values)
                and abs(norm - 1.0) < 0.2):
            last_pose_at = time.monotonic()
            last_pose_stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9

    subscription = node.create_subscription(
        PoseWithCovarianceStamped, "/localization/pose_with_covariance",
        on_pose, qos_profile_sensor_data)

    def spin():
        rclpy.spin_once(node, timeout_sec=0.05)

    def check_running():
        if stopped:
            raise InterruptedError("收到停止信号")
        if process.poll() is not None:
            raise RuntimeError(f"导航启动程序提前退出，退出码 {process.returncode}")

    def wait_future(future, timeout):
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            check_running()
            spin()
        if not future.done():
            raise TimeoutError("等待 Nav2 应答超时")
        return future.result()

    def feedback(msg):
        nonlocal last_feedback_at
        now = time.monotonic()
        if now - last_feedback_at >= 5.0:
            last_feedback_at = now
            node.get_logger().info(f"距离目标剩余 {msg.feedback.distance_remaining:.2f} m")

    log_dir.mkdir(parents=True, exist_ok=True)
    (log_dir / "goal.json").write_text(json.dumps(target, indent=2) + "\n")
    log_file = (log_dir / "navigation.log").open("w")
    outcome = {"success": False, "target": target}
    exit_code = 1
    try:
        process = subprocess.Popen(command, cwd=WORKSPACE, stdout=log_file,
                                   stderr=subprocess.STDOUT, start_new_session=True)
        print(f"导航日志：{log_dir / 'navigation.log'}", flush=True)
        node.get_logger().info("等待全局定位、TF、Nav2 和防碰撞节点就绪……")
        deadline = time.monotonic() + startup_timeout
        ready_since = None
        next_poll = next_report = next_activate = 0.0
        activation = None
        activation_started = 0.0
        while time.monotonic() < deadline:
            check_running()
            spin()
            now = time.monotonic()
            if now >= next_poll:
                next_poll = now + 0.5
                for name, client in clients.items():
                    if name in pending:
                        future, issued = pending[name]
                        if future.done():
                            response = future.result()
                            if response is not None:
                                states[name] = (response.current_state.label, now)
                            del pending[name]
                        elif now - issued > 2.0:
                            client.remove_pending_request(future)
                            del pending[name]
                    if name not in pending and client.service_is_ready():
                        pending[name] = (client.call_async(GetState.Request()), now)
            # Recover a lost startup service reply by retrying the normal
            # inactive -> active transition. Collision checks remain enabled.
            monitor = states.get("collision_monitor", ("unknown", 0))[0]
            if activation is not None:
                if activation.done() or now - activation_started > 3.0:
                    if not activation.done():
                        activate_client.remove_pending_request(activation)
                    activation = None
            if (monitor == "inactive" and activation is None
                    and now >= next_activate and activate_client.service_is_ready()):
                req = ChangeState.Request()
                req.transition.id = Transition.TRANSITION_ACTIVATE
                activation = activate_client.call_async(req)
                activation_started = now
                next_activate = now + 5.0
                node.get_logger().info("重试正常激活防碰撞节点")
            active = all(states.get(name, ("", 0))[0] == "active"
                         and now - states[name][1] < 3.0 for name in clients)
            ros_now = node.get_clock().now().nanoseconds / 1e9
            pose_fresh = (last_pose_at is not None and now - last_pose_at < 2.0
                          and -0.5 < ros_now - last_pose_stamp < 2.0)
            tf_ready = False
            try:
                tf = buffer.lookup_transform("map", "base_footprint", Time())
                tf_stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
                tf_ready = -0.5 < ros_now - tf_stamp < 2.0
            except Exception:
                pass
            if active and pose_fresh and tf_ready and action.server_is_ready():
                ready_since = ready_since if ready_since is not None else now
                if now - ready_since >= 0.5:
                    break
            else:
                ready_since = None
            if now >= next_report:
                next_report = now + 10.0
                missing = [name + "=" + states.get(name, ("未发现", 0))[0]
                           for name in clients if states.get(name, ("", 0))[0] != "active"]
                node.get_logger().info("等待：" + ", ".join(
                    missing + ([] if pose_fresh else ["新鲜定位"]) +
                    ([] if tf_ready else ["新鲜 map→base_footprint TF"])))
        else:
            raise TimeoutError(f"导航就绪超时；最后状态：{states}")

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = target["x"]
        goal.pose.pose.position.y = target["y"]
        goal.pose.pose.orientation.z = math.sin(target["yaw_rad"] / 2)
        goal.pose.pose.orientation.w = math.cos(target["yaw_rad"] / 2)
        node.get_logger().info(f"前往保存点：x={target['x']:.6f}, y={target['y']:.6f}, "
                               f"yaw={math.degrees(target['yaw_rad']):.3f}°")
        send_future = action.send_goal_async(goal, feedback_callback=feedback)
        goal_handle = wait_future(send_future, 10.0)
        if not goal_handle.accepted:
            raise RuntimeError("Nav2 拒绝了导航目标")
        result_future = goal_handle.get_result_async()
        result = wait_future(result_future, navigation_timeout)
        outcome["nav2_status"] = result.status
        if result.status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f"导航未成功，Nav2 状态码 {result.status}")
        node.get_logger().info("已到达保存点，停车并关闭本次导航程序")
        outcome["success"] = True
        exit_code = 0
    except Exception as exc:
        outcome["error"] = str(exc)
        exit_code = 130 if isinstance(exc, InterruptedError) else 1
        node.get_logger().error(str(exc))
    finally:
        # A signal can arrive between goal acceptance and delivery of its reply.
        if goal_handle is None and send_future is not None:
            until = time.monotonic() + 1.0
            while not send_future.done() and time.monotonic() < until:
                spin()
            if send_future.done() and send_future.exception() is None:
                goal_handle = send_future.result()
        if goal_handle is not None and goal_handle.accepted and (
                result_future is None or not result_future.done()):
            cancel = goal_handle.cancel_goal_async()
            until = time.monotonic() + 2.0
            while not cancel.done() and time.monotonic() < until:
                spin()
        if process is not None:
            # Clear every relay input, then send zeros directly to each serial
            # node so an escape command cannot outlive this navigation session.
            # nav_cmd_relay consumes /cmd_vel; /cmd_vel_safe stays here for a
            # stack that still routes through collision_monitor.
            topics = {"/cmd_vel", "/cmd_vel_safe", "/escape_cmd_vel"}
            for name, namespace in node.get_node_names_and_namespaces():
                if name == "mantis_comm_node":
                    topics.add(namespace.rstrip("/") + "/Teleop/cmd_vel")
            for topic in topics:
                stop_publishers[topic] = node.create_publisher(Twist, topic, 10)
            until = time.monotonic() + 0.6
            while time.monotonic() < until:
                for pub in stop_publishers.values():
                    pub.publish(Twist())
                spin()
            for sig, grace in ((signal.SIGINT, 10), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
                try:
                    os.killpg(process.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    process.wait(timeout=grace)
                    # ROS launch normally reaps all its children on SIGINT.
                    os.killpg(process.pid, 0)
                except ProcessLookupError:
                    break
                except subprocess.TimeoutExpired:
                    continue
        log_file.close()
        (log_dir / "result.json").write_text(json.dumps(outcome, ensure_ascii=False, indent=2) + "\n")
        action.destroy()
        node.destroy_node()
        rclpy.shutdown()
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)
    return exit_code


def main(argv=None):
    parser = argparse.ArgumentParser(description="启动无 RViz 导航，前往保存点，到达后关闭本次程序")
    parser.add_argument("--pose-file", type=Path, default=DEFAULT_RECORD)
    parser.add_argument("--startup-timeout", type=float, default=600.0, help="启动等待秒数（默认 600）")
    parser.add_argument("--navigation-timeout", type=float, default=900.0, help="导航等待秒数（默认 900）")
    parser.add_argument("--dry-run", action="store_true", help="仅显示目标与启动命令，不启动导航")
    args = parser.parse_args(argv)
    if any(not math.isfinite(v) or v <= 0 for v in (args.startup_timeout, args.navigation_timeout)):
        parser.error("超时时间必须是大于零的有限数值")
    try:
        record, target = load_target(args.pose_file.expanduser().resolve())
        command = launch_command(record)
        if args.dry_run:
            print(json.dumps(target, ensure_ascii=False, indent=2))
            print(shlex.join(command))
            return 0
        with (WORKSPACE / "log/saved-point-navigation.lock").open("w") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            running = existing_navigation_pids()
            if running:
                raise RuntimeError(f"已有导航程序正在运行（PID {running}）；请先在原终端 Ctrl+C 停止后再运行此脚本")
            stamp = dt.datetime.now().strftime("%Y%m%d_%H%M%S_%f")
            return run_mission(command, target, args.startup_timeout, args.navigation_timeout,
                               WORKSPACE / "log/saved-point-navigation" / stamp)
    except (OSError, ValueError, KeyError, RuntimeError) as exc:
        print(f"错误：{exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
