#!/usr/bin/env python3
"""把机器人当前位姿保存为 ``navigate_saved_point.py`` 可用的点位记录。

记录内容与 ``maps/localization_records/global_pose_*.json`` 完全一致：
定位话题中的 ``map -> body`` 位姿、同一时刻的 ``map -> base_footprint`` TF、
三维地图 PCD 的路径与 sha256、二维占据地图 YAML 路径。导航脚本只读取
``navigation_base_pose``，其余字段用于核对记录时的地图和定位是否一致。

用法：导航/定位程序已在运行时，执行本脚本；机器人到达目标位置后按回车记录。
"""
from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import math
from pathlib import Path
import select
import sys
import time

WORKSPACE = Path(__file__).resolve().parents[1]
DEFAULT_OUTPUT_DIR = WORKSPACE / "maps/localization_records"
DEFAULT_CURRENT_FILE = WORKSPACE / "maps/current_global_pose.json"
DEFAULT_PCD = WORKSPACE / "maps/pgo_session/map_consistent.pcd"
DEFAULT_MAP_YAML = WORKSPACE / "maps/nav2/pgm_v2/mid360_pgo_csf.yaml"


def yaw_from_quaternion(qx, qy, qz, qw):
    return math.atan2(2.0 * (qw * qz + qx * qy),
                      1.0 - 2.0 * (qy * qy + qz * qz))


def sha256_of(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


def compose(parent, child):
    """(translation, quaternion) of ``child`` in ``parent``."""
    px, py, pz, pqx, pqy, pqz, pqw = parent
    cx, cy, cz, cqx, cqy, cqz, cqw = child
    # rotate child translation by the parent quaternion
    rx = ((1 - 2 * (pqy * pqy + pqz * pqz)) * cx
          + 2 * (pqx * pqy - pqz * pqw) * cy
          + 2 * (pqx * pqz + pqy * pqw) * cz)
    ry = (2 * (pqx * pqy + pqz * pqw) * cx
          + (1 - 2 * (pqx * pqx + pqz * pqz)) * cy
          + 2 * (pqy * pqz - pqx * pqw) * cz)
    rz = (2 * (pqx * pqz - pqy * pqw) * cx
          + 2 * (pqy * pqz + pqx * pqw) * cy
          + (1 - 2 * (pqx * pqx + pqy * pqy)) * cz)
    # quaternion product parent * child
    qx = pqw * cqx + pqx * cqw + pqy * cqz - pqz * cqy
    qy = pqw * cqy - pqx * cqz + pqy * cqw + pqz * cqx
    qz = pqw * cqz + pqx * cqy - pqy * cqx + pqz * cqw
    qw = pqw * cqw - pqx * cqx - pqy * cqy - pqz * cqz
    return (px + rx, py + ry, pz + rz, qx, qy, qz, qw)


def pose_dict(values):
    x, y, z, qx, qy, qz, qw = values
    yaw = yaw_from_quaternion(qx, qy, qz, qw)
    return {
        "position_m": {"x": x, "y": y, "z": z},
        "orientation_xyzw": {"x": qx, "y": qy, "z": qz, "w": qw},
        "yaw_rad": yaw,
        "yaw_deg": math.degrees(yaw),
    }


def local_iso(stamp_sec: float, milliseconds: bool) -> str:
    moment = dt.datetime.fromtimestamp(stamp_sec).astimezone()
    return moment.isoformat(
        timespec="milliseconds" if milliseconds else "seconds")


def build_record(msg, base_values, base_stamp, args):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
    host_now = time.time()
    record = {
        "recorded_at": local_iso(host_now, milliseconds=False),
        "frame_id": msg.header.frame_id,
        "source_topic": args.pose_topic,
        "localized_frame": args.localized_frame,
        "pose_stamp_sec": stamp,
        "pose_stamp_local": local_iso(stamp, milliseconds=True),
        "pose_age_sec_at_recording": host_now - stamp,
        "localization_pose": pose_dict((p.x, p.y, p.z, q.x, q.y, q.z, q.w)),
        "covariance": [float(v) for v in msg.pose.covariance],
        "navigation_base_pose": {
            "frame_id": "map",
            "child_frame_id": "base_footprint",
            "timestamp_selection": "latest_available",
            "stamp_sec": base_stamp,
            **pose_dict(base_values),
        },
        "map_identity": {
            "path": str(args.pcd.resolve()),
            "sha256": args.pcd_sha256,
        },
        "occupancy_map_yaml": str(args.map_yaml.resolve()),
    }
    return record


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="记录机器人当前位姿为可导航点位 JSON")
    parser.add_argument("--pcd", type=Path, default=DEFAULT_PCD,
                        help=f"三维地图 PCD（默认 {DEFAULT_PCD}）")
    parser.add_argument("--map-yaml", type=Path, default=DEFAULT_MAP_YAML,
                        help=f"二维占据地图 YAML（默认 {DEFAULT_MAP_YAML}）")
    parser.add_argument("--pose-topic", default="/localization/pose_with_covariance")
    parser.add_argument("--localized-frame", default="body",
                        help="定位话题中位姿的子坐标系（默认 body）")
    parser.add_argument("--output-dir", type=Path, default=DEFAULT_OUTPUT_DIR)
    parser.add_argument("--current-file", type=Path,
                        default=DEFAULT_CURRENT_FILE,
                        help="同时覆盖的当前位姿文件（默认 maps/current_global_pose.json）")
    parser.add_argument("--no-update-current", action="store_true",
                        help="只写新的记录文件，不覆盖 current_global_pose.json")
    parser.add_argument("--now", action="store_true",
                        help="拿到第一个新鲜位姿后立即记录，不等待回车")
    parser.add_argument("--pose-timeout", type=float, default=600.0,
                        help="等待定位话题的秒数（默认 600）")
    args = parser.parse_args(argv)

    for path, label in ((args.pcd, "三维地图 PCD"),
                        (args.map_yaml, "二维地图 YAML")):
        if not path.expanduser().is_file():
            parser.error(f"{label}不存在：{path}")

    # Imported after argument checks so --help works without ROS.
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rclpy.time import Time
    import tf2_ros

    try:
        sys.stdin.reconfigure(line_buffering=True)
    except (AttributeError, ValueError):
        pass
    interactive = sys.stdin.isatty() and not args.now
    if not interactive and not args.now:
        parser.error("标准输入不是终端；请加 --now 立即记录，或在终端里交互运行")

    print(f"计算地图指纹：{args.pcd}", flush=True)
    args.pcd_sha256 = sha256_of(args.pcd.expanduser())

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("record_saved_point")
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer, node)

    latest = {"msg": None, "received_at": None}

    def on_pose(msg):
        latest["msg"] = msg
        latest["received_at"] = time.monotonic()

    node.create_subscription(PoseWithCovarianceStamped, args.pose_topic,
                             on_pose, qos_profile_sensor_data)

    def ros_now_sec():
        return node.get_clock().now().nanoseconds / 1e9

    def lookup_base():
        """``map -> base_footprint`` from TF, else composed from the pose."""
        try:
            tf = buffer.lookup_transform("map", "base_footprint", Time())
        except Exception:
            msg = latest["msg"]
            body_to_base = buffer.lookup_transform("body", "base_footprint", Time())
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            t, r = body_to_base.transform.translation, body_to_base.transform.rotation
            values = compose((p.x, p.y, p.z, q.x, q.y, q.z, q.w),
                             (t.x, t.y, t.z, r.x, r.y, r.z, r.w))
            return values, body_to_base.header.stamp.sec + \
                body_to_base.header.stamp.nanosec / 1e9
        t, r = tf.transform.translation, tf.transform.rotation
        stamp = tf.header.stamp.sec + tf.header.stamp.nanosec / 1e9
        return (t.x, t.y, t.z, r.x, r.y, r.z, r.w), stamp

    def fresh_pose():
        msg = latest["msg"]
        if msg is None:
            return None
        if msg.header.frame_id != "map":
            return None
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
        if not all(math.isfinite(v) for v in values):
            return None
        if abs(sum(v * v for v in values[3:]) - 1.0) > 0.2:
            return None
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if not -0.5 < ros_now_sec() - stamp < 1.0:
            return None
        return msg

    def capture():
        msg = fresh_pose()
        if msg is None:
            print("没有新鲜定位（/localization/pose_with_covariance），未记录",
                  flush=True)
            return False
        base_values = base_stamp = None
        for _ in range(20):
            try:
                base_values, base_stamp = lookup_base()
                break
            except Exception:
                rclpy.spin_once(node, timeout_sec=0.05)
        if base_values is None:
            print("无法获取 map -> base_footprint 变换；"
                  "请确认定位和 URDF 静态变换已启动", flush=True)
            return False
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if abs(base_stamp - stamp) > 2.0:
            print(f"提示：底盘 TF 时间戳与定位相差 {base_stamp - stamp:+.2f} s",
                  flush=True)
        record = build_record(msg, base_values, base_stamp, args)
        args.output_dir.mkdir(parents=True, exist_ok=True)
        name = dt.datetime.now().strftime("global_pose_%Y%m%d_%H%M%S")
        path = args.output_dir / f"{name}.json"
        while path.exists():
            time.sleep(0.01)
            name = dt.datetime.now().strftime("global_pose_%Y%m%d_%H%M%S_%f")
            path = args.output_dir / f"{name}.json"
        text = json.dumps(record, ensure_ascii=False, indent=2) + "\n"
        path.write_text(text)
        if not args.no_update_current:
            args.current_file.parent.mkdir(parents=True, exist_ok=True)
            args.current_file.write_text(text)
        base = record["navigation_base_pose"]
        print(f"已记录：{path}", flush=True)
        print("  导航目标 map -> base_footprint："
              f"x={base['position_m']['x']:.6f} m, "
              f"y={base['position_m']['y']:.6f} m, "
              f"yaw={base['yaw_deg']:.3f}°，"
              f"定位年龄 {record['pose_age_sec_at_recording']:.3f} s", flush=True)
        return True

    print(f"等待定位话题 {args.pose_topic}……", flush=True)
    deadline = time.monotonic() + args.pose_timeout
    while fresh_pose() is None and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if fresh_pose() is None:
        node.get_logger().error("等待新鲜定位超时；请先启动定位/导航程序")
        node.destroy_node()
        rclpy.shutdown()
        return 1

    print("定位已就绪。把机器人移动到目标位置后按回车记录；Ctrl+C 退出。",
          flush=True)
    if args.now:
        ok = capture()
        node.destroy_node()
        rclpy.shutdown()
        return 0 if ok else 1

    next_report = 0.0
    try:
        while True:
            rclpy.spin_once(node, timeout_sec=0.1)
            now = time.monotonic()
            msg = fresh_pose()
            if msg is not None and now >= next_report:
                next_report = now + 1.0
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                yaw = math.degrees(yaw_from_quaternion(q.x, q.y, q.z, q.w))
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
                print(f"当前位置 map: x={p.x:+.3f} y={p.y:+.3f} "
                      f"yaw={yaw:+.2f}°（定位年龄 {time.time() - stamp:.2f} s）"
                      "  回车记录", flush=True)
            ready, _, _ = select.select([sys.stdin], [], [], 0.1)
            if not ready:
                continue
            line = sys.stdin.readline()
            if line == "":
                break
            if line.strip().lower() == "q":
                break
            capture()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
