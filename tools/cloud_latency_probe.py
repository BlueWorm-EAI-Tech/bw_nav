#!/usr/bin/env python3
"""Measure the latency of one LiDAR frame from driver publish to /obstacle_points_fov.

All three topics are received in this single process and timed with the same
monotonic clock, so no cross-process clock offset is involved:

  hop 1  /livox/lidar          -> /cloud_registered_body   (FAST-LIO)
  hop 2  /cloud_registered_body -> /obstacle_points_fov    (ground segmentation)

The streams are paired by header stamp:
  * FOV copies the body cloud stamp verbatim (restamp_fov_output_to_now=false),
    so body->fov matches exactly.
  * FAST-LIO stamps /cloud_registered_body with the scan END time
    (lidar_beg_time + scan period), while the Livox driver stamps
    /livox/lidar with the scan START time.  Frames are paired by
    livox_stamp + period ~= body_stamp; the observed stamp delta is printed
    so the pairing can be sanity-checked.

Do NOT use `ros2 topic delay` for this: the header stamps are on the LiDAR
clock, which is offset ~1.4 s from the host clock, so it reports that offset
rather than the transport/processing latency.

Usage (on the robot, while the navigation stack is running):
    source /opt/ros/humble/setup.bash
    source ~/nav/install/setup.bash
    python3 cloud_latency_probe.py --duration 30
"""

import argparse
import bisect
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

from livox_ros_driver2.msg import CustomMsg

TOPICS = {
    "livox": ("/livox/lidar", CustomMsg),
    "body": ("/cloud_registered_body", PointCloud2),
    "fov": ("/obstacle_points_fov", PointCloud2),
}
SCAN_PERIOD_TOL_NS = 30_000_000  # accept |livox_stamp + period - body_stamp| <= 30 ms


class Probe(Node):
    def __init__(self):
        super().__init__("cloud_latency_probe")
        self.data = {key: [] for key in TOPICS}
        for key, (topic, msg_type) in TOPICS.items():
            self.create_subscription(
                msg_type,
                topic,
                lambda msg, k=key: self._record(k, msg),
                qos_profile_sensor_data,
            )
        self.get_logger().info(
            "listening: " + ", ".join(topic for topic, _ in TOPICS.values())
        )

    def _record(self, key, msg):
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        points = getattr(msg, "point_num", None)
        if points is None:
            points = msg.width * msg.height
        self.data[key].append((stamp, time.monotonic_ns(), points))

    def clear(self):
        for key in self.data:
            self.data[key].clear()


def quantile(values, q):
    if not values:
        return float("nan")
    ordered = sorted(values)
    index = min(len(ordered) - 1, int(q * (len(ordered) - 1) + 0.5))
    return ordered[index]


def ms(ns):
    return ns / 1e6


def summarize(name, values_ns):
    if not values_ns:
        print(f"  {name}: 无样本")
        return
    vals = [ms(v) for v in values_ns]
    print(
        f"  {name}: n={len(vals)} "
        f"p50={quantile(vals, 0.50):7.2f} ms "
        f"p90={quantile(vals, 0.90):7.2f} ms "
        f"p99={quantile(vals, 0.99):7.2f} ms "
        f"max={max(vals):7.2f} ms"
    )


def closest(records, target_stamp):
    """Return (stamp_delta_ns, record) for the nearest stamp in a sorted list."""
    stamps = [rec[0] for rec in records]
    index = bisect.bisect_left(stamps, target_stamp)
    best = None
    for j in (index - 1, index):
        if 0 <= j < len(records):
            delta = abs(records[j][0] - target_stamp)
            if best is None or delta < best[0]:
                best = (delta, records[j])
    return best


def analyze(probe, duration_s):
    livox = sorted(probe.data["livox"])
    body = sorted(probe.data["body"])
    fov = sorted(probe.data["fov"])

    print("\n=== 采样 ===")
    for key, recs in (("livox", livox), ("body", body), ("fov", fov)):
        print(
            f"  {TOPICS[key][0]:26s} {len(recs):5d} 帧  "
            f"≈{len(recs) / max(duration_s, 1e-9):5.2f} Hz"
        )
    if not livox or not body or not fov:
        print("  数据不足，确认导航栈在运行且上述话题存在。")
        return

    diffs = [
        b[0] - a[0]
        for a, b in zip(livox, livox[1:])
        if 50_000_000 <= b[0] - a[0] <= 200_000_000
    ]
    period_ns = statistics.median(diffs) if diffs else 100_000_000

    # body -> fov: stamps must be identical.
    body_by_stamp = {rec[0]: rec for rec in body}
    hop2 = []
    for stamp, recv, _points in fov:
        rec = body_by_stamp.get(stamp)
        if rec is not None:
            hop2.append(recv - rec[1])

    # livox -> body: pair via body_stamp ~= livox_stamp + scan period.
    hop1 = []
    total = []
    stamp_deltas = []
    unmatched = 0
    fov_by_stamp = {rec[0]: rec for rec in fov}
    for stamp, recv, _points in body:
        best = closest(livox, stamp - int(period_ns))
        if best is None or best[0] > SCAN_PERIOD_TOL_NS:
            unmatched += 1
            continue
        _delta, livox_rec = best
        hop1.append(recv - livox_rec[1])
        stamp_deltas.append(stamp - livox_rec[0])
        # End to end for the same physical frame: livox -> body -> fov.
        fov_rec = fov_by_stamp.get(stamp)
        if fov_rec is not None:
            total.append(fov_rec[1] - livox_rec[1])

    print("\n=== 配对校验 ===")
    if stamp_deltas:
        print(
            f"  body_stamp - livox_stamp: "
            f"中位 {ms(statistics.median(stamp_deltas)):.2f} ms "
            f"（应≈扫描周期 {ms(period_ns):.2f} ms）; "
            f"窗口内未匹配 body 帧 {unmatched}"
        )
    print(f"  body -> fov stamp 完全一致: {len(hop2)}/{len(fov)}")

    print("\n=== 延迟（本机接收时刻差，含 DDS 投递，约亚毫秒级）===")
    summarize("hop1  livox 发布 -> FAST-LIO 发布", hop1)
    summarize("hop2  FAST-LIO 发布 -> FOV 发布  ", hop2)
    summarize("全程  livox 发布 -> FOV 发布     ", total)

    if total:
        worst = max(total)
        print(f"\n  最慢一帧 {ms(worst):.2f} ms")

    print(
        "\n注：hop1 包含 FAST-LIO 等待整帧点云结束(约 100 ms)之后才开始的"
        "处理与调度；hop2 为地面分割一个回调的端到端耗时。"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--duration", type=float, default=30.0,
                        help="采集秒数（默认 30）")
    parser.add_argument("--warmup", type=float, default=2.0,
                        help="预热秒数，避免 DDS 发现阶段的长尾（默认 2）")
    args = parser.parse_args()

    rclpy.init()
    probe = Probe()

    deadline = time.monotonic() + args.warmup
    while time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(probe, timeout_sec=0.1)
    probe.clear()

    started = time.monotonic()
    deadline = started + args.duration
    while time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(probe, timeout_sec=0.1)
    elapsed = time.monotonic() - started

    analyze(probe, elapsed)
    probe.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
