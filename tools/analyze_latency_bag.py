#!/usr/bin/env python3
"""Offline latency analysis for a rosbag2 recording of the LiDAR -> FOV chain.

Records of /livox/lidar, /cloud_registered_body and /obstacle_points_fov taken
in one `ros2 bag record` process carry comparable receive timestamps (bag
time, same host clock).  The header stamp of every message is parsed directly
from the CDR payload, so the large point clouds are never deserialized.

Usage:
    python3 analyze_latency_bag.py /tmp/latency_bag
"""

import argparse
import bisect
import statistics
import struct

import rosbag2_py

KEYS = {
    "/livox/lidar": "livox",
    "/cloud_registered_body": "body",
    "/obstacle_points_fov": "fov",
}
SCAN_PERIOD_TOL_NS = 30_000_000


def parse_header_stamp(payload):
    """Read the std_msgs/Header stamp, the first field of both message types.

    CDR stream body starts after the 4-byte encapsulation header; the stamp is
    int32 sec + uint32 nanosec at body offsets 0 and 4.
    """
    if len(payload) < 12:
        return None
    representation = payload[:2]
    if representation not in (b"\x00\x01", b"\x00\x00"):
        return None
    endian = "<" if representation == b"\x00\x01" else ">"
    sec, nanosec = struct.unpack_from(endian + "iI", payload, 4)
    return sec * 1_000_000_000 + nanosec


def read_bag(uri):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=uri, storage_id="sqlite3"),
        rosbag2_py.ConverterOptions("", ""),
    )
    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    data = {key: [] for key in KEYS.values()}
    first_payload = {}
    while reader.has_next():
        topic, payload, bag_time = reader.read_next()
        key = KEYS.get(topic)
        if key is None:
            continue
        stamp = parse_header_stamp(payload)
        if stamp is None:
            continue
        first_payload.setdefault(key, (payload, topic_types.get(topic, ""), stamp))
        data[key].append((stamp, bag_time))

    # One real deserialization per topic to prove the raw parse above.
    try:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message

        for key, (payload, type_name, stamp) in first_payload.items():
            msg = deserialize_message(payload, get_message(type_name))
            ref = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            state = "OK" if ref == stamp else f"MISMATCH raw={stamp} ref={ref}"
            print(f"  header 解析校验 {key:6s} ({type_name}): {state}")
    except Exception as error:  # pragma: no cover - diagnostics only
        print(f"  header 解析校验跳过: {error}")

    return data


def quantile(values, q):
    ordered = sorted(values)
    if not ordered:
        return float("nan")
    index = min(len(ordered) - 1, int(q * (len(ordered) - 1) + 0.5))
    return ordered[index]


def summarize(name, values_ns):
    if not values_ns:
        print(f"  {name}: 无样本")
        return
    vals = [v / 1e6 for v in values_ns]
    print(
        f"  {name}: n={len(vals)} "
        f"p50={quantile(vals, 0.50):7.2f} ms "
        f"p90={quantile(vals, 0.90):7.2f} ms "
        f"p99={quantile(vals, 0.99):7.2f} ms "
        f"max={max(vals):7.2f} ms"
    )


def closest(records, target):
    stamps = [rec[0] for rec in records]
    index = bisect.bisect_left(stamps, target)
    best = None
    for j in (index - 1, index):
        if 0 <= j < len(records):
            delta = abs(records[j][0] - target)
            if best is None or delta < best[0]:
                best = (delta, records[j])
    return best


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("bag", help="rosbag2 directory")
    args = parser.parse_args()

    print("=== 读取 bag ===")
    data = read_bag(args.bag)

    livox = sorted(data["livox"])
    body = sorted(data["body"])
    fov = sorted(data["fov"])

    print("\n=== 采样 ===")
    for key, recs in (("livox", livox), ("body", body), ("fov", fov)):
        if not recs:
            print(f"  {key}: 无消息")
            continue
        span = (recs[-1][1] - recs[0][1]) / 1e9
        gaps = [(b[1] - a[1]) / 1e6 for a, b in zip(recs, recs[1:])]
        big = [g for g in gaps if g > 80.0]
        print(
            f"  {key:6s} n={len(recs):4d} 跨度={span:6.2f}s "
            f"≈{len(recs)/max(span, 1e-9):5.2f} Hz  "
            f"间隔中位={statistics.median(gaps) if gaps else float('nan'):6.2f} ms "
            f">80ms 间隔={len(big)} 个 最大={max(gaps) if gaps else float('nan'):7.2f} ms"
        )

    if not (livox and body and fov):
        print("消息不足，无法配对。")
        return

    diffs = [
        b[0] - a[0]
        for a, b in zip(livox, livox[1:])
        if 50_000_000 <= b[0] - a[0] <= 200_000_000
    ]
    period = statistics.median(diffs) if diffs else 100_000_000

    body_by_stamp = {rec[0]: rec for rec in body}
    fov_by_stamp = {rec[0]: rec for rec in fov}

    hop2 = [fov_by_stamp[s][1] - rec[1]
            for s, rec in body_by_stamp.items() if s in fov_by_stamp]

    hop1 = []
    total = []
    stamp_deltas = []
    unmatched = 0
    for stamp, body_time in body:
        best = closest(livox, stamp - int(period))
        if best is None or best[0] > SCAN_PERIOD_TOL_NS:
            unmatched += 1
            continue
        _delta, livox_rec = best
        hop1.append(body_time - livox_rec[1])
        stamp_deltas.append(stamp - livox_rec[0])
        fov_rec = fov_by_stamp.get(stamp)
        if fov_rec is not None:
            total.append(fov_rec[1] - livox_rec[1])

    print("\n=== 配对校验 ===")
    if stamp_deltas:
        print(
            f"  body_stamp - livox_stamp: 中位 "
            f"{statistics.median(stamp_deltas)/1e6:.2f} ms "
            f"(扫描周期中位 {period/1e6:.2f} ms); 窗口外 body 帧 {unmatched}"
        )
    print(f"  body -> fov stamp 完全一致: {len(hop2)}/{len(body)}")

    print("\n=== 延迟（bag 接收时刻差）===")
    summarize("hop1  livox 发布 -> FAST-LIO 发布", hop1)
    summarize("hop2  FAST-LIO 发布 -> FOV 发布  ", hop2)
    summarize("全程  livox 发布 -> FOV 发布     ", total)


if __name__ == "__main__":
    main()
