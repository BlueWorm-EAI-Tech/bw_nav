#!/usr/bin/env python3
"""Observe cloud stages and the next local/global costmap publication.

The cloud stages are paired by LiDAR header stamp. Costmaps do not carry the
source cloud's identity, so their numbers are *time to next observed publish*,
NOT proven per-cloud processing time or proof that a cloud entered that map.
Run next to the navigation stack with the same ROS_DOMAIN_ID and RMW settings.
"""

import argparse
import bisect
import csv
import json
from datetime import datetime
from pathlib import Path
import statistics
import time
from typing import NamedTuple


class Event(NamedTuple):
    stamp_ns: int
    recv_ns: int
    points: int = 0


FIELDS = (
    'body_stamp_ns', 'body_points', 'livox_stamp_ns', 'livox_points',
    'fov_points', 'livox_to_body_ms', 'body_to_fov_ms',
    'livox_to_fov_ms', 'fov_to_local_publish_ms',
    'fov_to_global_publish_ms', 'livox_to_local_publish_ms',
    'livox_to_global_publish_ms',
)


def _ms(delta_ns):
    return delta_ns / 1_000_000 if delta_ns is not None else None


def _nearest_stamp(records, stamps, stamp):
    index = bisect.bisect_left(stamps, stamp)
    candidates = (i for i in (index - 1, index) if 0 <= i < len(records))
    return min(candidates, key=lambda i: abs(stamps[i] - stamp), default=None)


def analyze_events(events, max_wait_ns=1_000_000_000,
                   scan_period_ns=None, scan_tolerance_ns=30_000_000):
    """Match cloud stamps, then observe the next publication of each costmap.

    Each row represents one body cloud; one map publication may follow several
    rows. Callback receipt ordering is required to avoid negative latencies.
    """
    names = ('livox', 'body', 'fov', 'local', 'global')
    valid = {name: sorted((e for e in events.get(name, ()) if e.stamp_ns > 0),
                          key=lambda e: e.stamp_ns if name in ('livox', 'body', 'fov')
                          else e.recv_ns) for name in names}
    invalid = {name: len(events.get(name, ())) - len(valid[name]) for name in names}
    livox = valid['livox']
    stamps = [e.stamp_ns for e in livox]
    periods = [b - a for a, b in zip(stamps, stamps[1:])
               if 50_000_000 <= b - a <= 200_000_000]
    period = int(statistics.median(periods)) if periods else (
        scan_period_ns if scan_period_ns is not None else 100_000_000)
    fov_by_stamp = {e.stamp_ns: e for e in valid['fov']}
    map_receipts = {name: [e.recv_ns for e in valid[name]]
                    for name in ('local', 'global')}
    out_of_order = {'livox_to_body': 0, 'body_to_fov': 0}
    matched = {'local': 0, 'global': 0}
    rows = []
    used_livox_stamps = set()
    matched_fov_stamps = set()
    for body in valid['body']:
        row = {key: None for key in FIELDS}
        row.update(body_stamp_ns=body.stamp_ns, body_points=body.points)
        index = _nearest_stamp(livox, stamps, body.stamp_ns - period)
        driver = None
        if index is not None:
            candidate = livox[index]
            if (abs(candidate.stamp_ns + period - body.stamp_ns)
                    <= scan_tolerance_ns and candidate.stamp_ns not in used_livox_stamps):
                used_livox_stamps.add(candidate.stamp_ns)
                row['livox_stamp_ns'] = candidate.stamp_ns
                row['livox_points'] = candidate.points
                if candidate.recv_ns <= body.recv_ns:
                    driver = candidate
                    row['livox_to_body_ms'] = _ms(body.recv_ns - driver.recv_ns)
                else:
                    out_of_order['livox_to_body'] += 1

        fov = fov_by_stamp.get(body.stamp_ns)
        if fov is not None:
            matched_fov_stamps.add(body.stamp_ns)
            row['fov_points'] = fov.points
            if fov.recv_ns >= body.recv_ns:
                row['body_to_fov_ms'] = _ms(fov.recv_ns - body.recv_ns)
                if driver is not None:
                    row['livox_to_fov_ms'] = _ms(fov.recv_ns - driver.recv_ns)
                for name in ('local', 'global'):
                    receipts = map_receipts[name]
                    next_index = bisect.bisect_right(receipts, fov.recv_ns)
                    if (next_index < len(receipts)
                            and receipts[next_index] - fov.recv_ns <= max_wait_ns):
                        row[f'fov_to_{name}_publish_ms'] = _ms(
                            receipts[next_index] - fov.recv_ns)
                        if driver is not None:
                            row[f'livox_to_{name}_publish_ms'] = _ms(
                                receipts[next_index] - driver.recv_ns)
                        matched[name] += 1
            else:
                out_of_order['body_to_fov'] += 1
        rows.append(row)

    summary = {
        'counts': {name: len(events.get(name, ())) for name in names},
        'invalid_stamp': invalid,
        'out_of_order': out_of_order,
        'unmatched_fov': len(valid['fov']) - len(matched_fov_stamps),
        'unmatched_body': len(valid['body']) - len(matched_fov_stamps),
        'matched_local': matched['local'],
        'matched_global': matched['global'],
        'local_messages': len(valid['local']),
        'global_messages': len(valid['global']),
        'scan_period_ms': _ms(period),
        'scan_period_estimated': bool(periods),
    }
    return rows, summary


def _print_summary(rows, summary, duration):
    print('Messages (after warmup):')
    for name, count in summary['counts'].items():
        print(f'  {name:8s} {count:5d}   ~{count / duration:5.2f} Hz')
    source = 'observed' if summary['scan_period_estimated'] else 'fallback'
    print(f"Livox scan period: {summary['scan_period_ms']:.1f} ms ({source})")
    print('Per-frame body->FOV matches:', len(rows) - summary['unmatched_body'],
          '/', len(rows), '; FOV without body:', summary['unmatched_fov'])
    print('Out-of-order callbacks:', summary['out_of_order'],
          '; zero-stamp messages:', summary['invalid_stamp'])
    for key, label in (
        ('livox_to_body_ms', 'Livox -> FAST-LIO'),
        ('body_to_fov_ms', 'FAST-LIO -> FOV'),
        ('livox_to_fov_ms', 'Livox -> FOV'),
        ('fov_to_local_publish_ms', 'FOV -> next local costmap publish'),
        ('fov_to_global_publish_ms', 'FOV -> next global costmap publish'),
        ('livox_to_local_publish_ms', 'Livox -> next local costmap publish'),
        ('livox_to_global_publish_ms', 'Livox -> next global costmap publish'),
    ):
        values = sorted(row[key] for row in rows if row[key] is not None)
        if not values:
            print(f'  {label}: no matched samples')
            continue
        def quantile(q):
            return values[round((len(values) - 1) * q)]
        print(f'  {label}: n={len(values)} p50={quantile(.50):.1f} '
              f'p90={quantile(.90):.1f} p99={quantile(.99):.1f} '
              f'max={values[-1]:.1f} ms')
    print('Note: costmap rows are receipt-time intervals to the next published map, '
          'not proof that this cloud was incorporated or the costmap callback duration.')


def _parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=60.0)
    parser.add_argument('--warmup', type=float, default=3.0)
    parser.add_argument('--max-wait', type=float, default=2.0,
                        help='maximum seconds to look ahead for a map publication')
    parser.add_argument('--output-dir', type=Path,
                        help='new directory; default monitor_logs/costmap_latency_TIMESTAMP')
    parser.add_argument('--livox-topic', default='/livox/lidar')
    parser.add_argument('--body-topic', default='/cloud_registered_body')
    parser.add_argument('--fov-topic', default='/obstacle_points_fov')
    parser.add_argument('--local-topic', default='/local_costmap/costmap')
    parser.add_argument('--global-topic', default='/global_costmap/costmap')
    args = parser.parse_args(argv)
    if args.duration <= 0 or args.warmup < 0 or args.max_wait <= 0:
        parser.error('duration/max-wait must be positive and warmup non-negative')
    if args.output_dir is None:
        args.output_dir = Path('monitor_logs') / (
            'costmap_latency_' + datetime.now().strftime('%Y%m%d_%H%M%S'))
    return args


def main(argv=None):
    args = _parse_args(argv)
    try:
        import rclpy
        from livox_ros_driver2.msg import CustomMsg
        from nav_msgs.msg import OccupancyGrid
        from rclpy.node import Node
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                              qos_profile_sensor_data)
        from sensor_msgs.msg import PointCloud2
    except ImportError as error:
        raise SystemExit('Source the navigation workspace and ROS Humble first: '
                         + str(error)) from error

    class Monitor(Node):
        def __init__(self):
            super().__init__('costmap_latency_probe')
            self.events = {name: [] for name in ('livox', 'body', 'fov', 'local', 'global')}
            costmap_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.VOLATILE)
            for name, topic, msg_type, qos in (
                ('livox', args.livox_topic, CustomMsg, qos_profile_sensor_data),
                ('body', args.body_topic, PointCloud2, qos_profile_sensor_data),
                ('fov', args.fov_topic, PointCloud2, qos_profile_sensor_data),
                ('local', args.local_topic, OccupancyGrid, costmap_qos),
                ('global', args.global_topic, OccupancyGrid, costmap_qos),
            ):
                self.create_subscription(
                    msg_type, topic, lambda msg, key=name: self.record(key, msg), qos)

        def record(self, name, message):
            stamp = message.header.stamp
            point_count = getattr(message, 'point_num', None)
            if point_count is None and hasattr(message, 'width'):
                point_count = message.width * message.height
            self.events[name].append(Event(
                stamp.sec * 1_000_000_000 + stamp.nanosec,
                time.monotonic_ns(), point_count or 0))

        def clear(self):
            for data in self.events.values():
                data.clear()

    rclpy.init()
    node = Monitor()
    try:
        started = time.monotonic()
        print('Observing clouds and local/global OccupancyGrid; Ctrl-C saves partial data.')
        try:
            until = started + args.warmup
            while time.monotonic() < until and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
            node.clear()
            started = time.monotonic()
            until = started + args.duration
            while time.monotonic() < until and rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.1)
        except KeyboardInterrupt:
            pass
        elapsed = max(time.monotonic() - started, 1e-9)
        rows, summary = analyze_events(
            node.events, max_wait_ns=int(args.max_wait * 1_000_000_000))
    finally:
        node.destroy_node()
        rclpy.shutdown()

    args.output_dir.mkdir(parents=True, exist_ok=False)
    with (args.output_dir / 'cloud_to_costmap.csv').open('w', newline='') as handle:
        writer = csv.DictWriter(handle, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(rows)
    (args.output_dir / 'summary.json').write_text(json.dumps(
        {'topics': {'livox': args.livox_topic, 'body': args.body_topic,
                    'fov': args.fov_topic, 'local': args.local_topic,
                    'global': args.global_topic},
         'duration_s': elapsed, 'metrics': summary,
         'costmap_metric': 'receipt time to next publish; incorporation unverified'},
        indent=2) + '\n')
    _print_summary(rows, summary, elapsed)
    print('Saved to:', args.output_dir.resolve())


if __name__ == '__main__':
    main()
