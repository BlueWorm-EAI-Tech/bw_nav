#!/usr/bin/env python3
"""Print live LiDAR clearance above the offline CSF ground map (ROS 2)."""

import argparse
import math
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformException, TransformListener


def load_ground(path):
    """Read the uncompressed binary PCD written by pcd_to_nav2_map --dump-dir."""
    header = {}
    with path.open('rb') as stream:
        for line in stream:
            parts = line.decode('ascii').split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0].upper()] = parts[1:]
            if parts[0].upper() == 'DATA':
                break
        if header.get('DATA') != ['binary']:
            raise ValueError('expected DATA binary from pcd_to_nav2_map --dump-dir')

        fields = header['FIELDS']
        sizes = [int(size) for size in header['SIZE']]
        counts = [int(count) for count in header.get('COUNT', ['1'] * len(fields))]
        types = header['TYPE']
        if not (len(fields) == len(sizes) == len(counts) == len(types)):
            raise ValueError('inconsistent PCD field metadata')
        if any(size <= 0 for size in sizes) or any(count <= 0 for count in counts):
            raise ValueError('invalid PCD field size or count')

        offsets = np.cumsum([0] + [size * count for size, count in zip(sizes, counts)])
        xyz_fields = [fields.index(axis) for axis in ('x', 'y', 'z')]
        if any(types[i] != 'F' or sizes[i] not in (4, 8) or counts[i] != 1
               for i in xyz_fields):
            raise ValueError('expected scalar floating-point x, y and z fields')
        dtype = np.dtype({
            'names': ['x', 'y', 'z'],
            'formats': [f'<f{sizes[i]}' for i in xyz_fields],
            'offsets': [int(offsets[i]) for i in xyz_fields],
            'itemsize': int(offsets[-1]),
        })
        count = int(header['POINTS'][0])
        if count < 1:
            raise ValueError('PCD contains no ground points')
        points = np.fromfile(stream, dtype=dtype, count=count)
        if len(points) != count:
            raise ValueError('truncated PCD point data')

    xyz = np.column_stack([points[axis] for axis in ('x', 'y', 'z')])
    xyz = xyz[np.isfinite(xyz).all(axis=1)]
    if len(xyz) < 3:
        raise ValueError('PCD contains fewer than three finite ground points')
    return xyz


class GroundMap:
    def __init__(self, xyz):
        self.z = xyz[:, 2]
        self.tree = cKDTree(xyz[:, :2])

    def ground_at(self, x, y, radius):
        # Match nav's CSF ground reference: up to five nearest points in XY,
        # using the upper median of their z values. Reject sparse queries.
        _, indices = self.tree.query((x, y), k=5, distance_upper_bound=radius)
        indices = indices[indices < len(self.z)]
        n = len(indices)
        if n < 3:
            return None, n
        middle = n // 2
        return float(np.partition(self.z[indices], middle)[middle]), n


class HeightMonitor(Node):
    def __init__(self, args, ground):
        super().__init__('csf_lidar_height')
        self.args = args
        self.ground = ground
        self.tf_buffer = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(1.0 / args.hz, self.report)
        self.get_logger().info(
            f'Loaded {ground.tree.n} CSF points from {args.ground_pcd}; '
            f'TF {args.map_frame} <- {args.lidar_frame}, {args.hz:g} Hz')

    def report(self):
        args = self.args
        try:
            tf = self.tf_buffer.lookup_transform(args.map_frame, args.lidar_frame, Time())
        except TransformException as error:
            self.get_logger().warning(f'No height: {error}', throttle_duration_sec=2.0)
            return

        stamp = Time.from_msg(tf.header.stamp)
        age = (self.get_clock().now() - stamp).nanoseconds / 1e9
        # A zero stamp is valid for a static-only TF chain.
        if stamp.nanoseconds and age > args.max_tf_age:
            self.get_logger().warning(
                f'No height: TF is stale ({age:.2f} s old)', throttle_duration_sec=2.0)
            return

        pos = tf.transform.translation
        if not all(map(math.isfinite, (pos.x, pos.y, pos.z))):
            self.get_logger().warning('No height: non-finite TF position', throttle_duration_sec=2.0)
            return
        ground_z, count = self.ground.ground_at(pos.x, pos.y, args.radius)
        if ground_z is None:
            self.get_logger().warning(
                f'No height: only {count} CSF ground points within {args.radius:g} m '
                f'of ({pos.x:.2f}, {pos.y:.2f}) in {args.map_frame}',
                throttle_duration_sec=2.0)
            return

        print(f'height={pos.z - ground_z:+.3f} m  lidar_z={pos.z:+.3f} m  '
              f'ground_z={ground_z:+.3f} m  neighbors={count}  '
              f'tf_stamp={tf.header.stamp.sec}.{tf.header.stamp.nanosec:09d}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ground-pcd', required=True, type=Path,
                        help='ground.pcd exported from the PCD used by localization')
    parser.add_argument('--map-frame', default='map')
    parser.add_argument('--lidar-frame', default='livox_frame')
    parser.add_argument('--hz', type=float, default=5.0, help='output rate (default: 5 Hz)')
    parser.add_argument('--radius', type=float, default=0.75,
                        help='max XY distance to ground samples in metres (default: 0.75)')
    parser.add_argument('--max-tf-age', type=float, default=1.0,
                        help='max age of dynamic TF in seconds (default: 1.0)')
    args = parser.parse_args(remove_ros_args()[1:])
    for name in ('hz', 'radius', 'max_tf_age'):
        value = getattr(args, name)
        if not math.isfinite(value) or value <= 0:
            parser.error(f'--{name.replace("_", "-")} must be finite and positive')
    try:
        ground = GroundMap(load_ground(args.ground_pcd))
    except (OSError, ValueError, KeyError, IndexError) as error:
        parser.error(f'{args.ground_pcd}: {error}')

    rclpy.init()
    node = HeightMonitor(args, ground)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
