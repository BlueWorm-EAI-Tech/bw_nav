#!/usr/bin/env python3
"""Bounded visualization copies only. Never publish to navigation inputs."""
from functools import partial
import hashlib
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.executors import ExternalShutdownException
from sensor_msgs.msg import PointCloud2, PointField
from nav_msgs.msg import OccupancyGrid

# period, voxel size (m), hard point budget. Grids are complete snapshots.
CHANNELS = {
    '/cloud_self_filtered': (1/3, .09, 2400),
    '/esdf_work/viz/occupied_voxels': (1., .14, 1400),
    '/esdf_work/viz/esdf': (1., .15, 2000),
    '/Laser_map': (3., .20, 4500),
    '/local_costmap/costmap': (.5, 0, 0),
    '/global_costmap/costmap': (1., 0, 0),
}


def sample(msg, leaf, limit):
    # PointCloud2 may contain padded rows and non-contiguous coordinate fields.
    fields = {f.name: f for f in msg.fields}
    names = ['x','y','z'] + [k for k in ('distance_m','intensity') if k in fields]
    dest = PointCloud2(header=msg.header, height=1, is_dense=True,
                       point_step=4*len(names), is_bigendian=False)
    dest.fields = [PointField(name=k, offset=4*i, datatype=PointField.FLOAT32, count=1)
                   for i,k in enumerate(names)]
    if not msg.width or not msg.height:
        return dest
    endian = '>' if msg.is_bigendian else '<'
    formats = {1:'i1',2:'u1',3:'i2',4:'u2',5:'i4',6:'u4',7:'f4',8:'f8'}
    dtype = np.dtype(dict(names=names, offsets=[fields[k].offset for k in names],
                          formats=[endian+formats[fields[k].datatype] for k in names],
                          itemsize=msg.point_step))
    raw = np.ndarray((msg.height,msg.width),dtype=dtype,buffer=msg.data,
                     strides=(msg.row_step,msg.point_step))
    step = max(1, (raw.size + limit*6-1)//(limit*6))
    rows = raw[0,::step] if msg.height==1 else raw.ravel()[::step]
    points = np.column_stack([rows[k] for k in names]).astype('<f4',copy=False)
    points = points[np.isfinite(points[:,:3]).all(axis=1)]
    if len(points):
        keys = np.floor(points[:,:3]/leaf).astype(np.int64)
        _, indices = np.unique(keys,axis=0,return_index=True)
        if len(indices)>limit:
            indices = indices[np.linspace(0,len(indices)-1,limit,dtype=int)]
        points = points[indices]
    dest.width = len(points)
    dest.row_step = dest.point_step*dest.width
    dest.data.frombytes(points.tobytes())
    return dest


class Preview(Node):
    def __init__(self):
        super().__init__('foxglove_preview')
        self.latest = {}
        self.digests = {}
        self.outputs = {}
        self.inputs = {}
        for name, (period, leaf, _) in CHANNELS.items():
            typ = PointCloud2 if leaf else OccupancyGrid
            qos = QoSProfile(depth=1)
            if not leaf or name == '/Laser_map':
                qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
            self.outputs[name] = self.create_publisher(typ,'/nav/preview'+name,qos)
            self.create_timer(period,partial(self.emit,name))
        self.create_timer(.4,self.demand)

    def store(self, name, msg):
        self.latest[name] = msg

    def demand(self):
        for name,pub in self.outputs.items():
            if not pub.get_subscription_count():
                if name in self.inputs:
                    self.destroy_subscription(self.inputs.pop(name))
                    self.latest.pop(name,None)
                    self.digests.pop(name,None)
                continue
            if name not in self.inputs:
                typ = PointCloud2 if CHANNELS[name][1] else OccupancyGrid
                qos = QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)
                self.inputs[name] = self.create_subscription(typ,name,
                    partial(self.store,name),qos)

    def emit(self,name):
        msg = self.latest.pop(name,None)
        if msg is None or not self.outputs[name].get_subscription_count():
            return
        _,leaf,limit = CHANNELS[name]
        if leaf:
            try:
                msg = sample(msg,leaf,limit)
            except (ValueError,KeyError,TypeError,BufferError) as exc:
                self.get_logger().warning(f'{name} preview skipped: {exc}',throttle_duration_sec=10.)
                return
        if not leaf or name == '/Laser_map':
            key = (msg.header.frame_id, str(msg.fields if leaf else msg.info),
                   hashlib.blake2s(msg.data,digest_size=16).digest())
            if self.digests.get(name)==key:
                return
            self.digests[name] = key
        self.outputs[name].publish(msg)


def main():
    rclpy.init()
    node = Preview()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt,ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

if __name__=='__main__':main()
