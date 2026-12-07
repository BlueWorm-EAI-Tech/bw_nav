#!/usr/bin/env python3
"""Draw the effective collision polygons published by the running Nav2 nodes."""
import math

import rclpy
from geometry_msgs.msg import Point, PolygonStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from visualization_msgs.msg import Marker


# Draw the outlines just above the map textures. XY is copied verbatim.
SOURCES = (
    ('/local_costmap/published_footprint', 'local_costmap', (0.1, 1.0, 0.30), 0.025),
    ('/global_costmap/published_footprint', 'global_costmap', (0.27, 0.72, 1.0), 0.014),
    ('/radar_stop_zone', 'radar_stop_zone', (1.0, 0.53, 0.12), 0.035),
    ('/esdf_work/recovery_footprint', 'recovery_footprint', (1.0, 0.84, 0.22), 0.046),
)


def outline(msg, name, color, lift):
    marker = Marker()
    marker.header = msg.header
    marker.ns = name
    marker.type = Marker.LINE_STRIP
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0
    marker.frame_locked = name in ('recovery_footprint', 'radar_stop_zone')
    marker.scale.x = 0.018
    marker.color.r, marker.color.g, marker.color.b = color
    marker.color.a = 1.0
    pts = msg.polygon.points
    if not msg.header.frame_id or len(pts) < 3 or not all(
        math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z) for p in pts
    ):
        marker.action = Marker.DELETE
        return marker
    marker.points = [Point(x=float(p.x), y=float(p.y), z=float(p.z) + lift) for p in pts]
    marker.points.append(marker.points[0])
    return marker


class NavCollisionMarkers(Node):
    def __init__(self):
        super().__init__('nav_collision_markers')
        self.publishers_by_source = {}
        self.inputs = []
        for source, name, color, lift in SOURCES:
            publisher = self.create_publisher(
                Marker, '/nav/viz/collision/' + name,
                QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            self.publishers_by_source[name] = publisher
            # Recovery hull is latched on activation. Other input streams are
            # live and can be received with either publisher reliability.
            qos = (QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
                   if name == 'recovery_footprint' else
                   QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
            self.inputs.append(self.create_subscription(
                PolygonStamped, source, lambda msg, n=name, c=color, z=lift, p=publisher:
                p.publish(outline(msg, n, c, z)), qos))


def main(args=None):
    rclpy.init(args=args)
    node = NavCollisionMarkers()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
