#!/usr/bin/env python3
"""Keep the fixed LiDAR-to-chassis transform available during bringup."""

import math

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster


class StaticMountTF(Node):
    def __init__(self):
        super().__init__("body_to_base_footprint")
        for name, default in {
            "x": -0.14, "y": 0.0, "z": -0.18,
            "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
            "parent_frame": "body", "child_frame": "base_footprint",
        }.items():
            self.declare_parameter(name, default)
        self.transform = TransformStamped()
        self.transform.header.frame_id = self.get_parameter("parent_frame").value
        self.transform.child_frame_id = self.get_parameter("child_frame").value
        for axis in ("x", "y", "z"):
            setattr(self.transform.transform.translation, axis,
                    float(self.get_parameter(axis).value))
        roll, pitch, yaw = [float(self.get_parameter(k).value) / 2.0
                            for k in ("roll", "pitch", "yaw")]
        sr, cr = math.sin(roll), math.cos(roll)
        sp, cp = math.sin(pitch), math.cos(pitch)
        sy, cy = math.sin(yaw), math.cos(yaw)
        q = self.transform.transform.rotation
        q.x = sr * cp * cy - cr * sp * sy
        q.y = cr * sp * cy + sr * cp * sy
        q.z = cr * cp * sy - sr * sp * cy
        q.w = cr * cp * cy + sr * sp * sy
        self.broadcaster = StaticTransformBroadcaster(self)
        self.publish_transform()
        # Some simultaneously starting listeners missed the retained mount TF
        # on this deployment. Re-send the same static geometry, from this sole
        # publisher, so they recover without a manual broadcaster or restart.
        self.timer = self.create_timer(1.0, self.publish_transform)
        self.get_logger().info(
            f"Publishing fixed {self.transform.header.frame_id} -> "
            f"{self.transform.child_frame_id}; refreshing every 1 s")

    def publish_transform(self):
        self.transform.header.stamp = self.get_clock().now().to_msg()
        self.broadcaster.sendTransform(self.transform)


def main():
    rclpy.init()
    node = StaticMountTF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
