"""Run the real PGO node in an isolated ROS domain with synthetic scans."""

import os
from pathlib import Path
import signal
import struct
import subprocess
import time

import pytest
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from std_srvs.srv import Trigger


EXECUTABLE = Path(os.environ["PGO_EXECUTABLE"])


def wait_for(node, predicate, timeout=10):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.02)
        if predicate():
            return
    raise AssertionError("Timed out waiting for ROS input/service")


def cloud_message(second):
    msg = PointCloud2()
    msg.header.frame_id = "body"
    msg.header.stamp.sec = second
    msg.height = 1
    points = [(x / 10, y / 10, .3, 1.) for x in range(10, 20) for y in range(10)]
    msg.width = len(points)
    msg.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(("x", "y", "z", "intensity"))]
    msg.point_step = 16
    msg.row_step = msg.width * msg.point_step
    msg.is_dense = True
    msg.data = b"".join(struct.pack("<4f", *p) for p in points)
    return msg


def test_sync_batch_drain_and_export_failure(tmp_path):
    # This test's environment sets a domain distinct from the robot's domain 42.
    assert os.environ["ROS_DOMAIN_ID"] != "42"
    rclpy.init()
    node = rclpy.create_node("pgo_pipeline_test")
    cloud = node.create_publisher(PointCloud2, "/test_cloud", 100)
    odom = node.create_publisher(Odometry, "/test_odom", 100)
    accepted = []
    subscription = node.create_subscription(Header, "/key_frames_ids", accepted.append, 100)
    client = node.create_client(Trigger, "/pgo_batch_optimize")
    session = tmp_path / "session"
    with (tmp_path / "pgo.log").open("w") as log:
        process = subprocess.Popen([
            str(EXECUTABLE), "--ros-args", "-p", f"save_directory:={session}",
            "-p", "cloud_topic:=/test_cloud", "-p", "odom_topic:=/test_odom",
            "-p", "keyframe_meter_gap:=0.1", "-p", "graphUpdateFrequency:=0.05",
            "-p", "vizmapFrequency:=10.0", "-p", "loopClosureFrequency:=0.05",
            "-p", "historyKeyframeSearchTimeDiff:=0.1",
        ], stdout=log, stderr=subprocess.STDOUT)
        try:
            wait_for(node, lambda: client.service_is_ready() and
                     cloud.get_subscription_count() > 0 and odom.get_subscription_count() > 0)

            def publish_odom(second, x):
                msg = Odometry()
                msg.header.stamp.sec = second
                msg.pose.pose.orientation.w = 1.
                msg.pose.pose.position.x = float(x)
                odom.publish(msg)

            def optimize():
                future = client.call_async(Trigger.Request())
                wait_for(node, future.done, timeout=15)
                return future.result()

            publish_odom(1, 0)
            cloud.publish(cloud_message(1))
            wait_for(node, lambda: len(accepted) == 1)
            cloud.publish(cloud_message(2))  # no odometry 2
            publish_odom(3, 1)
            cloud.publish(cloud_message(3))
            wait_for(node, lambda: len(accepted) == 2)
            publish_odom(4, 1.5)  # no cloud 4
            publish_odom(5, 2)
            cloud.publish(cloud_message(5))
            wait_for(node, lambda: len(accepted) == 3)

            # The periodic iSAM update sleeps 20 s; the service must incorporate
            # the pending graph rather than report an empty or stale graph.
            result = optimize()
            assert result.success, result.message
            assert "3 keyframes" in result.message
            assert "loop candidates=1" in result.message
            assert "odometry=1, cloud=1" in result.message
            assert [float(t) for t in (session / "times.txt").read_text().split()] == [1, 3, 5]
            poses = session / "optimized_poses_batch.txt"
            batch_map = session / "map_batch.pcd"
            assert len(poses.read_text().splitlines()) == 3
            assert batch_map.stat().st_size > 0
            pose_before, map_before = poses.read_bytes(), batch_map.read_bytes()

            # A blocked destination must return failure and preserve the other
            # output. Restoring the destination allows a subsequent export.
            poses.unlink()
            poses.mkdir()
            result = optimize()
            assert not result.success
            assert "not a regular file" in result.message
            assert batch_map.read_bytes() == map_before
            poses.rmdir()
            poses.write_bytes(pose_before)
            result = optimize()
            assert result.success, result.message
            assert len(poses.read_text().splitlines()) == 3

            pose_before, map_before = poses.read_bytes(), batch_map.read_bytes()
            batch_map.unlink()
            batch_map.mkdir()
            result = optimize()
            assert not result.success
            assert "not a regular file" in result.message
            assert poses.read_bytes() == pose_before
            batch_map.rmdir()
            batch_map.write_bytes(map_before)

            # A lost source keyframe also blocks an incomplete batch export.
            source = session / "Scans/000002.pcd"
            source.unlink()
            before = poses.read_bytes(), batch_map.read_bytes()
            result = optimize()
            assert not result.success
            assert "missing required keyframe scan" in result.message
            assert before == (poses.read_bytes(), batch_map.read_bytes())
            assert not list(session.glob(".batch_export_*"))
            assert process.poll() is None
        finally:
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=5)
            node.destroy_subscription(subscription)
            node.destroy_node()
            rclpy.shutdown()
    assert process.returncode == 0, (tmp_path / "pgo.log").read_text()
