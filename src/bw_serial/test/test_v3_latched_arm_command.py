"""Verify one-shot arm targets using a real serial node and a pseudo terminal."""

import os
from pathlib import Path
import pty
import select
import struct
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import JointState

from bw_interface.msg import SystemStatus
from bw_serial.srv import SetCtrlSrc
from v3_frame_sender import TYPE_FULL_FB, wrap


@pytest.mark.parametrize("latched, control_value", [(False, 25), (True, 25), (True, 1), (False, 1)])
def test_single_target_is_latched_only_when_requested(latched, control_value, tmp_path):
    master, slave = pty.openpty()
    namespace = f"/test_serial_hold_{uuid.uuid4().hex}"
    context = Context()
    rclpy.init(context=context, domain_id=219)
    peer = Node("arm_test", namespace=namespace, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(peer)
    binary = Path(get_package_prefix("bw_serial")) / "lib/bw_serial/mantis_comm_node"
    log_path = tmp_path / "serial.log"
    log = log_path.open("w")
    process = subprocess.Popen([
        str(binary), "--ros-args", "-r", f"__ns:={namespace}",
        "-p", f"port_name:={os.ttyname(slave)}", "-p", "baud_rate:=115200",
        "-p", "protocol_version:=v3",
        "-p", "publish_frequency:=100", "-p", "pelvis_startup_init_enabled:=false",
        "-p", f"latch_arm_command:={str(latched).lower()}",
    ], env={**os.environ, "ROS_DOMAIN_ID": "219"}, stdout=log, stderr=log)
    buffer = bytearray()

    def collect(duration, feedback=None):
        frames = []
        deadline = time.monotonic() + duration
        next_feedback = 0.0
        while time.monotonic() < deadline:
            if feedback is not None and time.monotonic() >= next_feedback:
                os.write(master, feedback)
                next_feedback = time.monotonic() + 0.02
            executor.spin_once(timeout_sec=0.01)
            assert process.poll() is None, log_path.read_text()
            if select.select([master], [], [], 0)[0]:
                buffer.extend(os.read(master, 65536))
            while len(buffer) >= 7:
                start = buffer.find(b"\x55\xaa")
                if start < 0:
                    del buffer[:-1]
                    break
                del buffer[:start]
                if len(buffer) < 7:
                    break
                length = int.from_bytes(buffer[3:5], "little")
                if len(buffer) < length + 7:
                    break
                if buffer[2] == 1 and length == 249:
                    frames.append(struct.unpack("<B62f", buffer[5:5 + length]))
                del buffer[:length + 7]
        return frames

    try:
        client = peer.create_client(SetCtrlSrc, "set_ctrl_src")
        publisher = peer.create_publisher(JointState, "Teleop/joint_angle_solution/smooth", 10)
        emergency_pub = peer.create_publisher(SystemStatus, "system/status", 10)
        deadline = time.monotonic() + 8.0
        while not (client.service_is_ready() and publisher.get_subscription_count()):
            collect(0.02)
            assert time.monotonic() < deadline, log_path.read_text()

        def enable(value):
            request = SetCtrlSrc.Request()
            request.value = value
            future = client.call_async(request)
            deadline = time.monotonic() + 3.0
            while not future.done():
                collect(0.02)
                assert time.monotonic() < deadline
            assert future.result().success

        enable(control_value)
        waiting_flag = 1 if (not latched and control_value == 1) else 0
        waiting = collect(0.1)
        assert waiting and all(frame[0] == waiting_flag for frame in waiting)
        command = JointState()
        command.name = [
            f"{side}_{joint}_joint"
            for side in ("left", "right")
            for joint in ("shoulder_pitch", "shoulder_yaw", "shoulder_roll", "elbow_pitch",
                          "wrist_roll", "wrist_pitch", "wrist_yaw")
        ]
        command.position = [
            0.0, 0.0, -0.08, 1.38, 0.0, 0.0, 0.0,
            0.12, 0.0, 0.04, 1.25, 0.0, 0.0, 0.0,
        ]
        command.velocity = [0.3] * 14
        if latched and control_value == 1:
            stale = JointState(name=command.name, position=command.position)
            stale.header.stamp.sec = 1
            publisher.publish(stale)
            incomplete = JointState(name=command.name, position=command.position[:-1])
            incomplete.header.stamp = peer.get_clock().now().to_msg()
            publisher.publish(incomplete)
            rejected = collect(0.1)
            assert rejected and all(frame[0] == 0 for frame in rejected)
        command.header.stamp = peer.get_clock().now().to_msg()
        publisher.publish(command)  # Exactly one target.
        expected = list(command.position[:7]) + [0.0] + list(command.position[7:]) + [0.0]
        if latched and control_value == 1:
            waiting_for_feedback = collect(0.15)
            assert waiting_for_feedback and all(frame[0] == 0 for frame in waiting_for_feedback)
            measured = expected.copy()
            measured[0] += 0.035
            measured[8] -= 0.045
            measured[11] += 0.042
            feedback = wrap(TYPE_FULL_FB, bytes([0x0E, 0xFF, 0x00, 0x07]) + struct.pack(
                '<61f', *([0.0] * 7 + [1350.0, 0.0] + measured + [0.0] * 36)
            ))
            os.write(master, feedback)
            stale_feedback = collect(0.17)
            assert all(frame[0] == 0 for frame in stale_feedback)
            early = collect(0.9, feedback)
            powered = [frame for frame in early if frame[0] != 0]
            assert powered, log_path.read_text()
            first_powered = powered[0]
            assert first_powered[0] == 1
            assert first_powered[9:25] == pytest.approx(measured)
            assert first_powered[28:44] == pytest.approx(([0.3] * 7 + [0.0]) * 2)
            assert any(frame[0] == 0 and frame[9:25] == pytest.approx(measured) for frame in early)
            assert all(frame[9:25] == pytest.approx(measured) for frame in powered[:10])
            for before, after in zip(powered, powered[1:]):
                assert max(abs(a - b) for a, b in zip(before[9:25], after[9:25])) <= 0.00151
        else:
            feedback = None
            early = collect(0.15)
        assert any(
            frame[0] == control_value and frame[9:25] == pytest.approx(expected)
            for frame in early
        ), log_path.read_text()
        target = next(
            frame[9:25] for frame in early
            if frame[0] == control_value and frame[9:25] == pytest.approx(expected)
        )
        collect(0.35)
        late = collect(0.15)
        assert late
        assert all(frame[9:25] == target for frame in late)
        assert all(frame[0] == (control_value if latched else 1) for frame in late)

        enable(0)
        assert all(frame[0] == 0 for frame in collect(0.1)[-3:])
        enable(control_value)
        reenabled = collect(0.1)
        assert reenabled and all(frame[0] == waiting_flag for frame in reenabled)
        command.header.stamp = peer.get_clock().now().to_msg()
        publisher.publish(command)
        assert any(frame[0] == control_value for frame in collect(0.25, feedback))
        emergency = SystemStatus()
        emergency.system_state = 3
        emergency_pub.publish(emergency)
        assert all(frame[0] == 0 for frame in collect(0.15)[-3:])
    finally:
        process.terminate()
        try:
            process.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=2.0)
        log.close()
        executor.shutdown()
        peer.destroy_node()
        context.shutdown()
        os.close(slave)
        os.close(master)
