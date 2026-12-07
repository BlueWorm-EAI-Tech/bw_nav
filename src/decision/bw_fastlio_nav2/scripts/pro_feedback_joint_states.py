#!/usr/bin/env python3
"""Convert full-body Mantis V3 feedback into Pro 2.0 visualization joints."""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

# Inverse of bw_serial's wire-coordinate transforms in comm_utils.hpp.
AXES = ('shoulder_pitch', 'shoulder_yaw', 'shoulder_roll', 'elbow_pitch',
        'wrist_roll', 'wrist_pitch', 'wrist_yaw')
MODEL_AXES = ('Shoulder_Pitch', 'Shoulder_Yaw', 'Shoulder_Roll', 'Elbow_Pitch',
              'Wrist_Roll', 'Wrist_Pitch', 'Wrist_Yaw')


def mapped_feedback(msg, pelvis_zero_mm):
    """Return one TF-ready sample; a chassis-only (0x22) frame has no arm joints."""
    if (msg.header.frame_id != 'mantis' or len(msg.name) != len(msg.position)
            or len(set(msg.name)) != len(msg.name)):
        return None
    raw = dict(zip(msg.name, msg.position))
    out = JointState()
    out.header.stamp = msg.header.stamp

    def add(name, position):
        out.name.append(name)
        out.position.append(float(position))

    try:
        for side, prefix, signs in (
            ('left', 'L', (-1, 1, -1, 1, 1, -1, 1)),
            ('right', 'R', (-1, -1, 1, 1, -1, -1, -1)),
        ):
            for axis, model_axis, sign in zip(AXES, MODEL_AXES, signs):
                add(f'{prefix}_{model_axis}_Joint', sign * raw[f'{side}_{axis}_joint'])
            # Protocol V3 jaw channel is normalized: 0=open, 1=closed.
            jaw = raw[f'{side}_gripper_joint']
            if not math.isfinite(jaw):
                return None
            opening = 0.04 * (1.0 - min(1.0, max(0.0, jaw)))
            for finger in ('L', 'R'):
                add(f'{prefix}_Hand_{finger}_Joint', opening)
        # Pro Waist_Joint is the linear lift, not the rotary waist feedback.
        add('Waist_Joint', (raw['pelvis_joint'] - pelvis_zero_mm) / 1000.0)
        add('Head_Joint', -raw['head_pitch_joint'])
        add('Neck_Joint', -raw['head_yaw_joint'])
    except KeyError:
        return None
    if not all(math.isfinite(q) for q in out.position):
        return None
    # No equivalent feedback fields for these passive display joints.
    add('L_Ear_Joint', 0.0)
    add('R_Ear_Joint', 0.0)
    return out


class ProFeedbackJointStates(Node):
    def __init__(self):
        super().__init__('pro_feedback_joint_states')
        source = self.declare_parameter('feedback_topic', 'joint_states_fdb_V3').value
        self.pelvis_zero_mm = self.declare_parameter('pelvis_zero_mm', -100.0).value
        if not math.isfinite(self.pelvis_zero_mm):
            raise ValueError('pelvis_zero_mm must be finite')
        self.output = self.create_publisher(JointState, '/nav/robot_model_joint_states', 1)
        self.feedback = self.create_subscription(JointState, source, self.on_feedback, 1)
        self.last_stamp = -1
        self.align_to_odom = self.declare_parameter('align_to_odom', False).value
        self.latest_feedback = None
        if self.align_to_odom:
            self.odom = self.create_subscription(Odometry, '/nav2_odom', self.on_odom,
                                                 qos_profile_sensor_data)

    def on_feedback(self, msg):
        stamp = msg.header.stamp
        ns = stamp.sec * 1000000000 + stamp.nanosec
        if ns <= 0 or ns <= self.last_stamp:
            return
        out = mapped_feedback(msg, self.pelvis_zero_mm)
        if out is not None:
            if self.align_to_odom:
                self.latest_feedback = (out, time.monotonic())
            else:
                self.output.publish(out)
            self.last_stamp = ns

    def on_odom(self, msg):
        # Firmware feedback is host-stamped while FAST-LIO may use a sensor
        # epoch. Sample the latest received arm posture at each LiDAR odometry
        # update; never restamp or re-publish old feedback after 200 ms.
        # This is bounded receive-time alignment, not per-beam joint sensing.
        if (self.latest_feedback is None or msg.header.frame_id != 'camera_init'
                or time.monotonic() - self.latest_feedback[1] > 0.20):
            return
        sample = self.latest_feedback[0]
        out = JointState()
        out.header.stamp = msg.header.stamp
        out.name, out.position = sample.name, sample.position
        self.output.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ProFeedbackJointStates()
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
