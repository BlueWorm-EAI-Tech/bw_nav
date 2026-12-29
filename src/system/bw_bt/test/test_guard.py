"""Exercise the real relay callbacks with synchronous message substitutes."""
import importlib.util
from pathlib import Path
import sys
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
import time
import math

import pytest


class Twist:
    def __init__(self):
        self.linear=NS(x=0.,y=0.,z=0.)
        self.angular=NS(x=0.,y=0.,z=0.)


def grid():
    return NS(info=NS(origin=NS(position=NS(x=-2.,y=-2.)),width=80,height=80,resolution=.05),
              data=[0]*6400,header=NS(stamp=0,frame_id='map'))


@pytest.fixture
def relay():
    path=Path(__file__).resolve().parents[2]/'bw_fastlio_nav2/scripts/nav_cmd_relay.py'
    spec=importlib.util.spec_from_file_location('nav_cmd_relay',path)
    mod=importlib.util.module_from_spec(spec)
    modules={k:Mock() for k in ('rclpy','rclpy.clock','rclpy.time','rclpy.qos','tf2_ros','bw_serial.srv',
                                'rclpy.signals','sensor_msgs.msg','pro_feedback_joint_states',
                                'action_msgs.msg','nav_msgs.msg','std_msgs.msg')}
    modules.update({'rclpy.node':NS(Node=object),'geometry_msgs.msg':NS(Twist=Twist,TwistStamped=object)})
    with patch.dict(sys.modules,modules):
        spec.loader.exec_module(mod)
        node=object.__new__(mod.NavCmdRelay)
        node.token = node.clear_token = 42
        node.ready_at = node.clear_at = time.monotonic()
        node.ready_pub = Mock()
        node.forwarding = True
        node.stopping = node.switch_input_mode = False
        node.power_pending = None
        node.normal_resume = 0.
        node.publisher=Mock()
        node.guard_pub=Mock()
        node.snapshot_id='a'*64
        node.request_power=Mock()
        node.get_logger=Mock()
        node.enable_motion=node.armed=node.patrol_guard=node.bumper_enabled=True
        node.mask=grid()
        node.bumper_costmap=grid()
        node.recent=lambda stamp:True
        node.robot_pose_in=lambda frame:(0.,0.,0.)
        node.last_escape=Twist()
        node.last_escape.linear.x=1.
        node.recovery=None
        node.limit=.2
        node.linear_scale=node.lateral_scale=1.
        node.command_timeout=node.escape_timeout=.25
        node.bumper_costmap_timeout=.6
        node.bumper_stop=.28
        node.bumper_slow=.9
        node.bumper_blocked=100
        node.bumper_half_width=.32
        node.bumper_self_min_x=-.48
        node.bumper_self_max_x=.12
        node.bumper_self_half_y=.33
        node.bumper_last_log=node.bumper_log_period=0.
        node.limit_seen=node.cloud_seen=node.last_escape_monotonic=node.bumper_costmap_stamp=time.monotonic()
        yield node


@pytest.mark.parametrize('field', ['armed','token','clear_token','clear_at','cloud_seen','limit_seen','bumper_costmap_stamp','mask'])
def test_no_escape_on_loss(relay,field):
    setattr(relay,field,0)
    relay.on_timer()
    assert relay.publisher.publish.call_args.args[0].linear.x==0


def test_no_output_when_motion_disabled(relay):
    relay.enable_motion = False
    relay.on_timer()
    relay.publisher.publish.assert_not_called()


def test_no_esdf_on_lease_expiry(relay):
    relay.recovery = Mock(owned=True)
    relay.limit_seen = 0.
    relay.on_timer()
    relay.recovery.command.assert_not_called()
    assert relay.publisher.publish.call_args.args[0].linear.x == 0


def test_escape_speed_zone_and_obstacle(relay):
    relay.on_timer()
    assert relay.publisher.publish.call_args.args[0].linear.x==.2
    relay.bumper_costmap.data[40*80+44]=100
    relay.on_timer()
    assert relay.publisher.publish.call_args.args[0].linear.x==0
    relay.bumper_costmap=grid()
    relay.mask.data[40*80+53]=100
    relay.on_timer()
    assert relay.publisher.publish.call_args.args[0].linear.x==0


def test_spin_and_invalid_commands(relay):
    t=Twist()
    t.angular.z=1.
    assert relay.apply_bumper(t).angular.z==.6
    relay.bumper_costmap.data[48*80+40]=100
    assert relay.apply_bumper(t).angular.z==0.
    t.linear.x=math.nan
    assert relay.apply_bumper(t).linear.x==0
    relay.robot_pose_in=lambda frame:None
    assert not relay.permitted(time.monotonic())


def test_limit_is_bound_to_loaded_snapshot_and_expires(relay):
    import json
    packet = dict(snapshot_id=relay.snapshot_id, speed=.25, sent_at=time.time())
    relay.on_limit(NS(data=json.dumps(packet)))
    assert relay.permitted(time.monotonic())
    for change in (dict(snapshot_id='b'*64), dict(sent_at=time.time()-1), dict(speed=.61)):
        relay.on_limit(NS(data=json.dumps(dict(packet, **change))))
        assert not relay.permitted(time.monotonic())
