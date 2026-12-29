"""Run the actual host command, lease, planner, feedback and stop callbacks without ROS."""
from datetime import datetime, timedelta, timezone
import importlib.util
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch
from uuid import uuid4

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))


def load_host():
    modules={k:Mock() for k in ('rclpy','rclpy.action','rclpy.context','rclpy.executors','rclpy.qos',
        'rclpy.time','diagnostic_msgs.msg','nav2_msgs.action','nav_msgs.msg','tf2_ros')}
    modules['std_msgs.msg']=NS(String=NS)
    spec=importlib.util.spec_from_file_location('host',Path(__file__).resolve().parents[1]/'scripts/patrol_host.py')
    mod=importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules,modules):
        spec.loader.exec_module(mod)
    return mod


def result(value):
    return NS(result=lambda:value)


def test_alignment_requires_complete_current_diagnostics():
    mod = load_host()
    host = object.__new__(mod.Host)
    host.fresh = lambda msg, limit: True
    fields = dict(has_converged='true', failure_category='healthy', fitness_score='0.1',
                  reinitialization_requested='false', accepted_gap_sec='0.2')
    item = NS(name='lidar_localization_ros2/alignment', level=bytes([0]), OK=bytes([0]))
    for change, expected in (({}, True), ({'accepted_gap_sec': '1.1'}, False),
                             ({'reinitialization_requested': 'true'}, False),
                             ({'failure_category': None}, False)):
        data = dict(fields, **change)
        item.values = [NS(key=k, value=v) for k, v in data.items() if v is not None]
        host.on_diag(NS(status=[item]))
        assert bool(host.align) == expected


def test_goals_fenced_until_planned_and_stopped(tmp_path):
    mod=load_host()
    h=object.__new__(mod.Host)
    h.record=tmp_path/'last.json'
    h.config={}
    h.active=dict(version_uid=str(uuid4()),snapshot_id='a'*64)
    h.boot=str(uuid4())
    h.last={}
    h.nav=Mock()
    h.maps=NS(journal=tmp_path/'switch')
    h.manifest={}
    h.planner,h.action,h.limit,h.status,h.reply,h.position=(Mock() for _ in range(6))
    h.healthy=lambda m:True
    h.sample=lambda:(1.,2.,0.)
    h.clear=lambda pt:True
    h.route=h.goal=h.map_job=h.result=h.overspeed_since=h.last_stage=None
    h.pending=h.planning=h.plan_ready=h.canceling=h.interrupted=False
    h.seq=h.speed=h.turn=h.path_time=h.last_status=0
    h.odom=time.monotonic()
    h.still_since=h.odom-1
    now=datetime.now(timezone.utc)
    cmd=dict(command_uid=str(uuid4()),queue_id='queue',identity_uid=str(uuid4()),generation=3,
             route_uid=str(uuid4()),plan_revision=1,run_uid=str(uuid4()),action='start',protocol=2,starts_at=(now-timedelta(seconds=1)).isoformat(),
             ends_at=(now+timedelta(minutes=2)).isoformat(),route=dict(version_uid=h.active['version_uid'],
             mode='once',speed=.3,points=[dict(x=1.,y=2.,yaw=0.,dwell=0)]))

    def receive(**changes):
        h.command(NS(data=json.dumps(dict(cmd,**changes))))

    def speed():
        return json.loads(h.limit.publish.call_args.args[0].data)['speed']

    receive(protocol=1)
    assert h.route is None
    h.still_since = None
    h.tick()
    assert json.loads(h.status.publish.call_args.args[0].data)['stale']
    h.still_since = h.odom - 1
    receive()
    assert json.loads(h.reply.publish.call_args.args[0].data)['state']=='running'
    h.tick()
    assert speed()==0
    receive(action='lease', protocol=1, sent_at=time.time(), boot_id=h.boot, control_revision=1, desired='run')
    h.tick()
    h.planner.send_goal_async.assert_not_called()
    receive(action='lease',sent_at=time.time(),boot_id=h.boot,control_revision=1,desired='run')
    h.tick()
    h.planner.send_goal_async.assert_called_once()
    assert speed()==0
    plan=Mock(accepted=True)
    h.accepted(result(plan))
    h.tick()
    assert speed()==0
    point=NS(pose=NS(position=NS(x=1.,y=2.)))
    path=NS(header=NS(frame_id='map'),poses=[point])
    h.done(result(NS(status=4,result=NS(path=path))))
    h.tick()
    h.action.send_goal_async.assert_called_once()
    goal=Mock(accepted=True)
    h.accepted(result(goal))
    h.tick()
    assert speed()==.3
    receive()
    h.tick()
    h.action.send_goal_async.assert_called_once()
    receive(action='stop',generation=2)
    h.tick()
    assert speed()==.3
    receive(action='stop')
    h.tick()
    goal.cancel_goal_async.assert_called_once()
    assert speed()==0
    h.done(result(NS(status=5)))
    h.tick()
    receive(action='stop')
    assert json.loads(h.reply.publish.call_args.args[0].data)['state']=='stopped'
    receive()
    assert json.loads(h.reply.publish.call_args.args[0].data)['state']=='superseded'


def test_external_cancel_does_not_retry_motion():
    mod = load_host()
    host = object.__new__(mod.Host)
    host.route = Mock(moving=True)
    host.planning = False
    host.done(result(NS(status=5)))
    host.route.stop.assert_called_once_with('failed', '导航目标被外部取消，请重新下发任务')
