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
    h.paused=False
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


def test_observation_can_locate_but_never_releases_motion(tmp_path):
    mod=load_host()
    h=object.__new__(mod.Host)
    h.paused=False
    now=time.monotonic()
    h.active=dict(version_uid=str(uuid4()),snapshot_id='a'*64)
    h.manifest=dict(h.active,geometry=dict(width=2,height=3,resolution=.05,origin=[0,0,0]),
                    occupancy_digest='grid',mask_digest='mask')
    h.grid=h.mask=NS(header=NS(frame_id='map'),info=NS(width=2,height=3,resolution=.05,
        origin=NS(orientation=NS(w=1.),position=NS(x=0.,y=0.))))
    h.digest,h.mask_digest='grid','mask'
    h.loaded,h.loaded_time='a'*64,now
    h.costmap,h.cost_time=h.grid,now
    h.guard,h.guard_time=None,0.
    h.odom=h.align=now
    h.still_since=now-2
    h.planner,h.action,h.limit,h.status,h.position=(Mock() for _ in range(5))
    h.sample=lambda:(.05,.06,0.)
    h.maps=NS(journal=tmp_path/'switch')
    h.route=h.map_job=h.goal=None
    h.pending=h.interrupted=False
    h.seq=h.last_status=0
    h.boot=str(uuid4())
    h.tick()
    assert json.loads(h.position.publish.call_args.args[0].data)['x']==.05
    assert json.loads(h.status.publish.call_args.args[0].data)['stale']
    assert json.loads(h.limit.publish.call_args.args[0].data)['speed']==0
    assert not h.healthy(h.manifest)
    h.guard,h.guard_time=h.loaded,now
    assert h.healthy(h.manifest)
    h.cost_time=now-3
    assert not h.healthy(h.manifest)
    h.cost_time=now
    h.mask_digest='old'
    assert not h.healthy(h.manifest)
    h.last_status=0
    h.tick()
    assert json.loads(h.position.publish.call_args.args[0].data)['x'] is None
    h.mask_digest='mask'
    h.loaded_time=h.guard_time=now-3
    assert mod.localization_issue(h,h.manifest,now)
    h.loaded_time=now
    h.align=now-2
    assert mod.localization_issue(h,h.manifest,now)


def test_cold_host_requires_standby_and_no_existing_navigation():
    mod=load_host()
    h=object.__new__(mod.Host)
    h.paused=False
    h.nav=Mock()
    h.nav.count_publishers.return_value=0
    h.route=h.goal=None
    h.pending=False
    with patch.object(mod,'navigation_off',return_value=True):
        assert not h.can_start_cold({})
        assert h.can_start_cold(dict(standby=True))
        h.nav.count_publishers.return_value=1
        assert not h.can_start_cold(dict(standby=True))


def test_menu_is_bound_to_current_host_and_snapshot(tmp_path):
    mod = load_host()
    h = object.__new__(mod.Host)
    h.boot = str(uuid4())
    h.active = dict(map_uid=str(uuid4()), version_uid=str(uuid4()), version=3,
                    sha256='a' * 64, snapshot_id='b' * 64)
    h.maps = NS(journal=tmp_path / 'switch.json')
    h.menu_status, h.map_result, h.pool = Mock(), Mock(), Mock()
    h.map_job = h.last_reply = h.route = h.interrupted = None
    h.paused = True
    h.report_navigation()
    status = json.loads(h.menu_status.publish.call_args.args[0].data)
    assert status['issue'] == '导航已停止' and not status['busy'] and not status['motion_ready']
    request = dict(h.active, protocol=1, command_uid=str(uuid4()), identity_uid=str(uuid4()),
                   menu_boot_id=status['boot_id'], menu_snapshot_id=status['snapshot_id'],
                   queue_id='local-menu', action='map.restart', expires_unix=time.time()+60)
    for change in [dict(menu_boot_id=str(uuid4())), dict(menu_snapshot_id='c'*64), dict(version=2)]:
        h.activate(NS(data=json.dumps(dict(request, **change))))
        assert json.loads(h.map_result.publish.call_args.args[0].data)['state'] == 'failed'
    h.pool.submit.assert_not_called()
    h.stopped = lambda: False
    h.can_start_cold = lambda req: True
    h.activate(NS(data=json.dumps(request)))
    h.pool.submit.assert_called_once()
    h.report_navigation()
    assert json.loads(h.menu_status.publish.call_args.args[0].data)['busy']


def test_costmap_proves_each_forbidden_cell_is_blocked():
    mod=load_host()
    mask=bytes([0,100,100,0,100])
    assert mod.zones_applied(mask, bytes([1,100,255,0,100]))
    assert not mod.zones_applied(mask, bytes([1,100,0,0,100]))
    assert not mod.zones_applied(mask, bytes([100]*4))


def test_install_command_dedup_and_stop_bound_to_current_version(tmp_path):
    mod=load_host()
    h=object.__new__(mod.Host)
    h.route=h.interrupted=h.active=h.map_job=h.last_reply=None
    h.maps=NS(journal=tmp_path/'switch')
    h.map_result,h.pool=Mock(),Mock()
    h.stopped=lambda:False
    h.can_start_cold=lambda req:True
    h.paused=False
    request=dict(command_uid=str(uuid4()),queue_id='q',identity_uid=str(uuid4()),version_uid=str(uuid4()),
                 map_uid=str(uuid4()),version=3,sha256='b'*64,action='map.activate',protocol=1,expires_unix=time.time()+60)
    def receive(**fields):
        h.activate(NS(data=json.dumps(dict(request,**fields))))
        return json.loads(h.map_result.publish.call_args.args[0].data)
    assert receive()['state']=='working'
    assert receive()['state']=='working'
    h.pool.submit.assert_called_once()
    h.map_job.result.return_value=dict(request,snapshot_id='a'*64)
    h.expected=lambda record:record
    h.poll_install()
    assert receive()['state']=='active'
    h.pool.submit.assert_called_once()
    assert receive(command_uid=str(uuid4()),action='map.stop',version=2)['state']=='failed'
    assert receive(command_uid=str(uuid4()),action='map.restart')['state']=='working'
    assert h.paused  # 重启后仅有活动记录，冷启动失败不能拉起原服务。
    h.map_job.result.side_effect=ValueError('新地图校验失败')
    h.nav=Mock()
    h.poll_install()
    assert h.paused and h.last_reply['state']=='failed'
    h.pool.submit.return_value=Mock()
    assert receive(command_uid=str(uuid4()),action='map.stop')['state']=='working'
    h.map_job.result.return_value=h.active
    h.poll_install()
    assert h.paused and h.last_reply['state']=='stopped'
