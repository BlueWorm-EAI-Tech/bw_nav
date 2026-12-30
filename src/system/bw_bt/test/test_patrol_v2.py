"""ROS-free route, safety and crash recovery tests."""
from datetime import datetime, timedelta, timezone
import json
from pathlib import Path
import sys
import time
from uuid import uuid4
from unittest.mock import patch

from PIL import Image
import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from patrol_maps import MapSwitch, NATIVE, read, verify
from publish_map_snapshot import atomic_json, digest
from route_engine import RouteEngine, check_request


def packet(mode='once', dwell=3):
    start = datetime.now(timezone.utc)
    return dict(protocol=2, action='start', command_uid=str(uuid4()), identity_uid=str(uuid4()),
                run_uid=str(uuid4()), route_uid=str(uuid4()), plan_revision=1, queue_id='q', generation=10,
                starts_at=(start-timedelta(seconds=1)).isoformat(),
                ends_at=(start+timedelta(minutes=10)).isoformat(),
                route=dict(version_uid=str(uuid4()),mode=mode,speed=.2,
                           points=[dict(x=0.,y=0.,yaw=0.,dwell=dwell),dict(x=1.,y=0.,yaw=1.,dwell=0)]))


def tick(r, now, **opts):
    args = dict(healthy=True,still=True,moving=False,busy=False)
    return r.tick(now,time.time(),**dict(args,**opts))


def control(r, now, desired='run', revision=1, **changes):
    r.control(dict(r.packet,desired=desired,control_revision=revision,**changes),now)


def engine(**opts):
    r=RouteEngine(packet(**opts),0,time.time(),dict(x=5.,y=6.,yaw=0.))
    assert tick(r,0) is None
    control(r,0)
    assert tick(r,0)=='send'
    return r


def test_wrong_map_forbidden_point_and_speed():
    cmd=packet()
    version=cmd['route']['version_uid']
    check_request(cmd,version,lambda pt:True)
    for change in (dict(protocol=1), dict(protocol=1, action='stop'), dict(route_uid=''), dict(plan_revision=0)):
        with pytest.raises(ValueError):
            check_request(dict(cmd, **change), version, lambda pt: True)
    with pytest.raises(ValueError):
        check_request(cmd,str(uuid4()),lambda pt:True)
    with pytest.raises(ValueError):
        check_request(cmd,version,lambda pt:False)
    cmd['route']['speed']=float('nan')
    with pytest.raises(ValueError):
        check_request(cmd,version,lambda pt:True)


def test_pause_freezes_dwell_and_single_pass_does_not_return():
    r=engine()
    tick(r,1,result='success')
    tick(r,2)
    control(r,2,'pause',2)
    tick(r,3)
    assert r.stage=='paused' and r.remaining==2 and r.index==0
    control(r,4,'run',1)
    tick(r,4)
    assert r.stage=='paused'
    control(r,5,'run',3)
    tick(r,5)
    assert tick(r,7)=='send' and r.index==1
    tick(r,8,result='success')
    tick(r,8.5)
    assert r.stage=='completed' and not r.returning


def test_pause_and_cancel_wait_for_goal_and_measured_stop():
    r=engine()
    control(r,1,'pause',2)
    assert tick(r,1,busy=True,still=False)=='cancel' and not r.moving
    tick(r,1.5,still=False)
    assert r.stage=='pausing'
    tick(r,2)
    control(r,3,'run',3)
    assert tick(r,3)=='send' and r.index==0
    control(r,3.2,'cancel',4)
    assert tick(r,3.3,busy=True)=='cancel'
    tick(r,4)
    assert r.stage=='canceled' and not r.returning


def test_loop_and_explicit_standby():
    r=engine(mode='loop',dwell=0)
    assert tick(r,1,result='success')=='send'
    assert tick(r,2,result='success')=='send'
    assert r.lap==2 and r.index==0
    control(r,3,'standby',2)
    assert tick(r,3,busy=True)=='cancel'
    tick(r,3.1)
    assert tick(r,3.2)=='send' and r.target==r.standby
    tick(r,4,result='success')
    tick(r,5)
    assert r.stage=='standby'


def test_watchdog_ignores_other_runs_and_faults_stop():
    for loss in ('lease','localization','deadline'):
        r=engine()
        control(r,4,run_uid=str(uuid4()))
        if loss=='deadline':
            r.deadline=1
        assert tick(r,6 if loss=='lease' else 2,healthy=loss!='localization',busy=True)=='cancel'
        assert not r.moving
        tick(r,7)
        assert r.stage in ('canceled','failed')


def test_blocked_recovery_and_timeout():
    r=engine()
    for t in range(1,10):
        control(r,t)
        tick(r,t,busy=True)
    assert r.stage=='blocked'
    control(r,10)
    tick(r,10,busy=True,moving=True)
    assert r.stage=='moving'
    for t in range(11,71):
        control(r,t)
        tick(r,t,busy=True)
    assert not r.moving and r.finish=='failed'


def test_bounded_retries():
    r=engine()
    for t in (1,5,9):
        control(r,t)
        tick(r,t,result='failure')
        tick(r,t+3)
    assert r.finish=='failed'


def release(root, number):
    version=str(uuid4())
    folder=root/'downloads'/'releases'/version
    native=folder/'native'
    native.mkdir(parents=True)
    for role in ('navigation','relocalization'):
        Image.new('L',(10,10),255).save(native/NATIVE[role])
        (native/NATIVE[role+'_yaml']).write_text(yaml.safe_dump(
            dict(image=NATIVE[role],resolution=.05,origin=[0,0,0],negate=0,free_thresh=.2,occupied_thresh=.65)))
    Image.new('L',(10,10),255).save(native/NATIVE['display'])
    (native/NATIVE['cloud']).write_bytes(b'FIELDS x y z\nDATA ascii\n0 0 0\n')
    archive=folder/'map.zip'
    archive.write_bytes(str(number).encode())
    bundle=dict(version_uid=version,map_uid=str(uuid4()),version=number,archive_sha256=digest(archive),
                files={p.name:dict(sha256=digest(p)) for p in native.iterdir()})
    atomic_json(folder/'bundle.json',bundle)
    return dict(bundle,sha256=digest(archive),expires_unix=time.time()+220)


def test_install_and_rollback_after_failed_confirmation(tmp_path):
    root=tmp_path.resolve()
    a,b=release(root,1),release(root,2)
    switch=MapSwitch(root)
    first=verify(root,a)
    switch.commit(first)
    selected=[]
    with patch.object(switch,'select',lambda v:selected.append(v['version_uid'])):
        with pytest.raises(ValueError):
            switch.install(b,lambda record,rollback=False:rollback,lambda:True)
        assert selected==[b['version_uid'],a['version_uid']]
        assert read(switch.active)==first and not switch.journal.exists()
        second=switch.install(b,lambda record:True,lambda:True)
        assert read(switch.active)==second
        atomic_json(switch.journal,first)
        with pytest.raises(RuntimeError):
            switch.recover(lambda record:False)
        assert switch.journal.exists()
        assert switch.recover(lambda record:True)==first
        assert not switch.journal.exists()


def test_invalid_download_cannot_replace_active_snapshot(tmp_path):
    root=tmp_path.resolve()
    req=release(root,1)
    verify(root,req)
    (root/'downloads'/'releases'/req['version_uid']/'native'/NATIVE['cloud']).write_bytes(b'tampered')
    with pytest.raises(ValueError):
        verify(root,req)


def test_first_install_never_marks_unverified_map_active_and_recovers(tmp_path):
    root=tmp_path.resolve()
    req=release(root,1)
    stopped=[]
    switch=MapSwitch(root, start=lambda:None, stop=lambda:stopped.append(True))
    original={'snapshot_id':'e'*64,'protocol':1}
    (root/'snapshots').mkdir()
    atomic_json(root/'snapshots/active.json',original)
    def check(candidate):
        assert not switch.active.exists()
        assert read(root/'snapshots/active.json') == original
        assert candidate['version_uid']==req['version_uid']
        return False
    with patch.object(switch,'select'):
        with pytest.raises(ValueError,match='未确认'):
            switch.install(req,check,lambda:True)
        assert stopped==[True] and not switch.journal.exists()
        assert not switch.active.exists() and read(root/'snapshots/active.json')==original
        assert not (root/'snapshots/current.json').exists()
        current=switch.install(req,lambda _:True,lambda:True)
        assert read(switch.active)==current
        assert read(root/'snapshots/active.json')['snapshot_id']==current['snapshot_id']


def test_cold_start_does_not_bypass_cancellation_or_failed_rollback(tmp_path):
    root=tmp_path.resolve()
    req=release(root,1)
    def broken():
        raise RuntimeError('stop failed')
    switch=MapSwitch(root, stop=broken)
    with patch.object(switch,'select') as select:
        with pytest.raises(ValueError,match='条件'):
            switch.install(req,lambda _:True,lambda:False)
        select.assert_not_called()
        with pytest.raises(RuntimeError,match='stop failed'):
            switch.install(req,lambda _:False,lambda:True)
        assert switch.journal.exists() and not switch.active.exists()
        switch.stop=lambda:None
        assert switch.recover(lambda _:False) is None
        assert not switch.journal.exists()


def test_failed_restart_restores_stopped_state_without_starting_previous_navigation(tmp_path):
    root=tmp_path.resolve()
    first, second=release(root,1),release(root,2)
    stopped=[]
    switch=MapSwitch(root,stop=lambda:stopped.append(True))
    previous=verify(root,first)
    switch.commit(previous)
    with patch.object(switch,'select') as select:
        with pytest.raises(ValueError,match='未确认'):
            switch.install(second,lambda _:False,lambda:True,was_stopped=True)
        select.assert_called_with(previous,launch=False)
    assert read(switch.active)==previous and stopped==[True]
