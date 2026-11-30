"""执行实际速度转发方法，确认超时许可会同时阻断普通与脱困速度。"""
import ast
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock


def relay(now=10.):
    source=Path(__file__).resolve().parents[1]/'scripts/nav_cmd_relay.py'
    tree=ast.parse(source.read_text(encoding='utf-8'))
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='NavCmdRelay')
    methods=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in ('on_timer','on_patrol_permit')]
    class Zero:pass
    scope=dict(time=SimpleNamespace(monotonic=lambda:now),Twist=Zero)
    exec(compile(ast.Module(body=methods,type_ignores=[]),str(source),'exec'),scope)
    state=SimpleNamespace(patrol_gate_enable=True,_patrol_permit=False,_patrol_seen=0.,
        publisher=Mock(),request_power=Mock(),last_escape=object(),last_escape_monotonic=now,
        escape_timeout=.3,output_command=lambda x:x)
    return state,scope,Zero


def test_absent_false_and_expired_permits_block_escape_before_power_request():
    state,code,Zero=relay()
    for allowed,seen in [(False,10.),(True,9.),(False,0.)]:
        state._patrol_permit=allowed;state._patrol_seen=seen
        code['on_timer'](state)
        assert isinstance(state.publisher.publish.call_args.args[0],Zero)
    state.request_power.assert_not_called()


def test_fresh_permit_allows_existing_relay_and_stale_supervisor_stops_it():
    state,code,Zero=relay()
    code['on_patrol_permit'](state,SimpleNamespace(data=True))
    code['on_timer'](state)
    assert state.publisher.publish.call_args.args[0] is state.last_escape
    state._patrol_seen=9.
    code['on_timer'](state)
    assert isinstance(state.publisher.publish.call_args.args[0],Zero)
