"""Navigation readiness regressions; no navigation goals are sent."""

from concurrent.futures import Future
import ast
import importlib.machinery
import importlib.util
import os
from pathlib import Path
from types import SimpleNamespace

import pytest
import rclpy
from lifecycle_msgs.msg import State


loader = importlib.machinery.SourceFileLoader(
    "points", str(Path(__file__).resolve().parents[3] / "points"))
spec = importlib.util.spec_from_loader(loader.name, loader)
points = importlib.util.module_from_spec(spec)
loader.exec_module(points)


@pytest.fixture
def readiness(monkeypatch):
    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(points.time, "monotonic", lambda: clock.now)

    def spin_once(node, timeout_sec):
        clock.now += timeout_sec

    monkeypatch.setattr(rclpy, "spin_once", spin_once)

    class Client:
        states = [State.PRIMARY_STATE_INACTIVE]
        ready = True
        calls = 0
        pending = False
        future = None

        def service_is_ready(self):
            return self.ready

        def call_async(self, request):
            self.calls += 1
            self.future = Future()
            if not self.pending:
                state_id = self.states[min(self.calls - 1, len(self.states) - 1)]
                self.future.set_result(SimpleNamespace(current_state=SimpleNamespace(
                    id=state_id, label="active" if state_id == 3 else "inactive")))
            return self.future

    client = Client()
    node = SimpleNamespace(
        create_client=lambda *args: client,
        destroy_client=lambda obj: destroyed.append(obj),
    )
    destroyed = []
    return node, client, clock, destroyed


def test_waits_for_active_before_reporting_ready(readiness):
    node, client, clock, destroyed = readiness
    client.states = [State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_ACTIVE]
    assert points.wait_for_navigator(node, 1.0, lambda: False) is None
    assert client.calls == 2
    assert clock.now >= 0.2
    assert destroyed == [client]


def test_inactive_reports_startup_diagnostic(readiness):
    node, client, clock, destroyed = readiness
    error = points.wait_for_navigator(node, 1.0, lambda: False)
    assert "状态=inactive" in error
    assert "lifecycle_manager_navigation" in error
    assert clock.now < 1.1
    assert destroyed == [client]


def test_waits_through_slow_startup_or_recovery(readiness):
    node, client, clock, destroyed = readiness
    client.states = [State.PRIMARY_STATE_INACTIVE] * 200 + [State.PRIMARY_STATE_ACTIVE]
    assert points.wait_for_navigator(
        node, points.NAVIGATOR_TIMEOUT_SEC, lambda: False) is None
    assert 30.0 < clock.now < points.NAVIGATOR_TIMEOUT_SEC
    assert destroyed == [client]


def test_missing_state_service_is_bounded(readiness):
    node, client, clock, destroyed = readiness
    client.ready = False
    assert "无法连接" in points.wait_for_navigator(node, 1.0, lambda: False)
    assert client.calls == 0
    assert clock.now < 1.2
    assert destroyed == [client]


def test_unresponsive_service_cancels_pending_request(readiness):
    node, client, clock, destroyed = readiness
    client.pending = True
    assert "Nav2 未就绪" in points.wait_for_navigator(node, 1.0, lambda: False)
    assert client.future.cancelled()
    assert clock.now < 1.2
    assert destroyed == [client]


def test_interruption_stops_waiting(readiness):
    node, client, clock, destroyed = readiness
    assert points.wait_for_navigator(node, 30.0, lambda: clock.now >= 0.3) == "中断"
    assert clock.now < 0.5
    assert destroyed == [client]


def test_inactive_navigation_does_not_cancel_or_send_goals(monkeypatch):
    from rclpy.action import ActionClient

    events = []
    node = SimpleNamespace(
        create_client=lambda *args: object(),
        destroy_client=lambda *args: None,
        destroy_node=lambda: None,
    )
    monkeypatch.setattr(rclpy, "init", lambda **kwargs: None)
    monkeypatch.setattr(rclpy, "ok", lambda: False)
    monkeypatch.setattr(rclpy, "create_node", lambda name: node)
    monkeypatch.setattr(ActionClient, "__init__", lambda *args: None)
    monkeypatch.setattr(ActionClient, "destroy", lambda *args: None)
    monkeypatch.setattr(ActionClient, "send_goal_async", lambda *args: events.append("send"))
    monkeypatch.setattr(points, "wait_for_server", lambda *args: True)
    def not_ready(node, timeout, stopped):
        assert timeout == points.NAVIGATOR_TIMEOUT_SEC
        return "Nav2 未就绪"

    monkeypatch.setattr(points, "wait_for_navigator", not_ready)
    monkeypatch.setattr(points, "cancel_all_goals", lambda *args: events.append("cancel"))

    assert points.run_navigation({}, 10.0) == (None, "Nav2 未就绪")
    assert events == []


def test_navigation_include_receives_scoped_bond_timeout_and_plugin_path(monkeypatch):
    from ament_index_python.packages import get_package_prefix
    from launch import LaunchContext
    from launch.actions import (
        AppendEnvironmentVariable, GroupAction, OpaqueFunction, SetEnvironmentVariable,
    )
    from launch_ros.actions import Node, SetParameter
    from launch.substitutions import TextSubstitution

    launch_path = (Path(__file__).resolve().parents[1]
                   / "launch/mid360_nav2_localization.launch.py")
    source = ast.parse(launch_path.read_text())
    assignment = next(
        item for item in ast.walk(source)
        if isinstance(item, ast.Assign)
        and any(isinstance(target, ast.Name) and target.id == "navigation"
                for target in item.targets))
    observed = []
    plugin_dir = os.path.join(get_package_prefix("bw_fastlio_nav2"), "lib")
    downstream_paths = []
    old_loader_path = os.pathsep.join(
        entry for entry in os.environ.get("LD_LIBRARY_PATH", "").split(os.pathsep)
        if entry and entry != plugin_dir)
    monkeypatch.setenv("LD_LIBRARY_PATH", old_loader_path)

    def inspect_manager(context):
        downstream_paths.append(context.environment["LD_LIBRARY_PATH"].split(os.pathsep))
        # Humble's upstream manager does not receive params_file. Verify the
        # scoped parameter still reaches the ROS command it will execute.
        manager = Node(package="nav2_lifecycle_manager", executable="lifecycle_manager",
                       name="lifecycle_manager_navigation",
                       parameters=[{"autostart": True}])
        manager._perform_substitutions(context)
        observed.extend(part.text for argument in manager.cmd for part in argument
                        if isinstance(part, TextSubstitution))

    namespace = dict(os=os, get_package_prefix=get_package_prefix, GroupAction=GroupAction,
                     AppendEnvironmentVariable=AppendEnvironmentVariable,
                     SetEnvironmentVariable=SetEnvironmentVariable, SetParameter=SetParameter,
                     navigation_include=OpaqueFunction(function=inspect_manager))
    exec(compile(ast.Module(body=[assignment], type_ignores=[]), str(launch_path), "exec"),
         namespace)
    context = LaunchContext()

    def visit(action):
        for child in action.visit(context) or []:
            visit(child)

    visit(namespace["navigation"])
    assert "bond_timeout:=15.0" in observed
    assert downstream_paths[0][0] == plugin_dir
    assert context.environment["LD_LIBRARY_PATH"] == old_loader_path
    assert not context.launch_configurations.get("global_params")
