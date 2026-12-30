"""不连接 DDS 或硬件，核对 Humble 创建每个 context、节点时实际看到的环境。"""
import importlib.util
import os
from pathlib import Path
import shutil
import subprocess
import sys
from types import SimpleNamespace
from unittest.mock import patch
from xml.etree import ElementTree

import pytest

from test_host_dispatch import load_host


ROOT = Path(__file__).resolve().parents[4]
spec = importlib.util.spec_from_file_location(
    'bw_utils.dds_scope', ROOT/'src/communication/bw_utils/bw_utils/dds_scope.py')
scope = importlib.util.module_from_spec(spec)
spec.loader.exec_module(scope)
CONFIG = dict(nav_domain_id=42, server_domain_id=0)
SN = 'BW_H5CH88T2'


@pytest.mark.parametrize('control', ['0', '1', None])
@pytest.mark.parametrize('rmw', ['rmw_fastrtps_cpp', 'rmw_cyclonedds_cpp'])
def test_host_separates_domain_scope_and_names(control, rmw):
    host = load_host()
    env = dict(RMW_IMPLEMENTATION=rmw, CYCLONEDDS_URI='site.xml', ROS_DISCOVERY_SERVER='site',
               FASTRTPS_DEFAULT_PROFILES_FILE='site.xml')
    if control:
        env['ROS_LOCALHOST_ONLY'] = control
    seen = []

    def observe(domain):
        seen.append((domain, os.getenv('ROS_LOCALHOST_ONLY')))
        if domain == 42:
            assert all(key not in os.environ for key in scope.UNSET)
            assert os.getenv('CYCLONEDDS_URI') == scope.LOCAL['CYCLONEDDS_URI']
        else:
            assert dict(os.environ) == env

    def init(*, args, context, domain_id):
        context.domain_id = domain_id
        observe(domain_id)

    def node(name, *, namespace, context):
        observe(context.domain_id)
        return namespace + '/' + name

    host.Context.side_effect = SimpleNamespace
    host.rclpy.init.side_effect = init
    host.rclpy.create_node.side_effect = node
    with patch.dict(sys.modules, {'bw_utils.dds_scope': scope}), patch.dict(os.environ, env, clear=True):
        nodes = host.create_nodes(CONFIG, SN)
        assert dict(os.environ) == env
        assert seen == [(42, '1'), (42, '1'), (0, control), (0, control)]
        assert [n for n, _ in nodes] == [f'/{SN}/bw_patrol_host', f'/{SN}/bw_patrol_bridge']


def test_invalid_scope_fails_before_start_and_restores_environment():
    host = load_host()
    with patch.dict(sys.modules, {'bw_utils.dds_scope': scope}):
        for sn in ('', '/', 'BW_A/B', '123'):
            with pytest.raises(ValueError):
                host.create_nodes(CONFIG, sn)
        with pytest.raises(ValueError):
            host.create_nodes(dict(CONFIG, nav_domain_id=0), SN)
        with patch.dict(os.environ, {'RMW_IMPLEMENTATION':'other'}, clear=True):
            with pytest.raises(ValueError):
                host.create_nodes(CONFIG, SN)
        host.rclpy.init.assert_not_called()
        with patch.dict(os.environ, {'CYCLONEDDS_URI':'site.xml'}, clear=True):
            host.rclpy.init.side_effect = RuntimeError('DDS failed')
            with pytest.raises(RuntimeError):
                host.create_nodes(CONFIG, SN)
            assert dict(os.environ) == {'CYCLONEDDS_URI':'site.xml'}


def test_launch_and_terminal_use_same_local_profile():
    actions = SimpleNamespace(SetEnvironmentVariable=lambda key, value: (key, value),
                              UnsetEnvironmentVariable=lambda key: (key, None))
    env = {'ROS_LOCALHOST_ONLY':'0', 'ROS_DISCOVERY_SERVER':'remote'}
    with patch.dict(sys.modules, {'launch.actions': actions}), patch.dict(os.environ, env, clear=True):
        settings = dict(scope.launch_scope(bridge=True))
        shell = scope.shell_scope()
        assert settings['BW_CONTROL_ROS_LOCALHOST_ONLY'] == '0'
        scope.apply_local()
        for key in (*scope.LOCAL, *scope.UNSET):
            assert os.getenv(key) == settings[key]
            assert key in shell
        assert 'remote' not in shell
        assert 'export ROS_LOCALHOST_ONLY=1' in shell
        assert ElementTree.fromstring(os.environ['CYCLONEDDS_URI']).findtext(
            './/MaxAutoParticipantIndex') == '100'


def test_nested_launch_preserves_control_discovery():
    env = {'CYCLONEDDS_URI': 'file:///site.xml', 'ROS_DISCOVERY_SERVER': 'site:11811',
           'FASTDDS_DEFAULT_PROFILES_FILE': 'site.xml', 'ROS_LOCALHOST_ONLY': '0'}
    with patch.dict(os.environ, env, clear=True):
        os.environ.update(scope.control_backup())
        scope.apply_local()
        assert scope.control_backup() == {}
        assert os.getenv('ROS_DISCOVERY_SERVER') is None
        scope.apply_control()
        assert {key: os.environ[key] for key in scope.KEYS if key in os.environ} == env


def test_navigation_terminal_and_domain_lease(tmp_path):
    manager_spec = importlib.util.spec_from_file_location(
        'nav_domain_manager', ROOT/'src/system/bw_fastlio_nav2/launch/nav_domain_manager.py')
    manager = importlib.util.module_from_spec(manager_spec)
    modules = {'bw_utils.dds_scope': scope}
    if os.name == 'nt':
        modules['fcntl'] = SimpleNamespace(LOCK_EX=2, LOCK_NB=4, flock=lambda *_: None)
    with patch.dict(sys.modules, modules):
        manager_spec.loader.exec_module(manager)
        domain, release = manager.reserve(SN, '42', 0, root=tmp_path)
    path = tmp_path/'nav_env.sh'
    try:
        assert domain == 42
        script = path.read_text()
        assert 'export ROS_DOMAIN_ID=42' in script
        assert 'export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp' in script
        assert scope.shell_scope() in script
    finally:
        release()
    assert not path.exists()


def test_sourcing_twice_keeps_original_control_settings():
    bash = shutil.which('bash')
    if os.name == 'nt' and Path('C:/Program Files/Git/bin/bash.exe').is_file():
        bash = 'C:/Program Files/Git/bin/bash.exe'
    if not bash:
        pytest.skip('需要 Bash')
    command = '''set -eu
unset BW_CONTROL_ROS_LOCALHOST_ONLY ROS_LOCALHOST_ONLY
export ROS_DISCOVERY_SERVER=site:11811
export CYCLONEDDS_URI="file:///site configuration.xml"
''' + scope.shell_scope() * 2 + '''
test "$BW_CONTROL_ROS_LOCALHOST_ONLY" = 0
test "$BW_CONTROL_ROS_DISCOVERY_SERVER" = site:11811
test "$BW_CONTROL_CYCLONEDDS_URI" = "file:///site configuration.xml"
test "$ROS_LOCALHOST_ONLY" = 1
test -z "${ROS_DISCOVERY_SERVER+x}"
'''
    subprocess.run([bash, '-c', command], check=True)
