"""Offline smoke checks for launch wiring and control invariants. No ROS graph or hardware."""
from array import array
from collections import OrderedDict
from contextlib import ExitStack
from importlib.util import module_from_spec, spec_from_file_location
import json
import logging
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
NAV = ROOT / 'src/system/bw_fastlio_nav2'
SCRIPTS = NAV / 'scripts'
sys.path.insert(0, str(NAV / 'launch'))
sys.path.insert(0, str(SCRIPTS))

import urdf_footprint
from patrol_config import build_patrol_config


class Action:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.__dict__.update(kwargs)

    def perform(self, context):
        return context[self.args[0]]


def module(path):
    spec = spec_from_file_location(path.stem, path)
    instance = module_from_spec(spec)
    spec.loader.exec_module(instance)
    return instance


def share(name):
    return str({'fast_lio': ROOT / 'src/perception/FAST_LIO',
                'bw_bt': ROOT / 'src/system/bw_bt'}.get(name, NAV))


def fake_ros():
    # Replace ROS transports and launch actions only. Run the actual configuration,
    # geometry, serialization, authority checks and status-transition methods.
    modules = {}
    for name in (
        'ament_index_python.packages bw_utils bw_utils.robot_profile '
        'launch launch.actions launch.conditions launch.event_handlers '
        'launch.launch_description_sources launch.logging launch.substitutions '
        'launch_ros.actions launch_ros.parameter_descriptions launch_ros.descriptions '
        'nav2_common.launch rclpy rclpy.clock rclpy.node rclpy.qos rclpy.time '
        'rclpy.executors rclpy.signals tf2_ros action_msgs.msg action_msgs.srv '
        'geometry_msgs.msg nav_msgs.msg std_msgs.msg sensor_msgs.msg bw_serial.srv'
    ).split():
        modules[name] = Mock()
    modules['launch'].LaunchDescription = list
    for name, fields in {
        'launch.actions': 'DeclareLaunchArgument GroupAction IncludeLaunchDescription OpaqueFunction '
                          'RegisterEventHandler SetEnvironmentVariable UnsetEnvironmentVariable TimerAction LogInfo',
        'launch_ros.actions': 'Node SetRemap',
        'launch.substitutions': 'LaunchConfiguration',
        'nav2_common.launch': 'RewrittenYaml',
    }.items():
        for field in fields.split():
            setattr(modules[name], field, Action)
    modules['launch.logging'].get_logger = logging.getLogger
    modules['ament_index_python.packages'].get_package_share_directory = share
    modules['ament_index_python.packages'].PackageNotFoundError = LookupError
    modules['bw_utils'].get_robot_sn = lambda: 'BW_TEST'
    modules['bw_utils.dds_scope'] = module(ROOT / 'src/communication/bw_utils/bw_utils/dds_scope.py')
    profile = modules['bw_utils.robot_profile']
    profile.load_robot_profile = lambda _: NS(robot_version='2.0')
    profile.robot_profile_to_pelvis_params = lambda _: {}
    modules['rclpy.node'].Node = object
    modules['std_msgs.msg'].UInt64 = NS
    modules['std_msgs.msg'].String = NS
    modules['geometry_msgs.msg'].Twist = NS
    modules['sensor_msgs.msg'].PointCloud2 = lambda **kw: NS(data=array('B'), **kw)
    modules['sensor_msgs.msg'].PointField = Action
    Action.FLOAT32 = 7
    if sys.platform == 'win32':
        import msvcrt

        def lock(file, flags):
            try:
                msvcrt.locking(file.fileno(), msvcrt.LK_NBLCK, 1)
            except PermissionError as exc:
                raise BlockingIOError from exc

        modules['fcntl'] = NS(flock=lock, LOCK_EX=2, LOCK_NB=4)
    return modules


MODEL = """<robot name="base">
<link name="base"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
<link name="arm"><collision><geometry><box size="1 1 1"/></geometry></collision></link>
<joint name="join" type="fixed"><parent link="base"/><child link="arm"/>
<origin xyz="2 0 0"/></joint></robot>"""


class MappingPreflight(unittest.TestCase):
    def run_check(self, nodes, *, sn='BW_H5CH88T2', blocked=True):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            shutil.copyfile(ROOT / 'mapping.sh', root / 'mapping.sh')
            (root / 'install').mkdir()
            # Never launch ROS, even if a regression allows the preflight to pass.
            (root / 'install/setup.bash').write_bytes(b'''
flock() { return 0; }
timeout() { shift; "$@"; }
python3() {
    if [[ "$1" == "-m" && "$2" == bw_utils.dds_scope && "$3" == ros2 ]]; then
        shift 3
        ros2 "$@"
    else
        [[ "$1" == "-c" && -n "$TEST_SN" ]] && echo "$TEST_SN"
    fi
}
mktemp() { return 87; }  # Stop immediately after a successful preflight.
ros2() {
    [[ "$*" == "node list --no-daemon --spin-time 2" ]] || exit 99
    echo "$TEST_NODES"
}
''')
            env = dict(os.environ, HOME=root.as_posix(), ROS_DOMAIN_ID='42', TEST_NODES=nodes, TEST_SN=sn)
            bash = shutil.which('bash') or 'C:/Program Files/Git/bin/bash.exe'
            result = subprocess.run([bash, 'mapping.sh', '--web'], cwd=root, env=env,
                                    capture_output=True, encoding='utf-8', timeout=10)
            self.assertEqual(result.returncode, 1 if blocked else 87, result.stderr)
            self.assertFalse(any((root / 'maps/runs').iterdir()))
            if not blocked:
                self.assertNotIn('建图失败：', result.stderr)
                return
            error, = [line for line in result.stderr.splitlines() if line.startswith('建图失败：')]
            self.assertLessEqual(len(error), 300)
            return error, result.stderr

    def test_foreign_robot_nodes_do_not_block_mapping(self):
        self.run_check('/BW_XXXXXXXX/map_server\n/BW_A1234567/nav/controller_server\n'
                       '/BW_A1234567/bt_navigator', blocked=False)

    def test_mixed_nodes_keep_local_and_unattributed_conflicts(self):
        protected = ['/map_server', '/BW_H5CH88T2/controller_server', '/BW_H5CH88T2/nav/bt_navigator',
                     '/nav/laser_mapping', '/BW_SHORT/laserPGO', '/BW_A12345678/pgo_node',
                     '/nav/BW_A1234567/global_localization_node']
        error, log = self.run_check('\n'.join(['/BW_A1234567/map_server', *protected]))
        self.assertIn('本机 SN=BW_H5CH88T2', error)
        self.assertNotIn('/BW_A1234567/map_server', log)
        for node in protected:
            self.assertIn(node, log)

    def test_unavailable_or_invalid_local_sn_keeps_all_conflicts(self):
        for sn in ('', 'invalid'):
            with self.subTest(sn=sn):
                error, _ = self.run_check('/BW_A1234567/map_server', sn=sn)
                self.assertIn('本机 SN=未知', error)
                self.assertIn('/BW_A1234567/map_server', error)

    def test_reports_only_matching_full_names(self):
        error, _ = self.run_check('/other/map_server\n/laserPGO\n/map_server_helper\n/arm_controller')
        for value in ('扫描前', 'ROS_DOMAIN_ID=42', '/other/map_server', '/laserPGO'):
            self.assertIn(value, error)
        self.assertNotIn('map_server_helper', error)
        self.assertNotIn('arm_controller', error)

    def test_long_conflict_list_is_preserved_in_service_log(self):
        nodes = [f'/robot_{i}/controller_server' for i in range(20)]
        error, log = self.run_check('\n'.join(nodes))
        self.assertIn(nodes[0], error)
        self.assertIn('日志', error)
        for node in nodes:
            self.assertIn(node, log)


class Integration(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with patch.dict(sys.modules, fake_ros()):
            cls.launch = module(NAV / 'launch/mid360_nav2_localization.launch.py')
            cls.domains = sys.modules['nav_domain_manager']
            cls.relay = module(SCRIPTS / 'nav_cmd_relay.py')
            cls.guard = module(SCRIPTS / 'nav_control_guard.py')
            cls.preview = module(SCRIPTS / 'foxglove_preview.py')
            cls.manager = module(SCRIPTS / 'chassis_backend_manager.py')

    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.stack.enter_context(patch.dict(sys.modules, fake_ros()))
        self.root = Path(self.stack.enter_context(tempfile.TemporaryDirectory()))
        self.stack.enter_context(patch.dict(os.environ, {
            'BW_URDF_FOOTPRINT_CACHE': str(self.root / 'cache'), 'ROS_DOMAIN_ID': '42'}))
        self.urdf = self.root / 'robot.urdf'
        self.urdf.write_text(MODEL)
        self.points = self.root / 'points.json'
        point = dict(x=1, y=2, yaw_rad=0.5, frame_id='map', child_frame_id='base_footprint')
        self.points.write_text(json.dumps(dict(p1=point, p2=point, standby=point)))

    def bringup(self, **overrides):
        defaults = {a.args[0]: a.default_value for a in self.launch.generate_launch_description()
                    if hasattr(a, 'default_value')}
        defaults.update(robot_urdf=str(self.urdf), pcd_map=str(self.points),
                        map_yaml=str(self.points), relocalization_yaml=str(self.points),
                        bw_bt_points_file=str(self.points))
        defaults.update(overrides)
        self.defaults = defaults
        self.stack.enter_context(patch.object(self.launch, 'atexit', NS(
            register=lambda fn, *a, **kw: self.stack.callback(fn, *a, **kw))))
        self.stack.enter_context(patch.object(self.launch, 'reserve',
            side_effect=lambda *a, **kw: self.domains.reserve(*a, root=self.root, **kw)))
        self.stack.enter_context(patch.object(self.domains, 'local_domains', return_value=({42}, set())))
        self.stack.enter_context(patch.object(self.domains, 'occupied_ports', return_value=[]))
        actions = self.launch._launch_setup(defaults)
        self.executables = {a.executable: a for a in actions if hasattr(a, 'executable')}
        manager = self.executables['chassis_backend_manager.py']
        self.backend = json.loads(manager.arguments[0])
        self.environment = (self.root / 'nav_env.sh').read_text()
        for action in actions:
            for child in getattr(action, 'actions', []):
                if hasattr(child, 'launch_arguments'):
                    config = dict(child.launch_arguments).get('config')
                    if config:
                        self.patrol = yaml.safe_load(Path(config).read_text(encoding='utf-8'))

    def test_default(self):
        self.bringup()
        self.assertEqual(self.backend['backend'], 'sdk')
        self.assertFalse(self.backend['motion'])
        self.assertTrue(self.backend['fallback'])
        self.assertNotIn('esdf_mapper', self.executables)
        self.assertIn('nav_control_guard.py', self.executables)
        self.assertEqual(self.backend['relay']['linear_scale'], 1.0)
        self.assertTrue(self.patrol['require_control_guard'])
        self.assertIn('/backup', self.patrol['execution_actions'])
        self.assertIn('L_Shoulder*', self.defaults['footprint_exclude_links'])
        self.assertEqual(self.defaults['foxglove_address'], '0.0.0.0')
        self.assertEqual(self.defaults['foxglove_port'], '8766')
        self.assertEqual(self.defaults['start_serial'], 'false')
        self.assertEqual(self.defaults['body_to_base_x'], '-0.111')
        self.assertEqual(self.defaults['body_to_base_y'], '-0.023')

    def test_guarded_snapshot_excludes_legacy_supervisor(self):
        folder = self.root / ('a' * 64)
        folder.mkdir()
        files = dict(map_yaml='navigation.yaml', pcd_map='localization.pcd',
                     relocalization_yaml='relocalization.yaml')
        for name in files.values():
            (folder / name).touch()
        self.bringup(patrol_guard='true', start_bw_bt='false', nav_domain_id='12',
                     teleop_domain_id='42', **{k: str(folder / v) for k, v in files.items()})
        self.assertFalse(hasattr(self, 'patrol'))
        self.assertTrue(self.backend['relay']['patrol_guard'])
        self.assertEqual(self.backend['relay']['patrol_snapshot'], folder.name)
        self.assertFalse(self.backend['motion'])

    def test_guarded_snapshot_refuses_mixed_sources(self):
        with self.assertRaisesRegex(ValueError, '同一快照'):
            self.bringup(patrol_guard='true', start_bw_bt='false')

    def test_guarded_snapshot_refuses_two_hosts(self):
        with self.assertRaisesRegex(ValueError, '双点宿主'):
            self.bringup(patrol_guard='true', start_bw_bt='true')

    def test_sdk(self):
        self.bringup(chassis_backend='sdk', teleop_domain_id='42', start_bw_bt='true',
                     shutdown_mode='1', enable_motion='true', minco_esdf='true', sdk_serial_fallback='true')
        self.assertEqual(self.backend['backend'], 'sdk')
        self.assertTrue(self.backend['fallback'])
        self.assertEqual(self.backend['relay']['shutdown_mode'], 1)
        self.assertIn('nav_control_guard.py', self.executables)
        self.assertEqual(self.patrol['server_domain_id'], 42)
        self.assertNotIn(self.patrol['nav_domain_id'], [0, 42])
        self.assertEqual(self.patrol['patrol_a'], [1., 2., .5])
        self.assertTrue(self.patrol['require_control_guard'])
        self.assertIn('/esdf_forward_recovery', self.patrol['execution_actions'])
        self.assertNotIn('/backup', self.patrol['execution_actions'])

    def test_external_driver(self):
        self.bringup(chassis_backend='external', enable_motion='true', minco_esdf='false',
                     start_bw_bt='true')
        self.assertEqual(self.backend['backend'], 'external')
        self.assertTrue(self.backend['motion'])
        self.assertNotIn('esdf_mapper', self.executables)
        self.assertFalse(self.backend['relay']['esdf_recovery_enabled'])
        self.assertIn('/backup', self.patrol['execution_actions'])
        self.assertNotIn('/esdf_forward_recovery', self.patrol['execution_actions'])

    def test_observation(self):
        self.bringup(chassis_backend='none', enable_motion='true', controller_mode='rpp',
                     teleop_domain_id='10')
        self.assertFalse(self.backend['motion'])
        self.assertNotIn('nav_control_guard.py', self.executables)
        self.assertNotIn('esdf_mapper', self.executables)

    def test_domain_collision(self):
        with self.assertRaises(RuntimeError):
            self.bringup(chassis_backend='sdk', nav_domain_id='42', teleop_domain_id='42')

    def test_invalid_points(self):
        self.points.write_text('{"p1":{"x":0,"y":0,"yaw_rad":0,"frame_id":"odom"}}')
        with self.assertLogs('points', 'ERROR'):
            config = build_patrol_config(Path(share('bw_bt')) / 'config/bw_bt.yaml',
                NAV / 'config/nav2_omni.yaml', 'BW_TEST', 42, 0, self.points,
                dict(patrol_a='p1', patrol_b='missing', standby=''), logging.getLogger('points'))
        self.assertIsNone(config['patrol_a'])
        self.assertIsNone(config['patrol_b'])

    def test_footprint_cache(self):
        def area(links):
            return urdf_footprint.compute_polygon(self.urdf, exclude_links=links,
                                                  log=lambda *_: None)['area']
        self.assertAlmostEqual(area(()), 3.)
        self.assertAlmostEqual(area(('ar*',)), 1.)
        self.assertAlmostEqual(area(()), 3.)

    def test_foxglove(self):
        for light in ('true', 'false'):
            context = dict(foxglove='true', foxglove_light=light)
            actions = self.launch._visualization_actions(context, str(NAV), False)
            self.assertEqual(actions[0].executable == 'foxglove_preview.py', light == 'true')
            args = dict(actions[-1].actions[0].launch_arguments)
            self.assertEqual('topic_whitelist' in args, light == 'true')
            layout = Path(actions[-2].msg.removeprefix('Foxglove layout: '))
            self.assertIn('/nav/preview/' if light == 'true' else '/cloud_self_filtered',
                          json.dumps(json.loads(layout.read_text(encoding='utf-8'))))
        points = np.arange(900, dtype='<f4').reshape(-1, 3)
        fields = [NS(name=k, datatype=7, offset=4*i) for i, k in enumerate('xyz')]
        msg = NS(header=None, fields=fields, width=len(points), height=1, is_bigendian=False,
                 point_step=12, row_step=points.nbytes, data=points.tobytes())
        preview = self.preview.sample(msg, 0.1, 10)
        self.assertEqual((preview.width, len(preview.data)), (10, 120))

    def test_mutex_and_cleanup(self):
        root = self.root
        with self.domains.lock_session(root):
            with self.assertRaises(RuntimeError):
                self.domains.reserve('BW_TEST', '42', 0, root=root)
        _, release = self.domains.reserve('BW_TEST', '42', 0, root=root)
        try:
            with self.assertRaises(RuntimeError):
                self.domains.lock_session(root)
        finally:
            release()
        self.assertFalse((root / 'nav_env.sh').exists())
        with self.domains.lock_session(root):
            pass

    def test_sdk_epoch_and_owner_loss(self):
        r = object.__new__(self.relay.NavCmdRelay)
        r.get_logger = Mock()
        r.stopping = r.armed = r.forwarding = False
        r.input_mode_state = r.switch_input_mode = 'sdk'
        r.feedback_count, r.feedback_at = 3, time.monotonic()
        r.power_request_id, r.control_epoch = 10, 0
        r.ready_pub, r.recovery = Mock(), None

        def reply(request, success, epoch):
            r.power_pending = Mock()
            r.power_pending.result.return_value = NS(
                request_id=request, success=success, authorized=True, source='sdk',
                control_epoch=epoch, message='result')
            r.on_power_done(r.power_pending)

        reply(9, True, 15)
        self.assertEqual(r.control_epoch, 0)
        reply(10, False, 15)
        self.assertEqual(r.control_epoch, 15)
        self.assertFalse(r.armed)
        r.power_request_id += 1
        reply(11, True, 14)
        self.assertFalse(r.armed)
        reply(11, True, 15)
        self.assertTrue(r.armed)
        r.forwarding = True
        r.on_input_mode_state(NS(data='vr'))
        self.assertFalse(r.armed or r.forwarding or r.may_request_sdk)
        self.assertEqual((r.token, r.control_epoch, r.clear_token), (0, 0, 0))
        r.on_input_mode_state(NS(data='none'))
        self.assertFalse(r.may_request_sdk)

    def test_loss_of_feedback_or_guard(self):
        for expired in ('feedback', 'guard'):
            r = object.__new__(self.relay.NavCmdRelay)
            r.enable_motion = r.armed = r.forwarding = True
            r.stopping = False
            r.token = r.clear_token = 5
            r.input_mode_state = r.switch_input_mode = 'sdk'
            r.feedback_count, r.feedback_at = 3, time.monotonic()
            r.clear_at, r.ready_at = time.monotonic(), 0.
            r.publisher, r.ready_pub, r.get_logger = Mock(), Mock(), Mock()
            r.power_pending = r.recovery = None
            if expired == 'feedback':
                r.feedback_at -= 1
            else:
                r.clear_at -= 1
            r.on_timer()
            self.assertFalse(r.forwarding)
            r.publisher.publish.assert_called_once()
            self.assertIsNone(r.last_command_monotonic)

    def test_guard_waits_for_specific_uuid(self):
        g = object.__new__(self.guard.ControlGuard)
        g.tasks, g.terminal = {}, OrderedDict()
        g.token, g.received, g.discovered = 3, time.monotonic(), True
        g.settle_until, g.fence_ns, g.alarm_at = 0., 100, 0.
        g.clear, g.get_clock, g.get_logger = Mock(), Mock(), Mock()
        g.get_clock.return_value.now.return_value.nanoseconds = 500
        client = Mock()
        g.cancel_clients = {'follow_path': client}
        uuid = bytes(range(16))
        info = NS(goal_id=NS(uuid=uuid), stamp=NS(sec=0, nanosec=99))
        status = NS(goal_info=info, status=self.guard.GoalStatus.STATUS_EXECUTING)
        g.observe('follow_path', NS(status_list=[status]))
        self.assertFalse(g.available())
        self.assertEqual(client.call_async.call_args.args[0].goal_info.goal_id.uuid, list(uuid))
        status.status = self.guard.GoalStatus.STATUS_CANCELED
        g.observe('follow_path', NS(status_list=[status]))
        self.assertFalse(g.available())
        g.settle_until = 0.
        self.assertTrue(g.available())

    def test_shutdown_keep_enabled(self):
        r = object.__new__(self.relay.NavCmdRelay)
        r.timer, r.ready_pub, r.publisher, r.power_client = Mock(), Mock(), Mock(), Mock()
        r.enable_motion = r.armed = True
        r.recovery = None
        r.switch_input_mode = r.input_mode_state = 'sdk'
        r.feedback_count, r.feedback_at = 3, time.monotonic()
        r.shutdown_mode = 1
        r.close_chassis()
        r.publisher.publish.assert_called_once()
        r.power_client.call_async.assert_not_called()

    def test_sdk_source_request_is_one_shot(self):
        r = object.__new__(self.relay.NavCmdRelay)
        r.enable_motion = r.may_request_sdk = True
        r.stopping = r.armed = False
        r.switch_input_mode = 'sdk'
        r.feedback_at, r.feedback_count = time.monotonic(), 3
        r.input_mode_pub, r.get_logger, r.power_client = Mock(), Mock(), Mock()
        r.input_mode_pub.get_subscription_count.return_value = 1
        r.input_mode_state = 'none'
        r.request_power(time.monotonic())
        r.request_power(time.monotonic())
        r.input_mode_pub.publish.assert_called_once_with(NS(data='sdk'))
        r.power_client.call_async.assert_not_called()

    def test_automatic_domain_discovery(self):
        with patch.object(self.domains, 'local_domains', return_value=({0, 42}, {42})):
            self.assertEqual(self.domains.discover('BW_TEST', 'auto'), 42)
        with patch.object(self.domains, 'local_domains', return_value=({0, 42}, {0, 42})):
            with self.assertRaises(RuntimeError):
                self.domains.discover('BW_TEST', 'auto')
        with self.assertRaises(ValueError):
            self.domains.domain(233)

    def test_backend_command(self):
        prefix = NS(get_package_prefix=lambda name: '/opt/' + name)
        with patch.dict(sys.modules, {'ament_index_python.packages': prefix}):
            cmd = self.manager.node_cmd('bw_serial', 'mantis_comm_node', 'BW_TEST',
                                        {'robot_version': '2.0', 'baud_rate': 4000000})
        self.assertIn('__ns:=/BW_TEST', cmd)
        self.assertIn("robot_version:='2.0'", cmd)
        self.assertIn('baud_rate:=4000000', cmd)

    def test_install(self):
        install = (ROOT / 'install.sh').read_text(encoding='utf-8')
        for name in ('bw_serial', 'bw_nav_domain_bridge', 'bw_bt', 'bw_fastlio_nav2'):
            self.assertIn(name, install.split('BUILD_PACKAGES=(')[1].split(')')[0].split())
        for name in ('chassis_backend_manager.py', 'nav_control_guard.py', 'foxglove_preview.py'):
            self.assertIn('scripts/' + name, (NAV / 'CMakeLists.txt').read_text())
        for name in ('bw_nav_domain_bridge', 'bw_fastlio_nav2'):
            self.assertEqual(ET.parse(NAV.parent / name / 'package.xml').findtext('name'), name)


if __name__ == '__main__':
    unittest.main(verbosity=2)
