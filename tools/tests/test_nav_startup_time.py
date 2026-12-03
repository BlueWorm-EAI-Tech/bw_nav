import importlib.util
from pathlib import Path
import sys
import unittest

SPEC = importlib.util.spec_from_file_location(
    'nav_startup_time', Path(__file__).parents[1] / 'nav_startup_time.py')
m = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = m
SPEC.loader.exec_module(m)


class LaunchCommandTests(unittest.TestCase):
    def test_default_command_matches_manual_single_chassis(self):
        cmd = m.build_launch_command('single', [])
        self.assertEqual(cmd[:4], [
            'ros2', 'launch', 'bw_fastlio_nav2',
            'mid360_nav2_localization.launch.py'])
        for arg in (
            'enable_motion:=true', 'protocol_version:=v3',
            'robot_version:=2.0', 'mantis_protocol_version:=v3_chassis',
            'baud_rate:=4000000', 'serial_frequency:=1000', 'rviz:=true',
        ):
            self.assertIn(arg, cmd)

    def test_nuc_profile_matches_manual_nuc(self):
        cmd = m.build_launch_command('nuc', [])
        self.assertIn('port_name:=/dev/bw_chassis', cmd)
        self.assertIn('mantis_protocol_version:=v3', cmd)
        self.assertNotIn('mantis_protocol_version:=v3_chassis', cmd)

    def test_launch_arg_overrides_default_without_duplicating(self):
        cmd = m.build_launch_command(
            'single', ['rviz:=false', 'serial_frequency:=500'])
        self.assertEqual(cmd.count('rviz:=false'), 1)
        self.assertNotIn('rviz:=true', cmd)
        self.assertEqual(cmd.count('serial_frequency:=500'), 1)
        self.assertNotIn('serial_frequency:=1000', cmd)


class LaunchLogParsingTests(unittest.TestCase):
    def test_parse_started_pid_line(self):
        line = ('[INFO] [launch]: process[laser_mapping-3]: '
                'started with pid [12345]')
        self.assertEqual(m.parse_started_pid(line), ('laser_mapping-3', 12345))

    def test_parse_started_pid_ignores_other_lines(self):
        self.assertIsNone(m.parse_started_pid(
            '[INFO] [launch]: All log files can be found below'))
        self.assertIsNone(m.parse_started_pid(
            '[INFO] [laser_mapping-3]: message'))

    def test_parse_started_pid_humble_logger_format(self):
        line = ('[INFO] [lifecycle_talker-1]: '
                'process started with pid [100470]')
        self.assertEqual(
            m.parse_started_pid(line), ('lifecycle_talker-1', 100470))

    def test_parse_exit_lines_humble_logger_format(self):
        finished = ('[INFO] [lifecycle_listener-2]: '
                    'process has finished cleanly [pid 100472]')
        died = ('[ERROR] [lifecycle_talker-1]: process has died '
                "[pid 100470, exit code -2, cmd '/opt/ros/humble/lib/x']")
        self.assertEqual(m.parse_process_exit(finished),
                         ('lifecycle_listener-2', 100472, 0))
        self.assertEqual(m.parse_process_exit(died),
                         ('lifecycle_talker-1', 100470, -2))

    def test_parse_exit_lines(self):
        self.assertEqual(
            m.parse_process_exit(
                '[INFO] [launch]: process[navigation_startup_gate-12]: '
                'process has finished cleanly [pid 4242]'),
            ('navigation_startup_gate-12', 4242, 0))
        self.assertEqual(
            m.parse_process_exit(
                '[ERROR] [launch]: process[foo-1] process has died '
                '[pid 77, exit code 2, cmd /bin/foo]'),
            ('foo-1', 77, 2))

    def test_parse_proc_stat_with_spaces_in_comm(self):
        line = '123 (foo bar) S ' + ' '.join(['0'] * 18) + ' 98765 0 0'
        self.assertEqual(m.parse_proc_stat(line), (123, 98765))

    def test_parse_logged_node_name(self):
        line = ('[lifecycle_listener-2] [INFO] [1794301550.647656870] '
                '[lc_listener]: notify callback: Transition')
        self.assertEqual(
            m.parse_logged_node_name(line), ('lifecycle_listener-2',
                                             'lc_listener'))

    def test_parse_logged_node_name_ignores_launch_lines(self):
        self.assertIsNone(m.parse_logged_node_name(
            '[INFO] [launch]: All log files can be found below'))
        self.assertIsNone(m.parse_logged_node_name(
            '[lifecycle_talker-1]: process started with pid [100470]'))

    def test_strip_launch_process_suffix(self):
        self.assertEqual(m.strip_launch_suffix('laser_mapping-3'),
                         'laser_mapping')
        self.assertEqual(m.strip_launch_suffix('laser_mapping'),
                         'laser_mapping')


class RosArgsTests(unittest.TestCase):
    def test_parse_ros_args_remap_node_and_namespace(self):
        cmd = ['/bin/foo', '--ros-args', '-r', '__node:=bar',
               '-r', '__ns:=/robot']
        self.assertEqual(m.parse_ros_args(cmd), ('bar', '/robot'))

    def test_parse_ros_args_accepts_remap_long_form(self):
        cmd = ['/bin/foo', '--ros-args', '--remap', '__node:=bar',
               '__ns:=baz']
        self.assertEqual(m.parse_ros_args(cmd), ('bar', 'baz'))

    def test_parse_ros_args_missing_returns_none(self):
        self.assertEqual(m.parse_ros_args(['/bin/foo']), (None, None))

    def test_full_node_name(self):
        self.assertEqual(m.full_node_name('foo', '/'), '/foo')
        self.assertEqual(m.full_node_name('foo', '/robot/'), '/robot/foo')
        self.assertEqual(m.full_node_name('/robot/foo', '/'), '/robot/foo')

    def test_param_service_filter(self):
        self.assertTrue(m.is_param_service(
            '/map_server/get_parameters', '/map_server'))
        self.assertTrue(m.is_param_service(
            '/map_server/set_parameters_atomically', '/map_server'))
        self.assertFalse(m.is_param_service(
            '/map_server/change_state', '/map_server'))
        self.assertFalse(m.is_param_service(
            '/map_server_extra/get_parameters', '/map_server'))

    def test_format_ms(self):
        self.assertEqual(m.format_ms(None), '-')
        self.assertEqual(m.format_ms(1.23456), '1234.6')


class TrackerTests(unittest.TestCase):
    def test_graph_visibility_records_first_time_only(self):
        tracker = m.StartupTracker()
        self.assertEqual(tracker.observe_graph(1.0, [('a', '/')]), ['/a'])
        self.assertEqual(tracker.observe_graph(2.0, [('a', '/')]), [])
        self.assertEqual(tracker.nodes['/a'].visible, 1.0)

    def test_ready_uses_earliest_evidence(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('a', '/')])
        tracker.note_active(3.0, '/a', 'active')
        tracker.note_data(2.5, '/a', '/a/out')
        self.assertEqual(tracker.ready_time('/a'), 2.5)
        self.assertEqual(tracker.ready_evidence('/a'), '数据 /a/out')

    def test_lifecycle_node_is_not_ready_before_active(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('map_server', '/')])
        tracker.note_service(
            1.5, '/map_server', '/map_server/change_state')
        self.assertTrue(tracker.nodes['/map_server'].lifecycle)
        self.assertIsNone(tracker.ready_time('/map_server'))
        self.assertEqual(tracker.status('/map_server'), '未激活')

    def test_lifecycle_node_ready_when_active(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('map_server', '/')])
        tracker.note_service(1.1, '/map_server', '/map_server/get_state')
        tracker.note_active(4.0, '/map_server', 'active')
        self.assertEqual(tracker.ready_time('/map_server'), 4.0)
        self.assertEqual(tracker.ready_evidence('/map_server'),
                         '生命周期 active')

    def test_service_node_ready_on_business_service(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('g', '/')])
        tracker.note_service(2.0, '/g', '/g/query')
        self.assertEqual(tracker.ready_time('/g'), 2.0)
        self.assertEqual(tracker.ready_evidence('/g'), '服务 /g/query')

    def test_param_services_do_not_make_ready(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('g', '/')])
        tracker.note_service(1.5, '/g', '/g/get_parameters')
        self.assertIsNone(tracker.ready_time('/g'))
        self.assertEqual(tracker.status('/g'), '可见未就绪')

    def test_visible_node_without_evidence_is_not_ready(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('g', '/')])
        self.assertIsNone(tracker.ready_time('/g'))
        self.assertEqual(tracker.status('/g'), '可见未就绪')

    def test_duplicate_evidence_keeps_earliest_time(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('a', '/')])
        tracker.note_data(2.0, '/a', '/a/out')
        tracker.note_data(3.0, '/a', '/a/out')
        self.assertEqual(tracker.ready_time('/a'), 2.0)

    def test_visible_before_process_spawn_is_discarded(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(0.4, [('map_server', '/')])
        tracker.note_process('/map_server', 123, 7.3, 'map_server-10')
        self.assertIsNone(tracker.nodes['/map_server'].visible)
        self.assertEqual(tracker.status('/map_server'), '未出现')
        tracker.observe_graph(7.4, [('map_server', '/')])
        self.assertEqual(tracker.nodes['/map_server'].visible, 7.4)

    def test_note_visible_does_not_treat_other_nodes_as_missing(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('a', '/')])
        self.assertTrue(tracker.note_visible(2.0, '/b'))
        self.assertEqual(tracker.nodes['/b'].visible, 2.0)
        self.assertIsNone(tracker.nodes['/a'].missing_since)
        self.assertFalse(tracker.note_visible(3.0, '/b'))

    def test_process_attached_and_snapshot_sorted_by_spawn(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('a', '/'), ('b', '/'), ('c', '/')])
        tracker.note_process('/b', 2, 1.0, 'b-1')
        tracker.note_process('/a', 1, 0.5, 'a-1')
        rows = tracker.snapshot()
        self.assertEqual([row['node'] for row in rows],
                         ['/a', '/b', '/c'])
        self.assertEqual(rows[0]['pid'], 1)
        self.assertEqual(rows[0]['spawn'], 0.5)

    def test_clean_exit_status(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('gate', '/')])
        tracker.note_exit(9.0, '/gate', 0)
        self.assertEqual(tracker.status('/gate'), '已退出(0)')

    def test_ready_node_exit_keeps_evidence(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('a', '/')])
        tracker.note_data(2.0, '/a', '/a/out')
        tracker.note_exit(5.0, '/a', 0)
        self.assertEqual(tracker.ready_time('/a'), 2.0)
        self.assertEqual(tracker.status('/a'), '已就绪后退出(0)')

    def test_missing_node_is_lost_only_after_grace(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('a', '/')])
        tracker.observe_graph(2.0, [])
        tracker.expire_missing(4.0, grace=3.0)
        self.assertNotEqual(tracker.status('/a'), '启动后消失')
        tracker.expire_missing(5.5, grace=3.0)
        self.assertEqual(tracker.status('/a'), '启动后消失')

    def test_reappearing_node_clears_missing(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('a', '/')])
        tracker.observe_graph(2.0, [])
        tracker.observe_graph(2.5, [('a', '/')])
        tracker.expire_missing(10.0, grace=3.0)
        self.assertEqual(tracker.status('/a'), '可见未就绪')


class ConcreteQosTests(unittest.TestCase):
    def test_unknown_policies_are_normalized(self):
        try:
            from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy,
                                   QoSLivelinessPolicy, QoSProfile,
                                   QoSReliabilityPolicy)
        except ImportError:
            self.skipTest('rclpy 不可用')
        raw = QoSProfile(
            history=QoSHistoryPolicy.UNKNOWN,
            depth=0,
            reliability=QoSReliabilityPolicy.UNKNOWN,
            durability=QoSDurabilityPolicy.UNKNOWN,
            liveliness=QoSLivelinessPolicy.UNKNOWN)
        qos = m.concrete_qos(raw)
        self.assertEqual(qos.history, QoSHistoryPolicy.KEEP_LAST)
        self.assertEqual(qos.depth, 10)
        self.assertEqual(qos.reliability, QoSReliabilityPolicy.RELIABLE)
        self.assertEqual(qos.durability, QoSDurabilityPolicy.VOLATILE)
        self.assertEqual(qos.liveliness, QoSLivelinessPolicy.AUTOMATIC)


class RuntimeHelperTests(unittest.TestCase):
    def test_process_identity_uses_ros_args(self):
        cmdline = ['/bin/foo', '--ros-args', '-r', '__node:=bar',
                   '-r', '__ns:=/robot']
        self.assertEqual(m.process_node_identity(cmdline), '/robot/bar')

    def test_process_identity_without_ros_args_is_none(self):
        self.assertIsNone(m.process_node_identity(['/bin/foo']))

    def test_match_process_prefers_full_ros_args_identity(self):
        names = {'/robot/foo', '/foo'}
        cmdline = ['/bin/foo', '--ros-args', '-r', '__node:=foo',
                   '-r', '__ns:=/robot']
        self.assertEqual(
            m.match_process_to_nodes('foo-3', cmdline, names), '/robot/foo')

    def test_match_process_falls_back_to_unique_launch_name(self):
        self.assertEqual(
            m.match_process_to_nodes('rviz2-9', ['/opt/rviz2'], {'/rviz2'}),
            '/rviz2')

    def test_match_process_does_not_guess_ambiguous_name(self):
        self.assertIsNone(m.match_process_to_nodes(
            'foo-1', ['/bin/foo'], {'/foo', '/robot/foo'}))

    def test_match_logged_node_by_logger_name(self):
        self.assertEqual(m.match_logged_node(
            'lifecycle_listener-2', {'lc_listener'},
            {'/lc_listener', '/lc_talker'}), '/lc_listener')

    def test_match_logged_node_accepts_namespaced_graph_name(self):
        self.assertEqual(m.match_logged_node(
            'x-1', {'bar'}, {'/robot/bar'}), '/robot/bar')

    def test_match_logged_node_does_not_guess_ambiguous_name(self):
        self.assertIsNone(m.match_logged_node(
            'foo-1', {'foo'}, {'/foo', '/robot/foo'}))
        self.assertIsNone(m.match_logged_node('foo-1', set(), {'/foo'}))

    def test_match_logged_node_maps_dotted_hierarchy_to_namespace(self):
        # Nav2 costmap 子节点在日志里是 ``global_costmap.global_costmap``，
        # 图里却是 ``/global_costmap/global_costmap``。
        self.assertEqual(m.match_logged_node(
            'planner_server-15', {'global_costmap.global_costmap'},
            {'/planner_server', '/global_costmap/global_costmap'}),
            '/global_costmap/global_costmap')

    def test_match_logged_node_dotted_name_must_match_full_path(self):
        self.assertIsNone(m.match_logged_node(
            'controller_server-13', {'local_costmap.global_costmap'},
            {'/global_costmap/global_costmap'}))

    def test_match_logged_nodes_returns_all_unique_matches(self):
        self.assertEqual(m.match_logged_nodes(
            {'planner_server', 'global_costmap.global_costmap'},
            {'/planner_server', '/global_costmap/global_costmap'}),
            {'/planner_server', '/global_costmap/global_costmap'})
        self.assertEqual(
            m.match_logged_nodes({'foo'}, {'/foo', '/robot/foo'}), set())

    def test_attach_processes_adds_extra_nodes_of_same_process(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(0.5, [('planner_server', '/'),
                                    ('global_costmap', '/global_costmap')])
        tracker.note_process('/planner_server', 1234, 0.1, 'planner_server-10')
        processes = {
            'planner_server-10': {
                'launch_process': 'planner_server-10',
                'pid': 1234,
                'spawn': 0.1,
                'full_name': '/planner_server',
                'exit_code': None,
                'exit_noted': False,
            },
        }
        m.attach_processes(
            tracker, {}, processes, now=9.0, t0_wall=0.0, t0_mono=0.0,
            boot_time=None, clk_tck=100.0, emit=lambda _text: None,
            log_names={'planner_server-10': {
                'planner_server', 'global_costmap.global_costmap'}})
        record = tracker.nodes['/global_costmap/global_costmap']
        self.assertEqual(record.launch_process, 'planner_server-10')
        self.assertEqual(record.pid, 1234)
        self.assertEqual(record.spawn, 0.1)

    def test_attach_processes_uses_logger_evidence_for_short_lived_node(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('other', '/')])
        processes = {
            'start_lifecycle_node.py-8': {
                'launch_process': 'start_lifecycle_node.py-8',
                'pid': 1234,
                'spawn': 4.3,
                'full_name': None,
                'exit_code': 0,
                'exit_noted': False,
            },
        }
        pending = {'start_lifecycle_node.py-8': (1234, 4.3)}
        m.attach_processes(
            tracker, pending, processes, now=5.0, t0_wall=100.0,
            t0_mono=100.0, boot_time=None, clk_tck=100.0,
            emit=lambda _text: None,
            log_names={'start_lifecycle_node.py-8': {'localization_startup'}},
            log_first={('start_lifecycle_node.py-8',
                        'localization_startup'): 104.6})
        record = tracker.nodes['/localization_startup']
        self.assertAlmostEqual(record.visible, 4.6)
        self.assertEqual(record.launch_process, 'start_lifecycle_node.py-8')
        self.assertEqual(processes['start_lifecycle_node.py-8']['full_name'],
                         '/localization_startup')
        self.assertNotIn('start_lifecycle_node.py-8', pending)

    def test_transition_event_topic_maps_to_node(self):
        self.assertEqual(
            m.transition_event_node('/map_server/transition_event'),
            '/map_server')
        self.assertEqual(
            m.transition_event_node('/robot/map_server/transition_event'),
            '/robot/map_server')
        self.assertIsNone(m.transition_event_node('/map_server'))

    def test_ignored_topics_include_shared_tf_and_infra(self):
        self.assertTrue(m.is_ignored_topic('/tf'))
        self.assertTrue(m.is_ignored_topic('/tf_static'))
        self.assertTrue(m.is_ignored_topic('/rosout'))
        self.assertFalse(m.is_ignored_topic('/scan'))

    def test_fastdds_environment_defaults_to_udp(self):
        self.assertEqual(
            m.fastdds_environment({}),
            {'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4'})
        self.assertEqual(
            m.fastdds_environment({'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp'}),
            {'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4'})

    def test_fastdds_environment_respects_existing_configuration(self):
        self.assertEqual(m.fastdds_environment(
            {'FASTDDS_BUILTIN_TRANSPORTS': 'SHM'}), {})
        self.assertEqual(m.fastdds_environment(
            {'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp'}), {})

    def test_internal_node_patterns(self):
        self.assertTrue(m.is_internal_node(
            '/transform_listener_impl_55f0a1b2'))
        self.assertTrue(m.is_internal_node('/launch_ros_1234'))
        self.assertTrue(m.is_internal_node(
            '/controller_server_rclcpp_node'))
        self.assertFalse(m.is_internal_node('/controller_server'))
        self.assertFalse(m.is_internal_node('/_ros2cli_1234'))

    def test_split_external_nodes(self):
        rows = [
            {'node': '/controller_server', 'launch_process': 'controller-1'},
            {'node': '/transform_listener_impl_ab', 'launch_process': None},
            {'node': '/external_node', 'launch_process': None},
        ]
        main_rows, external_rows = m.split_external_nodes(rows, False)
        self.assertEqual([row['node'] for row in main_rows],
                         ['/controller_server',
                          '/transform_listener_impl_ab'])
        self.assertEqual([row['node'] for row in external_rows],
                         ['/external_node'])
        self.assertEqual(m.split_external_nodes(rows, True), (rows, []))


class GraphMonitorTests(unittest.TestCase):
    class FakeProbe:
        def __init__(self):
            self.publisher_names = ['a']
            self.created = []
            self.destroyed = []

        def get_name(self):
            return 'probe'

        def get_namespace(self):
            return '/'

        def get_topic_names_and_types(self):
            return [('/x', ['std_msgs/msg/String'])]

        def get_publishers_info_by_topic(self, _topic):
            from types import SimpleNamespace
            return [SimpleNamespace(
                node_name=name, node_namespace='/',
                topic_type='std_msgs/msg/String', qos_profile=None)
                for name in self.publisher_names]

        def create_subscription(self, _cls, topic, _callback, qos):
            self.created.append((topic, qos))
            return f'sub-{len(self.created)}'

        def destroy_subscription(self, subscription):
            self.destroyed.append(subscription)

    def test_cancelled_attribution_allows_a_retry(self):
        from unittest import mock
        probe = self.FakeProbe()
        tracker = m.StartupTracker()
        tracker.observe_graph(0.0, [('a', '/')])
        monitor = m.GraphMonitor(
            probe, tracker, emit=lambda _text: None, t0_mono=0.0)
        with mock.patch.object(m, 'concrete_qos', lambda profile: profile):
            monitor.poll_topics(1.0)
        self.assertIn('/x', monitor.topic_attempted)
        probe.publisher_names = ['b']
        with mock.patch.object(m, 'concrete_qos', lambda profile: profile):
            monitor.verify_subscriptions(3.0)
        self.assertNotIn('/x', monitor.topic_attempted)
        self.assertEqual(probe.destroyed, ['sub-1'])


class LaunchRunnerStopTests(unittest.TestCase):
    def test_stop_kills_children_left_after_launch_exit(self):
        import tempfile
        import time
        pid_file = tempfile.NamedTemporaryFile(delete=False)
        pid_file.close()
        child_code = (
            'import signal,time\n'
            'signal.signal(signal.SIGINT, signal.SIG_IGN)\n'
            'signal.signal(signal.SIGTERM, signal.SIG_IGN)\n'
            'time.sleep(30)\n')
        parent_code = (
            'import subprocess,sys\n'
            f'child = subprocess.Popen([sys.executable, "-c", {child_code!r}])\n'
            f'open({pid_file.name!r}, "w").write(str(child.pid))\n')
        runner = m.LaunchRunner(
            [sys.executable, '-c', parent_code], time.monotonic())
        runner.process.wait(timeout=5)
        child_pid = int(Path(pid_file.name).read_text())
        runner.stop()
        runner.join_reader()
        deadline = time.monotonic() + 2.0
        while time.monotonic() < deadline:
            if not Path(f'/proc/{child_pid}').exists():
                break
            time.sleep(0.05)
        self.assertFalse(
            Path(f'/proc/{child_pid}').exists(),
            f'launch 子进程 {child_pid} 在 stop() 后仍存活')
        Path(pid_file.name).unlink(missing_ok=True)

    def test_stop_lets_stragglers_exit_on_sigterm_first(self):
        import tempfile
        import time
        pid_file = tempfile.NamedTemporaryFile(delete=False)
        pid_file.close()
        marker = Path(pid_file.name + '.term')
        child_code = (
            'import signal,sys,time\n'
            'def handler(_signum, _frame):\n'
            f'    open({str(marker)!r}, "w").write("sigterm")\n'
            '    sys.exit(0)\n'
            'signal.signal(signal.SIGTERM, handler)\n'
            'signal.signal(signal.SIGINT, signal.SIG_IGN)\n'
            'time.sleep(30)\n')
        parent_code = (
            'import subprocess,sys\n'
            f'child = subprocess.Popen([sys.executable, "-c", {child_code!r}])\n'
            f'open({pid_file.name!r}, "w").write(str(child.pid))\n')
        runner = m.LaunchRunner(
            [sys.executable, '-c', parent_code], time.monotonic())
        runner.process.wait(timeout=5)
        runner.stop()
        runner.join_reader()
        self.assertTrue(
            marker.exists(), '挂住的子进程没有收到 SIGTERM 优雅退出的机会')
        marker.unlink(missing_ok=True)
        Path(pid_file.name).unlink(missing_ok=True)


class SummaryTests(unittest.TestCase):
    def test_summary_counts_and_key_times(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('a', '/'), ('b', '/')])
        tracker.note_process('/a', 1, 0.5, 'a-1')
        tracker.note_process('/b', 2, 0.8, 'b-1')
        tracker.note_data(2.0, '/a', '/a/out')
        tracker.note_active(3.0, '/b', 'active')
        summary = m.summarize(tracker)
        self.assertEqual(summary['node_count'], 2)
        self.assertEqual(summary['visible_count'], 2)
        self.assertEqual(summary['ready_count'], 2)
        self.assertEqual(summary['first_spawn'], 0.5)
        self.assertEqual(summary['last_spawn'], 0.8)
        self.assertEqual(summary['all_visible'], 1.0)
        self.assertEqual(summary['last_ready'], 3.0)

    def test_all_visible_is_none_when_a_record_never_appeared(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('a', '/')])
        tracker.note_data(1.5, '/x', '/x/out')
        summary = m.summarize(tracker)
        self.assertEqual(summary['node_count'], 2)
        self.assertEqual(summary['visible_count'], 1)
        self.assertIsNone(summary['all_visible'])

    def test_last_ready_ignores_unready_nodes(self):
        tracker = m.StartupTracker()
        tracker.observe_graph(1.0, [('a', '/'), ('b', '/')])
        tracker.note_data(2.0, '/a', '/a/out')
        summary = m.summarize(tracker)
        self.assertEqual(summary['ready_count'], 1)
        self.assertEqual(summary['last_ready'], 2.0)


if __name__ == '__main__':
    unittest.main()
