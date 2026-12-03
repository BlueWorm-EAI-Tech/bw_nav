import importlib.util
from pathlib import Path
import unittest
import csv
import json
import os
import subprocess
import sys
import tempfile
import time

SPEC = importlib.util.spec_from_file_location('ros_monitor', Path(__file__).parents[1] / 'ros_monitor.py')
m = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(m)


class MonitorTests(unittest.TestCase):
    def test_explicit_namespace_and_no_substring_matching(self):
        processes = [
            {'pid': 10, 'name': 'python3', 'cmdline': ['python3', '/tmp/controller_server_debug.py']},
            {'pid': 11, 'name': 'controller_server', 'cmdline': ['/opt/controller_server', '--ros-args', '-r', '__node:=controller_server', '-r', '__ns:=/robot']},
        ]
        matched, unresolved = m.match_nodes(['/robot/controller_server', '/controller_server'], processes, {})
        self.assertEqual(matched, {11: ['/robot/controller_server']})
        self.assertIn('/controller_server', unresolved)

    def test_ambiguous_processes_are_not_guessed(self):
        processes = [{'pid': p, 'name': 'foo', 'cmdline': ['/bin/foo']} for p in (11, 12)]
        matched, unresolved = m.match_nodes(['/foo'], processes, {})
        self.assertFalse(matched)
        self.assertIn('ambiguous', unresolved['/foo'])

    def test_aliases_and_shared_pid(self):
        processes = [{'pid': 12, 'name': 'component_container', 'cmdline': ['/bin/component_container']}]
        matched, unresolved = m.match_nodes(['/a', '/b'], processes, {'/a': 'component_container', '/b': 'component_container'})
        self.assertEqual(matched, {12: ['/a', '/b']})
        self.assertFalse(unresolved)

    def test_cpu_deltas_not_lifetime_ratio_and_pid_reuse(self):
        sampler = m.CpuSampler()
        self.assertIsNone(sampler.update(1, 100, 10, 20, 80))
        self.assertEqual(sampler.update(1, 100, 12, 23, 81), (150.0, 50.0, 200.0))
        self.assertIsNone(sampler.update(1, 200, 13, 1, 0))

    def test_orin_multi_gpc_and_offline_cores(self):
        raw = 'RAM 2345/7620MB (lfb 2x4MB) SWAP 12/3810MB (cached 0MB) CPU [12%@729,off,100%@1510] EMC_FREQ 25%@2133 GR3D_FREQ 45%@[918,918] cpu@52.5C VDD_IN 7200mW/7000mW'
        data = m.parse_tegrastats(raw)
        self.assertEqual(data['ram_used_mb'], 2345)
        self.assertEqual(data['gpu_pct'], 45)
        self.assertEqual(data['gpu_mhz'], [918, 918])
        self.assertEqual(data['temperatures_c']['cpu'], 52.5)
        self.assertEqual(data['cpu'], ['12%@729', 'off', '100%@1510'])
        self.assertEqual(data['power_mw']['VDD_IN'], 7200)

    def test_missing_telemetry_is_unknown_not_zero(self):
        self.assertEqual(m.parse_tegrastats('unrecognized output'), {})
        self.assertNotIn('gpu_pct', m.parse_tegrastats('RAM 10/100MB'))
        self.assertEqual(m.parse_tegrastats('GR3D_FREQ 0%')['gpu_pct'], 0)

    def test_namespace_only_remap_does_not_match_root_node(self):
        matched, unresolved = m.match_nodes(['/foo'], [{'pid': 1, 'name': 'foo',
            'cmdline': ['/bin/foo', '--ros-args', '-r', '__ns:=/robot']}], {})
        self.assertFalse(matched)
        self.assertIn('/foo', unresolved)

    def test_stopped_telemetry_is_not_current(self):
        tegra = m.TegraStats('off', 1)
        tegra.state = ({'gpu_pct': 99}, time.monotonic(), 'tegrastats ended: OK')
        data, age, status = tegra.snapshot(time.monotonic(), 1)
        self.assertEqual(data, {})
        self.assertIn('ended', status)

    def test_duplicate_ros_names_are_unresolved(self):
        matched, unresolved = m.match_nodes(['/foo', '/foo'],
            [{'pid': 1, 'name': 'foo', 'cmdline': ['/bin/foo']}], {})
        self.assertFalse(matched)
        self.assertIn('duplicate', unresolved['/foo'])

    def test_stale_telemetry_not_reported_as_current(self):
        tegra = m.TegraStats('off', 1)
        tegra.state = ({'gpu_pct': 99}, time.monotonic() - 10, 'OK')
        data, age, status = tegra.snapshot(time.monotonic(), 1)
        self.assertEqual(data, {})
        self.assertGreater(age, 9)
        self.assertIn('STALE', status)

    def test_missing_hardware_tool_does_not_abort(self):
        tegra = m.TegraStats('/nonexistent/ros_monitor_tegrastats', 1)
        data, age, status = tegra.snapshot(time.monotonic(), 1)
        self.assertEqual(data, {})
        self.assertIsNone(age)
        self.assertIn('No such file', status)
        tegra.close()

    def test_cli_capture_and_tegrastats_child_cleanup(self):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            # Stand-in for hardware: exercise the actual pipe, parser, log and
            # child lifecycle without requiring an Orin or ROS installation.
            tegra = root / 'tegrastats'
            tegra.write_text('#!' + sys.executable + '\nimport os, time\n'
                + 'from pathlib import Path\n'
                + 'Path(' + repr(str(root / 'pid')) + ').write_text(str(os.getpid()))\n'
                + 'while True:\n'
                + ' print("RAM 2345/7620MB CPU [12%@729,off] GR3D_FREQ 45%@[918,918]", flush=True)\n'
                + ' time.sleep(0.05)\n')
            tegra.chmod(0o755)
            ros = root / 'ros2'
            ros.write_text('#!' + sys.executable + '\nprint("/fixture")\n')
            ros.chmod(0o755)
            output = root / 'capture'
            command = [sys.executable, str(Path(m.__file__)), '--plain', '--duration', '0.8',
                       '--interval', '0.1', '--pid', str(os.getpid()), '--output-dir', str(output),
                       '--tegrastats', str(tegra)]
            result = subprocess.run(command, capture_output=True, text=True,
                env=dict(os.environ, PATH=str(root)), timeout=5)
            self.assertEqual(result.returncode, 0, result.stderr)
            with (output / 'processes.csv').open() as handle:
                rows = list(csv.DictReader(handle))
            self.assertGreaterEqual(len(rows), 3)
            self.assertEqual(rows[0]['cpu_pct'], '')
            self.assertNotEqual(rows[-1]['cpu_pct'], '')
            self.assertGreater(float(rows[-1]['rss_mib']), 0)
            with (output / 'system.csv').open() as handle:
                system = list(csv.DictReader(handle))
            self.assertEqual(json.loads(system[-1]['tegrastats_json'])['gpu_pct'], 45)
            self.assertIn('/fixture', json.loads(system[-1]['unresolved_json']))
            self.assertTrue((output / 'tegrastats.log').read_text())
            self.assertFalse(m.psutil.pid_exists(int((root / 'pid').read_text())))
            # Existing captures must not be silently overwritten.
            again = subprocess.run(command, capture_output=True, text=True, timeout=5)
            self.assertNotEqual(again.returncode, 0)
            self.assertIn('File exists', again.stderr)

    def test_hung_ros_discovery_is_bounded_and_display_continues(self):
        with tempfile.TemporaryDirectory() as temporary:
            ros = Path(temporary) / 'ros2'
            ros.write_text('#!' + sys.executable + '\nimport time\ntime.sleep(10)\n')
            ros.chmod(0o755)
            result = subprocess.run([sys.executable, str(Path(m.__file__)), '--plain',
                '--duration', '0.5', '--interval', '0.1', '--ros-timeout', '0.1',
                '--tegrastats', 'off', '--pid', str(os.getpid())],
                env=dict(os.environ, PATH=temporary), capture_output=True, text=True, timeout=3)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('Discovery error:', result.stdout)
            self.assertIn('timed out', result.stdout)
            self.assertGreaterEqual(result.stdout.count('RAM '), 3)


if __name__ == '__main__':
    unittest.main()
