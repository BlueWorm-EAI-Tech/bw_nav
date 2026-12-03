#!/usr/bin/env python3
"""Local ROS 2 process and Jetson telemetry monitor. See ros_monitor.md."""
import argparse
import csv
from datetime import datetime
import json
import math
import os
import platform
from pathlib import Path
import re
import shutil
import subprocess
import sys
import threading
import time
from collections import Counter
from contextlib import ExitStack

try:
    import psutil
except ImportError:
    psutil = None

DEFAULT_ALIASES = {'/laser_mapping': 'fastlio_mapping',
                   '/live_ground_obstacle_segmentation': 'laser_map_ground_grid'}


def full_name(name):
    return '/' + name.strip('/')


def process_identity(info):
    """Return explicit ROS name and conservative executable/script basenames."""
    cmd = info.get('cmdline') or []
    node = namespace = None
    if '--ros-args' in cmd:
        args = cmd[cmd.index('--ros-args') + 1:]
        if '--' in args:
            args = args[:args.index('--')]
        for arg in args:
            if arg.startswith(('__node:=', '__name:=')):
                node = arg.split(':=', 1)[1]
            elif arg.startswith('__ns:='):
                namespace = arg.split(':=', 1)[1]
    explicit = full_name((namespace or '').strip('/') + '/' + node) if node else None
    if not node and namespace and namespace.strip('/'):
        # Namespace is known but default node name is not. Block the root-name
        # fallback; an explicit --alias can still identify this executable.
        explicit = '<namespace-only>'
    # argv[0] is exact (Linux process names can be truncated). For Python,
    # include the first script argument, not arbitrary strings in the command.
    names = {Path(cmd[0]).name} if cmd else {info.get('name', '')}
    if cmd and re.fullmatch(r'python(?:\d+(?:\.\d+)*)?', Path(cmd[0]).name):
        for arg in cmd[1:]:
            if arg in ('-c', '-m', '--ros-args'):
                break
            if not arg.startswith('-'):
                names.add(Path(arg).name)
                if arg.endswith('.py'):
                    names.add(Path(arg).stem)
                break
    return explicit, names


def match_nodes(nodes, processes, aliases):
    """Ambiguous and remote/container nodes stay unresolved; never guess a PID."""
    identities = [(p['pid'], *process_identity(p)) for p in processes]
    matched, unresolved = {}, {}
    for node, count in sorted(Counter(nodes).items()):
        if count > 1:
            unresolved[node] = 'ambiguous: duplicate ROS node name'
            continue
        candidates = {pid for pid, explicit, _ in identities if explicit == node}
        if not candidates:
            executable = aliases.get(node, node.rsplit('/', 1)[-1])
            # Namespace cannot be inferred from an executable. An explicit alias
            # is the user's mapping for components/custom launch arrangements.
            candidates = {pid for pid, explicit, names in identities
                          if (node in aliases or (explicit is None and node.count('/') == 1))
                          and executable in names}
        if len(candidates) == 1:
            matched.setdefault(candidates.pop(), []).append(node)
        else:
            unresolved[node] = ('ambiguous: multiple local PIDs' if candidates
                                else 'unresolved: remote/component/name mismatch')
    return matched, unresolved


class CpuSampler:
    def __init__(self):
        self.previous = {}

    def update(self, key, created, now, user, system):
        previous = self.previous.get(key)
        self.previous[key] = (created, now, user, system)
        if previous is None or previous[0] != created or now <= previous[1]:
            return None
        du, ds = user - previous[2], system - previous[3]
        if du < 0 or ds < 0:
            return None
        elapsed = now - previous[1]
        usr, sys_pct = du / elapsed * 100, ds / elapsed * 100
        return usr, sys_pct, usr + sys_pct

    def retain(self, keys):
        self.previous = {k: v for k, v in self.previous.items() if k in keys}


def parse_tegrastats(line):
    data = {}
    for field in ('RAM', 'SWAP'):
        match = re.search(r'\b' + field + r'\s+(\d+)/(\d+)MB', line)
        if match:
            data[field.lower() + '_used_mb'] = int(match[1])
            data[field.lower() + '_total_mb'] = int(match[2])
    match = re.search(r'\bCPU\s+\[([^]]*)\]', line)
    if match:
        data['cpu'] = match[1].split(',')
    for source, target in [('GR3D_FREQ', 'gpu'), ('EMC_FREQ', 'emc')]:
        match = re.search(r'\b' + source + r'\s+(\d+)%' + r'(?:@(?:\[([\d,]+)\]|(\d+)))?', line)
        if match:
            data[target + '_pct'] = int(match[1])
            if match[2] or match[3]:
                data[target + '_mhz'] = [int(v) for v in (match[2] or match[3]).split(',')]
    temperatures = {name: float(value) for name, value in
                    re.findall(r'([\w-]+)@(-?[\d.]+)C', line)}
    if temperatures:
        data['temperatures_c'] = temperatures
    power = {name: int(value) for name, value in
             re.findall(r'\b([A-Z][A-Z0-9_]+)\s+(\d+)mW/\d+mW', line)}
    if power:
        data['power_mw'] = power
    return data


class Discovery:
    def __init__(self, interval, timeout):
        self.interval, self.timeout = interval, timeout
        self.stop = threading.Event()
        self.lock = threading.Lock()
        self.state = ([], 'ROS discovery starting', None)
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        while not self.stop.is_set():
            try:
                result = subprocess.run(['ros2', 'node', 'list'], capture_output=True,
                                        text=True, timeout=self.timeout)
                if result.returncode:
                    raise RuntimeError(' '.join(result.stderr.split())[-300:] or 'ros2 node list failed')
                nodes = [line.strip() for line in result.stdout.splitlines()
                         if line.strip().startswith('/')]
                status = ('OK' if nodes else 'No ROS nodes discovered')
                if result.stderr.strip():
                    status += ': ' + ' '.join(result.stderr.split())[-300:]
                with self.lock:
                    self.state = (nodes, status, time.monotonic())
            except (OSError, subprocess.TimeoutExpired, RuntimeError) as error:
                with self.lock:
                    # Retain last graph, explicitly labelled stale on failure.
                    self.state = (self.state[0], 'Discovery error: ' + str(error)[:300], self.state[2])
            self.stop.wait(self.interval)

    def snapshot(self):
        with self.lock:
            return self.state

    def close(self):
        self.stop.set()
        if self.thread.ident is not None:
            self.thread.join(self.timeout + 1)


class TegraStats:
    def __init__(self, executable, interval, raw_file=None):
        self.lock = threading.Lock()
        self.state = ({}, None, 'disabled')
        self.process = self.thread = None
        self.raw_file = raw_file
        if executable == 'off':
            return
        executable = shutil.which('tegrastats') if executable == 'auto' else executable
        if not executable:
            self.state = ({}, None, 'tegrastats not found (use --tegrastats PATH)')
            return
        try:
            self.process = subprocess.Popen(
                [executable, '--interval', str(max(100, round(interval * 1000)))],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, bufsize=1)
            self.state = ({}, None, 'waiting for tegrastats')
            self.thread = threading.Thread(target=self.read, daemon=True)
            self.thread.start()
        except OSError as error:
            self.state = ({}, None, str(error))

    def read(self):
        try:
            for line in self.process.stdout:
                if self.raw_file:
                    self.raw_file.write(datetime.now().astimezone().isoformat() + ' ' + line)
                    self.raw_file.flush()
                data = parse_tegrastats(line)
                with self.lock:
                    if data:
                        self.state = (data, time.monotonic(), 'OK')
                    else:
                        self.state = (self.state[0], self.state[1], line.strip()[:300])
        except (OSError, ValueError) as error:
            with self.lock:
                self.state = (self.state[0], self.state[1], str(error))
        finally:
            with self.lock:
                self.state = (self.state[0], self.state[1], 'tegrastats ended: ' + self.state[2])

    def snapshot(self, now, interval):
        with self.lock:
            data, updated, status = self.state
        age = None if updated is None else max(0, now - updated)
        if status.startswith('tegrastats ended:'):
            return {}, age, status
        if age is not None and age > max(3, interval * 3):
            return {}, age, 'STALE: ' + status
        return data, age, status

    def close(self):
        if self.process:
            if self.process.poll() is None:
                self.process.terminate()
                try:
                    self.process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=2)
            if self.thread:
                self.thread.join(timeout=2)
            self.process.stdout.close()


class ROSMonitor:
    def __init__(self, args):
        self.args = args
        self.cpu = CpuSampler()
        self.thread_cpu = CpuSampler()

    def sample(self, mapping):
        rows, live, live_threads = [], set(), set()
        for pid, nodes in mapping.items():
            row = dict(pid=pid, nodes=';'.join(nodes), status='OK')
            try:
                process = psutil.Process(pid)
                with process.oneshot():
                    created = process.create_time()
                    times = process.cpu_times()
                    usage = self.cpu.update(pid, created, time.monotonic(), times.user, times.system)
                    row.update(process=process.name(), created=created,
                               rss_mib=process.memory_info().rss / 1024**2,
                               threads=process.num_threads())
                live.add(pid)
                if usage:
                    row.update(zip(('usr_pct', 'sys_pct', 'cpu_pct'), usage))
                else:
                    row['status'] = 'warming up'
                if not self.args.no_threads:
                    try:
                        hottest = None
                        now = time.monotonic()
                        for thread in process.threads():
                            key = (pid, thread.id)
                            live_threads.add(key)
                            value = self.thread_cpu.update(key, created, now, thread.user_time, thread.system_time)
                            if value and (hottest is None or value[2] > hottest[1]):
                                hottest = (thread.id, value[2])
                        if hottest:
                            row.update(hot_tid=hottest[0], hot_thread_pct=hottest[1])
                    except (psutil.Error, OSError):
                        row['status'] += '; thread metrics unavailable'
            except (psutil.Error, OSError) as error:
                row['status'] = type(error).__name__
            rows.append(row)
        self.cpu.retain(live)
        self.thread_cpu.retain(live_threads)
        return sorted(rows, key=lambda row: row.get('cpu_pct', -1), reverse=True)


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('must be a finite positive number')
    return number


def arguments(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--interval', type=positive, default=1.0, help='sample interval in seconds (default: 1)')
    parser.add_argument('--discovery-interval', type=positive, default=10.0)
    parser.add_argument('--ros-timeout', type=positive, default=3.0)
    parser.add_argument('--duration', type=positive, help='stop after N seconds; otherwise Ctrl-C')
    parser.add_argument('--output-dir', type=Path, help='create a NEW capture directory for CSV, metadata and raw tegrastats')
    parser.add_argument('--tegrastats', default='auto', metavar='auto|off|PATH')
    parser.add_argument('--alias', action='append', default=[], metavar='/NODE=EXECUTABLE', help='exact executable basename; repeatable, including components')
    parser.add_argument('--pid', type=int, action='append', default=[], help='also monitor an explicit local PID (repeatable)')
    parser.add_argument('--no-threads', action='store_true', help='skip per-thread sampling')
    parser.add_argument('--plain', action='store_true', help='plain output, also used when Rich is unavailable')
    args = parser.parse_args(argv)
    args.aliases = dict(DEFAULT_ALIASES)
    for alias in args.alias:
        node, separator, executable = alias.partition('=')
        if not separator or not node.strip('/') or not executable or '/' in executable:
            parser.error('--alias requires /NODE=EXECUTABLE_BASENAME')
        args.aliases[full_name(node)] = executable
    if any(pid <= 0 for pid in args.pid):
        parser.error('--pid must be positive')
    return args


PROCESS_FIELDS = ['timestamp', 'elapsed_s', 'pid', 'created', 'nodes', 'process', 'usr_pct', 'sys_pct',
                  'cpu_pct', 'rss_mib', 'threads', 'hot_tid', 'hot_thread_pct', 'status']
SYSTEM_FIELDS = ['timestamp', 'elapsed_s', 'cpu_per_core_pct', 'ram_used_mib', 'ram_available_mib',
                 'swap_used_mib', 'tegrastats_age_s', 'tegrastats_status', 'tegrastats_json',
                 'discovery_status', 'discovery_age_s', 'unresolved_json', 'sample_ms']


def csv_writer(stack, directory, filename, fields):
    handle = stack.enter_context((directory / filename).open('x', newline='', buffering=1))
    writer = csv.DictWriter(handle, fieldnames=fields)
    writer.writeheader()
    return writer


def display(rows, system):
    def number(value):
        return '-' if value is None else f'{value:.1f}'
    hardware = json.loads(system['tegrastats_json'])
    lines = [f"{system['timestamp']} | CPU %: {system['cpu_per_core_pct']}",
             f"RAM {system['ram_used_mib']:.0f} MiB, available {system['ram_available_mib']:.0f} MiB | swap {system['swap_used_mib']:.0f} MiB",
             f"ROS: {system['discovery_status']} | graph age: {number(system['discovery_age_s'])} s",
             f"Jetson: {system['tegrastats_status']} | age: {number(system['tegrastats_age_s'])} s | {json.dumps(hardware, ensure_ascii=False)}",
             'PID     CPU%    USR%    SYS%   RSS MiB  Thr  HotTID:CPU%  Nodes (100% = one logical CPU)']
    for row in rows:
        lines.append(f"{row['pid']:<7} {number(row.get('cpu_pct')):>6} {number(row.get('usr_pct')):>7} "
                     f"{number(row.get('sys_pct')):>7} {number(row.get('rss_mib')):>9} "
                     f"{str(row.get('threads', '-')):>4} {row.get('hot_tid', '-')}:{number(row.get('hot_thread_pct'))} "
                     f"{row['nodes']} [{row['status']}]")
    for node, reason in json.loads(system['unresolved_json']).items():
        lines.append(f'  {node}: {reason}')
    if not rows:
        lines.append('No matched local processes yet; check ROS environment, --alias or --pid.')
    return '\n'.join(lines)


def run(args):
    if psutil is None:
        raise RuntimeError('Missing psutil. Install with: python3 -m pip install psutil')
    monitor = ROSMonitor(args)
    with ExitStack() as stack:
        process_csv = system_csv = raw_file = None
        if args.output_dir:
            args.output_dir.mkdir(parents=True, exist_ok=False)
            metadata = {'started': datetime.now().astimezone().isoformat(), 'host': platform.node(),
                        'arguments': {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()},
                        'ros_environment': {key: os.environ.get(key) for key in
                                            ('ROS_DISTRO', 'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION', 'ROS_LOCALHOST_ONLY')},
                        'cpu_units': '100% = one logical CPU; process only, no children; blank = unavailable/warmup'}
            (args.output_dir / 'metadata.json').write_text(json.dumps(metadata, indent=2) + '\n')
            process_csv = csv_writer(stack, args.output_dir, 'processes.csv', PROCESS_FIELDS)
            system_csv = csv_writer(stack, args.output_dir, 'system.csv', SYSTEM_FIELDS)
            raw_file = stack.enter_context((args.output_dir / 'tegrastats.log').open('x', buffering=1))
        tegra = TegraStats(args.tegrastats, args.interval, raw_file)
        stack.callback(tegra.close)
        discovery = Discovery(args.discovery_interval, args.ros_timeout)
        stack.callback(discovery.close)
        discovery.thread.start()
        live = None
        if not args.plain and sys.stdout.isatty():
            try:
                from rich.live import Live
                live = stack.enter_context(Live('', auto_refresh=False))
            except ImportError:
                pass
        psutil.cpu_percent(percpu=True)  # prime system counters
        started = time.monotonic()
        first = True
        while args.duration is None or time.monotonic() - started < args.duration:
            tick = time.monotonic()
            nodes, discovery_status, graph_time = discovery.snapshot()
            processes = [p.info for p in psutil.process_iter(['pid', 'name', 'cmdline'])]
            mapping, unresolved = match_nodes(nodes, processes, args.aliases)
            for pid in args.pid:
                mapping.setdefault(pid, [f'<explicit PID {pid}>'])
            rows = monitor.sample(mapping)
            hardware, age, hardware_status = tegra.snapshot(time.monotonic(), args.interval)
            ram, swap = psutil.virtual_memory(), psutil.swap_memory()
            per_core = psutil.cpu_percent(percpu=True)
            timestamp = datetime.now().astimezone().isoformat(timespec='milliseconds')
            system = dict(timestamp=timestamp, elapsed_s=round(tick - started, 3),
                          cpu_per_core_pct=json.dumps([] if first else per_core),
                          ram_used_mib=ram.used / 1024**2, ram_available_mib=ram.available / 1024**2,
                          swap_used_mib=swap.used / 1024**2, tegrastats_age_s=age,
                          tegrastats_status=hardware_status, tegrastats_json=json.dumps(hardware),
                          discovery_status=discovery_status,
                          discovery_age_s=None if graph_time is None else max(0, tick - graph_time),
                          unresolved_json=json.dumps(unresolved), sample_ms=round((time.monotonic() - tick) * 1000, 2))
            first = False
            if process_csv:
                for row in rows:
                    process_csv.writerow(dict(row, timestamp=timestamp, elapsed_s=system['elapsed_s']))
                system_csv.writerow(system)
            text = display(rows, system)
            if live:
                from rich.text import Text
                live.update(Text(text), refresh=True)
            else:
                print(text, flush=True)
            remaining = args.interval - (time.monotonic() - tick)
            if args.duration:
                remaining = min(remaining, args.duration - (time.monotonic() - started))
            if remaining > 0:
                time.sleep(remaining)


def main():
    args = arguments()
    try:
        run(args)
    except KeyboardInterrupt:
        print('\nStopped; capture files closed.', file=sys.stderr)
    except (OSError, RuntimeError) as error:
        print(f'ros_monitor: {error}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
