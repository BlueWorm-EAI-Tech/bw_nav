#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""nav_startup_time.py —— 导航启动逐节点耗时测量工具。

在发出 ``ros2 launch`` 命令前一刻取时间零点 t0，然后用 rclpy 图接口轮询
所有 ROS 节点，记录每个节点：

* 进程启动：从 launch 日志的 ``started with pid`` 拿到 PID，再读
  ``/proc/<pid>/stat`` 的进程创建时间（约 10 ms 精度）；
* ROS 出现：节点第一次出现在 ROS 图里的时刻（含 DDS 发现延迟）；
* 就绪：最早的可用证据——生命周期 ``transition_event`` 变为 active、
  独占业务话题上收到第一条消息、或出现第一个业务 service。

所有节点都会列出，包括 tf2 listener、rviz、lifecycle manager 等内部节点。
结果写 JSON/CSV，便于多次启动横向对比。

用法::

    source /opt/ros/humble/setup.bash
    source install/setup.bash
    python3 tools/nav_startup_time.py                    # manual 单底盘命令
    python3 tools/nav_startup_time.py --profile nuc      # manual 工控机命令
    python3 tools/nav_startup_time.py --launch-arg rviz:=false
    python3 tools/nav_startup_time.py --timeout 240 --settle 20

依赖：ROS 2 Humble 的 rclpy 与 rosidl_runtime_py；其余只用标准库。
探针会与导航 launch 一样把 Fast DDS 内置传输固定为 UDPv4（用户已显式
配置或改用其他 RMW 时不覆盖），避免同机 SHM/UDP 混用拖慢节点发现。
"""

from __future__ import annotations

import argparse
import collections
import csv
import datetime
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import unicodedata
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

# ---------------------------------------------------------------------------
# manual.md 里的两条正式启动命令（参数顺序也保持一致）
# ---------------------------------------------------------------------------

MANUAL_PROFILES = {
    'single': {
        'enable_motion': 'true',
        'protocol_version': 'v3',
        'robot_version': '2.0',
        'mantis_protocol_version': 'v3_chassis',
        'baud_rate': '4000000',
        'serial_frequency': '1000',
        'rviz': 'true',
    },
    'nuc': {
        'enable_motion': 'true',
        'protocol_version': 'v3',
        'robot_version': '2.0',
        'mantis_protocol_version': 'v3',
        'port_name': '/dev/bw_chassis',
        'baud_rate': '4000000',
        'serial_frequency': '1000',
        'rviz': 'true',
    },
}

DEFAULT_PACKAGE = 'bw_fastlio_nav2'
DEFAULT_LAUNCH_FILE = 'mid360_nav2_localization.launch.py'

#: ROS 内部基础设施服务，只说明进程起来了，不代表业务接口可用。
PARAM_SERVICE_NAMES = frozenset({
    'get_parameters',
    'get_parameter_types',
    'set_parameters',
    'set_parameters_atomically',
    'describe_parameters',
    'list_parameters',
})

#: 生命周期状态服务；它们出现时节点通常还没有 active。
LIFECYCLE_SERVICE_NAMES = frozenset({'change_state', 'get_state'})


def build_launch_command(profile, overrides=(), package=DEFAULT_PACKAGE,
                         launch_file=DEFAULT_LAUNCH_FILE):
    """按 manual 参数表生成 ros2 launch 命令，overrides 按 ``k:=v`` 覆盖。"""
    if profile not in MANUAL_PROFILES:
        raise ValueError(f'未知 profile: {profile}')
    args = dict(MANUAL_PROFILES[profile])
    for item in overrides:
        key, sep, value = item.partition(':=')
        if not sep or not key:
            raise ValueError(f'launch 参数必须写成 key:=value: {item!r}')
        args[key] = value
    return ['ros2', 'launch', package, launch_file] + [
        f'{key}:={value}' for key, value in args.items()]


# Humble 的 launch 日志有两种写法，都要认：
#   [INFO] [launch]: process[foo-1]: started with pid [123]
#   [INFO] [foo-1]: process started with pid [123]
_STARTED_PID_RE = re.compile(
    r'process\[([^\]]+)\]:\s*started with pid \[(\d+)\]'
    r'|\[([^\[\]]+)\]:\s*process started with pid \[(\d+)\]')
_FINISHED_RE = re.compile(
    r'process\[([^\]]+)\]:?\s*process has finished cleanly \[pid (\d+)\]'
    r'|\[([^\[\]]+)\]:\s*process has finished cleanly \[pid (\d+)\]')
_DIED_RE = re.compile(
    r'process\[([^\]]+)\]:?\s*process has died '
    r'\[pid (\d+), exit code (-?\d+)'
    r'|\[([^\[\]]+)\]:\s*process has died '
    r'\[pid (\d+), exit code (-?\d+)')
_LAUNCH_SUFFIX_RE = re.compile(r'-\d+$')
# 进程自己打印的日志行，logger 名往往才是真正的 ROS 节点名：
#   [lifecycle_listener-2] [INFO] [1794301550.647656870] [lc_listener]: ...
_LOGGED_NODE_RE = re.compile(
    r'^\[([^\[\]]+)\]\s+\[(?:DEBUG|INFO|WARN|WARNING|ERROR|FATAL)\]\s+'
    r'\[[\d.]+\]\s+\[([^\[\]]+)\]:')


def parse_started_pid(line):
    """从 launch 日志行解析 ``(进程名, pid)``，不是启动行返回 None。"""
    match = _STARTED_PID_RE.search(line)
    if not match:
        return None
    if match.group(1) is not None:
        return match.group(1), int(match.group(2))
    return match.group(3), int(match.group(4))


def parse_process_exit(line):
    """解析 launch 进程退出行，返回 ``(进程名, pid, 退出码)``。"""
    match = _FINISHED_RE.search(line)
    if match:
        if match.group(1) is not None:
            return match.group(1), int(match.group(2)), 0
        return match.group(3), int(match.group(4)), 0
    match = _DIED_RE.search(line)
    if match:
        if match.group(1) is not None:
            return match.group(1), int(match.group(2)), int(match.group(3))
        return match.group(4), int(match.group(5)), int(match.group(6))
    return None


def parse_proc_stat(text):
    """解析 ``/proc/<pid>/stat`` 内容，返回 ``(pid, starttime_ticks)``。

    comm 字段可能包含空格和右括号，所以从最后一个 ``)`` 之后再切分。
    starttime 是整体第 22 个字段，在 ``)`` 之后是第 20 个（下标 19）。
    """
    left, rest = text.split('(', 1)
    pid = int(left.strip())
    _comm, rest = rest.rsplit(')', 1)
    fields = rest.split()
    return pid, int(fields[19])


def parse_logged_node_name(line):
    """从进程日志行解析 ``(launch 进程名, logger 节点名)``。

    只认带 ROS 时间戳和 logger 名的行，launch 自身的日志行返回 None。
    """
    match = _LOGGED_NODE_RE.match(line)
    if match is None:
        return None
    return match.group(1), match.group(2)


def strip_launch_suffix(name):
    """``laser_mapping-3`` -> ``laser_mapping``。"""
    return _LAUNCH_SUFFIX_RE.sub('', name)


def parse_ros_args(cmdline):
    """从进程命令行解析 ``(节点名, 命名空间)``；缺失的项为 None。"""
    node = None
    namespace = None
    index = 0
    while index < len(cmdline):
        token = cmdline[index]
        if token in ('-r', '--remap'):
            if index + 1 < len(cmdline):
                index += 1
                token = cmdline[index]
            else:
                break
        key, sep, value = token.partition(':=')
        if sep:
            if key == '__node':
                node = value
            elif key == '__ns':
                namespace = value
        index += 1
    return node, namespace


def full_node_name(name, namespace):
    """拼出 ``/ns/name``；name 已经是全名时原样规范化。"""
    if not name:
        return ''
    if name.startswith('/'):
        return '/' + name.lstrip('/')
    ns = (namespace or '').strip('/')
    if not ns:
        return '/' + name
    return f'/{ns}/{name}'


def is_param_service(service, node_full_name):
    """该 service 是否只是节点的内建参数服务。"""
    prefix = node_full_name.rstrip('/') + '/'
    if not service.startswith(prefix):
        return False
    return service[len(prefix):] in PARAM_SERVICE_NAMES


def format_ms(seconds):
    """秒 -> 表格里的毫秒字符串，None 显示为 ``-``。"""
    if seconds is None:
        return '-'
    return f'{seconds * 1000.0:.1f}'


#: 基础设施话题，以及 /tf、/tf_static 这种多发布者共享话题。共享话题无法把
#: 收到的消息可靠归因到某个节点，因此不作为「数据就绪」证据。
IGNORED_TOPICS = frozenset({
    '/rosout', '/rosout_agg', '/parameter_events', '/clock',
    '/tf', '/tf_static',
})

TRANSITION_SUFFIX = '/transition_event'


def is_ignored_topic(topic: str) -> bool:
    return topic in IGNORED_TOPICS


def transition_event_node(topic: str) -> Optional[str]:
    """``/ns/node/transition_event`` -> ``/ns/node``；不是该话题返回 None。"""
    if not topic.endswith(TRANSITION_SUFFIX):
        return None
    node = topic[:-len(TRANSITION_SUFFIX)]
    return node or '/'


def process_node_identity(cmdline) -> Optional[str]:
    """从进程命令行找出它声明的 ROS 全名；没有 ``__node`` 返回 None。"""
    name, namespace = parse_ros_args(cmdline)
    if not name:
        return None
    return full_node_name(name, namespace)


def match_process_to_nodes(launch_process: str, cmdline, graph_names):
    """把 launch 进程映射到 ROS 图节点；有歧义时返回 None，不猜。"""
    names = set(graph_names)
    identity = process_node_identity(cmdline)
    if identity and identity in names:
        return identity
    base = strip_launch_suffix(launch_process)
    matches = [name for name in sorted(names)
               if split_full_name(name)[0] == base]
    return matches[0] if len(matches) == 1 else None


def match_logged_nodes(logged_names, graph_names):
    """把进程日志里的每个 logger 名解析成图节点，跳过有歧义的 logger。

    简单节点的 logger 名就是节点 leaf 名；组合节点（如 Nav2 costmap
    server 的子节点）的 logger 是点号分级路径 ``global_costmap.global_costmap``，
    对应图里的 ``/global_costmap/global_costmap``。一个进程可能同时托管
    多个节点，所以逐个 logger 归因。
    """
    names = set(graph_names)
    matched = set()
    for logged in logged_names:
        logged = logged.lstrip('/')
        candidates = set()
        for name in names:
            if split_full_name(name)[0] == logged:
                candidates.add(name)
            elif name.strip('/').replace('/', '.') == logged:
                candidates.add(name)
        if len(candidates) == 1:
            matched.update(candidates)
    return matched


def match_logged_node(launch_process, logged_names, graph_names):
    """用进程日志里打印的 logger 名映射到唯一图节点；有歧义时返回 None。"""
    matches = match_logged_nodes(logged_names, graph_names)
    return next(iter(matches)) if len(matches) == 1 else None


# ---------------------------------------------------------------------------
# 节点时间线
# ---------------------------------------------------------------------------


@dataclass
class NodeRecord:
    full_name: str
    name: str
    namespace: str
    visible: Optional[float] = None
    spawn: Optional[float] = None
    pid: Optional[int] = None
    launch_process: Optional[str] = None
    first_data: Optional[float] = None
    first_data_topic: Optional[str] = None
    active: Optional[float] = None
    service_ready: Optional[float] = None
    service_name: Optional[str] = None
    lifecycle: bool = False
    exit_code: Optional[int] = None
    missing_since: Optional[float] = None
    lost: bool = False


def split_full_name(full_name: str) -> Tuple[str, str]:
    """``/robot/foo`` -> ``('foo', '/robot')``；``/foo`` -> ``('foo', '/')``。"""
    full_name = '/' + full_name.lstrip('/')
    if full_name == '/':
        return '', '/'
    namespace, _sep, name = full_name.rpartition('/')
    return name, (namespace or '/')


class StartupTracker:
    """只接收观测事件、不碰 ROS 的状态机，便于单元测试。"""

    def __init__(self) -> None:
        self.nodes: Dict[str, NodeRecord] = {}
        self.revision = 0

    def _record(self, full_name: str) -> NodeRecord:
        record = self.nodes.get(full_name)
        if record is None:
            name, namespace = split_full_name(full_name)
            record = NodeRecord(full_name, name, namespace)
            self.nodes[full_name] = record
        return record

    def observe_graph(self, now: float, nodes) -> List[str]:
        """记录本轮到场的 ``(name, namespace)``，返回首次出现的节点。"""
        seen = set()
        new_nodes = []
        for name, namespace in nodes:
            full_name = full_node_name(name, namespace)
            if not full_name:
                continue
            seen.add(full_name)
            record = self.nodes.get(full_name)
            if record is None:
                record = self._record(full_name)
                record.visible = now
                new_nodes.append(full_name)
                self.revision += 1
            else:
                if record.visible is None:
                    record.visible = now
                    self.revision += 1
                if record.missing_since is not None:
                    record.missing_since = None
                    record.lost = False
                    self.revision += 1
        for full_name, record in self.nodes.items():
            if full_name not in seen and record.missing_since is None:
                record.missing_since = now
                self.revision += 1
        return new_nodes

    def expire_missing(self, now: float, grace: float) -> None:
        """节点消失超过 grace 秒后标记为丢失。"""
        for record in self.nodes.values():
            if (record.missing_since is not None and not record.lost
                    and now - record.missing_since >= grace):
                record.lost = True
                self.revision += 1

    def note_visible(self, now: float, full_name: str) -> bool:
        """记录单个节点的首次可见时间，不把其它节点当作已消失。

        图轮询会漏掉存活时间极短的节点（如启动完生命周期就退出的
        脚本）；进程自己的日志行可以作为该节点存在过的证据。
        """
        record = self._record(full_name)
        if record.visible is not None:
            return False
        record.visible = now
        record.missing_since = None
        record.lost = False
        self.revision += 1
        return True

    def note_process(self, full_name: str, pid: int, spawn: float,
                     launch_process: str) -> None:
        record = self._record(full_name)
        if (record.pid, record.spawn, record.launch_process) != (
                pid, spawn, launch_process):
            record.pid = pid
            record.spawn = spawn
            record.launch_process = launch_process
            if (record.visible is not None and spawn is not None
                    and record.visible < spawn):
                # 节点不可能早于自己的进程出现：这是上一轮残留的 DDS
                # 发现记录，清掉后等下一轮图查询重新计时。
                record.visible = None
                record.missing_since = None
                record.lost = False
            self.revision += 1

    def note_data(self, now: float, full_name: str, topic: str) -> bool:
        record = self._record(full_name)
        if record.first_data is None or now < record.first_data:
            record.first_data = now
            record.first_data_topic = topic
            self.revision += 1
            return True
        return False

    def note_active(self, now: float, full_name: str, label: str) -> bool:
        if label != 'active':
            return False
        record = self._record(full_name)
        if record.active is None or now < record.active:
            record.active = now
            self.revision += 1
            return True
        return False

    def note_service(self, now: float, full_name: str,
                     service: str) -> bool:
        record = self._record(full_name)
        if is_param_service(service, full_name):
            return False
        prefix = full_name.rstrip('/') + '/'
        suffix = service[len(prefix):] if service.startswith(prefix) else ''
        if suffix in LIFECYCLE_SERVICE_NAMES:
            if not record.lifecycle:
                record.lifecycle = True
                self.revision += 1
            return False
        if record.service_ready is None or now < record.service_ready:
            record.service_ready = now
            record.service_name = service
            self.revision += 1
            return True
        return False

    def note_exit(self, now: float, full_name: str, code: int) -> None:
        record = self._record(full_name)
        if record.exit_code != code:
            record.exit_code = code
            self.revision += 1

    def ready_time(self, full_name: str) -> Optional[float]:
        record = self.nodes.get(full_name)
        if record is None:
            return None
        if record.lifecycle:
            candidates = [record.active, record.first_data]
        else:
            candidates = [record.active, record.first_data,
                          record.service_ready]
        candidates = [value for value in candidates if value is not None]
        return min(candidates) if candidates else None

    def ready_evidence(self, full_name: str) -> Optional[str]:
        record = self.nodes.get(full_name)
        if record is None:
            return None
        candidates = []
        if record.active is not None:
            candidates.append((record.active, 0, '生命周期 active'))
        if record.first_data is not None:
            candidates.append(
                (record.first_data, 1, f'数据 {record.first_data_topic}'))
        if not record.lifecycle and record.service_ready is not None:
            candidates.append(
                (record.service_ready, 2, f'服务 {record.service_name}'))
        if not candidates:
            return None
        return min(candidates)[2]

    def status(self, full_name: str) -> str:
        record = self.nodes.get(full_name)
        if record is None:
            return '未出现'
        ready = self.ready_time(full_name)
        if record.exit_code is not None:
            if ready is not None:
                return f'已就绪后退出({record.exit_code})'
            return f'已退出({record.exit_code})'
        if record.lost:
            return '启动后消失'
        if ready is not None:
            return '就绪'
        if record.lifecycle:
            return '未激活'
        if record.visible is not None:
            return '可见未就绪'
        return '未出现'

    def snapshot(self) -> List[dict]:
        rows = []
        for full_name, record in self.nodes.items():
            rows.append({
                'node': full_name,
                'name': record.name,
                'namespace': record.namespace,
                'pid': record.pid,
                'launch_process': record.launch_process,
                'spawn': record.spawn,
                'visible': record.visible,
                'ready': self.ready_time(full_name),
                'ready_evidence': self.ready_evidence(full_name),
                'status': self.status(full_name),
                'lifecycle': record.lifecycle,
                'data_topic': record.first_data_topic,
                'active_at': record.active,
                'service': record.service_name,
                'exit_code': record.exit_code,
            })
        rows.sort(key=lambda row: (
            row['spawn'] is None,
            row['spawn'] if row['spawn'] is not None else 0.0,
            row['visible'] is None,
            row['visible'] if row['visible'] is not None else 0.0,
            row['node'],
        ))
        return rows


#: 这些节点由 launch 进程内部创建，没有独立的 launch 进程行。
INTERNAL_PREFIXES = ('transform_listener_impl_', 'launch_ros_')
INTERNAL_SUFFIXES = ('_rclcpp_node',)


def is_internal_node(full_name: str) -> bool:
    """tf2 listener、launch 事件节点等由进程内部创建的节点。"""
    name, _namespace = split_full_name(full_name)
    return (name.startswith(INTERNAL_PREFIXES)
            or name.endswith(INTERNAL_SUFFIXES))


def split_external_nodes(rows: List[dict], include_external: bool):
    """把未映射到本次 launch 进程、也不是内部节点的行单独分出。"""
    if include_external:
        return rows, []
    main_rows, external_rows = [], []
    for row in rows:
        if row['launch_process'] is None and not is_internal_node(row['node']):
            external_rows.append(row)
        else:
            main_rows.append(row)
    return main_rows, external_rows


def summarize_rows(rows: List[dict]) -> dict:
    """汇总节点数、首/末进程启动、全部可见与末次就绪时间。"""
    spawns = [row['spawn'] for row in rows if row['spawn'] is not None]
    visibles = [row['visible'] for row in rows if row['visible'] is not None]
    readies = [row['ready'] for row in rows if row['ready'] is not None]
    return {
        'node_count': len(rows),
        'spawn_count': len(spawns),
        'visible_count': len(visibles),
        'ready_count': len(readies),
        'first_spawn': min(spawns) if spawns else None,
        'last_spawn': max(spawns) if spawns else None,
        'all_visible': (max(visibles)
                        if visibles and len(visibles) == len(rows) else None),
        'last_ready': max(readies) if readies else None,
    }


def summarize(tracker: StartupTracker) -> dict:
    return summarize_rows(tracker.snapshot())


# ---------------------------------------------------------------------------
# /proc：进程真实启动时间
# ---------------------------------------------------------------------------


def read_proc_stat(pid: int):
    """读 ``/proc/<pid>/stat``；进程不存在或格式异常返回 None。"""
    try:
        text = Path(f'/proc/{pid}/stat').read_text()
        return parse_proc_stat(text)
    except (OSError, ValueError, IndexError):
        return None


def read_cmdline(pid: int) -> List[str]:
    try:
        raw = Path(f'/proc/{pid}/cmdline').read_bytes()
    except OSError:
        return []
    return [part.decode('utf-8', 'replace')
            for part in raw.split(b'\0') if part]


def read_boot_time() -> Optional[float]:
    try:
        lines = Path('/proc/stat').read_text().splitlines()
    except OSError:
        return None
    for line in lines:
        if line.startswith('btime '):
            try:
                return float(line.split()[1])
            except (IndexError, ValueError):
                return None
    return None


def process_spawn_wall(pid: int, boot_time: Optional[float],
                       clk_tck: float) -> Optional[float]:
    """由 /proc 启动 tick 换算进程创建时的墙钟时间。"""
    parsed = read_proc_stat(pid)
    if parsed is None or boot_time is None:
        return None
    return boot_time + parsed[1] / clk_tck


class LaunchRunner:
    """拉起 ros2 launch，持续读取日志并把进程启动/退出事件排成队列。"""

    def __init__(self, command: List[str], t0_mono: float,
                 log_path: Optional[Path] = None, echo: bool = False):
        self.command = command
        self.t0_mono = t0_mono
        self.echo = echo
        self._log_handle = (
            open(log_path, 'w', encoding='utf-8', buffering=1)
            if log_path is not None else None)
        self.process = subprocess.Popen(
            command,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            start_new_session=True,
        )
        self._started: Dict[str, Tuple[int, float]] = {}
        self._exits: Dict[str, Tuple[int, int, float]] = {}
        self._log_names: Dict[str, set] = collections.defaultdict(set)
        self._log_first: Dict[Tuple[str, str], float] = {}
        self._lock = threading.Lock()
        self._tail = collections.deque(maxlen=40)
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def _read(self) -> None:
        try:
            for line in self.process.stdout:
                now = time.monotonic()
                rel = now - self.t0_mono
                text = line.rstrip('\n')
                if self._log_handle is not None:
                    self._log_handle.write(f'[{rel:9.3f}] {text}\n')
                    self._log_handle.flush()
                if self.echo:
                    print(f'[launch {rel:8.3f}s] {text}', flush=True)
                with self._lock:
                    self._tail.append(text)
                started = parse_started_pid(text)
                if started is not None:
                    with self._lock:
                        self._started[started[0]] = (started[1], now)
                    continue
                logged = parse_logged_node_name(text)
                if logged is not None:
                    with self._lock:
                        self._log_names[logged[0]].add(logged[1])
                        self._log_first.setdefault(logged, now)
                exited = parse_process_exit(text)
                if exited is not None:
                    name, pid, code = exited
                    with self._lock:
                        self._exits[name] = (pid, code, now)
        finally:
            try:
                self.process.stdout.close()
            except OSError:
                pass
            if self._log_handle is not None:
                self._log_handle.close()

    def take_started(self) -> Dict[str, Tuple[int, float]]:
        with self._lock:
            events = dict(self._started)
            self._started.clear()
            return events

    def take_exits(self) -> Dict[str, Tuple[int, int, float]]:
        with self._lock:
            events = dict(self._exits)
            self._exits.clear()
            return events

    def snapshot_log_names(self) -> Dict[str, set]:
        with self._lock:
            return {name: set(values)
                    for name, values in self._log_names.items()}

    def snapshot_log_first(self) -> Dict[Tuple[str, str], float]:
        """每个 (launch 进程, logger) 首次打印日志的绝对 monotonic 时间。"""
        with self._lock:
            return dict(self._log_first)

    def tail(self) -> List[str]:
        with self._lock:
            return list(self._tail)

    def stop(self) -> None:
        """先 SIGINT 整个进程组，再逐步升级，确保不留孤儿进程。"""
        if self.process.poll() is not None:
            self._kill_group()
            return
        for sig, wait_seconds in (
                (signal.SIGINT, 8.0),
                (signal.SIGTERM, 3.0),
                (signal.SIGKILL, 2.0)):
            try:
                os.killpg(self.process.pid, sig)
            except ProcessLookupError:
                return
            try:
                self.process.wait(timeout=wait_seconds)
            except subprocess.TimeoutExpired:
                continue
            self._kill_group()
            return

    def _kill_group(self) -> None:
        """launch 主进程已退出时，先礼后兵清掉挂住的子进程。

        先 SIGTERM 让 rclcpp 节点正常销毁 DDS 参与方，避免残留的发现
        记录在下一轮测量里被当成“启动前已存在”；仍不退出的再 SIGKILL。
        """
        for sig, wait_seconds in ((signal.SIGTERM, 1.5),
                                  (signal.SIGKILL, 0.5)):
            try:
                os.killpg(self.process.pid, sig)
            except ProcessLookupError:
                return
            deadline = time.monotonic() + wait_seconds
            while time.monotonic() < deadline:
                try:
                    os.killpg(self.process.pid, 0)
                except ProcessLookupError:
                    return
                time.sleep(0.05)

    def join_reader(self, timeout: float = 2.0) -> None:
        self._thread.join(timeout=timeout)


# ---------------------------------------------------------------------------
# ROS 图监控
# ---------------------------------------------------------------------------

#: 单个节点最多为多少个话题建一次订阅，避免异常节点拖慢探针。
MAX_SUBSCRIPTIONS_PER_NODE = 12


def fastdds_environment(environ):
    """导航 launch 把子进程固定为 Fast DDS UDPv4；探针也跟随。

    SHM 与 UDP 混用时，同机发现在本机实测会拖到十几秒，足以掩盖真实
    的启动耗时。用户显式配置过或使用其他 RMW 时不干预。
    """
    if environ.get('FASTDDS_BUILTIN_TRANSPORTS'):
        return {}
    rmw = environ.get('RMW_IMPLEMENTATION', '')
    if rmw and 'fastrtps' not in rmw and 'fastdds' not in rmw:
        return {}
    return {'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4'}


def concrete_qos(profile):
    """把 TopicEndpointInfo.qos_profile 变成可创建订阅的具体 QoS。

    DDS 上报的 profile 里 history 可能是 SYSTEM_DEFAULT，rclpy 直接拿去
    建订阅会报 ``Unknown QoS history policy``，所以这里补齐默认值。
    """
    from rclpy.qos import (QoSDurabilityPolicy, QoSHistoryPolicy,
                           QoSLivelinessPolicy, QoSProfile,
                           QoSReliabilityPolicy)

    history = profile.history
    if history in (QoSHistoryPolicy.SYSTEM_DEFAULT, QoSHistoryPolicy.UNKNOWN):
        history = QoSHistoryPolicy.KEEP_LAST
    depth = profile.depth if profile.depth and profile.depth > 0 else 10
    reliability = profile.reliability
    if reliability in (QoSReliabilityPolicy.SYSTEM_DEFAULT,
                       QoSReliabilityPolicy.UNKNOWN):
        reliability = QoSReliabilityPolicy.RELIABLE
    durability = profile.durability
    if durability in (QoSDurabilityPolicy.SYSTEM_DEFAULT,
                      QoSDurabilityPolicy.UNKNOWN):
        durability = QoSDurabilityPolicy.VOLATILE
    liveliness = profile.liveliness
    if liveliness in (QoSLivelinessPolicy.SYSTEM_DEFAULT,
                      QoSLivelinessPolicy.UNKNOWN):
        liveliness = QoSLivelinessPolicy.AUTOMATIC
    return QoSProfile(
        history=history,
        depth=depth,
        reliability=reliability,
        durability=durability,
        lifespan=profile.lifespan,
        deadline=profile.deadline,
        liveliness=liveliness,
        liveliness_lease_duration=profile.liveliness_lease_duration,
        avoid_ros_namespace_conventions=(
            profile.avoid_ros_namespace_conventions),
    )


class GraphMonitor:
    """用 rclpy 图接口发现节点，并为每个节点收集就绪证据。"""

    def __init__(self, probe, tracker: StartupTracker, emit,
                 t0_mono: float, data_enabled: bool = True,
                 ignored_nodes=()):
        self.probe = probe
        self.tracker = tracker
        self.emit = emit
        self.t0_mono = t0_mono
        self.data_enabled = data_enabled
        self.ignored_nodes = set(ignored_nodes)
        self.probe_full_name = full_node_name(
            probe.get_name(), probe.get_namespace())
        self.topic_attempted = set()
        self.subscriptions = {}
        self.subs_by_node = collections.defaultdict(list)
        self.subscription_publishers = {}
        self.lifecycle_topics = set()
        self.lifecycle_subs = []
        self.errors: List[str] = []
        self._next_verify = 0.0

    def _note_error(self, text: str) -> None:
        if len(self.errors) < 50:
            self.errors.append(text)

    def _now(self) -> float:
        return time.monotonic() - self.t0_mono

    def poll_nodes(self, now: float) -> None:
        try:
            pairs = self.probe.get_node_names_and_namespaces()
        except Exception as exc:  # rclpy 在关闭瞬间可能抛异常
            self._note_error(f'节点列表查询失败: {exc}')
            return
        visible = []
        for name, namespace in pairs:
            full_name = full_node_name(name, namespace)
            if (full_name and full_name != self.probe_full_name
                    and full_name not in self.ignored_nodes):
                visible.append((name, namespace))
        for full_name in self.tracker.observe_graph(now, visible):
            self.emit(f'节点出现  {full_name}')

    def poll_services(self, now: float) -> None:
        for full_name, record in list(self.tracker.nodes.items()):
            if record.service_ready is not None or record.lifecycle:
                continue
            try:
                services = self.probe.get_service_names_and_types_by_node(
                    record.name, record.namespace)
            except Exception:
                continue
            for service, _types in services:
                if self.tracker.note_service(now, full_name, service):
                    self.emit(f'服务出现  {full_name}  {service}')

    def poll_topics(self, now: float) -> None:
        try:
            topics = self.probe.get_topic_names_and_types()
        except Exception as exc:
            self._note_error(f'话题列表查询失败: {exc}')
            return
        for topic, types in topics:
            if topic in self.topic_attempted:
                continue
            if is_ignored_topic(topic):
                self.topic_attempted.add(topic)
                continue
            try:
                endpoints = self.probe.get_publishers_info_by_topic(topic)
            except Exception as exc:
                self._note_error(f'{topic} 发布者查询失败: {exc}')
                continue
            if not endpoints:
                continue
            event_node = transition_event_node(topic)
            if event_node is not None:
                if event_node not in self.ignored_nodes:
                    self._subscribe_lifecycle(topic, endpoints[0], event_node)
                self.topic_attempted.add(topic)
                continue
            if not self.data_enabled:
                self.topic_attempted.add(topic)
                continue
            publishers = {full_node_name(endpoint.node_name,
                                         endpoint.node_namespace)
                          for endpoint in endpoints}
            if len(publishers) != 1:
                # 共享话题无法把消息归因到单个节点，直接放弃数据证据。
                self.topic_attempted.add(topic)
                continue
            node_full_name_ = next(iter(publishers))
            if (node_full_name_ in self.ignored_nodes
                    or self.tracker.ready_time(node_full_name_) is not None):
                self.topic_attempted.add(topic)
                continue
            if (len(self.subs_by_node[node_full_name_])
                    >= MAX_SUBSCRIPTIONS_PER_NODE):
                continue
            endpoint = endpoints[0]
            type_name = endpoint.topic_type or (types[0] if types else '')
            if not type_name:
                self.topic_attempted.add(topic)
                continue
            try:
                from rosidl_runtime_py.utilities import get_message
                message_class = get_message(type_name)
            except Exception as exc:
                self._note_error(f'{topic} 类型 {type_name} 无法导入: {exc}')
                self.topic_attempted.add(topic)
                continue
            try:
                subscription = self.probe.create_subscription(
                    message_class, topic,
                    lambda _msg, node=node_full_name_, topic_name=topic:
                    self._on_data(node, topic_name),
                    concrete_qos(endpoint.qos_profile))
            except Exception as exc:
                self._note_error(f'{topic} 订阅失败: {exc}')
                self.topic_attempted.add(topic)
                continue
            key = (node_full_name_, topic)
            self.subscriptions[key] = subscription
            self.subs_by_node[node_full_name_].append(key)
            self.subscription_publishers[key] = frozenset(publishers)
            self.topic_attempted.add(topic)

    def _subscribe_lifecycle(self, topic: str, endpoint, node_full: str) -> None:
        if topic in self.lifecycle_topics:
            return
        type_name = endpoint.topic_type or 'lifecycle_msgs/msg/TransitionEvent'
        try:
            from rosidl_runtime_py.utilities import get_message
            message_class = get_message(type_name)
            subscription = self.probe.create_subscription(
                message_class, topic,
                lambda msg, node=node_full: self._on_lifecycle(msg, node),
                concrete_qos(endpoint.qos_profile))
        except Exception as exc:
            self._note_error(f'{topic} 生命周期订阅失败: {exc}')
            return
        self.lifecycle_topics.add(topic)
        self.lifecycle_subs.append(subscription)

    def _on_data(self, node_full: str, topic: str) -> None:
        if node_full in self.ignored_nodes:
            return
        if self.tracker.note_data(self._now(), node_full, topic):
            self.emit(f'首条数据  {node_full}  {topic}')

    def _on_lifecycle(self, msg, node_full: str) -> None:
        if node_full in self.ignored_nodes:
            return
        label = getattr(getattr(msg, 'goal_state', None), 'label', '')
        if self.tracker.note_active(self._now(), node_full, label):
            self.emit(f'生命周期激活  {node_full}')

    def verify_subscriptions(self, now: float) -> None:
        """话题后来出现别的发布者时，取消这个不可靠的数据归因。"""
        if now < self._next_verify:
            return
        self._next_verify = now + 2.0
        for key, expected in list(self.subscription_publishers.items()):
            node_full, topic = key
            if self.tracker.ready_time(node_full) is not None:
                continue
            try:
                endpoints = self.probe.get_publishers_info_by_topic(topic)
            except Exception:
                continue
            publishers = frozenset(
                full_node_name(endpoint.node_name, endpoint.node_namespace)
                for endpoint in endpoints)
            if publishers != expected:
                self._note_error(
                    f'{topic} 发布者变为 {sorted(publishers)}，取消数据归因')
                self._destroy(key)
                # 允许 poll_topics 之后按新的发布者重新尝试归因。
                self.topic_attempted.discard(topic)

    def _destroy(self, key) -> None:
        subscription = self.subscriptions.pop(key, None)
        if subscription is not None:
            try:
                self.probe.destroy_subscription(subscription)
            except Exception:
                pass
        node_full, _topic = key
        keys = self.subs_by_node.get(node_full)
        if keys and key in keys:
            keys.remove(key)
        self.subscription_publishers.pop(key, None)

    def cleanup(self) -> None:
        """节点已就绪或已消失后，销毁它剩下的数据订阅。"""
        for node_full in list(self.subs_by_node):
            record = self.tracker.nodes.get(node_full)
            ready = self.tracker.ready_time(node_full) is not None
            gone = record is None or record.exit_code is not None or record.lost
            if ready or gone:
                for key in list(self.subs_by_node[node_full]):
                    self._destroy(key)


# ---------------------------------------------------------------------------
# 进程 -> 节点映射
# ---------------------------------------------------------------------------


def attach_processes(tracker: StartupTracker,
                     pending_started: Dict[str, Tuple[int, float]],
                     processes: Dict[str, dict],
                     now: float, t0_wall: float, t0_mono: float,
                     boot_time: Optional[float], clk_tck: float,
                     emit, log_names=None, log_first=None) -> None:
    graph_names = set(tracker.nodes)
    used_names = {record.full_name for record in tracker.nodes.values()
                  if record.pid is not None}
    for launch_name in list(pending_started):
        pid, line_mono = pending_started[launch_name]
        info = processes.setdefault(launch_name, {
            'launch_process': launch_name,
            'pid': pid,
            'spawn': None,
            'full_name': None,
            'exit_code': None,
            'exit_noted': False,
        })
        if info['spawn'] is None:
            spawn_wall = process_spawn_wall(pid, boot_time, clk_tck)
            info['spawn'] = max(0.0, (
                spawn_wall - t0_wall if spawn_wall is not None
                else line_mono - t0_mono))
        if info['full_name'] is None:
            full_name = match_process_to_nodes(
                launch_name, read_cmdline(pid), graph_names)
            if full_name is None:
                full_name = match_logged_node(
                    launch_name, (log_names or {}).get(launch_name, ()),
                    graph_names)
            if full_name is not None and full_name not in used_names:
                info['full_name'] = full_name
                used_names.add(full_name)
                tracker.note_process(
                    full_name, pid, info['spawn'], launch_name)
                emit(f"进程启动  {launch_name} (pid {pid}) -> {full_name}")
        if info['full_name'] is not None:
            pending_started.pop(launch_name, None)
            if info['exit_code'] is not None and not info['exit_noted']:
                tracker.note_exit(
                    now, info['full_name'], info['exit_code'])
                info['exit_noted'] = True

    # 一个 launch 进程可能托管多个图节点（如 Nav2 server 与它的
    # costmap 子节点）。主节点映射完成后，按该进程日志里的其余
    # logger 名补齐同进程节点。
    for launch_name, info in processes.items():
        if info['full_name'] is None or info['spawn'] is None:
            continue
        for full_name in sorted(match_logged_nodes(
                (log_names or {}).get(launch_name, ()), graph_names)):
            if full_name in used_names:
                continue
            used_names.add(full_name)
            tracker.note_process(
                full_name, info['pid'], info['spawn'], launch_name)
            emit(f"同进程节点  {launch_name} (pid {info['pid']}) -> "
                 f"{full_name}")

    # 存活时间极短的节点可能在两次图轮询之间就退出了。进程已经退出、
    # 图里始终没捕捉到、且它只打印过一个 logger 名时，用这行日志
    # 证明节点存在并给出首次出现时间。
    for launch_name, info in processes.items():
        if info['full_name'] is not None or info['exit_code'] is None:
            continue
        logged = (log_names or {}).get(launch_name, ())
        if len(logged) != 1:
            continue
        logger_name = next(iter(logged))
        first = (log_first or {}).get((launch_name, logger_name))
        if first is None:
            continue
        full_name = '/' + logger_name.lstrip('/').replace('.', '/')
        if full_name in used_names:
            continue
        used_names.add(full_name)
        info['full_name'] = full_name
        pending_started.pop(launch_name, None)
        tracker.note_process(
            full_name, info['pid'], info['spawn'], launch_name)
        tracker.note_visible(first - t0_mono, full_name)
        emit(f"日志证据  {launch_name} (pid {info['pid']}) -> {full_name}")

    for launch_name, info in processes.items():
        if (info['full_name'] is not None
                and info['exit_code'] is not None
                and not info['exit_noted']):
            tracker.note_exit(now, info['full_name'], info['exit_code'])
            info['exit_noted'] = True


def record_exits(runner: LaunchRunner, processes: Dict[str, dict]) -> bool:
    """把 launch 退出事件并入进程表，返回是否有新事件。"""
    exits = runner.take_exits()
    for launch_name, (pid, code, _line_mono) in exits.items():
        info = processes.setdefault(launch_name, {
            'launch_process': launch_name,
            'pid': pid,
            'spawn': None,
            'full_name': None,
            'exit_code': None,
            'exit_noted': False,
        })
        info['exit_code'] = code
        if info['pid'] is None:
            info['pid'] = pid
    return bool(exits)


def gate_status(processes: Dict[str, dict], gate_name: str):
    """返回 ``(门控进程是否出现, 是否已退出)``；gate_name 为空视为已放行。"""
    if not gate_name:
        return True, True
    matched = [info for name, info in processes.items()
               if strip_launch_suffix(name) == gate_name]
    seen = bool(matched)
    exited = any(info['exit_code'] is not None for info in matched)
    return seen, exited


# ---------------------------------------------------------------------------
# 输出
# ---------------------------------------------------------------------------


def display_width(text: str) -> int:
    return sum(2 if unicodedata.east_asian_width(char) in ('W', 'F') else 1
               for char in text)


def pad(text: str, width: int) -> str:
    return text + ' ' * max(0, width - display_width(text))


def row_own_time(row: dict) -> Optional[float]:
    if row['spawn'] is None or row['ready'] is None:
        return None
    return row['ready'] - row['spawn']


def sort_rows(rows: List[dict], mode: str) -> List[dict]:
    rows = list(rows)
    if mode == 'ready':
        rows.sort(key=lambda row: (
            row['ready'] is None,
            row['ready'] if row['ready'] is not None else 0.0,
            row['node']))
    elif mode == 'name':
        rows.sort(key=lambda row: row['node'])
    return rows


def print_table(rows: List[dict]) -> None:
    headers = ['节点', '进程', 'PID', '启动(ms)', '出现(ms)', '就绪(ms)',
               '自身(ms)', '证据', '状态']
    body = []
    for row in rows:
        body.append([
            row['node'],
            row['launch_process'] or '-',
            str(row['pid']) if row['pid'] is not None else '-',
            format_ms(row['spawn']),
            format_ms(row['visible']),
            format_ms(row['ready']),
            format_ms(row_own_time(row)),
            row['ready_evidence'] or '-',
            row['status'],
        ])
    widths = [display_width(header) for header in headers]
    for cells in body:
        for index, cell in enumerate(cells):
            widths[index] = max(widths[index], display_width(cell))
    print('  '.join(pad(header, widths[index])
                    for index, header in enumerate(headers)))
    print('  '.join('-' * width for width in widths))
    for cells in body:
        print('  '.join(pad(cell, widths[index])
                        for index, cell in enumerate(cells)))


def write_reports(out_dir: Path, rows: List[dict],
                  processes: Dict[str, dict], payload: dict,
                  csv_path: Optional[Path] = None,
                  json_path: Optional[Path] = None) -> Tuple[Path, Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    csv_path = csv_path or out_dir / 'nodes.csv'
    json_path = json_path or out_dir / 'startup.json'

    with open(csv_path, 'w', encoding='utf-8-sig', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow([
            'node', 'namespace', 'launch_process', 'pid',
            'spawn_ms', 'visible_ms', 'ready_ms', 'own_ms',
            'ready_evidence', 'status', 'data_topic', 'service', 'exit_code',
        ])
        for row in rows:
            writer.writerow([
                row['node'], row['namespace'], row['launch_process'] or '',
                row['pid'] if row['pid'] is not None else '',
                format_ms(row['spawn']), format_ms(row['visible']),
                format_ms(row['ready']), format_ms(row_own_time(row)),
                row['ready_evidence'] or '', row['status'],
                row['data_topic'] or '', row['service'] or '',
                row['exit_code'] if row['exit_code'] is not None else '',
            ])

    with open(out_dir / 'processes.csv', 'w', encoding='utf-8-sig',
              newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['launch_process', 'pid', 'spawn_ms', 'node',
                         'status', 'exit_code'])
        for name, info in sorted(processes.items()):
            status = ('已入图' if info['full_name'] is not None
                      else '未出现在 ROS 图')
            writer.writerow([
                name, info['pid'] if info['pid'] is not None else '',
                format_ms(info['spawn']), info['full_name'] or '',
                status,
                info['exit_code'] if info['exit_code'] is not None else '',
            ])

    with open(json_path, 'w', encoding='utf-8') as handle:
        json.dump(payload, handle, ensure_ascii=False, indent=2)
        handle.write('\n')
    return csv_path, json_path


def build_payload(command, args, t0_wall: float, t0_mono: float,
                  rows: List[dict], summary: dict,
                  processes: Dict[str, dict], monitor: GraphMonitor,
                  runner: LaunchRunner, log_path: Optional[Path],
                  pre_existing=(), external_rows=()) -> dict:
    environment = {
        key: os.environ.get(key)
        for key in ('ROS_DISTRO', 'ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION',
                    'ROS_LOCALHOST_ONLY', 'FASTDDS_BUILTIN_TRANSPORTS')
    }
    return {
        'schema': 1,
        'created_at': datetime.datetime.now().astimezone().isoformat(
            timespec='seconds'),
        'hostname': socket.gethostname(),
        'cwd': os.getcwd(),
        'command': command,
        'profile': args.profile,
        't0_epoch': t0_wall,
        'environment': environment,
        'settings': {
            'timeout_s': args.timeout,
            'settle_s': args.settle,
            'min_runtime_s': args.min_runtime,
            'gate_node': args.gate_node,
            'data_enabled': not args.no_data,
            'include_preexisting': args.include_preexisting,
            'include_external': args.include_external,
        },
        'launch': {
            'pid': runner.process.pid,
            'exit_code': runner.process.returncode,
            'log': str(log_path) if log_path is not None else None,
        },
        'summary': summary,
        'nodes': rows,
        'external_nodes': list(external_rows),
        'pre_existing_nodes': sorted(pre_existing),
        'processes': [
            {'launch_process': name, **info}
            for name, info in sorted(processes.items())
        ],
        'subscription_errors': monitor.errors,
        'notes': [
            '时间均为相对 t0（发出 ros2 launch 前一刻）的秒数。',
            '启动=进程创建时刻；出现=节点首次进入 ROS 图；'
            '就绪=最早的 active/首条数据/业务 service 证据。',
            '/tf、/tf_static 及多发布者共享话题不作为数据就绪证据。',
            '内部节点（tf2 listener、rviz、lifecycle manager 等）全部列出。',
            '启动前已存在的节点默认不参与统计，见 pre_existing_nodes。',
        ],
    }


# ---------------------------------------------------------------------------
# 主流程
# ---------------------------------------------------------------------------


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description='测量导航启动过程中所有节点的进程启动、ROS 出现与就绪时间',
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog='''
示例:
  python3 tools/nav_startup_time.py
  python3 tools/nav_startup_time.py --profile nuc
  python3 tools/nav_startup_time.py --launch-arg rviz:=false
  python3 tools/nav_startup_time.py --timeout 240 --settle 20
  python3 tools/nav_startup_time.py --sort ready --no-data

度量口径:
  启动 = /proc 记录的进程创建时刻（launch 日志的 pid 行用于定位进程）
  出现 = 节点第一次出现在 ROS 图里的时刻
  就绪 = 最早的可用证据：生命周期 active、独占业务话题首条消息、
         或第一个业务 service；都没等到则只标记为可见。
''')
    parser.add_argument('--profile', choices=sorted(MANUAL_PROFILES),
                        default='single',
                        help='manual 里的启动参数组合（默认 single）')
    parser.add_argument('--launch-arg', action='append', default=[],
                        metavar='KEY:=VALUE',
                        help='覆盖 manual 参数，可重复；如 rviz:=false')
    parser.add_argument('--package', default=DEFAULT_PACKAGE,
                        help=f'启动包（默认 {DEFAULT_PACKAGE}）')
    parser.add_argument('--launch-file', default=DEFAULT_LAUNCH_FILE,
                        help=f'launch 文件（默认 {DEFAULT_LAUNCH_FILE}）')
    parser.add_argument('--timeout', type=float, default=180.0,
                        help='整体超时秒数（默认 180）')
    parser.add_argument('--settle', type=float, default=15.0,
                        help='状态静默多少秒后收工（默认 15）')
    parser.add_argument('--min-runtime', type=float, default=5.0,
                        help='至少测量多少秒（默认 5）')
    parser.add_argument('--gate-node', default='navigation_startup_gate',
                        help='等待该进程退出后才开始静默计时；'
                             '传空字符串可禁用（默认 navigation_startup_gate）')
    parser.add_argument('--no-data', action='store_true',
                        help='不订阅业务话题，只等生命周期/服务证据（更轻）')
    parser.add_argument('--include-preexisting', action='store_true',
                        help='把启动前就已存在的节点也纳入统计（默认忽略）')
    parser.add_argument('--include-external', action='store_true',
                        help='把未映射到本次 launch 进程的外部节点也纳入统计')
    parser.add_argument('--no-live', action='store_true',
                        help='不打印实时流水')
    parser.add_argument('--sort', choices=('spawn', 'ready', 'name'),
                        default='spawn', help='表格排序方式（默认 spawn）')
    parser.add_argument('--out-dir', default=None,
                        help='输出目录（默认 log/startup_timing/<时间戳>）')
    parser.add_argument('--json', default=None, help='JSON 路径（覆盖默认）')
    parser.add_argument('--csv', default=None, help='节点 CSV 路径（覆盖默认）')
    parser.add_argument('--no-save', action='store_true',
                        help='不写任何结果文件')
    parser.add_argument('--show-launch-output', action='store_true',
                        help='把 ros2 launch 输出实时打到终端')
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)

    if shutil.which('ros2') is None:
        print('找不到 ros2 命令：请先 source /opt/ros/humble/setup.bash '
              '和 install/setup.bash', file=sys.stderr)
        return 2
    try:
        import rclpy
        from rclpy.node import Node
    except ImportError as exc:
        print(f'无法导入 rclpy（{exc}）：请先 source ROS 与工作空间环境',
              file=sys.stderr)
        return 2

    try:
        command = build_launch_command(
            args.profile, args.launch_arg, args.package, args.launch_file)
    except ValueError as exc:
        print(f'启动参数错误: {exc}', file=sys.stderr)
        return 2

    timestamp = time.strftime('%Y%m%d_%H%M%S')
    workspace = Path(__file__).resolve().parents[1]
    out_dir = (Path(args.out_dir).expanduser() if args.out_dir
               else workspace / 'log' / 'startup_timing' / timestamp)
    if not args.no_save:
        out_dir.mkdir(parents=True, exist_ok=True)
    log_path = None if args.no_save else out_dir / 'launch.log'
    json_path = (Path(args.json).expanduser()
                 if args.json else out_dir / 'startup.json')
    csv_path = (Path(args.csv).expanduser()
                if args.csv else out_dir / 'nodes.csv')

    boot_time = read_boot_time()
    clk_tck = os.sysconf('SC_CLK_TCK') if hasattr(os, 'sysconf') else 100.0

    # ---------- 启动前先记录已存在的节点，避免旧进程污染本次结果 ----------
    for key, value in fastdds_environment(os.environ).items():
        os.environ[key] = value
    rclpy.init(args=None)
    probe = Node(f'_nav_startup_time_probe_{os.getpid()}')
    probe_full_name = full_node_name(
        probe.get_name(), probe.get_namespace())
    pre_existing = set()
    deadline = time.monotonic() + 0.5
    while time.monotonic() < deadline:
        rclpy.spin_once(probe, timeout_sec=0.05)
        try:
            pairs = probe.get_node_names_and_namespaces()
        except Exception:
            break
        for name, namespace in pairs:
            full_name = full_node_name(name, namespace)
            if full_name and full_name != probe_full_name:
                pre_existing.add(full_name)

    print('启动命令:', ' '.join(command))
    print(f'测量超时: {args.timeout:.0f}s | 静默: {args.settle:.0f}s | '
          f'门控进程: {args.gate_node or "无"}')
    if pre_existing:
        if args.include_preexisting:
            print(f'启动前已存在 {len(pre_existing)} 个节点（按参数纳入统计）')
        else:
            shown = ', '.join(sorted(pre_existing)[:8])
            suffix = ' ...' if len(pre_existing) > 8 else ''
            print(f'启动前已存在 {len(pre_existing)} 个节点，默认忽略: '
                  f'{shown}{suffix}')
    if not args.no_save:
        print('输出目录:', out_dir)
    print('-' * 100, flush=True)

    t0_mono = time.monotonic()
    t0_wall = time.time()

    def emit(text: str) -> None:
        if args.no_live:
            return
        print(f'[{time.monotonic() - t0_mono:8.3f}s] {text}', flush=True)

    tracker = StartupTracker()
    pending_started: Dict[str, Tuple[int, float]] = {}
    processes: Dict[str, dict] = {}
    stop_controller = {'stop': False, 'count': 0}
    runner = None
    monitor = None
    reason = ''
    old_handlers = {}

    try:
        try:
            runner = LaunchRunner(command, t0_mono, log_path,
                                  echo=args.show_launch_output)
        except OSError as exc:
            print(f'启动失败: {exc}', file=sys.stderr)
            return 2

        def handle_signal(_signum, _frame):
            stop_controller['count'] += 1
            stop_controller['stop'] = True
            if stop_controller['count'] >= 2:
                try:
                    os.killpg(runner.process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass

        for sig in (signal.SIGINT, signal.SIGTERM):
            old_handlers[sig] = signal.signal(sig, handle_signal)

        ignored = set() if args.include_preexisting else pre_existing
        monitor = GraphMonitor(
            probe, tracker, emit, t0_mono,
            data_enabled=not args.no_data, ignored_nodes=ignored)
        last_revision = tracker.revision
        last_change = 0.0
        next_graph = next_topics = next_services = 0.0
        launch_exit_seen = None

        while True:
            rclpy.spin_once(probe, timeout_sec=0.02)
            now = time.monotonic() - t0_mono

            if stop_controller['stop']:
                reason = '收到中断信号'
                break

            started = runner.take_started()
            if started:
                pending_started.update(started)
                last_change = now
            if record_exits(runner, processes):
                last_change = now

            if now >= next_graph:
                monitor.poll_nodes(now)
                next_graph = now + 0.1
            if now >= next_topics:
                monitor.poll_topics(now)
                next_topics = now + 0.5
            if now >= next_services:
                monitor.poll_services(now)
                next_services = now + 1.0

            attach_processes(tracker, pending_started, processes,
                             now, t0_wall, t0_mono,
                             boot_time, clk_tck, emit,
                             log_names=runner.snapshot_log_names(),
                             log_first=runner.snapshot_log_first())
            monitor.verify_subscriptions(now)
            monitor.cleanup()
            tracker.expire_missing(now, grace=3.0)

            if tracker.revision != last_revision:
                last_revision = tracker.revision
                last_change = now

            if runner.process.poll() is not None:
                if launch_exit_seen is None:
                    launch_exit_seen = now
                elif now - launch_exit_seen >= 1.0:
                    reason = f'launch 已退出（code {runner.process.returncode}）'
                    break
            if now >= args.timeout:
                reason = f'达到超时 {args.timeout:.0f}s'
                break
            gate_seen, gate_exited = gate_status(processes, args.gate_node)
            settle_allowed = not args.gate_node or not gate_seen or gate_exited
            if (now >= args.min_runtime
                    and now - last_change >= args.settle
                    and settle_allowed):
                reason = f'状态静默 {args.settle:.0f}s'
                break

        runner.join_reader()
        if runner.process.poll() is None:
            print('\n正在停止导航（SIGINT 进程组）...', flush=True)
        runner.stop()
        runner.join_reader()
    finally:
        if runner is not None:
            try:
                runner.stop()
            except Exception:
                pass
            runner.join_reader()
        try:
            probe.destroy_node()
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)

    all_rows = sort_rows(tracker.snapshot(), args.sort)
    rows, external_rows = split_external_nodes(
        all_rows, args.include_external)
    summary = summarize_rows(rows)
    all_spawns = [row['spawn'] for row in rows
                  if row['spawn'] is not None]
    all_spawns += [info['spawn'] for info in processes.values()
                   if info['spawn'] is not None]
    summary['first_spawn_all'] = min(all_spawns) if all_spawns else None
    summary['process_count'] = len(processes)
    summary['unmatched_process_count'] = sum(
        1 for info in processes.values() if info['full_name'] is None)

    print()
    print(f'测量结束：{reason}')
    print('=' * 100)
    print_table(rows)

    if external_rows:
        print()
        print(f'未关联到本次 launch 的节点 {len(external_rows)} 个'
              '（可能是外部/残留节点，未计入汇总；--include-external 可纳入）:')
        for row in external_rows:
            print(f"  出现 {format_ms(row['visible']):>10} ms  {row['node']}"
                  f"  {row['status']}")

    unmatched = [info for info in processes.values()
                 if info['full_name'] is None]
    if unmatched:
        print()
        print('未识别进程（已启动但未出现在 ROS 图）:')
        for info in sorted(unmatched,
                           key=lambda item: (item['spawn'] is None,
                                             item['spawn'] or 0.0)):
            exit_text = (f"  exit={info['exit_code']}"
                         if info['exit_code'] is not None else '')
            print(f"  {format_ms(info['spawn']):>10} ms  "
                  f"{info['launch_process']}  pid={info['pid']}{exit_text}")

    print()
    print('启动汇总:')
    print(f"  节点 {summary['node_count']} 个 | 出现 "
          f"{summary['visible_count']} | 就绪 {summary['ready_count']} | "
          f"launch 进程 {summary['process_count']} 个")
    print(f"  t0 → 首个进程启动:      "
          f"{format_ms(summary['first_spawn_all'])} ms")
    print(f"  t0 → 最后一个节点出现:   "
          f"{format_ms(summary['all_visible'])} ms")
    print(f"  t0 → 最后一个节点就绪:   "
          f"{format_ms(summary['last_ready'])} ms")
    slowest = sorted(
        (row for row in rows
         if row['spawn'] is not None and row['ready'] is not None),
        key=lambda row: row['ready'] - row['spawn'], reverse=True)[:5]
    if slowest:
        print('  自身初始化最慢:')
        for row in slowest:
            print(f"    {format_ms(row['ready'] - row['spawn']):>10} ms  "
                  f"{row['node']}  ({row['ready_evidence'] or '-'})")
    unready = [row for row in rows if row['ready'] is None]
    if unready:
        print(f"  无就绪证据的节点 {len(unready)} 个: "
              + ', '.join(row['node'] for row in unready[:10])
              + (' ...' if len(unready) > 10 else ''))

    if not args.no_save:
        payload = build_payload(
            command, args, t0_wall, t0_mono, rows, summary,
            processes, monitor, runner, log_path,
            pre_existing=pre_existing, external_rows=external_rows)
        try:
            csv_file, json_file = write_reports(
                out_dir, rows, processes, payload, csv_path, json_path)
            print(f'  结果: {csv_file}')
            print(f'        {json_file}')
            print(f'        {out_dir / "processes.csv"}')
            if log_path is not None:
                print(f'        {log_path}')
        except OSError as exc:
            print(f'  写结果失败: {exc}', file=sys.stderr)

    if runner.process.returncode not in (0, None, -signal.SIGINT,
                                         -signal.SIGTERM, -signal.SIGKILL):
        print('\nlaunch 日志末尾:', file=sys.stderr)
        for line in runner.tail():
            print('  ' + line, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
