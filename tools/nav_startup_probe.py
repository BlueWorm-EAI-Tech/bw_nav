#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""nav_startup_probe.py —— 导航启动逐节点耗时探针。

统计口径（关键：节点拿到可用证据才算启动完成）
===============================================================================
* 【出现】  节点第一次出现在 ROS 图里的时刻。受 DDS 发现延迟影响，通常 <100 ms。
* 【就绪】  节点真正可用的时刻：
            - 普通节点：它自己发布的某个话题上收到了第一条消息；
            - 服务型节点（纯服务/动作、GUI、按需才发布数据）：它自己的某个
              service server 出现在图里的时刻；只有内建参数服务的记「节点存活」；
            - 生命周期节点（nav2 的 map_server / costmap / controller_server ...）：
              收到 transition_event 里 goal_state == "active" 的时刻，同时记录
              是否已经出数据。nav2 里「激活」就是「可用」，未激活的节点即使
              存在于图里也不会发布任何数据。
* 【自身】  就绪 - 出现 ≈ 节点进程内部初始化耗时（不含 ros2 launch 自身的开销）。

  判定细节：
  - 「数据」只认节点自己发布的话题；/rosout、/parameter_events、/clock、
    */transition_event 这些基础设施话题不算。
  - 共享话题（/tf、/scan、/map ...）在节点出现前就有数据在流，只认该节点
    出现之后收到的第一条消息，不会把别的发布者的消息算到它头上。
  - 生命周期节点优先用 transition_event；万一订阅晚于激活、事件漏抓，
    会调 <节点>/get_state 服务兜底（表格里记为 active(service)）。
  - 没有数据可等的节点用 service server 兜底：本节点自己的业务服务（不是
    get_parameters 等内建参数服务）出现即「服务就绪」；只有内建参数服务的，
    记「节点存活」（进程已起，业务接口未验证）。服务证据只在节点长时间没有
    数据时才采用，不会改变数据/生命周期节点的就绪时间。
  - 生命周期节点不参与服务兜底：没激活、也没出数据，就是没就绪。
  - 判定每轮重算，不封口：先判「未发布数据」的节点后来出数据了，会升级为
    「数据就绪」，就绪时间仍按第一条数据算。

时间零点 t0
===============================================================================
* launch 模式：执行启动命令的那一瞬间（包含 ros2 launch 的 python 启动开销）。
* attach 模式：第一个节点出现的瞬间（适合「先开探针，再在别的终端启动导航」）。
  也可以用 --t0 launch 强制用探针启动时刻。

用法
===============================================================================
  # 1) 由探针拉起导航（推荐，t0 最准）
  source install/setup.bash
  python3 tools/nav_startup_probe.py -- \
      ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py

  # 2) 附加模式：先开探针，再在另一个终端启动导航
  python3 tools/nav_startup_probe.py --attach
  #    省略 --attach 也可以（不给启动命令时默认就是附加模式）
  python3 tools/nav_startup_probe.py --sort ready

  # 3) 只看结果、不要实时行；并把结果存到指定目录
  python3 tools/nav_startup_probe.py --attach --no-live --out-dir /tmp/nav_startup

输出
===============================================================================
* 终端实时打印「节点就绪」流水 + 最终表格（按出现时间排序，--sort ready 可按就绪时间排）
* 自动保存 JSON（完整数据，便于多次启动对比）和 CSV（节点级表格，--csv 指定路径）
* 表格列：节点 / 出现 / 就绪 / 自身 / 数据/服务 / 频率 / 状态，时间单位 ms
* launch 的输出默认写进同一目录的 nav_launch_*.log，失败时自动打印末尾若干行。

性能
===============================================================================
所有话题都用 raw 回调订阅（只数消息、不反序列化），点云/图像这类大消息不会
拖慢探针；只有生命周期事件会解析内容。

依赖：ros2 humble 的 rclpy / rosidl_runtime_py（source 过 ROS 环境即可）。
"""

from __future__ import annotations

import argparse
import collections
import csv
import json
import os
import shlex
import signal
import subprocess
import sys
import tempfile
import time
import unicodedata
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Set, Tuple

# ---------------------------------------------------------------------------
# 常量
# ---------------------------------------------------------------------------

#: 这些话题是 ROS 基础设施，不是「业务数据」，不能用来判定节点就绪。
DENY_TOPICS = frozenset({"/rosout", "/rosout_agg", "/parameter_events", "/clock"})

#: 生命周期事件话题，用于判定 active，不参与「数据就绪」。
TRANSITION_SUFFIX = "/transition_event"

#: ROS 2 内建参数服务（相对节点全名的后缀）。它们只说明节点进程起来了，
#: 不代表业务接口可用，所以只作为「节点存活」的兜底证据。
PARAM_SERVICE_SUFFIXES = frozenset(
    {
        "/get_parameters",
        "/get_parameter_types",
        "/set_parameters",
        "/set_parameters_atomically",
        "/describe_parameters",
        "/list_parameters",
    }
)

#: 纯 ROS 内部节点（tf2 监听器、launch 事件节点、nav2 action client 包装节点），
#: 默认不显示，--all 可以看到它们。
INTERNAL_PREFIXES = ("transform_listener_impl_", "launch_ros_", "_ros2cli_", "ros2cli_")
INTERNAL_SUFFIXES = ("_rclcpp_node",)

STATUS_ZH = {
    "waiting": "等待判定",
    "data": "数据就绪",
    "active": "生命周期激活",
    "active_data": "激活+数据",
    "service": "服务就绪",
    "alive": "节点存活",
    "no_topic": "无数据话题",
    "silent": "未发布数据",
    "lost": "启动后退出",
    "timeout": "超时未就绪",
    "pre": "启动前已存在",
}

#: 判定为「已结束」的状态，用于决定何时收工。
FINAL_STATUSES = frozenset(
    {
        "data",
        "active",
        "active_data",
        "service",
        "alive",
        "no_topic",
        "silent",
        "lost",
    }
)


# ---------------------------------------------------------------------------
# 小工具
# ---------------------------------------------------------------------------


def node_key(name: str, namespace: str) -> str:
    """(name, namespace) -> '/ns/name'。"""
    ns = (namespace or "").rstrip("/")
    return f"{ns}/{name}" if ns else f"/{name}"


def is_meta_topic(topic: str) -> bool:
    return topic in DENY_TOPICS or topic.endswith(TRANSITION_SUFFIX)


def is_internal_node(name: str) -> bool:
    if name.startswith(INTERNAL_PREFIXES):
        return True
    return any(name.endswith(suffix) for suffix in INTERNAL_SUFFIXES)


def display_width(text: str) -> int:
    """终端显示宽度：中日韩全角字符按 2 列算。"""
    return sum(2 if unicodedata.east_asian_width(ch) in ("W", "F") else 1 for ch in text)


def pad(text: str, width: int) -> str:
    return text + " " * max(0, width - display_width(text))


def fmt_ms(value: Optional[float]) -> str:
    return "-" if value is None else f"{value * 1000.0:.0f}"


def prepare_ros_log_dir() -> Optional[str]:
    """~/.ros/log 不可写时（只读挂载 / 沙箱）切到临时目录，避免 rclpy 起不来。"""
    configured = os.environ.get("ROS_LOG_DIR")
    candidates = [configured] if configured else [
        os.path.join(os.path.expanduser("~"), ".ros", "log")
    ]
    for path in candidates:
        try:
            os.makedirs(path, exist_ok=True)
            with tempfile.TemporaryFile(dir=path):
                pass
            return None
        except OSError:
            continue
    fallback = os.path.join(tempfile.gettempdir(), "nav_startup_probe_logs")
    os.makedirs(fallback, exist_ok=True)
    os.environ["ROS_LOG_DIR"] = fallback
    return fallback


# ---------------------------------------------------------------------------
# 数据结构
# ---------------------------------------------------------------------------


@dataclass
class TopicState:
    name: str
    type_str: str = ""
    #: 发布者 key -> QoSProfile
    publishers: Dict[str, Any] = field(default_factory=dict)
    first_rx: Optional[float] = None
    last_rx: Optional[float] = None
    count: int = 0
    #: 最近若干条消息的到达时刻：共享话题在节点出现前就在出数据，
    #: 需要用它找到「该节点出现之后」的第一条消息。
    rx_times: Any = field(default_factory=lambda: collections.deque(maxlen=256))
    subscription: Any = None
    failed: bool = False

    @property
    def shared(self) -> bool:
        return len(self.publishers) > 1

    def rate_hz(self) -> Optional[float]:
        if self.count < 2 or self.first_rx is None or self.last_rx is None:
            return None
        span = self.last_rx - self.first_rx
        if span <= 1e-6:
            return None
        return (self.count - 1) / span


@dataclass
class NodeState:
    key: str
    name: str
    namespace: str
    appear: float
    topics: Set[str] = field(default_factory=set)
    ready: Optional[float] = None
    data_topic: Optional[str] = None
    data_time: Optional[float] = None
    status: str = "waiting"
    lifecycle: bool = False
    active: Optional[float] = None
    transitions: List[Tuple[str, float]] = field(default_factory=list)
    lost_at: Optional[float] = None
    missing_since: Optional[float] = None
    #: 节点自己的 service server：服务名 -> 首次在图中看到的时刻。
    services: Dict[str, float] = field(default_factory=dict)
    #: 服务兜底判定实际采用的证据（业务服务 / 仅内建参数服务）。
    service: Optional[str] = None
    service_kind: Optional[str] = None
    service_time: Optional[float] = None
    #: 已播报过的状态（状态变化时再播报一次）
    reported: Optional[str] = None


# ---------------------------------------------------------------------------
# 探针主体
# ---------------------------------------------------------------------------


class StartupProbe:
    def __init__(self, args: argparse.Namespace, launch_cmd: List[str]) -> None:
        self.args = args
        self.launch_cmd = launch_cmd

        self.t0 = time.monotonic()
        self.t0_wall = time.time()
        self.first_appear: Optional[float] = None
        self.last_new_node = self.t0

        self.nodes: Dict[str, NodeState] = {}
        self.topics: Dict[str, TopicState] = {}
        self.preexisting: Set[str] = set()
        self.self_key = ""

        self.node: Any = None
        self.child: Optional[subprocess.Popen] = None
        self.child_log_handle: Any = None
        self.child_log_path: Optional[str] = None
        self.child_exit_at: Optional[float] = None
        self.stop_reason = ""
        self._msg_cache: Dict[str, Any] = {}
        #: 生命周期节点 -> get_state 客户端（过渡事件漏抓时用它兜底查状态）
        self._state_clients: Dict[str, Any] = {}
        self._state_queries: Dict[str, float] = {}
        self._failed_types: Set[str] = set()
        self._scan_dt = max(0.05, args.scan_period)
        #: 节点名扫描比话题扫描快一倍，保证「出现」时刻足够细。
        self._name_period = max(0.05, self._scan_dt / 2.0)
        self._topic_period = self._scan_dt
        #: 节点出现后多久仍没有任何发布话题，就认为它没有「数据话题」。
        self._topic_grace = max(args.topic_grace, 3.0 * self._scan_dt)

    # -- ROS 初始化 --------------------------------------------------------

    def setup_ros(self) -> None:
        import rclpy
        from rclpy.signals import SignalHandlerOptions

        self._rclpy = rclpy
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        self.node = rclpy.create_node("nav_startup_probe")
        self.self_key = node_key(
            self.node.get_name(), self.node.get_namespace()
        )
        if self.args.attach:
            # 已经在跑的节点不是「本次启动」，只记录，不参与统计。
            # 刚 create_node 时图缓存是空的，直接扫会把已经存在的节点也算成新启动的，
            # 所以先空转一小会儿（顺带把发现结果收集起来），再拍快照。
            print(
                f"等待 {self.args.attach_settle:.1f}s 完成节点发现，"
                f"请在这之后启动导航 ..."
            )
            deadline = time.monotonic() + self.args.attach_settle
            while time.monotonic() < deadline:
                self._rclpy.spin_once(self.node, timeout_sec=0.05)
                for name, ns in self.node.get_node_names_and_namespaces():
                    key = node_key(name, ns)
                    if key != self.self_key:
                        self.preexisting.add(key)
            print(f"启动前已存在 {len(self.preexisting)} 个节点（不参与统计）")

    def start_child(self) -> None:
        if not self.launch_cmd:
            return
        print("启动命令: " + " ".join(shlex.quote(part) for part in self.launch_cmd))
        print(f"时间零点: {time.strftime('%Y-%m-%d %H:%M:%S')} (t0)")
        if self.args.show_launch_output:
            self.child = subprocess.Popen(self.launch_cmd, start_new_session=True)
        else:
            os.makedirs(self.args.out_dir, exist_ok=True)
            stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(self.t0_wall))
            self.child_log_path = os.path.join(
                self.args.out_dir, f"nav_launch_{stamp}.log"
            )
            self.child_log_handle = open(self.child_log_path, "w", encoding="utf-8")
            self.child = subprocess.Popen(
                self.launch_cmd,
                stdout=self.child_log_handle,
                stderr=subprocess.STDOUT,
                start_new_session=True,
                text=True,
            )
            print(f"launch 输出: {self.child_log_path}")
        print("-" * 78, flush=True)

    # -- 图扫描 ------------------------------------------------------------

    def refresh_nodes(self, now: float) -> None:
        pairs = self.node.get_node_names_and_namespaces()
        seen: Set[str] = set()
        for name, ns in pairs:
            key = node_key(name, ns)
            if key == self.self_key:
                continue
            seen.add(key)
            state = self.nodes.get(key)
            if state is None:
                if key in self.preexisting:
                    continue
                state = NodeState(key=key, name=name, namespace=ns or "/", appear=now)
                self.nodes[key] = state
                self.last_new_node = now
                if self.first_appear is None:
                    self.first_appear = now
                if self.args.live:
                    print(
                        f"[{now - self._base():7.2f}s] + {key} 出现", flush=True
                    )
            state.missing_since = None

        for key, state in self.nodes.items():
            if key in seen:
                if state.lost_at is not None:
                    # 节点又回来了（重启 / DDS 抖动）：撤销「已退出」。
                    state.lost_at = None
                    state.missing_since = None
                    if state.ready is None:
                        state.status = "waiting"
                        state.reported = None
                continue
            if state.lost_at is not None:
                continue
            if state.missing_since is None:
                state.missing_since = now
            elif now - state.missing_since > 1.5:
                # DDS 发现抖动很常见，连续 1.5 s 看不到才认为退出。
                state.lost_at = now

    def refresh_topics(self, now: float) -> None:
        topic_types = dict(self.node.get_topic_names_and_types())

        for topic, types in topic_types.items():
            state = self.topics.get(topic)
            if state is None:
                state = TopicState(name=topic, type_str=self._pick_type(types))
                self.topics[topic] = state

            try:
                infos = self.node.get_publishers_info_by_topic(topic)
            except Exception:  # topic 刚消失 / 图缓存竞态
                infos = []
            state.publishers = {
                node_key(info.node_name, info.node_namespace): info.qos_profile
                for info in infos
            }
            if state.subscription is None and not state.failed:
                self._subscribe(state)

        # 反查：节点 -> 它发布的话题；同时识别生命周期节点。
        for state in self.nodes.values():
            state.topics.clear()
        for topic, topic_state in self.topics.items():
            for key in topic_state.publishers:
                owner = self.nodes.get(key)
                if owner is not None:
                    owner.topics.add(topic)
            if topic.endswith(TRANSITION_SUFFIX):
                owner = self.nodes.get(topic[: -len(TRANSITION_SUFFIX)])
                if owner is not None and topic_state.type_str.startswith("lifecycle_msgs"):
                    owner.lifecycle = True

    def refresh_services(self, now: float) -> None:
        """扫描每个节点自己的 service server，给「没有数据可等」的节点留证据。

        get_service_names_and_types_by_node 会返回该节点全部服务（含
        get_parameters 等内建参数服务）。节点刚好在扫描间隙消失时会抛
        NodeNameNonExistentError，跳过即可。
        """
        for state in self.nodes.values():
            if state.ready is not None or state.lost_at is not None:
                continue
            try:
                services = self.node.get_service_names_and_types_by_node(
                    state.name, state.namespace
                )
            except Exception:  # 节点在扫描间隙消失 / 图缓存竞态
                continue
            for service, _types in services:
                state.services.setdefault(service, now)

    def _pick_type(self, types: List[str]) -> str:
        for type_str in types:
            if type_str.startswith("lifecycle_msgs/msg/TransitionEvent"):
                return type_str
        return types[0] if types else ""

    def _subscribe(self, state: TopicState) -> None:
        """给话题建订阅：收到第一条消息即为「该话题开始出数据」。"""
        if not state.type_str or not state.publishers:
            return
        cls = self._msg_cache.get(state.type_str)
        if cls is None:
            if state.type_str in self._failed_types:
                state.failed = True
                return
            try:
                from rosidl_runtime_py.utilities import get_message

                cls = get_message(state.type_str)
            except Exception as exc:  # 自定义消息没装 / 没 source
                self._failed_types.add(state.type_str)
                state.failed = True
                print(
                    f"[warn] 话题 {state.name} 类型 {state.type_str} 无法加载（{exc}），"
                    f"该话题不参与判定",
                    file=sys.stderr,
                )
                return
            self._msg_cache[state.type_str] = cls

        qos = self._make_qos(state)
        # 除了生命周期事件，其它话题一律用 raw 回调：只关心「有没有数据」，
        # 不反序列化，点云/图像这类大消息不会拖慢探针。
        raw = not state.name.endswith(TRANSITION_SUFFIX)
        try:
            state.subscription = self.node.create_subscription(
                cls,
                state.name,
                lambda msg, topic=state.name: self._on_message(topic, msg),
                qos,
                raw=raw,
            )
        except Exception as exc:
            state.failed = True
            print(
                f"[warn] 订阅 {state.name} 失败（{exc}），该话题不参与判定",
                file=sys.stderr,
            )

    @staticmethod
    def _make_qos(state: TopicState) -> Any:
        """按发布者 QoS 取并集，保证能匹配上（否则 best_effort 传感器话题收不到）。"""
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )

        depth = 10
        reliability = ReliabilityPolicy.RELIABLE
        durability = DurabilityPolicy.VOLATILE
        for qos in state.publishers.values():
            depth = max(depth, int(getattr(qos, "depth", 0) or 0))
            if getattr(qos, "reliability", None) == ReliabilityPolicy.BEST_EFFORT:
                reliability = ReliabilityPolicy.BEST_EFFORT
            if getattr(qos, "durability", None) == DurabilityPolicy.TRANSIENT_LOCAL:
                durability = DurabilityPolicy.TRANSIENT_LOCAL
        return QoSProfile(
            depth=depth,
            history=HistoryPolicy.KEEP_LAST,
            reliability=reliability,
            durability=durability,
        )

    def _on_message(self, topic: str, msg: Any) -> None:
        now = time.monotonic()
        state = self.topics.get(topic)
        if state is None:
            return
        state.count += 1
        state.last_rx = now
        state.rx_times.append(now)
        if state.first_rx is None:
            state.first_rx = now
        if topic.endswith(TRANSITION_SUFFIX):
            try:
                label = msg.goal_state.label
            except AttributeError:
                return
            owner = self.nodes.get(topic[: -len(TRANSITION_SUFFIX)])
            if owner is None:
                return
            owner.transitions.append((label, now))
            if label == "active" and owner.active is None:
                owner.active = now

    # -- 生命周期状态兜底查询 ----------------------------------------------

    def poll_lifecycle_state(self, now: float) -> None:
        """过渡事件可能漏抓（订阅比激活晚），用 get_state 服务补一次。

        只在节点出现 0.4 s 之后、且还没拿到 active 时才查，每 0.5 s 最多一次。
        """
        try:
            from lifecycle_msgs.srv import GetState
        except ImportError:
            return

        for state in self.nodes.values():
            if (
                not state.lifecycle
                or state.ready is not None
                or state.active is not None
                or now - state.appear < 0.4
            ):
                continue
            client = self._state_clients.get(state.key)
            if client is None:
                try:
                    client = self.node.create_client(
                        GetState, f"{state.key}/get_state"
                    )
                except Exception:
                    continue
                self._state_clients[state.key] = client
                self._state_queries[state.key] = 0.0
            if now - self._state_queries[state.key] < 0.5:
                continue
            if not client.service_is_ready():
                continue
            self._state_queries[state.key] = now
            future = client.call_async(GetState.Request())
            future.add_done_callback(
                lambda fut, key=state.key: self._on_state_result(key, fut)
            )

    def _on_state_result(self, key: str, future: Any) -> None:
        state = self.nodes.get(key)
        if state is None or state.active is not None:
            return
        try:
            response = future.result()
        except Exception:
            return
        if response is not None and getattr(response.current_state, "id", 0) == 3:
            # 3 == ACTIVE
            state.active = time.monotonic()
            state.transitions.append(("active(service)", state.active))

    # -- 判定 --------------------------------------------------------------

    def evaluate(self, now: float) -> None:
        for state in self.nodes.values():
            if state.ready is not None:
                continue
            if state.lost_at is not None:
                # 退出前已经看到的服务证据仍然有效（例如启动门控节点）。
                if not state.lifecycle:
                    evidence = self._service_evidence(state)
                    if evidence is not None:
                        self._mark_ready_service(state, evidence)
                if state.status != "lost":
                    state.status = "lost"
                    self._announce(state, now)
                continue

            # 每轮重算，不设「已定案」状态：迟到的发布者/数据也能升级
            # （例如 nav2 生命周期节点在 configure 之后才创建 costmap 发布者）。
            data_topic, data_time = self._earliest_data(state)
            has_data_topics = self._has_data_topics(state)
            grace = self._topic_grace
            if state.lifecycle:
                grace = max(grace, self.args.lifecycle_grace)

            if state.lifecycle and state.active is not None:
                # nav2 生命周期节点：激活即可用；激活后还没出数据的也先记「激活」。
                self._mark_ready(state, now, state.active, data_topic, data_time)
                state.status = "active_data" if data_time is not None else "active"
            elif data_time is not None and (
                not state.lifecycle
                or now - state.appear >= self.args.lifecycle_grace
            ):
                # 生命周期节点没抓到激活事件时，用「出数据」兜底。
                self._mark_ready(state, now, data_time, data_topic, data_time)
                state.status = "data"
            elif not has_data_topics and now - state.appear > grace:
                # 没有数据话题：先看它有没有自己的服务接口（纯服务/动作节点）。
                evidence = (
                    None
                    if state.lifecycle or state.missing_since is not None
                    else self._service_evidence(state)
                )
                if evidence is not None:
                    self._mark_ready_service(state, evidence)
                else:
                    state.status = "no_topic"
            elif now - state.appear > self.args.data_timeout:
                # 有数据话题但一直没出数据：服务接口只能证明进程可用，降级判定。
                evidence = (
                    None
                    if state.lifecycle or state.missing_since is not None
                    else self._service_evidence(state)
                )
                if evidence is not None:
                    self._mark_ready_service(state, evidence)
                else:
                    state.status = "silent"
            else:
                state.status = "waiting"

            self._announce(state, now)

    @staticmethod
    def _mark_ready(
        state: NodeState,
        now: float,
        ready: float,
        data_topic: Optional[str],
        data_time: Optional[float],
    ) -> None:
        state.ready = ready
        state.data_topic = data_topic
        state.data_time = data_time

    @staticmethod
    def _mark_ready_service(
        state: NodeState, evidence: Tuple[str, str, float]
    ) -> None:
        kind, service, stamp = evidence
        state.ready = stamp
        state.data_topic = None
        state.data_time = None
        state.service = service
        state.service_kind = kind
        state.service_time = stamp
        state.status = "service" if kind == "business" else "alive"

    def _service_evidence(
        self, state: NodeState
    ) -> Optional[Tuple[str, str, float]]:
        """服务证据：优先业务服务，其次内建参数服务。"""
        if not state.services:
            return None
        business = [
            (service, stamp)
            for service, stamp in state.services.items()
            if not self._is_param_service(state, service)
        ]
        if business:
            service, stamp = min(business, key=lambda item: item[1])
            return ("business", service, stamp)
        service, stamp = min(state.services.items(), key=lambda item: item[1])
        return ("parameter", service, stamp)

    @staticmethod
    def _is_param_service(state: NodeState, service: str) -> bool:
        if not service.startswith(state.key + "/"):
            return False
        return service[len(state.key) :] in PARAM_SERVICE_SUFFIXES

    @staticmethod
    def _evidence_label(
        data_topic: Optional[str],
        service: Optional[str],
        service_kind: Optional[str],
    ) -> str:
        if data_topic:
            return data_topic
        if service:
            return "参数服务" if service_kind == "parameter" else f"srv:{service}"
        return "-"

    def _earliest_data(self, state: NodeState) -> Tuple[Optional[str], Optional[float]]:
        best_topic: Optional[str] = None
        best_time: Optional[float] = None
        for topic in state.topics:
            if is_meta_topic(topic):
                continue
            topic_state = self.topics.get(topic)
            if topic_state is None:
                continue
            first = self._first_rx_after(topic_state, state.appear)
            if first is None:
                continue
            if best_time is None or first < best_time:
                best_time = first
                best_topic = topic
        return best_topic, best_time

    @staticmethod
    def _first_rx_after(topic_state: TopicState, moment: float) -> Optional[float]:
        """该话题在 moment 之后的第一条消息时刻。

        共享话题（例如 /tf、/scan）在节点出现之前就一直在出数据，直接用
        first_rx 会把别的发布者的消息算到它头上；这里只认它出现之后的。
        """
        if topic_state.first_rx is None:
            return None
        if topic_state.first_rx >= moment:
            return topic_state.first_rx
        for stamp in topic_state.rx_times:
            if stamp >= moment:
                return stamp
        return None

    @staticmethod
    def _has_data_topics(state: NodeState) -> bool:
        return any(not is_meta_topic(topic) for topic in state.topics)

    def _announce(self, state: NodeState, now: float) -> None:
        # 同一节点可能先报「未发布数据」、后又拿到数据，状态变了就再报一次。
        if state.reported == state.status:
            return
        if state.status == "waiting":
            return
        state.reported = state.status
        if not self.args.live:
            return
        base = self._base()
        status = STATUS_ZH.get(state.status, state.status)
        if state.ready is not None:
            own = (state.ready - state.appear) * 1000.0
            topic = self._evidence_label(
                state.data_topic, state.service, state.service_kind
            )
            print(
                f"[{state.ready - base:7.2f}s] ✓ {pad(state.key, 42)} "
                f"{pad(status, 14)} {topic}  (自身 {own:.0f} ms)",
                flush=True,
            )
        else:
            print(
                f"[{now - base:7.2f}s] · {pad(state.key, 42)} {status}",
                flush=True,
            )

    # -- 收工条件 ----------------------------------------------------------

    def should_stop(self, now: float) -> bool:
        if self.child is not None and self.child_exit_at is None:
            if self.child.poll() is not None:
                self.child_exit_at = now
        if self.child_exit_at is not None and now - self.child_exit_at > 2.0:
            self.stop_reason = "启动进程已退出"
            return True
        if now - self.t0 > self.args.total_timeout:
            self.stop_reason = f"达到总超时 {self.args.total_timeout:.0f}s"
            return True
        if now - self.t0 < self.args.min_runtime:
            return False
        if now - self.last_new_node < self.args.settle:
            return False
        if not self.nodes:
            return False
        for state in self.nodes.values():
            if state.ready is not None or state.status in FINAL_STATUSES:
                continue
            return False
        self.stop_reason = "全部节点判定完成"
        return True

    # -- 输出 --------------------------------------------------------------

    def _base(self) -> float:
        if self.args.time_base == "first-node" and self.first_appear is not None:
            return self.first_appear
        return self.t0

    def build_report(self, now: float) -> Dict[str, Any]:
        base = self._base()
        rows = []
        hidden = 0
        for state in self.nodes.values():
            if not self.args.all and is_internal_node(state.name):
                hidden += 1
                continue
            status = state.status if state.status != "waiting" else "timeout"
            # 就绪之后才出数据的情况（例如 nav2 激活后才发 costmap）：就绪时间不变，
            # 但把数据话题补上，方便看「这个节点到底在发什么」。
            data_topic, data_time = state.data_topic, state.data_time
            if data_topic is None:
                live_topic, live_time = self._earliest_data(state)
                data_topic, data_time = live_topic, live_time
            if status == "active" and data_topic is not None:
                status = "active_data"
            rows.append(
                {
                    "node": state.key,
                    "name": state.name,
                    "namespace": state.namespace,
                    "appear_sec": round(state.appear - base, 4),
                    "ready_sec": (
                        None if state.ready is None else round(state.ready - base, 4)
                    ),
                    "self_sec": (
                        None
                        if state.ready is None
                        else round(state.ready - state.appear, 4)
                    ),
                    "status": status,
                    "status_zh": STATUS_ZH.get(status, status),
                    "lifecycle": state.lifecycle,
                    "active_sec": (
                        None if state.active is None else round(state.active - base, 4)
                    ),
                    "transitions": [
                        {"state": label, "sec": round(ts - base, 3)}
                        for label, ts in state.transitions
                    ],
                    "data_topic": data_topic,
                    "data_sec": None if data_time is None else round(data_time - base, 4),
                    "data_after_ready_sec": (
                        None
                        if (data_time is None or state.ready is None)
                        else round(data_time - state.ready, 4)
                    ),
                    "data_rate_hz": self._topic_rate(data_topic),
                    "data_shared": self._topic_shared(data_topic),
                    "service": state.service,
                    "service_kind": state.service_kind,
                    "service_sec": (
                        None
                        if state.service_time is None
                        else round(state.service_time - base, 4)
                    ),
                    "evidence": self._evidence_label(
                        data_topic, state.service, state.service_kind
                    ),
                    "topics": sorted(state.topics),
                    "lost_sec": (
                        None if state.lost_at is None else round(state.lost_at - base, 4)
                    ),
                }
            )

        if self.args.sort == "ready":
            rows.sort(key=lambda item: (item["ready_sec"] is None, item["ready_sec"] or 0.0))
        elif self.args.sort == "name":
            rows.sort(key=lambda item: item["node"])
        else:
            rows.sort(key=lambda item: (item["appear_sec"], item["node"]))

        ready_times = [row["ready_sec"] for row in rows if row["ready_sec"] is not None]
        last_ready = max(ready_times) if ready_times else None
        last_ready_node = None
        if last_ready is not None:
            for row in rows:
                if row["ready_sec"] == last_ready:
                    last_ready_node = row["node"]
                    break

        summary: Dict[str, Any] = {
            "node_total": len(rows),
            "ready_total": len(ready_times),
            "all_ready": bool(rows) and len(ready_times) == len(rows),
            "hidden_internal": hidden,
            "preexisting": len(self.preexisting),
            "first_appear_sec": (
                None if self.first_appear is None else round(self.first_appear - base, 4)
            ),
            "all_ready_sec": last_ready,
            "all_ready_node": last_ready_node,
            "probe_elapsed_sec": round(now - self.t0, 3),
            "counts": {},
            "not_ready": [],
        }
        for row in rows:
            summary["counts"][row["status_zh"]] = (
                summary["counts"].get(row["status_zh"], 0) + 1
            )
            if row["ready_sec"] is None:
                summary["not_ready"].append(row["node"])

        return {
            "generated_at": time.strftime("%Y-%m-%d %H:%M:%S"),
            "mode": "attach" if self.args.attach else "launch",
            "command": " ".join(shlex.quote(part) for part in self.launch_cmd) or None,
            "time_base": self.args.time_base,
            "start_epoch": round(self.t0_wall, 3),
            "start_wall": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(self.t0_wall)),
            "stop_reason": self.stop_reason,
            "summary": summary,
            "nodes": rows,
            "topics": [
                {
                    "topic": topic_state.name,
                    "type": topic_state.type_str,
                    "publishers": sorted(topic_state.publishers),
                    "first_rx_sec": (
                        None
                        if topic_state.first_rx is None
                        else round(topic_state.first_rx - base, 4)
                    ),
                    "count": topic_state.count,
                    "rate_hz": (
                        None
                        if topic_state.rate_hz() is None
                        else round(topic_state.rate_hz(), 2)
                    ),
                }
                for topic_state in sorted(self.topics.values(), key=lambda item: item.name)
            ],
        }

    def _topic_rate(self, topic: Optional[str]) -> Optional[float]:
        if not topic:
            return None
        state = self.topics.get(topic)
        if state is None or state.rate_hz() is None:
            return None
        return round(state.rate_hz(), 2)

    def _topic_shared(self, topic: Optional[str]) -> bool:
        if not topic:
            return False
        state = self.topics.get(topic)
        return bool(state and state.shared)

    # -- 最终打印 ----------------------------------------------------------

    def print_report(self, report: Dict[str, Any]) -> None:
        rows = report["nodes"]
        summary = report["summary"]

        print()
        print("=" * 104)
        print("导航启动逐节点耗时（时间零点: %s）" % report["time_base"])
        print("=" * 104)
        if report["start_wall"]:
            print(f"启动时刻: {report['start_wall']}    结束原因: {report['stop_reason'] or '-'}")
        if summary["first_appear_sec"] is not None:
            print(f"首个节点出现: {summary['first_appear_sec']:.3f} s")
        if summary["all_ready_sec"] is not None:
            label = "全部节点就绪" if summary["all_ready"] else "最晚就绪节点"
            print(
                f"{label}: {summary['all_ready_sec']:.3f} s"
                f"（{summary['all_ready_node']}）"
            )
        counts = "，".join(f"{name} {count}" for name, count in summary["counts"].items())
        print(
            f"节点 {summary['node_total']} 个，已就绪 {summary['ready_total']} 个：{counts}"
        )
        if summary["hidden_internal"]:
            print(f"（已隐藏 {summary['hidden_internal']} 个 ROS 内部节点，--all 可显示）")
        if summary["preexisting"]:
            print(f"（attach 模式下启动前已存在 {summary['preexisting']} 个节点，未统计）")

        if not rows:
            print()
            print("一个节点都没观察到，先确认这几点：")
            print("  1) 探针和导航是否 source 了同一个工作区的 install/setup.bash")
            print("  2) ROS_DOMAIN_ID / ROS_LOCALHOST_ONLY 是否一致（echo $ROS_DOMAIN_ID）")
            print("  3) 导航是否真的起来了：另开终端 ros2 node list 看看有没有节点")
            print("  4) 跨机器时 MTU / 多播是否正常：ros2 daemon stop && ros2 node list")
            return
        print()

        headers = ["节点", "出现", "就绪", "自身", "数据/服务", "频率", "状态"]
        table: List[List[str]] = []
        for row in rows:
            topic = row.get("evidence") or "-"
            if row["data_shared"]:
                topic += "*"
            if len(topic) > 34:
                topic = topic[:31] + "..."
            rate = row["data_rate_hz"]
            table.append(
                [
                    row["node"],
                    fmt_ms(row["appear_sec"]),
                    fmt_ms(row["ready_sec"]),
                    fmt_ms(row["self_sec"]),
                    topic,
                    "-" if rate is None else f"{rate:.1f}",
                    row["status_zh"],
                ]
            )

        widths = [display_width(header) for header in headers]
        for line in table:
            for index, cell in enumerate(line):
                widths[index] = max(widths[index], display_width(cell))
        spacer = "  "
        print(
            spacer.join(pad(header, widths[i]) for i, header in enumerate(headers))
        )
        print(spacer.join("-" * widths[i] for i in range(len(headers))))
        for line in table:
            print(spacer.join(pad(cell, widths[i]) for i, cell in enumerate(line)))
        print()
        print("时间单位 ms，相对时间零点；「自身」= 就绪 - 出现；* 表示该话题有多个发布者")
        print("状态：数据就绪=收到本节点话题消息；生命周期激活=进入 active（nav2 节点可用）")
        print("      服务就绪=本节点业务 service 已可用；节点存活=只见内建参数服务（进程已起）")

        lifecycle_rows = [row for row in rows if row["transitions"]]
        if lifecycle_rows:
            print()
            print("生命周期节点状态变化：")
            for row in lifecycle_rows:
                chain = " → ".join(
                    f"{item['state']}@{item['sec']:.2f}s" for item in row["transitions"]
                )
                print(f"  {row['node']}: {chain}")

        if summary["not_ready"]:
            row_by_node = {row["node"]: row for row in rows}
            print()
            print("未就绪节点（没有数据、服务或激活证据）：")
            for node in summary["not_ready"]:
                status = row_by_node.get(node, {}).get("status_zh", "")
                print(f"  - {node}" + (f"（{status}）" if status else ""))

    def save_outputs(self, report: Dict[str, Any]) -> List[str]:
        if self.args.no_save:
            return []
        os.makedirs(self.args.out_dir, exist_ok=True)
        stamp = time.strftime("%Y%m%d_%H%M%S", time.localtime(self.t0_wall))
        json_path = self.args.json or os.path.join(
            self.args.out_dir, f"nav_startup_{stamp}.json"
        )
        paths = [json_path]
        with open(json_path, "w", encoding="utf-8") as handle:
            json.dump(report, handle, ensure_ascii=False, indent=2)

        csv_path = self.args.csv
        if csv_path:
            with open(csv_path, "w", encoding="utf-8-sig", newline="") as handle:
                writer = csv.writer(handle)
                writer.writerow(
                    [
                        "node",
                        "namespace",
                        "appear_ms",
                        "ready_ms",
                        "self_ms",
                        "status",
                        "data_topic",
                        "service",
                        "service_kind",
                        "service_ms",
                        "rate_hz",
                        "lifecycle",
                        "transitions",
                        "topics",
                    ]
                )
                for row in report["nodes"]:
                    writer.writerow(
                        [
                            row["name"],
                            row["namespace"],
                            fmt_ms(row["appear_sec"]),
                            fmt_ms(row["ready_sec"]),
                            fmt_ms(row["self_sec"]),
                            row["status"],
                            row["data_topic"] or "",
                            row["service"] or "",
                            row["service_kind"] or "",
                            fmt_ms(row["service_sec"]),
                            "" if row["data_rate_hz"] is None else row["data_rate_hz"],
                            int(row["lifecycle"]),
                            ";".join(
                                f"{item['state']}@{item['sec']:.2f}"
                                for item in row["transitions"]
                            ),
                            " ".join(row["topics"]),
                        ]
                    )
            paths.append(csv_path)
        return paths

    # -- 生命周期管理 ------------------------------------------------------

    def shutdown_child(self, hard: bool = False) -> None:
        child = self.child
        if child is None or child.poll() is not None:
            if self.child_log_handle is not None:
                self.child_log_handle.close()
                self.child_log_handle = None
            return
        try:
            os.killpg(os.getpgid(child.pid), signal.SIGINT)
        except ProcessLookupError:
            return
        try:
            child.wait(timeout=6.0)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(os.getpgid(child.pid), signal.SIGKILL)
            except ProcessLookupError:
                pass
        if self.child_log_handle is not None:
            self.child_log_handle.close()
            self.child_log_handle = None

    def tail_child_log(self, lines: int = 25) -> None:
        if not self.child_log_path or not os.path.exists(self.child_log_path):
            return
        try:
            with open(self.child_log_path, "r", encoding="utf-8", errors="replace") as handle:
                content = handle.readlines()
        except OSError:
            return
        if not content:
            return
        print()
        print(f"--- launch 输出末尾（{self.child_log_path}）---")
        for line in content[-lines:]:
            print("  " + line.rstrip())
        print("---")

    def close_ros(self) -> None:
        if self.node is not None:
            try:
                self.node.destroy_node()
            except Exception:
                pass
            self.node = None
        try:
            self._rclpy.shutdown()
        except Exception:
            pass

    # -- 主循环 ------------------------------------------------------------

    def run(self) -> int:
        fallback = prepare_ros_log_dir()
        if fallback:
            print(f"[info] ~/.ros/log 不可写，ROS_LOG_DIR 改到 {fallback}")
        self.setup_ros()
        self.start_child()

        next_names = 0.0
        next_topics = 0.0
        interrupted = False

        try:
            while True:
                self._rclpy.spin_once(self.node, timeout_sec=0.02)
                now = time.monotonic()
                if now >= next_names:
                    self.refresh_nodes(now)
                    next_names = now + self._name_period
                if now >= next_topics:
                    self.refresh_topics(now)
                    self.refresh_services(now)
                    next_topics = now + self._topic_period
                self.poll_lifecycle_state(now)
                self.evaluate(now)
                if self.should_stop(now):
                    break
        except KeyboardInterrupt:
            interrupted = True
            self.stop_reason = "用户中断"

        now = time.monotonic()
        report = self.build_report(now)
        self.print_report(report)
        paths = self.save_outputs(report)
        if paths:
            print()
            print("已保存: " + "  ".join(paths))

        if interrupted:
            print()
            print("收到 Ctrl-C，以上为中断时的结果。")

        if self.child is not None and not self.args.keep:
            print("正在停止导航进程 ...（--keep 可保留运行）")
            self.shutdown_child()
        elif self.child is not None and self.child.poll() is None:
            print("导航进程保留运行中（--keep）。")

        if self.child is not None and self.child.poll() not in (None, 0, -2):
            self.tail_child_log()

        self.close_ros()
        return 0


# ---------------------------------------------------------------------------
# 命令行
# ---------------------------------------------------------------------------


def split_command(argv: List[str]) -> Tuple[List[str], List[str]]:
    """'--' 之后的内容作为启动命令，原样传递。"""
    if "--" in argv:
        index = argv.index("--")
        return argv[:index], argv[index + 1 :]
    return argv, []


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="nav_startup_probe.py",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        description="导航启动逐节点耗时探针：节点真正发布数据（或 nav2 生命周期激活）才算启动完成。",
        epilog="""示例:
  python3 nav_startup_probe.py -- ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py
  python3 nav_startup_probe.py --attach
  python3 nav_startup_probe.py --launch "ros2 launch bw_fastlio_nav2 mid360_nav2_localization.launch.py" --keep
""",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--attach",
        action="store_true",
        help="附加模式：先启动探针，再在另一个终端启动导航",
    )
    mode.add_argument(
        "--launch",
        metavar="CMD",
        help="启动命令（也可写成 -- <命令...>）",
    )
    parser.add_argument(
        "--t0",
        dest="time_base",
        choices=("launch", "first-node"),
        default=None,
        help="时间零点：launch=启动命令发出时；first-node=首个节点出现时"
        "（默认 launch 模式用 launch，attach 模式用 first-node）",
    )
    parser.add_argument("--settle", type=float, default=5.0, help="多久没有新节点就认为启动结束（秒）")
    parser.add_argument(
        "--attach-settle",
        type=float,
        default=2.0,
        help="attach 模式下先观察多久，把「启动前已存在」的节点排除掉（秒）",
    )
    parser.add_argument("--data-timeout", type=float, default=12.0, help="节点出现后多久没数据算「未发布数据」（秒）")
    parser.add_argument("--topic-grace", type=float, default=3.0, help="节点出现后多久还没发布任何话题算「无数据话题」（秒）")
    parser.add_argument("--lifecycle-grace", type=float, default=3.0, help="生命周期节点没抓到激活事件时，用数据兜底的等待时间（秒）")
    parser.add_argument("--total-timeout", type=float, default=120.0, help="整体超时（秒）")
    parser.add_argument("--min-runtime", type=float, default=3.0, help="至少观察多久才允许收工（秒）")
    parser.add_argument(
        "--scan-period",
        type=float,
        default=0.2,
        help="话题/发布者重扫周期（秒）；节点名扫描取其一半",
    )
    parser.add_argument(
        "--sort",
        choices=("appear", "ready", "name"),
        default="appear",
        help="表格排序：出现时间 / 就绪时间 / 名字",
    )
    parser.add_argument("--all", action="store_true", help="显示 tf2/launch/nav2 内部包装节点")
    parser.add_argument("--no-live", dest="live", action="store_false", help="不打印实时就绪流水")
    parser.add_argument("--keep", action="store_true", help="测完保留导航进程（默认结束时停止）")
    parser.add_argument("--show-launch-output", action="store_true", help="把 launch 输出直接打到终端")
    parser.add_argument("--out-dir", default=".", help="JSON/CSV/launch 日志目录（默认当前目录）")
    parser.add_argument("--json", default=None, help="JSON 输出路径（默认在 out-dir 下按时间戳命名）")
    parser.add_argument("--csv", default=None, help="额外导出 CSV 路径")
    parser.add_argument("--no-save", action="store_true", help="不写文件，只打印")
    return parser


def main(argv: Optional[List[str]] = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    head, command = split_command(argv)
    parser = build_parser()
    args = parser.parse_args(head)

    if args.launch:
        command = shlex.split(args.launch)
    if args.attach and command:
        parser.error("--attach 与启动命令不能同时使用")
    if not args.attach and not command:
        # 只调参数、没给启动命令：按附加模式跑，别让用户去猜 argparse 的报错。
        args.attach = True
        print(
            "提示：没有给启动命令，按附加模式（--attach）运行。\n"
            "      现在到另一个终端启动导航；或者用 -- ros2 launch ... 让本脚本代启。",
            file=sys.stderr,
        )
    if args.time_base is None:
        args.time_base = "first-node" if args.attach else "launch"

    try:
        import rclpy  # noqa: F401
    except ImportError:
        print(
            "rclpy 导入失败：请先 source ROS 环境，例如\n"
            "  source /opt/ros/humble/setup.bash && source install/setup.bash",
            file=sys.stderr,
        )
        return 2

    probe = StartupProbe(args, command)
    return probe.run()


if __name__ == "__main__":
    sys.exit(main())
