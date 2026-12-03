"""Threaded rclpy bridge for the map tuner panel.

rqt owns its own executor, so the panel keeps a private rclpy context and
executor in a worker thread.  The GUI thread never touches rclpy: it only
enqueues commands, and every result comes back through a Qt signal.
"""

from __future__ import annotations

import json
import queue
import threading

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import ParameterType
from rcl_interfaces.srv import GetParameters, SetParameters
from PyQt5.QtCore import QObject, pyqtSignal
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .param_spec import BOOL, DOUBLE, INT, PARAMETER_NAMES, SPEC_BY_NAME, STRING

_PARAMETER_TYPES = {
    BOOL: Parameter.Type.BOOL,
    INT: Parameter.Type.INTEGER,
    DOUBLE: Parameter.Type.DOUBLE,
    STRING: Parameter.Type.STRING,
}


def _value_to_python(value):
    """Convert a rcl_interfaces/ParameterValue into a Python scalar."""
    if value.type == ParameterType.PARAMETER_BOOL:
        return bool(value.bool_value)
    if value.type == ParameterType.PARAMETER_INTEGER:
        return int(value.integer_value)
    if value.type == ParameterType.PARAMETER_DOUBLE:
        return float(value.double_value)
    if value.type == ParameterType.PARAMETER_STRING:
        return str(value.string_value)
    return None


class RosBridge(QObject):
    """Owns the rclpy node used to talk to the ``map_tuner`` node."""

    connected = pyqtSignal(str)          # node name
    disconnected = pyqtSignal(str)       # human readable reason
    parameters = pyqtSignal(dict)        # parameter name -> python value
    map_data = pyqtSignal(dict)          # grid payload, see _on_map
    cloud_data = pyqtSignal(dict)        # point cloud payload, see _on_cloud
    stats = pyqtSignal(dict)             # parsed stats JSON
    param_result = pyqtSignal(bool, str)  # success, error reason
    service_result = pyqtSignal(str, bool, str)  # tag, success, message
    log = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self._commands = queue.Queue()
        self._stop = threading.Event()
        self._thread = None
        self._context = None
        self._node = None
        self._executor = None
        self._connected_name = ""
        self._subs = []
        self._set_client = None
        self._service_clients = {}
        self._closing = False

    # ------------------------------------------------------------------
    # lifecycle
    # ------------------------------------------------------------------
    def start(self):
        if self._thread is not None:
            return
        self._thread = threading.Thread(
            target=self._run, name="rqt_bw_map_tuner_ros", daemon=True)
        self._thread.start()

    def stop(self):
        self._closing = True
        self._stop.set()
        thread = self._thread
        if thread is not None and thread.is_alive():
            thread.join(timeout=3.0)
        self._thread = None

    def _run(self):
        try:
            context = rclpy.Context()
            rclpy.init(context=context,
                       signal_handler_options=rclpy.SignalHandlerOptions.NO)
            node = Node("rqt_bw_map_tuner_client", context=context)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
        except Exception as exc:  # noqa: BLE001 - surfaced in the GUI
            self.log.emit("ROS 初始化失败：{}".format(exc))
            return
        self._context, self._node, self._executor = context, node, executor
        try:
            while not self._stop.is_set():
                try:
                    executor.spin_once(timeout_sec=0.05)
                except Exception as exc:  # noqa: BLE001
                    self.log.emit("ROS 自旋异常：{}".format(exc))
                    break
                while True:
                    try:
                        command = self._commands.get_nowait()
                    except queue.Empty:
                        break
                    try:
                        command()
                    except Exception as exc:  # noqa: BLE001
                        self.log.emit("ROS 命令失败：{}".format(exc))
        finally:
            self._teardown()
            try:
                executor.shutdown()
            except Exception:  # noqa: BLE001
                pass
            try:
                node.destroy_node()
            except Exception:  # noqa: BLE001
                pass
            try:
                context.try_shutdown()
            except Exception:  # noqa: BLE001
                pass
            self._context = None
            self._node = None
            self._executor = None

    # ------------------------------------------------------------------
    # public API (GUI thread): enqueue only
    # ------------------------------------------------------------------
    def connect_to_node(self, node_name):
        self._submit(lambda: self._connect(node_name))

    def refresh_parameters(self):
        self._submit(lambda: self._read_parameters(emit=True))

    def set_parameters(self, updates):
        self._submit(lambda: self._set_parameters(updates))

    def call_service(self, tag, timeout=30.0):
        self._submit(lambda: self._call_service(tag, timeout))

    # ------------------------------------------------------------------
    # worker side
    # ------------------------------------------------------------------
    def _submit(self, command):
        if not self._closing:
            self._commands.put(command)

    def _teardown(self):
        if self._node is None:
            return
        for sub in self._subs:
            try:
                self._node.destroy_subscription(sub)
            except Exception:  # noqa: BLE001
                pass
        self._subs = []
        clients = list(self._service_clients.values())
        if self._set_client is not None:
            clients.append(self._set_client)
        for client in clients:
            try:
                self._node.destroy_client(client)
            except Exception:  # noqa: BLE001
                pass
        self._set_client = None
        self._service_clients = {}
        self._connected_name = ""

    def _emit_disconnected(self, reason):
        self._connected_name = ""
        self.disconnected.emit(reason)

    def _connect(self, node_name):
        node_name = (node_name or "").strip()
        if not node_name:
            self._emit_disconnected("节点名为空")
            return
        if not node_name.startswith("/"):
            node_name = "/" + node_name
        if self._node is None:
            return
        self._teardown()
        client = self._node.create_client(
            GetParameters, node_name + "/get_parameters")
        if not client.wait_for_service(timeout_sec=1.5):
            self._node.destroy_client(client)
            self._emit_disconnected("未找到节点 {}（是否已启动 map_tuner？）".format(
                node_name))
            return
        request = GetParameters.Request(names=list(PARAMETER_NAMES))
        future = client.call_async(request)
        self._wait(future, timeout=5.0)
        self._node.destroy_client(client)
        response = future.result() if future.done() else None
        if response is None:
            self._emit_disconnected("读取 {} 参数超时".format(node_name))
            return
        values = {}
        missing = []
        for name, value in zip(PARAMETER_NAMES, response.values):
            python_value = _value_to_python(value)
            if python_value is None:
                missing.append(name)
            else:
                values[name] = python_value
        if missing:
            self._emit_disconnected("节点 {} 缺少参数 {}".format(
                node_name, ", ".join(missing[:3])))
            return

        self._set_client = self._node.create_client(
            SetParameters, node_name + "/set_parameters")
        self._service_clients = {
            tag: self._node.create_client(Trigger, "{}/{}".format(node_name, tag))
            for tag in ("reload", "render", "save")
        }
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        self._subs = [
            self._node.create_subscription(
                String, "{}/stats".format(node_name), self._on_stats, qos),
            self._node.create_subscription(
                OccupancyGrid, "{}/map".format(node_name), self._on_map, qos),
            self._node.create_subscription(
                PointCloud2, "{}/cloud".format(node_name), self._on_cloud, qos),
        ]
        self._connected_name = node_name
        self.connected.emit(node_name)
        self.parameters.emit(values)

    def _wait(self, future, timeout):
        if self._executor is None:
            return
        try:
            rclpy.spin_until_future_complete(
                self._node, future, executor=self._executor,
                timeout_sec=timeout)
        except Exception as exc:  # noqa: BLE001
            self.log.emit("等待 ROS 调用失败：{}".format(exc))

    def _read_parameters(self, emit):
        if not self._connected_name or self._set_client is None:
            return
        name = self._connected_name
        client = self._node.create_client(
            GetParameters, name + "/get_parameters")
        if not client.wait_for_service(timeout_sec=1.0):
            self._node.destroy_client(client)
            self._emit_disconnected("节点 {} 已断开".format(name))
            return
        future = client.call_async(
            GetParameters.Request(names=list(PARAMETER_NAMES)))
        self._wait(future, timeout=5.0)
        self._node.destroy_client(client)
        response = future.result() if future.done() else None
        if response is None:
            self._emit_disconnected("读取参数超时")
            return
        values = {name_: _value_to_python(value)
                  for name_, value in zip(PARAMETER_NAMES, response.values)}
        if emit:
            self.parameters.emit(values)

    def _set_parameters(self, updates):
        if not self._connected_name or self._set_client is None:
            self.param_result.emit(False, "未连接 map_tuner 节点")
            return
        request = SetParameters.Request()
        for name, value in updates.items():
            spec = SPEC_BY_NAME.get(name)
            if spec is None:
                continue
            parameter = Parameter(
                name=name, type_=_PARAMETER_TYPES[spec["type"]], value=value)
            request.parameters.append(parameter.to_parameter_msg())
        if not request.parameters:
            return
        if not self._set_client.wait_for_service(timeout_sec=1.5):
            self._emit_disconnected("参数服务不可用，节点可能已退出")
            self.param_result.emit(False, "节点已断开")
            return
        future = self._set_client.call_async(request)
        self._wait(future, timeout=10.0)
        response = future.result() if future.done() else None
        if response is None:
            self.param_result.emit(False, "设置参数超时")
            return
        failures = [result.reason for result in response.results
                    if not result.successful]
        if failures:
            self.param_result.emit(False, "；".join(failures[:3]))
        else:
            self.param_result.emit(True, "")

    def _call_service(self, tag, timeout):
        if not self._connected_name or tag not in self._service_clients:
            self.service_result.emit(tag, False, "未连接 map_tuner 节点")
            return
        client = self._service_clients[tag]
        if not client.wait_for_service(timeout_sec=1.5):
            self._emit_disconnected("服务 {} 不可用，节点可能已退出".format(tag))
            self.service_result.emit(tag, False, "服务不可用")
            return
        future = client.call_async(Trigger.Request())
        self._wait(future, timeout=timeout)
        response = future.result() if future.done() else None
        if response is None:
            self.service_result.emit(tag, False, "服务调用超时")
        else:
            self.service_result.emit(tag, bool(response.success),
                                     str(response.message))

    # ------------------------------------------------------------------
    # subscriptions (worker thread)
    # ------------------------------------------------------------------
    def _on_stats(self, message):
        try:
            payload = json.loads(message.data)
        except (TypeError, ValueError) as exc:
            self.log.emit("无法解析 stats：{}".format(exc))
            return
        if isinstance(payload, dict):
            self.stats.emit(payload)

    def _on_map(self, message):
        info = message.info
        width, height = int(info.width), int(info.height)
        if width <= 0 or height <= 0:
            return
        data = np.frombuffer(bytes(message.data), dtype=np.int8)
        if data.size != width * height:
            self.log.emit("地图尺寸与数据长度不一致 ({}x{}, {} cells)".format(
                width, height, data.size))
            return
        self.map_data.emit({
            "width": width,
            "height": height,
            "resolution": float(info.resolution),
            "origin_x": float(info.origin.position.x),
            "origin_y": float(info.origin.position.y),
            "frame_id": message.header.frame_id,
            "data": data.reshape((height, width)).copy(),
        })

    def _on_cloud(self, message):
        count = int(message.width) * int(message.height)
        step = int(message.point_step)
        if count <= 0 or step <= 0:
            return
        if len(message.data) < count * step:
            self.log.emit("点云数据长度不足 ({} 点, {} 字节)".format(
                count, len(message.data)))
            return
        offsets = {
            field.name: int(field.offset)
            for field in message.fields
            if field.datatype == PointField.FLOAT32 and field.count == 1
        }
        if not {"x", "y", "z"} <= set(offsets):
            self.log.emit("点云缺少 x/y/z 字段，无法绘制")
            return
        names = [name for name in ("x", "y", "z", "intensity")
                 if name in offsets]
        dtype = np.dtype({
            "names": names,
            "formats": ["<f4"] * len(names),
            "offsets": [offsets[name] for name in names],
            "itemsize": step,
        })
        try:
            raw = np.frombuffer(bytes(message.data), dtype=dtype, count=count)
        except ValueError as exc:
            self.log.emit("无法解析点云：{}".format(exc))
            return
        xyz = np.stack([raw["x"], raw["y"], raw["z"]], axis=1).astype(
            np.float32)
        if "intensity" in names:
            classes = np.rint(raw["intensity"]).astype(np.int8)
        else:
            classes = np.zeros(count, dtype=np.int8)
        self.cloud_data.emit({
            "xyz": np.ascontiguousarray(xyz),
            "classes": classes,
            "frame_id": message.header.frame_id,
        })
