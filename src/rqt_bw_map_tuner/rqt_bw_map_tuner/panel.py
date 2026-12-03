"""The rqt panel: parameter editor on the left, live PGM preview on the right."""

from __future__ import annotations

import os
from pathlib import Path

from PyQt5.QtCore import QSettings, Qt, QTimer, QUrl
from PyQt5.QtGui import QDesktopServices
from PyQt5.QtWidgets import (
    QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QFrame, QGridLayout,
    QGroupBox, QHBoxLayout, QLabel, QLineEdit, QPushButton, QScrollArea,
    QSizePolicy, QSlider, QSpinBox, QSplitter, QStackedWidget, QVBoxLayout,
    QWidget)

from .cloud_view3d import CloudView3D
from .map_canvas import MapCanvas
from .param_spec import (
    BOOL, DOUBLE, GROUP_HINTS, GROUP_ORDER, INT, PARAMETERS,
    SPEC_BY_NAME, bbs_preset_values, build_cli_command, guess_poses_file,
    nav_preset_values, specs_by_group, tooltip_for, wall_preset_values)
from .ros_bridge import RosBridge

_STATE_META = {
    "idle": ("空闲", "#9e9e9e"),
    "loading": ("载入点云…", "#42a5f5"),
    "rendering": ("渲染中…", "#ffb300"),
    "ok": ("就绪", "#43a047"),
    "error": ("错误", "#e53935"),
}

_ACTION_NAMES = {"reload": "重载", "render": "渲染", "save": "保存"}


class MapTunerPanel(QWidget):
    def __init__(self, context=None, parent=None):
        super().__init__(parent)
        self.setObjectName("MapTunerPanel")
        self._context = context
        self._bridge = RosBridge(self)

        self._widgets = {}
        self._values = {spec["name"]: spec["default"] for spec in PARAMETERS}
        self._pending = {}
        # True while poses_file was filled by auto-discovery, so selecting a
        # new PCD may update it; a manually entered path is left alone.
        self._poses_auto = False
        self._connected = False
        self._node_name = "/map_tuner"
        self._last_dir = str(Path.home())
        self._stats = {}
        self._last_message = ""
        self._view_mode = "3d"

        self._flush_timer = QTimer(self)
        self._flush_timer.setSingleShot(True)
        self._flush_timer.setInterval(160)
        self._flush_timer.timeout.connect(self._flush_pending)

        self._reconnect_timer = QTimer(self)
        self._reconnect_timer.setSingleShot(True)
        self._reconnect_timer.setInterval(2000)
        self._reconnect_timer.timeout.connect(self._connect)

        self._build_ui()
        self.setMinimumSize(980, 640)
        self._wire_bridge()
        self._restore_settings()
        self._set_actions_enabled(False)
        self._bridge.start()
        QTimer.singleShot(0, self._connect)

    # ------------------------------------------------------------------
    # construction
    # ------------------------------------------------------------------
    def _build_ui(self):
        root = QVBoxLayout(self)
        root.setContentsMargins(6, 6, 6, 6)
        root.setSpacing(6)

        root.addLayout(self._build_toolbar())

        self._splitter = QSplitter(Qt.Horizontal)
        self._splitter.addWidget(self._build_parameter_panel())
        self._splitter.addWidget(self._build_preview_panel())
        self._splitter.setStretchFactor(0, 0)
        self._splitter.setStretchFactor(1, 1)
        self._splitter.setSizes([470, 830])
        root.addWidget(self._splitter, 1)

        root.addWidget(self._build_status_bar())

    def _build_toolbar(self):
        bar = QHBoxLayout()
        bar.setSpacing(6)

        bar.addWidget(QLabel("节点"))
        self._node_edit = QLineEdit(self._node_name)
        self._node_edit.setMaximumWidth(170)
        self._node_edit.setToolTip("map_tuner 节点的名字（默认 /map_tuner）")
        self._node_edit.returnPressed.connect(self._connect)
        bar.addWidget(self._node_edit)

        self._connect_btn = QPushButton("连接")
        self._connect_btn.setToolTip("连接/重新连接 map_tuner 节点")
        self._connect_btn.clicked.connect(self._connect)
        bar.addWidget(self._connect_btn)

        bar.addWidget(self._separator())

        self._load_btn = QPushButton("载入…")
        self._load_btn.setToolTip("选择一致性点云 PCD 并让节点重新载入")
        self._load_btn.clicked.connect(self._browse_input)
        bar.addWidget(self._load_btn)

        self._reload_btn = QPushButton("重载")
        self._reload_btn.setToolTip("重新读取当前 input_path")
        self._reload_btn.clicked.connect(self._reload)
        bar.addWidget(self._reload_btn)

        self._render_btn = QPushButton("渲染")
        self._render_btn.setToolTip("用当前参数重算一次（auto_render 关闭时也生效）")
        self._render_btn.clicked.connect(self._render)
        bar.addWidget(self._render_btn)

        self._save_btn = QPushButton("保存")
        self._save_btn.setToolTip("把当前渲染结果写成 Nav2 的 PGM + YAML")
        self._save_btn.clicked.connect(self._save_map)
        bar.addWidget(self._save_btn)

        bar.addWidget(self._separator())

        self._copy_btn = QPushButton("复制 CLI")
        self._copy_btn.setToolTip("复制与当前参数等价的 pcd_to_nav2_map 命令")
        self._copy_btn.clicked.connect(self._copy_cli)
        bar.addWidget(self._copy_btn)

        self._defaults_btn = QPushButton("默认值")
        self._defaults_btn.setToolTip("把所有参数恢复为转换器的默认值")
        self._defaults_btn.clicked.connect(self._reset_defaults)
        bar.addWidget(self._defaults_btn)

        self._nav_preset_btn = QPushButton("导航预设")
        self._nav_preset_btn.setToolTip(
            "应用 generate_nav2_maps.launch.py 的生产导航参数：聚团 0.10 m、"
            "连通域 ≥20 格、raycast 自由空间、4 m 上限、封闭孤岛、边界封口。"
            "保存结果即 mid360_pgo_csf.pgm。")
        self._nav_preset_btn.clicked.connect(self._apply_nav_preset)
        bar.addWidget(self._nav_preset_btn)

        self._bbs_preset_btn = QPushButton("BBS 预设")
        self._bbs_preset_btn.setToolTip(
            "应用同一 launch 的 BBS 重定位参数：保留原始障碍层（不聚团、"
            "不删小块），自由层用 0.08 m euclid、不封口。"
            "保存结果即 mid360_pgo_bbs.pgm。")
        self._bbs_preset_btn.clicked.connect(self._apply_bbs_preset)
        bar.addWidget(self._bbs_preset_btn)

        self._preset_btn = QPushButton("墙体预设")
        self._preset_btn.setToolTip(
            "应用最新建图命令的墙体参数：voxel 0.02、max-height 2.20、"
            "无离群点/邻居过滤、无占据膨胀、padding 0、连通域 ≥15 格")
        self._preset_btn.clicked.connect(self._apply_wall_preset)
        bar.addWidget(self._preset_btn)

        bar.addStretch(1)
        return bar

    def _build_parameter_panel(self):
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QFrame.NoFrame)
        scroll.setMinimumWidth(360)
        scroll.setMaximumWidth(470)
        self._scroll = scroll

        content = QWidget()
        layout = QVBoxLayout(content)
        layout.setContentsMargins(4, 4, 8, 4)
        layout.setSpacing(8)

        for group in GROUP_ORDER:
            box = QGroupBox(group)
            box.setToolTip(GROUP_HINTS.get(group, ""))
            grid = QGridLayout(box)
            grid.setContentsMargins(8, 8, 8, 8)
            grid.setHorizontalSpacing(6)
            grid.setVerticalSpacing(4)
            grid.setColumnStretch(1, 1)
            for row, spec in enumerate(specs_by_group(group)):
                label = QLabel(spec["label"])
                label.setMinimumWidth(92)
                label.setToolTip(tooltip_for(spec))
                grid.addWidget(label, row, 0)
                bundle = self._create_editor(spec)
                grid.addWidget(bundle["container"], row, 1)
                self._widgets[spec["name"]] = bundle
            layout.addWidget(box)

        layout.addStretch(1)
        scroll.setWidget(content)
        return scroll

    def _create_editor(self, spec):
        name = spec["name"]
        tooltip = tooltip_for(spec)
        container = QWidget()
        row = QHBoxLayout(container)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(6)
        bundle = {"container": container}

        if spec["type"] == DOUBLE:
            slider = QSlider(Qt.Horizontal)
            ticks = max(1, int(round((spec["max"] - spec["min"]) /
                                     spec["step"])))
            slider.setRange(0, ticks)
            slider.setPageStep(max(1, ticks // 20))
            slider.setToolTip(tooltip)
            spin = QDoubleSpinBox()
            spin.setDecimals(spec["decimals"])
            spin.setRange(spec["min"], spec["max"])
            spin.setSingleStep(spec["step"])
            spin.setKeyboardTracking(False)
            spin.setMinimumWidth(92)
            spin.setToolTip(tooltip)
            if spec["unit"]:
                spin.setSuffix(" " + spec["unit"])
            slider.valueChanged.connect(
                lambda tick, s=spec, sp=spin: self._on_slider(s, tick, sp))
            spin.valueChanged.connect(
                lambda value, s=spec, sl=slider: self._on_spin(s, value, sl))
            row.addWidget(slider, 1)
            row.addWidget(spin)
            bundle.update(slider=slider, spin=spin)

        elif spec["type"] == INT:
            slider = QSlider(Qt.Horizontal)
            slider.setRange(int(spec["min"]), int(spec["max"]))
            slider.setPageStep(max(1, int((spec["max"] - spec["min"]) / 20)))
            slider.setToolTip(tooltip)
            spin = QSpinBox()
            spin.setRange(int(spec["min"]), int(spec["max"]))
            spin.setKeyboardTracking(False)
            spin.setMinimumWidth(76)
            spin.setToolTip(tooltip)
            slider.valueChanged.connect(
                lambda value, s=spec, sp=spin: self._on_int_slider(s, value, sp))
            spin.valueChanged.connect(
                lambda value, s=spec, sl=slider: self._on_int_spin(s, value, sl))
            row.addWidget(slider, 1)
            row.addWidget(spin)
            bundle.update(slider=slider, spin=spin)

        elif spec["type"] == BOOL:
            check = QCheckBox("启用")
            check.setToolTip(tooltip)
            check.toggled.connect(
                lambda checked, n=name: self._stage(n, bool(checked)))
            row.addWidget(check)
            row.addStretch(1)
            bundle.update(check=check)

        elif spec.get("choices"):
            combo = QComboBox()
            combo.addItems(list(spec["choices"]))
            combo.setToolTip(tooltip)
            combo.currentTextChanged.connect(
                lambda text, n=name: self._stage(n, text))
            row.addWidget(combo, 1)
            bundle.update(combo=combo)

        else:  # STRING
            line = QLineEdit()
            line.setMinimumWidth(220)
            line.setToolTip(tooltip)
            line.setClearButtonEnabled(True)
            if name == "output_prefix":
                line.setPlaceholderText("留空则保存时询问")
            elif name == "input_path":
                line.setPlaceholderText("选择三维一致性点云 .pcd")
            line.editingFinished.connect(
                lambda n=name, edit=line: self._stage(n, edit.text().strip()))
            row.addWidget(line, 1)
            if name == "input_path":
                browse = QPushButton("…")
                browse.setFixedWidth(30)
                browse.setToolTip("浏览 PCD 文件")
                browse.clicked.connect(self._browse_input)
                row.addWidget(browse)
                bundle.update(browse=browse)
            bundle.update(line=line)

        return bundle

    def _build_preview_panel(self):
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(4)

        bar = QHBoxLayout()
        bar.setSpacing(6)
        title = QLabel("预览")
        title.setStyleSheet("font-weight: 600;")
        bar.addWidget(title)
        hint = QLabel("黑=占据  白=自由  灰=未知")
        hint.setStyleSheet("color: #888;")
        bar.addWidget(hint)
        bar.addSpacing(10)
        bar.addWidget(QLabel("视图"))
        self._view_combo = QComboBox()
        self._view_combo.addItem("3D 点云", "3d")
        self._view_combo.addItem("2D 栅格", "2d")
        self._view_combo.setToolTip(
            "3D 点云：轨道相机，左键旋转、右键平移、滚轮缩放\n"
            "2D 栅格：俯视 PGM 预览，可查看占据/自由/未知单元格")
        self._view_combo.currentIndexChanged.connect(self._set_view_mode)
        bar.addWidget(self._view_combo)
        bar.addStretch(1)

        self._fit_btn = QPushButton("适应视图")
        self._fit_btn.setToolTip("缩放并居中显示整张地图（也可双击画布）")
        self._fit_btn.clicked.connect(self._fit)
        bar.addWidget(self._fit_btn)

        self._grid_check = QCheckBox("网格")
        self._grid_check.setChecked(True)
        self._grid_check.toggled.connect(self._toggle_grid)
        bar.addWidget(self._grid_check)

        self._open_dir_btn = QPushButton("输出目录")
        self._open_dir_btn.setToolTip("打开 output_prefix 所在目录")
        self._open_dir_btn.clicked.connect(self._open_output_dir)
        bar.addWidget(self._open_dir_btn)

        layout.addLayout(bar)

        cloud_bar = QHBoxLayout()
        cloud_bar.setSpacing(6)
        self._cloud_check = QCheckBox("显示点云")
        self._cloud_check.setChecked(True)
        self._cloud_check.setToolTip(
            "叠加显示参与建图的点云\n绿 = 地面，红 = 障碍，蓝 = 未入图")
        self._cloud_check.toggled.connect(self._toggle_cloud)
        cloud_bar.addWidget(self._cloud_check)

        cloud_bar.addWidget(QLabel("点大小"))
        self._cloud_size_spin = QSpinBox()
        self._cloud_size_spin.setRange(1, 6)
        self._cloud_size_spin.setValue(1)
        self._cloud_size_spin.setSuffix(" px")
        self._cloud_size_spin.setFixedWidth(72)
        self._cloud_size_spin.setToolTip("每个点的屏幕尺寸")
        self._cloud_size_spin.valueChanged.connect(self._set_cloud_point_size)
        cloud_bar.addWidget(self._cloud_size_spin)

        cloud_bar.addWidget(QLabel("着色"))
        self._cloud_color_combo = QComboBox()
        self._cloud_color_combo.addItem("按分类", "class")
        self._cloud_color_combo.addItem("按高度", "height")
        self._cloud_color_combo.setToolTip(
            "按分类：地面/障碍/未入图\n按高度：蓝色低 → 红色高")
        self._cloud_color_combo.currentIndexChanged.connect(
            self._set_cloud_color_mode)
        cloud_bar.addWidget(self._cloud_color_combo)

        self._cloud_label = QLabel("点云 0")
        self._cloud_label.setStyleSheet("color: #888;")
        cloud_bar.addStretch(1)
        cloud_bar.addWidget(self._cloud_label)
        layout.addLayout(cloud_bar)

        self._canvas = MapCanvas()
        self._canvas.cursor_moved.connect(self._on_cursor)
        self._canvas.cursor_left.connect(self._on_cursor_left)
        self._canvas.view_changed.connect(self._on_view_changed)
        self._view3d = CloudView3D()
        self._view3d.view_changed.connect(self._on_3d_view_changed)
        self._view_stack = QStackedWidget()
        self._view_stack.addWidget(self._canvas)
        self._view_stack.addWidget(self._view3d)
        self._view_stack.setCurrentIndex(1)
        layout.addWidget(self._view_stack, 1)
        return panel

    def _build_status_bar(self):
        box = QWidget()
        layout = QVBoxLayout(box)
        layout.setContentsMargins(2, 0, 2, 0)
        layout.setSpacing(1)

        top = QHBoxLayout()
        top.setSpacing(6)
        self._state_dot = QLabel("●")
        self._state_dot.setStyleSheet("color: #9e9e9e; font-size: 15px;")
        top.addWidget(self._state_dot)
        self._state_label = QLabel("未连接")
        top.addWidget(self._state_label)

        top.addWidget(self._separator())

        self._stats_label = QLabel("尚无地图")
        self._stats_label.setSizePolicy(QSizePolicy.Ignored,
                                        QSizePolicy.Preferred)
        top.addWidget(self._stats_label, 1)

        self._dirty_label = QLabel("")
        self._dirty_label.setStyleSheet("color: #ffb300; font-weight: 600;")
        top.addWidget(self._dirty_label)
        layout.addLayout(top)

        bottom = QHBoxLayout()
        bottom.setSpacing(6)
        self._message_label = QLabel("等待连接 map_tuner 节点")
        self._message_label.setStyleSheet("color: #777;")
        self._message_label.setSizePolicy(QSizePolicy.Ignored,
                                          QSizePolicy.Preferred)
        bottom.addWidget(self._message_label, 1)
        self._zoom_label = QLabel("")
        self._zoom_label.setStyleSheet("color: #777;")
        bottom.addWidget(self._zoom_label)
        self._cursor_label = QLabel("")
        self._cursor_label.setMinimumWidth(240)
        self._cursor_label.setAlignment(Qt.AlignRight | Qt.AlignVCenter)
        bottom.addWidget(self._cursor_label)
        layout.addLayout(bottom)
        return box

    @staticmethod
    def _separator():
        line = QFrame()
        line.setFrameShape(QFrame.VLine)
        line.setFrameShadow(QFrame.Sunken)
        return line

    def _wire_bridge(self):
        self._bridge.connected.connect(self._on_connected)
        self._bridge.disconnected.connect(self._on_disconnected)
        self._bridge.parameters.connect(self._on_parameters)
        self._bridge.map_data.connect(self._on_map)
        self._bridge.cloud_data.connect(self._on_cloud)
        self._bridge.stats.connect(self._on_stats)
        self._bridge.param_result.connect(self._on_param_result)
        self._bridge.service_result.connect(self._on_service_result)
        self._bridge.log.connect(self._on_log)

    # ------------------------------------------------------------------
    # parameter widgets
    # ------------------------------------------------------------------
    def _tick_value(self, spec, tick):
        value = spec["min"] + tick * spec["step"]
        value = min(spec["max"], max(spec["min"], value))
        return round(value, spec["decimals"])

    def _value_tick(self, spec, value):
        tick = int(round((value - spec["min"]) / spec["step"]))
        return min(int(round((spec["max"] - spec["min"]) / spec["step"])),
                   max(0, tick))

    def _set_widget_value(self, name, value):
        spec = SPEC_BY_NAME[name]
        bundle = self._widgets[name]
        self._values[name] = value
        if spec["type"] == DOUBLE:
            spin, slider = bundle["spin"], bundle["slider"]
            spin.blockSignals(True)
            slider.blockSignals(True)
            spin.setValue(float(value))
            slider.setValue(self._value_tick(spec, float(value)))
            spin.blockSignals(False)
            slider.blockSignals(False)
        elif spec["type"] == INT:
            spin, slider = bundle["spin"], bundle["slider"]
            spin.blockSignals(True)
            slider.blockSignals(True)
            spin.setValue(int(value))
            slider.setValue(int(value))
            spin.blockSignals(False)
            slider.blockSignals(False)
        elif spec["type"] == BOOL:
            check = bundle["check"]
            check.blockSignals(True)
            check.setChecked(bool(value))
            check.blockSignals(False)
        elif "combo" in bundle:
            combo = bundle["combo"]
            combo.blockSignals(True)
            index = combo.findText(str(value))
            if index >= 0:
                combo.setCurrentIndex(index)
            combo.blockSignals(False)
        else:
            line = bundle["line"]
            line.blockSignals(True)
            line.setText(str(value))
            line.setCursorPosition(0)
            line.blockSignals(False)

    def _on_slider(self, spec, tick, spin):
        value = self._tick_value(spec, tick)
        spin.blockSignals(True)
        spin.setValue(value)
        spin.blockSignals(False)
        self._stage(spec["name"], value)

    def _on_spin(self, spec, value, slider):
        slider.blockSignals(True)
        slider.setValue(self._value_tick(spec, value))
        slider.blockSignals(False)
        self._stage(spec["name"], float(value))

    def _on_int_slider(self, spec, value, spin):
        spin.blockSignals(True)
        spin.setValue(int(value))
        spin.blockSignals(False)
        self._stage(spec["name"], int(value))

    def _on_int_spin(self, spec, value, slider):
        slider.blockSignals(True)
        slider.setValue(int(value))
        slider.blockSignals(False)
        self._stage(spec["name"], int(value))

    def _autofill_poses(self, input_path):
        """Match poses_file to the PCD directory; return None if unchanged.

        A path the user typed is never touched.  A value that came from
        auto-discovery is replaced -- or cleared when the new PCD directory has
        no candidate -- so switching maps cannot silently reuse a stale
        trajectory.
        """
        current = str(self._values.get("poses_file", "")).strip()
        if current and not self._poses_auto:
            return None
        guess = guess_poses_file(input_path)
        if guess == current:
            return None
        self._poses_auto = bool(guess)
        self._set_widget_value("poses_file", guess)
        if self._connected:
            self._pending["poses_file"] = guess
            self._flush_timer.start()
        return guess

    def _stage(self, name, value):
        if self._values.get(name) == value:
            return
        self._values[name] = value
        if name == "poses_file":
            self._poses_auto = False
        elif name == "input_path":
            self._autofill_poses(value)
        if not self._connected:
            self._set_message("未连接节点，参数仅保存在面板中", error=True)
            return
        self._pending[name] = value
        self._set_message("参数已修改，等待应用…")
        self._flush_timer.start()

    def _flush_pending(self):
        self._flush_timer.stop()
        if not self._pending or not self._connected:
            return
        updates = dict(self._pending)
        self._pending.clear()
        self._bridge.set_parameters(updates)
        self._set_message("正在应用 {} 个参数…".format(len(updates)))

    def _flush_now(self):
        self._flush_timer.stop()
        self._flush_pending()

    def _reset_defaults(self):
        if not self._connected:
            return
        changed = 0
        for spec in PARAMETERS:
            if spec["name"] in ("input_path", "output_prefix"):
                continue
            default = spec["default"]
            if self._values.get(spec["name"]) == default:
                continue
            self._values[spec["name"]] = default
            self._set_widget_value(spec["name"], default)
            if spec["name"] == "poses_file":
                self._poses_auto = False
            self._pending[spec["name"]] = default
            changed += 1
        if changed:
            self._flush_now()
        else:
            self._set_message("参数已经是默认值")

    def _apply_preset(self, values, label):
        """Apply preset overrides; queue them if the node is not connected yet."""
        changed = 0
        for spec in PARAMETERS:
            name = spec["name"]
            if name in ("input_path", "output_prefix"):
                continue
            value = values[name]
            if self._values.get(name) == value:
                continue
            self._set_widget_value(name, value)
            self._pending[name] = value
            changed += 1
        if not changed:
            self._set_message("当前参数已经是{}".format(label))
            return
        if self._connected:
            self._flush_now()
        else:
            self._set_message("已应用{}，连接节点后自动下发".format(label))

    def _apply_nav_preset(self):
        if not str(self._values.get("poses_file", "")).strip():
            self._set_message(
                "导航预设需要轨迹文件：选择 PCD 后会自动匹配同目录的 "
                "optimized_poses_batch.txt 等；都没有时请手动指定 poses_file",
                error=True)
            return
        self._apply_preset(nav_preset_values(), "导航预设")

    def _apply_bbs_preset(self):
        self._apply_preset(bbs_preset_values(), "BBS 预设")

    def _apply_wall_preset(self):
        self._apply_preset(wall_preset_values(), "墙体预设")

    # ------------------------------------------------------------------
    # bridge events
    # ------------------------------------------------------------------
    def _connect(self):
        name = self._node_edit.text().strip() or "/map_tuner"
        self._node_name = name
        self._reconnect_timer.stop()
        self._connect_btn.setEnabled(False)
        self._set_state("连接中…", "#ffb300")
        self._set_message("正在连接 {}…".format(name))
        self._bridge.connect_to_node(name)

    def _on_connected(self, name):
        self._connected = True
        self._node_name = name
        if self._node_edit.text().strip() != name:
            self._node_edit.blockSignals(True)
            self._node_edit.setText(name)
            self._node_edit.blockSignals(False)
        self._connect_btn.setEnabled(True)
        self._set_actions_enabled(True)
        self._set_state("已连接", "#43a047")
        self._set_message("已连接 {}，等待地图…".format(name))

    def _on_disconnected(self, reason):
        was_connected = self._connected
        self._connected = False
        if was_connected:
            # A failed connection attempt must keep an offline preset queued.
            self._pending.clear()
        self._connect_btn.setEnabled(True)
        self._set_actions_enabled(False)
        self._set_state("未连接", "#e53935")
        self._stats_label.setText("尚无地图")
        self._dirty_label.setText("")
        self._cloud_label.setText("点云 0")
        self._canvas.clear()
        self._view3d.clear()
        self._zoom_label.setText("")
        self._set_message(reason or "连接已断开", error=True)
        self._reconnect_timer.start()

    def _on_parameters(self, values):
        for name, value in values.items():
            if (name in self._widgets and value is not None
                    and name not in self._pending):
                self._set_widget_value(name, value)
        self._autofill_poses(self._values.get("input_path", ""))
        if self._pending and self._connected:
            self._flush_now()
        elif not self._stats and self._connected:
            self._set_message("已同步节点参数")

    def _on_param_result(self, ok, reason):
        if ok:
            self._set_message("参数已应用")
        else:
            self._pending.clear()
            self._set_message("参数被拒绝：{}".format(reason), error=True)
            self._bridge.refresh_parameters()

    def _on_service_result(self, tag, ok, message):
        label = _ACTION_NAMES.get(tag, tag)
        self._set_message("{}：{}".format(label, message), error=not ok)

    def _on_stats(self, stats):
        self._stats = stats
        state = stats.get("state", "?")
        text, color = _STATE_META.get(state, (state, "#9e9e9e"))
        self._set_state(text, color)

        width = int(stats.get("width", 0) or 0)
        height = int(stats.get("height", 0) or 0)
        if width and height:
            resolution = float(stats.get("resolution", 0.0) or 0.0)
            self._stats_label.setText(
                "{}×{} @ {:.3f} m   地面 {}   障碍 {}   连通块 {}   "
                "占据 {} / 自由 {}   渲染 {:.1f} ms".format(
                    width, height, resolution,
                    stats.get("ground_points", 0),
                    stats.get("obstacle_points", 0),
                    stats.get("obstacle_components", 0),
                    stats.get("occupied_cells", 0),
                    stats.get("free_cells", 0),
                    float(stats.get("render_ms", 0.0) or 0.0)))
            self._stats_label.setToolTip(
                "输入 {} 点，滤波后 {} 点\n离地 {} 点，无地面参考 {} 点\n"
                "障碍连通块 {} 个\n未知 {} 格\n原点 ({:.3f}, {:.3f})\n"
                "载入 {:.1f} ms".format(
                    stats.get("input_points", 0),
                    stats.get("filtered_points", 0),
                    stats.get("off_ground_points", 0),
                    stats.get("no_ground_reference_points", 0),
                    stats.get("obstacle_components", 0),
                    stats.get("unknown_cells", 0),
                    float(stats.get("origin_x", 0.0) or 0.0),
                    float(stats.get("origin_y", 0.0) or 0.0),
                    float(stats.get("load_ms", 0.0) or 0.0)))
        else:
            self._stats_label.setText("尚无地图")

        if stats.get("dirty"):
            self._dirty_label.setText("渲染排队中…")
        else:
            self._dirty_label.setText("")
        if state == "error":
            self._set_message(stats.get("message") or "渲染失败", error=True)
        self._update_cloud_tooltip()

    def _on_map(self, payload):
        self._canvas.set_map(payload)
        self._view3d.set_map(payload)
        frame = payload.get("frame_id", "map")
        if frame:
            self._canvas.setToolTip("frame_id: {}".format(frame))
            self._view3d.setToolTip("frame_id: {}".format(frame))

    def _on_cloud(self, payload):
        self._canvas.set_cloud(payload)
        self._view3d.set_cloud(payload)
        self._cloud_label.setText("点云 {}".format(self._canvas.cloud_count()))
        self._update_cloud_tooltip()

    def _update_cloud_tooltip(self):
        total = self._canvas.cloud_count()
        ground = self._stats.get("ground_points")
        obstacles = self._stats.get("obstacle_points")
        if ground is None or obstacles is None:
            return
        self._cloud_label.setToolTip(
            "地面 {} · 障碍 {} · 未入图 {}".format(
                ground, obstacles,
                max(0, total - int(ground) - int(obstacles))))

    def _toggle_cloud(self, checked):
        self._canvas.set_show_cloud(bool(checked))
        self._view3d.set_show_cloud(bool(checked))

    def _set_cloud_point_size(self, value):
        self._canvas.set_cloud_point_size(int(value))
        self._view3d.set_cloud_point_size(int(value))

    def _set_cloud_color_mode(self, index):
        mode = self._cloud_color_combo.itemData(index)
        self._canvas.set_cloud_color_mode(mode or "class")
        self._view3d.set_cloud_color_mode(mode or "class")

    def _on_cursor(self, wx, wy, cell):
        self._cursor_label.setText(
            "x {:+.2f}  y {:+.2f}  {}".format(wx, wy, cell))

    def _on_cursor_left(self):
        self._cursor_label.setText("")

    def _on_view_changed(self, scale):
        if self._view_mode == "3d":
            return
        if scale >= 10:
            text = "{:.0f} px/m".format(scale)
        else:
            text = "{:.2f} px/m".format(scale)
        self._zoom_label.setText(text)

    def _on_3d_view_changed(self, text):
        if self._view_mode == "3d":
            self._zoom_label.setText(text)

    def _set_view_mode(self, index):
        mode = self._view_combo.itemData(index) or "2d"
        self._view_mode = mode
        self._view_stack.setCurrentIndex(0 if mode == "2d" else 1)
        if mode == "3d":
            self._cursor_label.setText("")
            self._zoom_label.setText(self._view3d.view_text())
            self._fit_btn.setToolTip("按点云/地图范围重置 3D 视角（也可双击视图）")
        else:
            self._on_view_changed(self._canvas.zoom_scale())
            self._fit_btn.setToolTip("缩放并居中显示整张地图（也可双击画布）")

    def _on_log(self, message):
        self._set_message(message, error=True)

    # ------------------------------------------------------------------
    # toolbar actions
    # ------------------------------------------------------------------
    def _set_actions_enabled(self, enabled):
        for button in (self._load_btn, self._reload_btn, self._render_btn,
                       self._save_btn, self._copy_btn, self._defaults_btn,
                       self._open_dir_btn):
            button.setEnabled(enabled)

    def _browse_input(self):
        start = self._last_dir
        current = self._values.get("input_path", "")
        if current and os.path.exists(current):
            start = os.path.dirname(os.path.abspath(current))
        path, _ = QFileDialog.getOpenFileName(
            self, "选择三维一致性点云", start,
            "PCD 点云 (*.pcd);;所有文件 (*)")
        if not path:
            return
        self._last_dir = os.path.dirname(path)
        self._values["input_path"] = path
        self._set_widget_value("input_path", path)
        auto_poses = self._autofill_poses(path)
        if not self._connected:
            self._set_message("未连接节点，无法载入", error=True)
            return
        self._pending.pop("input_path", None)
        updates = {"input_path": path}
        if auto_poses is not None:
            self._pending.pop("poses_file", None)
            updates["poses_file"] = auto_poses
        self._bridge.set_parameters(updates)
        if auto_poses:
            self._set_message("正在载入 {}…（已自动匹配轨迹 {}）".format(
                os.path.basename(path), os.path.basename(auto_poses)))
        elif auto_poses == "":
            self._set_message("正在载入 {}…（同目录未找到轨迹文件）".format(
                os.path.basename(path)))
        else:
            self._set_message("正在载入 {}…".format(os.path.basename(path)))

    def _reload(self):
        self._bridge.call_service("reload", 60.0)

    def _render(self):
        self._bridge.call_service("render", 60.0)

    def _save_map(self):
        prefix = str(self._values.get("output_prefix", "")).strip()
        if not prefix:
            default = self._default_save_path()
            path, _ = QFileDialog.getSaveFileName(
                self, "保存 PGM + YAML", default, "PGM 图像 (*.pgm)")
            if not path:
                return
            for suffix in (".pgm", ".yaml", ".yml"):
                if path.lower().endswith(suffix):
                    path = path[:-len(suffix)]
                    break
            prefix = path
            self._values["output_prefix"] = prefix
            self._set_widget_value("output_prefix", prefix)
            self._pending.pop("output_prefix", None)
            self._bridge.set_parameters({"output_prefix": prefix})
        self._last_dir = os.path.dirname(prefix) or self._last_dir
        if self._pending:
            updates = dict(self._pending)
            self._pending.clear()
            self._bridge.set_parameters(updates)
        self._bridge.call_service("save", 30.0)
        self._set_message("正在保存 {} …".format(prefix))

    def _default_save_path(self):
        input_path = str(self._values.get("input_path", "")).strip()
        if input_path:
            stem = Path(input_path).stem
            return str(Path(self._last_dir) / (stem + "_nav2.pgm"))
        return str(Path(self._last_dir) / "nav2_map.pgm")

    def _copy_cli(self):
        command = build_cli_command(self._values)
        from PyQt5.QtWidgets import QApplication
        QApplication.clipboard().setText(command)
        self._set_message("已复制 CLI 命令（可直接在终端运行）")
        self._copy_btn.setToolTip(command)

    def _fit(self):
        if self._view_mode == "3d":
            self._view3d.fit()
        else:
            self._canvas.fit()

    def _toggle_grid(self, checked):
        self._canvas.set_show_grid(checked)
        self._view3d.set_show_grid(checked)

    def _open_output_dir(self):
        prefix = str(self._values.get("output_prefix", "")).strip()
        directory = os.path.dirname(os.path.abspath(prefix)) if prefix \
            else self._last_dir
        if not os.path.isdir(directory):
            self._set_message("目录不存在：{}".format(directory), error=True)
            return
        QDesktopServices.openUrl(QUrl.fromLocalFile(directory))

    def _set_state(self, text, color):
        self._state_dot.setStyleSheet(
            "color: {}; font-size: 15px;".format(color))
        self._state_label.setText(text)

    def _set_message(self, text, error=False):
        self._last_message = text
        color = "#e53935" if error else "#3a7bd5"
        self._message_label.setStyleSheet("color: {};".format(color))
        self._message_label.setText(text)
        self._message_label.setToolTip(text)

    # ------------------------------------------------------------------
    # settings / lifetime
    # ------------------------------------------------------------------
    def _restore_settings(self):
        settings = QSettings("bw_nav", "rqt_bw_map_tuner")
        node_name = settings.value("node_name", "/map_tuner", type=str)
        if node_name:
            self._node_name = node_name
            self._node_edit.setText(node_name)
        self._last_dir = settings.value(
            "last_dir", str(Path.home()), type=str) or str(Path.home())
        grid = settings.value("show_grid", True, type=bool)
        self._grid_check.setChecked(bool(grid))
        self._canvas.set_show_grid(bool(grid))
        show_cloud = settings.value("show_cloud", True, type=bool)
        self._cloud_check.setChecked(bool(show_cloud))
        self._canvas.set_show_cloud(bool(show_cloud))
        point_size = settings.value("cloud_point_size", 1, type=int)
        self._cloud_size_spin.setValue(int(point_size))
        color_mode = settings.value("cloud_color_mode", "class", type=str)
        index = self._cloud_color_combo.findData(color_mode)
        self._cloud_color_combo.setCurrentIndex(max(0, index))
        view_mode = settings.value("view_mode", "3d", type=str)
        view_index = self._view_combo.findData(view_mode)
        self._view_combo.setCurrentIndex(max(0, view_index))
        self._set_view_mode(max(0, view_index))
        if self._context is None:
            geometry = settings.value("geometry")
            if geometry is not None:
                self.restoreGeometry(geometry)
            splitter = settings.value("splitter")
            if splitter is not None:
                self._splitter.restoreState(splitter)

    def _persist_settings(self):
        settings = QSettings("bw_nav", "rqt_bw_map_tuner")
        settings.setValue("node_name", self._node_name)
        settings.setValue("last_dir", self._last_dir)
        settings.setValue("show_grid", self._canvas.show_grid())
        settings.setValue("show_cloud", self._canvas.show_cloud())
        settings.setValue("cloud_point_size", self._canvas.cloud_point_size())
        settings.setValue("cloud_color_mode", self._canvas.cloud_color_mode())
        settings.setValue("view_mode", self._view_mode)
        if self._context is None:
            settings.setValue("geometry", self.saveGeometry())
            settings.setValue("splitter", self._splitter.saveState())
        settings.sync()

    def save_plugin_settings(self, instance_settings):
        instance_settings.set_value("node_name", self._node_name)
        instance_settings.set_value("show_grid", self._canvas.show_grid())
        instance_settings.set_value("show_cloud", self._canvas.show_cloud())
        instance_settings.set_value(
            "cloud_color_mode", self._canvas.cloud_color_mode())
        instance_settings.set_value("view_mode", self._view_mode)

    def restore_plugin_settings(self, instance_settings):
        try:
            node_name = instance_settings.value("node_name", self._node_name)
            show_grid = instance_settings.value("show_grid",
                                                self._canvas.show_grid())
            show_cloud = instance_settings.value(
                "show_cloud", self._canvas.show_cloud())
            color_mode = instance_settings.value(
                "cloud_color_mode", self._canvas.cloud_color_mode())
            view_mode = instance_settings.value("view_mode",
                                                self._view_mode)
        except Exception:  # noqa: BLE001 - rqt settings backend differences
            return
        if node_name:
            self._node_name = str(node_name)
            self._node_edit.setText(self._node_name)
        self._grid_check.setChecked(bool(show_grid))
        self._canvas.set_show_grid(bool(show_grid))
        self._cloud_check.setChecked(bool(show_cloud))
        self._canvas.set_show_cloud(bool(show_cloud))
        index = self._cloud_color_combo.findData(str(color_mode))
        self._cloud_color_combo.setCurrentIndex(max(0, index))
        view_index = self._view_combo.findData(str(view_mode))
        self._view_combo.setCurrentIndex(max(0, view_index))
        self._set_view_mode(max(0, view_index))

    def shutdown(self):
        self._flush_timer.stop()
        self._reconnect_timer.stop()
        self._persist_settings()
        self._bridge.stop()

    def resizeEvent(self, event):  # noqa: N802
        super().resizeEvent(event)
