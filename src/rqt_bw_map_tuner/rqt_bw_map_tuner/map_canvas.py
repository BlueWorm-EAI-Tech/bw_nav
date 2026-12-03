"""Interactive PGM-style preview canvas.

The widget renders the occupancy grid exactly like the generated PGM
(0 = occupied -> black, 254 = free -> white, 205 = unknown -> grey) and
supports pan / zoom / fit plus a cursor read-out in map coordinates.
"""

from __future__ import annotations

import math

import numpy as np
from PyQt5.QtCore import QPointF, QRectF, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QFont, QImage, QPainter, QPen
from PyQt5.QtWidgets import QWidget

from .cloud_colors import cloud_colors
from .map_data import display_rows

OCCUPIED = 100
FREE = 0
UNKNOWN = -1

_STATE_NAMES = {OCCUPIED: "占据", FREE: "自由", UNKNOWN: "未知"}

_GRID_STEPS = (0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0,
               100.0, 200.0, 500.0, 1000.0)


class MapCanvas(QWidget):
    cursor_moved = pyqtSignal(float, float, str)
    cursor_left = pyqtSignal()
    view_changed = pyqtSignal(float)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(420, 320)
        self.setMouseTracking(True)
        self.setFocusPolicy(Qt.StrongFocus)

        self._data = None
        self._image = None
        self._width = 0
        self._height = 0
        self._resolution = 0.05
        self._origin = (0.0, 0.0)
        self._frame_id = "map"
        self._scale = 20.0          # screen pixels per meter
        self._center = (0.0, 0.0)   # world coordinate at widget centre
        self._show_grid = True
        self._panning = False
        self._last_mouse = None
        self._fitted_once = False

        self._cloud_xyz = None
        self._cloud_classes = None
        self._cloud_version = 0
        self._show_cloud = True
        self._cloud_point_size = 1
        self._cloud_color_mode = "class"
        self._cloud_color_key = None
        self._cloud_colors = None
        self._cloud_key = None
        self._cloud_image_cache = None

    # ------------------------------------------------------------------
    # public API
    # ------------------------------------------------------------------
    def has_map(self):
        return self._image is not None

    def set_show_grid(self, enabled):
        self._show_grid = bool(enabled)
        self.update()

    def show_grid(self):
        return self._show_grid

    def clear(self):
        self._data = None
        self._image = None
        self._width = 0
        self._height = 0
        self._fitted_once = False
        self.clear_cloud()
        self.update()

    def set_show_cloud(self, enabled):
        self._show_cloud = bool(enabled)
        self._invalidate_cloud_layer()
        self.update()

    def show_cloud(self):
        return self._show_cloud

    def set_cloud_point_size(self, pixels):
        self._cloud_point_size = max(1, min(8, int(pixels)))
        self._invalidate_cloud_layer()
        self.update()

    def cloud_point_size(self):
        return self._cloud_point_size

    def set_cloud_color_mode(self, mode):
        self._cloud_color_mode = "height" if mode == "height" else "class"
        self._invalidate_cloud_layer()
        self.update()

    def cloud_color_mode(self):
        return self._cloud_color_mode

    def zoom_scale(self):
        return self._scale

    def cloud_count(self):
        return 0 if self._cloud_xyz is None else int(self._cloud_xyz.shape[0])

    def clear_cloud(self):
        self._cloud_xyz = None
        self._cloud_classes = None
        self._cloud_version += 1
        self._invalidate_cloud_layer()

    def set_cloud(self, payload):
        xyz = payload.get("xyz")
        if xyz is None:
            self.clear_cloud()
            return
        xyz = np.asarray(xyz, dtype=np.float32)
        if xyz.ndim != 2 or xyz.shape[1] != 3 or xyz.shape[0] == 0:
            self.clear_cloud()
            return
        classes = payload.get("classes")
        if classes is None or len(classes) != len(xyz):
            classes = np.zeros(len(xyz), dtype=np.int8)
        else:
            classes = np.asarray(classes, dtype=np.int8)
        self._cloud_xyz = np.ascontiguousarray(xyz)
        self._cloud_classes = classes
        self._cloud_version += 1
        self._invalidate_cloud_layer()
        self.update()

    def set_map(self, payload):
        data = payload.get("data")
        width = int(payload.get("width", 0))
        height = int(payload.get("height", 0))
        if data is None or width <= 0 or height <= 0:
            return
        data = np.asarray(data, dtype=np.int8)
        if data.shape != (height, width):
            return
        rows = display_rows(data)
        rgb = np.empty((height, width, 3), dtype=np.uint8)
        rgb[:, :] = (205, 205, 205)
        rgb[rows == FREE] = (255, 255, 255)
        rgb[rows == OCCUPIED] = (0, 0, 0)
        image = QImage(rgb.data, width, height, 3 * width,
                       QImage.Format_RGB888).copy()
        size_changed = (width, height) != (self._width, self._height)
        self._data = data
        self._image = image
        self._width = width
        self._height = height
        self._resolution = float(payload.get("resolution", 0.05))
        self._origin = (float(payload.get("origin_x", 0.0)),
                        float(payload.get("origin_y", 0.0)))
        self._frame_id = payload.get("frame_id", "map")
        if not self._fitted_once or size_changed:
            self.fit()
        self.update()

    def map_info(self):
        if not self.has_map():
            return {}
        return {
            "width": self._width,
            "height": self._height,
            "resolution": self._resolution,
            "origin": self._origin,
            "frame_id": self._frame_id,
        }

    def fit(self):
        if not self.has_map():
            return
        world_w = self._width * self._resolution
        world_h = self._height * self._resolution
        margin = 36
        avail_w = max(80, self.width() - 2 * margin)
        avail_h = max(80, self.height() - 2 * margin)
        if world_w <= 0 or world_h <= 0:
            return
        self._scale = max(0.02, min(avail_w / world_w, avail_h / world_h))
        self._center = (self._origin[0] + world_w / 2.0,
                        self._origin[1] + world_h / 2.0)
        self._fitted_once = True
        self.view_changed.emit(self._scale)
        self.update()

    # ------------------------------------------------------------------
    # coordinate helpers
    # ------------------------------------------------------------------
    def _left(self):
        return self._center[0] - self.width() / (2.0 * self._scale)

    def _top(self):
        return self._center[1] + self.height() / (2.0 * self._scale)

    def _to_screen(self, wx, wy):
        return QPointF((wx - self._left()) * self._scale,
                       (self._top() - wy) * self._scale)

    def _to_world(self, x, y):
        return (self._left() + x / self._scale,
                self._top() - y / self._scale)

    def _cell_state(self, wx, wy):
        if not self.has_map():
            return "无地图"
        ix = int(math.floor((wx - self._origin[0]) / self._resolution))
        iy = int(math.floor((wy - self._origin[1]) / self._resolution))
        if 0 <= ix < self._width and 0 <= iy < self._height:
            value = int(self._data[iy, ix])
            return _STATE_NAMES.get(value, str(value))
        return "地图外"

    def _nice_step(self, min_pixels):
        target = min_pixels / max(self._scale, 1e-9)
        for step in _GRID_STEPS:
            if step >= target:
                return step
        return _GRID_STEPS[-1]

    # ------------------------------------------------------------------
    # painting
    # ------------------------------------------------------------------
    def paintEvent(self, event):  # noqa: N802 - Qt naming
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor(30, 32, 36))
        if not self.has_map():
            self._paint_placeholder(painter)
            painter.end()
            return

        self._paint_grid(painter)

        world_w = self._width * self._resolution
        world_h = self._height * self._resolution
        top_left = self._to_screen(self._origin[0],
                                   self._origin[1] + world_h)
        rect = QRectF(top_left.x(), top_left.y(),
                      world_w * self._scale, world_h * self._scale)
        painter.setRenderHint(QPainter.SmoothPixmapTransform,
                              self._scale * self._resolution < 2.0)
        painter.drawImage(rect, self._image)
        painter.setRenderHint(QPainter.SmoothPixmapTransform, False)
        painter.setPen(QPen(QColor(150, 150, 150), 1))
        painter.drawRect(rect)

        if self._show_grid and self._scale * self._resolution >= 12.0:
            self._paint_cell_grid(painter, rect)
        self._paint_cloud(painter, rect)
        self._paint_origin(painter)
        self._paint_scale_bar(painter)
        painter.end()

    def _paint_placeholder(self, painter):
        painter.setPen(QColor(190, 192, 196))
        font = QFont(self.font())
        font.setPointSize(max(11, font.pointSize() + 2))
        painter.setFont(font)
        painter.drawText(self.rect().adjusted(0, -20, 0, -20),
                         Qt.AlignCenter, "等待地图数据…")
        font.setPointSize(max(9, font.pointSize() - 2))
        painter.setFont(font)
        painter.setPen(QColor(130, 133, 138))
        painter.drawText(self.rect().adjusted(0, 30, 0, 30), Qt.AlignCenter,
                         "在左侧设置输入 PCD，节点渲染后自动显示")

    def _paint_grid(self, painter):
        if not self._show_grid:
            return
        step = self._nice_step(70.0)
        left, top = self._to_world(0, 0)
        right, bottom = self._to_world(self.width(), self.height())
        painter.setPen(QPen(QColor(62, 66, 72), 1))
        x = math.ceil(left / step) * step
        while x <= right:
            sx = (x - self._left()) * self._scale
            painter.drawLine(QPointF(sx, 0), QPointF(sx, self.height()))
            x += step
        y = math.ceil(bottom / step) * step
        while y <= top:
            sy = (self._top() - y) * self._scale
            painter.drawLine(QPointF(0, sy), QPointF(self.width(), sy))
            y += step

        if step * self._scale < 60.0:
            return
        painter.setPen(QColor(110, 114, 120))
        font = QFont(self.font())
        font.setPointSize(8)
        painter.setFont(font)
        x = math.ceil(left / step) * step
        while x <= right:
            sx = (x - self._left()) * self._scale
            painter.drawText(QPointF(sx + 3, self.height() - 5),
                             "{:g}".format(round(x, 3)))
            x += step
        y = math.ceil(bottom / step) * step
        while y <= top:
            sy = (self._top() - y) * self._scale
            painter.drawText(QPointF(4, sy - 3), "{:g}".format(round(y, 3)))
            y += step

    def _paint_cell_grid(self, painter, rect):
        cell_px = self._scale * self._resolution
        cols = int(rect.width() / cell_px) + 2
        rows = int(rect.height() / cell_px) + 2
        if cols * rows > 40000:
            return
        painter.save()
        painter.setClipRect(rect)
        painter.setPen(QPen(QColor(0, 0, 0, 28), 1))
        for index in range(cols + 1):
            x = rect.left() + index * cell_px
            painter.drawLine(QPointF(x, rect.top()), QPointF(x, rect.bottom()))
        for index in range(rows + 1):
            y = rect.top() + index * cell_px
            painter.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
        painter.restore()

    def _paint_origin(self, painter):
        origin = self._to_screen(*self._origin)
        if not self.rect().adjusted(-200, -200, 200, 200).contains(
                origin.toPoint()):
            return
        painter.setPen(QPen(QColor(220, 70, 70), 2))
        painter.drawLine(origin,
                         self._to_screen(self._origin[0] + 1.0, self._origin[1]))
        painter.setPen(QPen(QColor(70, 200, 100), 2))
        painter.drawLine(origin,
                         self._to_screen(self._origin[0], self._origin[1] + 1.0))
        painter.setPen(QColor(230, 230, 230))
        font = QFont(self.font())
        font.setPointSize(8)
        painter.setFont(font)
        painter.drawText(origin + QPointF(5, -6), "origin")

    def _paint_scale_bar(self, painter):
        meters = self._nice_step(110.0)
        length = meters * self._scale
        if length <= 4 or length > self.width() - 40:
            return
        x = 18
        y = self.height() - 26
        painter.setPen(QPen(QColor(20, 20, 20, 180), 5))
        painter.drawLine(QPointF(x, y), QPointF(x + length, y))
        painter.setPen(QPen(QColor(240, 240, 240), 3))
        painter.drawLine(QPointF(x, y), QPointF(x + length, y))
        painter.setPen(QColor(235, 235, 235))
        font = QFont(self.font())
        font.setPointSize(8)
        painter.setFont(font)
        painter.drawText(QPointF(x, y - 6), "{:g} m".format(meters))
        painter.setPen(QColor(160, 163, 168))
        painter.drawText(QPointF(x, self.height() - 8),
                         "滚轮缩放 · 左键拖动 · 双击适应")

    # ------------------------------------------------------------------
    # point cloud overlay
    # ------------------------------------------------------------------
    def _invalidate_cloud_layer(self):
        self._cloud_key = None
        self._cloud_image_cache = None

    def _cloud_color_array(self):
        key = (self._cloud_version, self._cloud_color_mode)
        if self._cloud_colors is not None and self._cloud_color_key == key:
            return self._cloud_colors
        colors = cloud_colors(self._cloud_xyz, self._cloud_classes,
                              self._cloud_color_mode)
        self._cloud_colors = colors
        self._cloud_color_key = key
        return colors

    def _ensure_cloud_image(self):
        if (not self._show_cloud) or self._cloud_xyz is None:
            return None
        width, height = self.width(), self.height()
        if width <= 0 or height <= 0:
            return None
        key = (self._cloud_version, round(self._scale, 6), self._center,
               width, height, self._cloud_point_size,
               self._cloud_color_mode)
        if key == self._cloud_key:
            return self._cloud_image_cache

        xyz = self._cloud_xyz
        finite = np.isfinite(xyz).all(axis=1)
        screen_x = (xyz[finite, 0] - self._left()) * self._scale
        screen_y = (self._top() - xyz[finite, 1]) * self._scale
        inside = ((screen_x >= 0.0) & (screen_x < width) &
                  (screen_y >= 0.0) & (screen_y < height))
        if not inside.any():
            self._cloud_key = key
            self._cloud_image_cache = None
            return None

        columns = screen_x[inside].astype(np.int32)
        rows = screen_y[inside].astype(np.int32)
        colors = self._cloud_color_array()[finite][inside]
        rgba = np.zeros((height, width, 4), dtype=np.uint8)
        size = max(1, int(self._cloud_point_size))
        for offset_y in range(size):
            shifted_rows = rows + offset_y
            rows_ok = shifted_rows < height
            if not rows_ok.any():
                continue
            for offset_x in range(size):
                shifted_columns = columns + offset_x
                ok = rows_ok & (shifted_columns < width)
                if not ok.any():
                    continue
                rgba[shifted_rows[ok], shifted_columns[ok], :3] = colors[ok]
                rgba[shifted_rows[ok], shifted_columns[ok], 3] = 235

        image = QImage(rgba.data, width, height, 4 * width,
                       QImage.Format_RGBA8888).copy()
        self._cloud_key = key
        self._cloud_image_cache = image
        return image

    def _paint_cloud(self, painter, rect):
        image = self._ensure_cloud_image()
        if image is None:
            return
        painter.save()
        painter.setClipRect(rect)
        painter.drawImage(0, 0, image)
        painter.restore()

    # ------------------------------------------------------------------
    # interaction
    # ------------------------------------------------------------------
    def wheelEvent(self, event):  # noqa: N802
        if not self.has_map():
            return
        position = event.pos()
        before = self._to_world(position.x(), position.y())
        steps = event.angleDelta().y() / 120.0
        if steps == 0:
            return
        new_scale = self._scale * (1.2 ** steps)
        new_scale = max(0.02, min(4000.0, new_scale))
        if abs(new_scale - self._scale) < 1e-9:
            return
        self._scale = new_scale
        after = self._to_world(position.x(), position.y())
        self._center = (self._center[0] + (before[0] - after[0]),
                        self._center[1] + (before[1] - after[1]))
        self.view_changed.emit(self._scale)
        self._emit_cursor(position)
        self.update()

    def mousePressEvent(self, event):  # noqa: N802
        if event.button() == Qt.LeftButton and self.has_map():
            self._panning = True
            self._last_mouse = event.pos()
            self.setCursor(Qt.ClosedHandCursor)

    def mouseMoveEvent(self, event):  # noqa: N802
        if self._panning and self._last_mouse is not None:
            delta = event.pos() - self._last_mouse
            self._last_mouse = event.pos()
            self._center = (self._center[0] - delta.x() / self._scale,
                            self._center[1] + delta.y() / self._scale)
            self.update()
        self._emit_cursor(event.pos())

    def mouseReleaseEvent(self, event):  # noqa: N802
        if event.button() == Qt.LeftButton and self._panning:
            self._panning = False
            self.setCursor(Qt.ArrowCursor)

    def mouseDoubleClickEvent(self, event):  # noqa: N802
        if event.button() == Qt.LeftButton:
            self.fit()

    def leaveEvent(self, event):  # noqa: N802
        self.cursor_left.emit()

    def _emit_cursor(self, position):
        wx, wy = self._to_world(position.x(), position.y())
        self.cursor_moved.emit(wx, wy, self._cell_state(wx, wy))
