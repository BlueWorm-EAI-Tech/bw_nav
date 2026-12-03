"""RViz-style 3D point cloud view with an orbit camera.

The widget is a pure ``QPainter`` renderer: points are projected on the CPU and
splatted into an RGBA buffer with a painter's-algorithm depth order.  That keeps
the panel free of OpenGL / PyOpenGL dependencies and makes it work on software
X servers (CI, Xvfb) as well as on the robot.

Controls mirror RViz' orbit camera:

* left drag: rotate (yaw / pitch)
* middle or right drag: pan the look-at target
* wheel: dolly in / out
* double click: fit the cloud / map
"""

from __future__ import annotations

import math

import numpy as np
from PyQt5.QtCore import QPointF, Qt, pyqtSignal
from PyQt5.QtGui import (QColor, QFont, QImage, QPainter, QPen, QPolygonF,
                         QTransform)
from PyQt5.QtWidgets import QWidget

from .cloud_colors import cloud_colors
from .map_data import display_rows

_NEAR = 0.05
_MIN_DISTANCE = 0.6
_MAX_DISTANCE = 8000.0
_PITCH_LIMIT = math.radians(89.0)
_DEFAULT_FOV = 45.0


def orbit_eye(target, yaw, pitch, distance):
    """Return the eye position for a spherical orbit around ``target``."""
    cp = math.cos(pitch)
    return (target[0] + distance * cp * math.cos(yaw),
            target[1] + distance * cp * math.sin(yaw),
            target[2] + distance * math.sin(pitch))


def camera_basis(yaw, pitch):
    """Return (forward, right, up) unit vectors looking at the target."""
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    forward = np.array((-cp * cy, -cp * sy, -sp), dtype=np.float64)
    right = np.cross(forward, np.array((0.0, 0.0, 1.0)))
    norm = np.linalg.norm(right)
    if norm < 1e-9:
        right = np.array((0.0, 1.0, 0.0))
    else:
        right = right / norm
    up = np.cross(right, forward)
    return forward, right, up


def project_points(xyz, eye, forward, right, up, width, height, tan_v,
                   near=_NEAR):
    """Perspective-project ``xyz`` (N, 3).

    Returns ``(px, py, depth, valid)`` where ``valid`` marks points in front of
    the camera.  ``tan_v`` is ``tan(fov / 2)`` for the vertical axis.
    """
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.size == 0:
        empty = np.zeros(0, dtype=np.float64)
        return empty, empty, empty, np.zeros(0, dtype=bool)
    view = xyz - np.asarray(eye, dtype=np.float64)
    depth = view @ forward
    valid = depth > near
    safe = np.where(valid, depth, 1.0)
    aspect = float(width) / max(1.0, float(height))
    tan_h = tan_v * aspect
    ndc_x = (view @ right) / (safe * tan_h)
    ndc_y = (view @ up) / (safe * tan_v)
    px = (ndc_x + 1.0) * 0.5 * width
    py = (1.0 - ndc_y) * 0.5 * height
    return px, py, depth, valid


class CloudView3D(QWidget):
    """Interactive 3D view of the preview cloud and the occupancy plane."""

    view_changed = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(420, 320)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setMouseTracking(True)

        self._cloud_xyz = None
        self._cloud_classes = None
        self._cloud_colors = None
        self._cloud_version = 0
        self._color_key = None
        self._show_cloud = True
        self._point_size = 1
        self._color_mode = "class"

        self._map_image = None
        self._map_width = 0
        self._map_height = 0
        self._map_resolution = 0.05
        self._map_origin = (0.0, 0.0)
        self._show_map = True
        self._show_grid = True

        self._target = np.array((0.0, 0.0, 0.0))
        self._yaw = math.radians(-125.0)
        self._pitch = math.radians(32.0)
        self._distance = 30.0
        self._fov_deg = _DEFAULT_FOV
        self._fitted_once = False

        self._drag_button = None
        self._last_pos = None

    # ------------------------------------------------------------------
    # public API
    # ------------------------------------------------------------------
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
        rgba = np.zeros((height, width, 4), dtype=np.uint8)
        rgba[rows == 0] = (235, 235, 235, 120)
        rgba[rows == 100] = (22, 22, 22, 220)
        rgba[rows == -1] = (120, 126, 138, 42)
        rgba = np.ascontiguousarray(rgba)
        self._map_image = QImage(rgba.data, width, height, 4 * width,
                                 QImage.Format_RGBA8888).copy()
        self._map_width = width
        self._map_height = height
        self._map_resolution = float(payload.get("resolution", 0.05))
        self._map_origin = (float(payload.get("origin_x", 0.0)),
                            float(payload.get("origin_y", 0.0)))
        if not self._fitted_once:
            self.fit()
        self.update()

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
        self._color_key = None
        self._cloud_colors = None
        if not self._fitted_once:
            self.fit()
        self.update()

    def clear(self):
        self.clear_cloud()
        self._map_image = None
        self._map_width = 0
        self._map_height = 0
        self._fitted_once = False
        self.update()

    def clear_cloud(self):
        self._cloud_xyz = None
        self._cloud_classes = None
        self._cloud_version += 1
        self._color_key = None
        self._cloud_colors = None
        self.update()

    def cloud_count(self):
        return 0 if self._cloud_xyz is None else int(self._cloud_xyz.shape[0])

    def has_data(self):
        return self._cloud_xyz is not None or self._map_image is not None

    def show_cloud(self):
        return self._show_cloud

    def set_show_cloud(self, enabled):
        self._show_cloud = bool(enabled)
        self.update()

    def cloud_point_size(self):
        return self._point_size

    def set_cloud_point_size(self, pixels):
        self._point_size = max(1, min(8, int(pixels)))
        self.update()

    def cloud_color_mode(self):
        return self._color_mode

    def set_cloud_color_mode(self, mode):
        self._color_mode = "height" if mode == "height" else "class"
        if self._color_key is not None and self._color_key[1] != self._color_mode:
            self._color_key = None
            self._cloud_colors = None
        self.update()

    def show_grid(self):
        return self._show_grid

    def set_show_grid(self, enabled):
        self._show_grid = bool(enabled)
        self.update()

    def set_show_map(self, enabled):
        self._show_map = bool(enabled)
        self.update()

    def view_text(self):
        return "方位 {:.0f}° · 俯仰 {:.0f}° · 距离 {:.1f} m".format(
            math.degrees(self._yaw) % 360.0,
            math.degrees(self._pitch),
            self._distance)

    def set_view(self, yaw_deg, pitch_deg, distance):
        self._yaw = math.radians(yaw_deg)
        self._pitch = max(-_PITCH_LIMIT, min(_PITCH_LIMIT,
                                             math.radians(pitch_deg)))
        self._distance = max(_MIN_DISTANCE,
                             min(_MAX_DISTANCE, float(distance)))
        self.view_changed.emit(self.view_text())
        self.update()

    def fit(self):
        points = self._bounds_points()
        if points is None:
            self._target = np.zeros(3)
            self._distance = 30.0
            self._fitted_once = True
            self.view_changed.emit(self.view_text())
            self.update()
            return
        low = points.min(axis=0)
        high = points.max(axis=0)
        self._target = (low + high) * 0.5
        radius = max(1.0, float(np.linalg.norm(high - low)) * 0.5)
        distance = radius / math.tan(math.radians(self._fov_deg * 0.5)) * 1.15
        self._distance = max(2.0, min(_MAX_DISTANCE, distance))
        self._yaw = math.radians(-125.0)
        self._pitch = math.radians(32.0)
        self._fitted_once = True
        self.view_changed.emit(self.view_text())
        self.update()

    # ------------------------------------------------------------------
    # bounds / colours
    # ------------------------------------------------------------------
    def _bounds_points(self):
        if self._cloud_xyz is not None and len(self._cloud_xyz):
            return np.asarray(self._cloud_xyz, dtype=np.float64)
        if self._map_image is not None:
            ox, oy = self._map_origin
            width = self._map_width * self._map_resolution
            height = self._map_height * self._map_resolution
            return np.array(((ox, oy, 0.0), (ox + width, oy, 0.0),
                             (ox, oy + height, 0.0),
                             (ox + width, oy + height, 0.0)))
        return None

    def _colors(self):
        key = (self._cloud_version, self._color_mode)
        if self._cloud_colors is not None and self._color_key == key:
            return self._cloud_colors
        self._cloud_colors = cloud_colors(
            self._cloud_xyz, self._cloud_classes, self._color_mode)
        self._color_key = key
        return self._cloud_colors

    def _ground_bounds(self):
        if self._map_image is not None:
            ox, oy = self._map_origin
            return (ox, oy,
                    ox + self._map_width * self._map_resolution,
                    oy + self._map_height * self._map_resolution)
        if self._cloud_xyz is not None and len(self._cloud_xyz):
            x = self._cloud_xyz[:, 0]
            y = self._cloud_xyz[:, 1]
            return (float(x.min()), float(y.min()),
                    float(x.max()), float(y.max()))
        return (-10.0, -10.0, 10.0, 10.0)

    # ------------------------------------------------------------------
    # painting
    # ------------------------------------------------------------------
    def paintEvent(self, event):  # noqa: N802 - Qt naming
        painter = QPainter(self)
        painter.fillRect(self.rect(), QColor(22, 24, 28))
        if not self.has_data():
            self._paint_placeholder(painter)
            painter.end()
            return

        width = max(1, self.width())
        height = max(1, self.height())
        tan_v = math.tan(math.radians(self._fov_deg * 0.5))
        eye = orbit_eye(self._target, self._yaw, self._pitch,
                        self._distance)
        forward, right, up = camera_basis(self._yaw, self._pitch)

        self._paint_ground(painter, eye, forward, right, up, tan_v,
                           width, height)
        self._paint_cloud(painter, eye, forward, right, up, tan_v,
                          width, height)
        self._paint_overlay(painter)
        painter.end()

    def _project(self, points, eye, forward, right, up, tan_v, width, height):
        return project_points(points, eye, forward, right, up, width, height,
                              tan_v)

    def _paint_ground(self, painter, eye, forward, right, up, tan_v,
                      width, height):
        x0, y0, x1, y1 = self._ground_bounds()
        if not np.isfinite([x0, y0, x1, y1]).all():
            return
        if self._show_map and self._map_image is not None:
            self._paint_map_plane(painter, eye, forward, right, up, tan_v,
                                  width, height)
        if self._show_grid:
            self._paint_grid(painter, eye, forward, right, up, tan_v,
                             width, height, x0, y0, x1, y1)
        self._paint_axes(painter, eye, forward, right, up, tan_v,
                         width, height)

    def _paint_map_plane(self, painter, eye, forward, right, up, tan_v,
                         width, height):
        ox, oy = self._map_origin
        world_w = self._map_width * self._map_resolution
        world_h = self._map_height * self._map_resolution
        world = np.array((
            (ox, oy + world_h, 0.0),
            (ox + world_w, oy + world_h, 0.0),
            (ox + world_w, oy, 0.0),
            (ox, oy, 0.0),
        ))
        px, py, depth, valid = self._project(
            world, eye, forward, right, up, tan_v, width, height)
        if not valid.all() or (depth < _NEAR).any():
            return
        source = QPolygonF([QPointF(0.0, 0.0),
                            QPointF(self._map_width, 0.0),
                            QPointF(self._map_width, self._map_height),
                            QPointF(0.0, self._map_height)])
        target = QPolygonF([QPointF(float(px[i]), float(py[i]))
                            for i in range(4)])
        transform = QTransform()
        if not QTransform.quadToQuad(source, target, transform):
            return
        painter.save()
        painter.setRenderHint(QPainter.SmoothPixmapTransform, True)
        painter.setTransform(transform)
        painter.drawImage(QPointF(0.0, 0.0), self._map_image)
        painter.restore()

    def _paint_grid(self, painter, eye, forward, right, up, tan_v,
                    width, height, x0, y0, x1, y1):
        span = max(x1 - x0, y1 - y0)
        step = 1.0
        for candidate in (1.0, 2.0, 5.0, 10.0, 20.0, 50.0):
            step = candidate
            if span / candidate <= 60.0:
                break
        x0 = math.floor(x0 / step) * step
        y0 = math.floor(y0 / step) * step
        lines = []
        x = x0
        while x <= x1 + step * 0.5:
            lines.append(((x, y0, 0.0), (x, y1, 0.0)))
            x += step
        y = y0
        while y <= y1 + step * 0.5:
            lines.append(((x0, y, 0.0), (x1, y, 0.0)))
            y += step
        if not lines:
            return
        segments = np.array(lines, dtype=np.float64)
        points = segments.reshape(-1, 3)
        px, py, depth, valid = self._project(
            points, eye, forward, right, up, tan_v, width, height)
        valid = valid.reshape(-1, 2)
        px = px.reshape(-1, 2)
        py = py.reshape(-1, 2)
        painter.save()
        painter.setRenderHint(QPainter.Antialiasing, True)
        for index in range(len(lines)):
            if not valid[index].all():
                continue
            painter.setPen(QPen(QColor(70, 76, 88, 170), 1))
            painter.drawLine(QPointF(float(px[index, 0]),
                                     float(py[index, 0])),
                             QPointF(float(px[index, 1]),
                                     float(py[index, 1])))
        painter.restore()

    def _paint_axes(self, painter, eye, forward, right, up, tan_v,
                    width, height):
        ox, oy = (self._map_origin if self._map_image is not None else (0, 0))
        length = 2.0
        axes = (
            ((ox, oy, 0.0), (ox + length, oy, 0.0), QColor(220, 70, 70)),
            ((ox, oy, 0.0), (ox, oy + length, 0.0), QColor(70, 200, 100)),
            ((ox, oy, 0.0), (ox, oy, length), QColor(80, 140, 230)),
        )
        painter.save()
        painter.setRenderHint(QPainter.Antialiasing, True)
        for start, end, color in axes:
            px, py, depth, valid = self._project(
                np.array((start, end)), eye, forward, right, up, tan_v,
                width, height)
            if not valid.all():
                continue
            painter.setPen(QPen(color, 2))
            painter.drawLine(QPointF(float(px[0]), float(py[0])),
                             QPointF(float(px[1]), float(py[1])))
        painter.restore()

    def _paint_cloud(self, painter, eye, forward, right, up, tan_v,
                     width, height):
        if (not self._show_cloud) or self._cloud_xyz is None:
            return
        if self._cloud_xyz.shape[0] == 0:
            return
        px, py, depth, valid = self._project(
            self._cloud_xyz, eye, forward, right, up, tan_v, width, height)
        if not valid.any():
            return
        inside = (valid & np.isfinite(px) & np.isfinite(py) &
                  (px >= 0.0) & (px < width) & (py >= 0.0) & (py < height))
        indices = np.nonzero(inside)[0]
        if indices.size == 0:
            return
        order = indices[np.argsort(-depth[indices])]
        colors = self._colors()[order]
        rows = np.rint(py[order]).astype(np.int32)
        cols = np.rint(px[order]).astype(np.int32)
        size = self._point_size
        offsets = [(dy, dx) for dy in range(size) for dx in range(size)]
        if size > 1:
            half = size // 2
            offsets = [(dy - half, dx - half) for dy in range(size)
                       for dx in range(size)]
        rgba = np.zeros((height, width, 4), dtype=np.uint8)
        chunk = 400
        for start in range(0, order.size, chunk):
            stop = min(start + chunk, order.size)
            chunk_rows = rows[start:stop]
            chunk_cols = cols[start:stop]
            chunk_colors = colors[start:stop]
            for dy, dx in offsets:
                r = chunk_rows + dy
                c = chunk_cols + dx
                ok = (r >= 0) & (r < height) & (c >= 0) & (c < width)
                if not ok.any():
                    continue
                rgba[r[ok], c[ok], :3] = chunk_colors[ok]
                rgba[r[ok], c[ok], 3] = 255
        image = QImage(rgba.data, width, height, 4 * width,
                       QImage.Format_RGBA8888).copy()
        painter.drawImage(0, 0, image)

    def _paint_overlay(self, painter):
        painter.save()
        font = QFont(self.font())
        font.setPointSize(8)
        painter.setFont(font)
        painter.setPen(QColor(200, 203, 208))
        painter.drawText(12, 20, "3D 点云 · " + self.view_text())
        painter.setPen(QColor(150, 155, 162))
        painter.drawText(12, self.height() - 10,
                         "左键旋转 · 中键/右键平移 · 滚轮缩放 · 双击适应")
        painter.restore()

    def _paint_placeholder(self, painter):
        painter.save()
        painter.setPen(QColor(170, 174, 180))
        font = QFont(self.font())
        font.setPointSize(10)
        painter.setFont(font)
        painter.drawText(self.rect(), Qt.AlignCenter,
                         "等待点云数据…\n连接节点并载入 PCD 后自动显示")
        painter.restore()

    # ------------------------------------------------------------------
    # interaction
    # ------------------------------------------------------------------
    def resizeEvent(self, event):  # noqa: N802 - Qt naming
        super().resizeEvent(event)
        self.update()

    def mousePressEvent(self, event):  # noqa: N802 - Qt naming
        if event.button() in (Qt.LeftButton, Qt.MiddleButton,
                              Qt.RightButton):
            self._drag_button = event.button()
            self._last_pos = event.pos()
            self.setCursor(Qt.ClosedHandCursor)
        super().mousePressEvent(event)

    def mouseMoveEvent(self, event):  # noqa: N802 - Qt naming
        if self._drag_button is None or self._last_pos is None:
            return
        delta = event.pos() - self._last_pos
        self._last_pos = event.pos()
        if self._drag_button == Qt.LeftButton:
            self._yaw -= delta.x() * 0.006
            self._pitch = max(-_PITCH_LIMIT,
                              min(_PITCH_LIMIT,
                                  self._pitch + delta.y() * 0.006))
        else:
            tan_v = math.tan(math.radians(self._fov_deg * 0.5))
            scale = (2.0 * self._distance * tan_v /
                     max(1.0, float(self.height())))
            _, right, up = camera_basis(self._yaw, self._pitch)
            self._target = (self._target - right * delta.x() * scale +
                            up * delta.y() * scale)
        self.view_changed.emit(self.view_text())
        self.update()

    def mouseReleaseEvent(self, event):  # noqa: N802 - Qt naming
        self._drag_button = None
        self._last_pos = None
        self.unsetCursor()
        super().mouseReleaseEvent(event)

    def wheelEvent(self, event):  # noqa: N802 - Qt naming
        delta = event.angleDelta().y()
        if delta:
            self._distance = max(
                _MIN_DISTANCE,
                min(_MAX_DISTANCE,
                    self._distance * math.exp(-delta / 120.0 * 0.15)))
            self.view_changed.emit(self.view_text())
            self.update()
        event.accept()

    def mouseDoubleClickEvent(self, event):  # noqa: N802 - Qt naming
        self.fit()
        event.accept()
