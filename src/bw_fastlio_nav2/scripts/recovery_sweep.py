"""Collision and visibility checks for a short, straight recovery motion."""

import math

import numpy as np

from urdf_footprint import convex_hull, offset_convex


DIRECTIONS = ((-1, 0), (0, 1), (0, -1))
LABELS = ("back", "left", "right")
STOP_ZONE_OCCUPIED = "near-field stop zone occupied"
BRAKING_ROOM = 0.10
MARGIN = 0.02


def rotation(yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array(((c, -s), (s, c)))


def _sweep(hull, delta):
    return convex_hull(np.vstack((hull, hull + delta)))


def _intersects(polygon, points, cell_half_size=0.0):
    edges = np.roll(polygon, -1, axis=0) - polygon
    normals = np.vstack((np.column_stack((edges[:, 1], -edges[:, 0])), np.eye(2)))
    limits = polygon @ normals.T
    projected = points @ normals.T
    # SAT: include the full square of every occupied cell, not just its center.
    radius = cell_half_size * np.abs(normals).sum(axis=1)
    return np.any(np.all((projected >= limits.min(axis=0) - radius)
                         & (projected <= limits.max(axis=0) + radius), axis=1))


class RecoverySweep:
    def __init__(self, footprint, stop_zone):
        self.hull = self._hull(footprint)
        self.stop_zone = self._hull(stop_zone)
        self.padded = offset_convex(self.hull, MARGIN)
        self.near = _sweep(offset_convex(self.hull, 0.10), np.array((0.23, 0.0)))

    @staticmethod
    def _hull(vertices):
        vertices = np.asarray(vertices, dtype=float)
        if (vertices.ndim != 2 or vertices.shape[1] != 2 or len(vertices) < 3
                or not np.isfinite(vertices).all()):
            raise ValueError("invalid recovery polygon")
        hull = convex_hull(vertices)
        if len(hull) < 3:
            raise ValueError("degenerate recovery polygon")
        return hull

    def has_near_obstacle(self, scene):
        return scene.obstructed(self.near)

    def ranked_directions(self, scene):
        # Prefer stepping away from the occupied flank before trying reverse.
        flank = self.near[self.near[:, 1] >= 0, 1].max()
        x_min, x_max = self.near[:, 0].min(), self.near[:, 0].max()
        left = scene.obstructed(np.array(((x_min, 0.24), (x_max, 0.24),
                                         (x_max, flank), (x_min, flank))))
        right = scene.obstructed(np.array(((x_min, -flank), (x_max, -flank),
                                          (x_max, -0.24), (x_min, -0.24))))
        order = (2, 0, 1) if left and not right else (1, 0, 2) if right and not left else (0, 1, 2)
        return ((LABELS[i], DIRECTIONS[i]) for i in order)

    def block_reason(self, scene, direction, remaining):
        if _intersects(self.stop_zone, scene.obstacles):
            return STOP_ZONE_OCCUPIED
        distance = remaining + BRAKING_ROOM
        delta = distance * np.asarray(direction)
        if scene.obstructed(_sweep(self.padded, delta)):
            return "occupied or outside costmap"

        # Require recent low-beam returns beyond the leading boundary. An
        # unobserved area (e.g. behind the chassis) is not assumed clear.
        axis = 1 if direction[0] else 0
        leading = []
        for a, b in zip(self.padded, np.roll(self.padded, -1, axis=0)):
            edge = b - a
            if np.dot((edge[1], -edge[0]), direction) <= 1e-9:
                continue
            n = max(1, math.ceil(abs(edge[axis]) / 0.06))
            leading.extend(a + (index / n) * edge + delta for index in range(n + 1))
        if not leading or not scene.observed(np.asarray(leading)):
            return "insufficient LiDAR coverage"
        return None


class RecoveryScene:
    def __init__(self, pose, grid, obstacle_xy, ray_origin, ray_endpoints):
        self.pose = pose  # x, y, yaw in the rolling costmap frame
        self.rotation = rotation(pose[2])
        self.obstacles = (obstacle_xy - pose[:2]) @ self.rotation
        info = grid.info
        origin = info.origin.position
        self.origin = np.array((origin.x, origin.y))
        self.resolution = info.resolution
        self.shape = np.array((info.width, info.height))
        costs = np.asarray(grid.data, dtype=np.int8).reshape(info.height, info.width)
        row, col = np.nonzero((costs >= 100) | (costs < 0))
        self.blocked = self.origin + (np.column_stack((col, row)) + 0.5) * self.resolution
        rays = ray_endpoints - ray_origin
        lengths = np.linalg.norm(rays, axis=1)
        valid = lengths > 0.05
        self.ray_origin = ray_origin
        self.ray_lengths = lengths[valid]
        self.ray_units = rays[valid] / self.ray_lengths[:, None]

    def obstructed(self, polygon):
        if _intersects(polygon, self.obstacles):
            return True
        world = polygon @ self.rotation.T + self.pose[:2]
        low, high = world.min(axis=0), world.max(axis=0)
        if np.any(low < self.origin) or np.any(high >= self.origin + self.shape * self.resolution):
            return True
        half = self.resolution / 2
        close = self.blocked[np.all((self.blocked >= low - half)
                                    & (self.blocked <= high + half), axis=1)]
        return _intersects(world, close, half)

    def observed(self, base_points):
        targets = base_points @ self.rotation.T + self.pose[:2] - self.ray_origin
        along = (targets[:, 0, None] * self.ray_units[:, 0]
                 + targets[:, 1, None] * self.ray_units[:, 1])
        across = np.abs(targets[:, 0, None] * self.ray_units[:, 1]
                        - targets[:, 1, None] * self.ray_units[:, 0])
        return bool(np.all(np.any((along > 0.0) & (across <= 0.035)
                                  & (self.ray_lengths >= along + 0.05), axis=1)))
