"""Shared colours for the point cloud preview layers."""

from __future__ import annotations

import numpy as np

# Classes published by the node in the intensity field of the preview cloud.
CLASS_COLORS = np.array(
    ((70, 200, 90), (235, 80, 80), (90, 150, 250), (200, 200, 200)),
    dtype=np.uint8)

HEIGHT_STOPS = np.array(
    ((40, 70, 180), (40, 190, 220), (120, 225, 90), (245, 210, 70),
     (235, 90, 60)),
    dtype=np.uint8)


def cloud_colors(xyz, classes, mode):
    """Return an (N, 3) uint8 colour array for the preview cloud."""
    if xyz is None or len(xyz) == 0:
        return np.zeros((0, 3), dtype=np.uint8)
    xyz = np.asarray(xyz, dtype=np.float32)
    if mode == "height":
        z = xyz[:, 2]
        finite = np.isfinite(z)
        if finite.any():
            low, high = np.percentile(z[finite], (2.0, 98.0))
        else:
            low, high = 0.0, 0.0
        if high - low < 1e-6:
            normalized = np.full(len(z), 0.5, dtype=np.float32)
        else:
            normalized = np.clip((z - low) / (high - low), 0.0, 1.0)
        positions = np.linspace(0.0, 1.0, len(HEIGHT_STOPS))
        colors = np.empty((len(z), 3), dtype=np.uint8)
        for channel in range(3):
            colors[:, channel] = np.interp(
                normalized, positions,
                HEIGHT_STOPS[:, channel]).astype(np.uint8)
        return colors
    index = np.clip(np.asarray(classes, dtype=np.int32),
                    0, len(CLASS_COLORS) - 1)
    return CLASS_COLORS[index]
