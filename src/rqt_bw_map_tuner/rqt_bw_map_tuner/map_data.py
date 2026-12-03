"""Row-order helpers shared by the 2D canvas and the 3D view."""

from __future__ import annotations

import numpy as np


def display_rows(data):
    """Return occupancy rows in image order (row 0 is the largest world y).

    nav_msgs/OccupancyGrid stores row 0 at the grid origin, i.e. the smallest
    y, while QImage row 0 is drawn at the top of the widget, i.e. the largest
    y.  Flipping once here keeps both previews aligned with the cloud, with
    RViz and with the PGM written by the node.
    """
    rows = np.asarray(data, dtype=np.int8)
    return np.ascontiguousarray(np.flipud(rows))
