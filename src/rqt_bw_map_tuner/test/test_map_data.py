"""Tests for the occupancy row-order helper."""

import numpy as np

from rqt_bw_map_tuner.map_data import display_rows


def test_flips_occupancy_rows_for_display():
    data = np.zeros((4, 3), dtype=np.int8)
    data[0, 1] = 100          # grid origin row, smallest world y
    data[3, 2] = -1
    rows = display_rows(data)
    assert rows[3, 1] == 100  # image row 0 is the largest world y
    assert rows[0, 2] == -1
    assert np.array_equal(rows, data[::-1])


def test_returns_contiguous_int8():
    data = np.arange(12, dtype=np.int16).reshape(3, 4)
    rows = display_rows(data)
    assert rows.dtype == np.int8
    assert rows.flags["C_CONTIGUOUS"]
