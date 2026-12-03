"""Exercise the real map rebuilder on small body-frame keyframe recordings."""

import os
from pathlib import Path
import struct
import subprocess

import pytest


EXECUTABLE = Path(os.environ.get(
    "REBUILD_PGO_MAP_EXECUTABLE",
    Path(__file__).resolve().parents[3] / "build/bw_fastlio_nav2/rebuild_pgo_consistent_map",
))
IDENTITY = "1 0 0 0 0 1 0 0 0 0 1 0"


def write_scan(path, points):
    header = (
        "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\n"
        "SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n"
        f"WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
        f"POINTS {len(points)}\nDATA binary\n"
    )
    path.write_bytes(header.encode() + b"".join(struct.pack("<4f", *p) for p in points))


def rebuild(tmp_path, points, *extra, pose=IDENTITY):
    scans = tmp_path / "Scans"
    scans.mkdir(exist_ok=True)
    for index in range(2):
        write_scan(scans / f"{index:06d}.pcd", points)
    poses = tmp_path / "poses.txt"
    poses.write_text(f"{pose}\n{pose}\n")
    output = tmp_path / "map.pcd"
    result = subprocess.run([
        str(EXECUTABLE), "--scans-directory", str(scans),
        "--poses", str(poses), "--output", str(output), "--threads", "2",
        *extra,
    ], capture_output=True, text=True, check=False, timeout=30)
    return result, output


def read_points(path):
    data = path.read_bytes().split(b"DATA binary\n", 1)[1]
    return list(struct.iter_unpack("<4f", data))


def test_default_removes_self_including_box_faces_but_keeps_nearby_and_overhead(tmp_path):
    inside = [
        (0, 0, 0), (-.50, 0, 0), (.17, 0, 0),
        (0, -.35, 0), (0, .35, 0), (0, 0, -.25), (0, 0, .25),
    ]
    outside = [
        (-.501, 0, 0), (.171, 0, 0), (0, -.351, 0),
        (0, .351, 0), (0, 0, -.251), (0, 0, .251), (0, 0, 1),
    ]
    points = [(*xyz, float(i)) for i, xyz in enumerate(inside + outside)]
    result, output = rebuild(tmp_path, points)
    assert result.returncode == 0, result.stderr
    assert "dropped_self     14" in result.stdout  # two keyframes
    assert sorted(p[3] for p in read_points(output)) == list(range(7, 14))


def test_filter_is_applied_before_rotated_translated_pose(tmp_path):
    # The environment point lands inside the WORLD-space self box. The self
    # point lands outside it: selecting in the wrong frame reverses the result.
    pose = "0 -1 0 -0.1 1 0 0 -1 0 0 1 0"
    result, output = rebuild(
        tmp_path, [(-.15, 0, .1, 1), (1, 0, .1, 2)], pose=pose,
    )
    assert result.returncode == 0, result.stderr
    points = read_points(output)
    assert len(points) == 1
    assert points[0] == pytest.approx((-.1, 0, .1, 2))


def test_can_disable_or_override_body_box(tmp_path):
    points = [(-.15, 0, .1, 1), (1, 0, .1, 2)]
    for extra in (("--self-filter", "false"), ("--self-min-x", "-0.1")):
        result, output = rebuild(tmp_path, points, *extra)
        assert result.returncode == 0, result.stderr
        assert "dropped_self     0" in result.stdout
        assert sorted(p[3] for p in read_points(output)) == [1, 2]


@pytest.mark.parametrize("extra", [
    ("--self-min-x", "0.17"),
    ("--self-max-z", "nan"),
    ("--self-filter", "invalid"),
])
def test_rejects_invalid_self_filter_configuration(tmp_path, extra):
    result, output = rebuild(tmp_path, [(1, 0, 0, 1)], *extra)
    assert result.returncode != 0
    assert "self-filter" in result.stderr
    assert not output.exists()


def test_missing_keyframe_fails_before_overwriting_existing_map(tmp_path):
    scans = tmp_path / "Scans"
    scans.mkdir()
    write_scan(scans / "000000.pcd", [(1, 0, 0, 1)])
    poses = tmp_path / "poses.txt"
    poses.write_text(f"{IDENTITY}\n{IDENTITY}\n")
    output = tmp_path / "map.pcd"
    output.write_bytes(b"previous map must survive")
    result = subprocess.run([
        str(EXECUTABLE), "--scans-directory", str(scans), "--poses", str(poses),
        "--output", str(output),
    ], capture_output=True, text=True, timeout=30)
    assert result.returncode != 0
    assert "missing required scan" in result.stderr
    assert "000001.pcd" in result.stderr
    assert output.read_bytes() == b"previous map must survive"
