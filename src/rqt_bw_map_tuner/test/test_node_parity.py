"""End-to-end test: map_tuner node must match the CLI converter byte for byte.

The test starts the node, subscribes to its topics, calls its services and
compares the saved PGM/YAML with a fresh ``pcd_to_nav2_map`` run.  It also
exercises live parameter updates and rejection of invalid combinations.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import time
from pathlib import Path

import pytest

pytest.importorskip("rclpy")
pytest.importorskip("ament_index_python")

import numpy as np  # noqa: E402

from ament_index_python.packages import get_package_prefix  # noqa: E402
from nav_msgs.msg import OccupancyGrid  # noqa: E402
from rcl_interfaces.msg import (  # noqa: E402
    Parameter as ParameterMsg, ParameterType, ParameterValue)
from rcl_interfaces.srv import SetParameters  # noqa: E402
from rclpy.qos import (  # noqa: E402
    DurabilityPolicy, QoSProfile, ReliabilityPolicy)
from sensor_msgs.msg import PointCloud2  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402


def _make_pcd(path):
    """A small but valid map: ground grid plus a one-cell-thick wall."""
    points = []
    for ix in range(28):
        for iy in range(20):
            points.append((ix * 0.2, iy * 0.2, 0.0, 0.0))
    for iy in range(20):
        points.append((2.4, iy * 0.2, 0.6, 0.0))
    header = (
        "# .PCD v0.7 - Point Cloud Data file format\n"
        "VERSION 0.7\n"
        "FIELDS x y z intensity\n"
        "SIZE 4 4 4 4\n"
        "TYPE F F F F\n"
        "COUNT 1 1 1 1\n"
        "WIDTH {n}\nHEIGHT 1\n"
        "VIEWPOINT 0 0 0 1 0 0 0\n"
        "POINTS {n}\nDATA ascii\n").format(n=len(points))
    with open(path, "w", encoding="utf-8") as handle:
        handle.write(header)
        for point in points:
            handle.write("%.3f %.3f %.3f %.1f\n" % point)
    return path


def _binaries():
    prefix = Path(get_package_prefix("bw_fastlio_nav2"))
    directory = prefix / "lib" / "bw_fastlio_nav2"
    return directory / "map_tuner", directory / "pcd_to_nav2_map"


@pytest.fixture(scope="module")
def ros(tmp_path_factory):
    log_dir = tmp_path_factory.mktemp("roslog")
    os.environ["ROS_LOG_DIR"] = str(log_dir)
    os.environ["ROS_HOME"] = str(log_dir)
    os.environ.setdefault("ROS_DOMAIN_ID", "82")
    import rclpy

    rclpy.init()
    node = rclpy.create_node("map_tuner_test_client")
    yield rclpy, node
    node.destroy_node()
    rclpy.shutdown()


def _spin_until(rclpy, node, predicate, timeout, message):
    deadline = time.time() + timeout
    while time.time() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if predicate():
            return
    raise AssertionError("timeout: " + message)


def _call(rclpy, node, client, request, timeout):
    future = client.call_async(request)
    _spin_until(rclpy, node, future.done, timeout, "service call")
    return future.result()


def test_node_matches_cli_and_tunes_live(ros, tmp_path):
    rclpy, node = ros
    map_tuner, cli = _binaries()
    if not map_tuner.exists() or not cli.exists():
        pytest.skip("bw_fastlio_nav2 executables are not built")

    pcd = _make_pcd(tmp_path / "synth.pcd")
    cli_prefix = tmp_path / "cli_map"
    node_prefix = tmp_path / "node_map"
    result = subprocess.run(
        [str(cli), "--input", str(pcd), "--output-prefix", str(cli_prefix)],
        capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stderr

    log = open(tmp_path / "node.log", "w", encoding="utf-8")
    process = subprocess.Popen(
        [str(map_tuner), "--ros-args",
         "-p", "input_path:=" + str(pcd),
         "-p", "output_prefix:=" + str(node_prefix)],
        stdout=log, stderr=subprocess.STDOUT, env=os.environ.copy())
    try:
        stats = {}
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        grids = []
        clouds = []

        node.create_subscription(
            String, "/map_tuner/stats",
            lambda msg: stats.update(json.loads(msg.data)), qos)
        node.create_subscription(
            OccupancyGrid, "/map_tuner/map", grids.append, qos)
        node.create_subscription(
            PointCloud2, "/map_tuner/cloud", clouds.append, qos)

        _spin_until(rclpy, node, lambda: stats.get("state") == "ok", 40,
                    "node did not render the synthetic map")
        assert stats["input_points"] > 0
        match = re.search(
            r"Obstacle components \(>= \d+ cells\): (\d+)",
            result.stdout)
        assert match, result.stdout
        _spin_until(
            rclpy, node,
            lambda: stats.get("obstacle_components") == int(match.group(1)),
            10, "node did not report the CLI component count")
        _spin_until(rclpy, node, lambda: bool(grids), 10,
                    "no OccupancyGrid received")
        assert grids[-1].info.width == stats["width"]
        assert len(grids[-1].data) == stats["width"] * stats["height"]

        _spin_until(rclpy, node, lambda: bool(clouds), 10,
                    "no PointCloud2 preview cloud received")
        cloud = clouds[-1]
        assert cloud.header.frame_id == "map"
        assert cloud.point_step == 16
        assert [field.name for field in cloud.fields] == [
            "x", "y", "z", "intensity"]
        assert cloud.width == stats["cloud_points"] == stats["filtered_points"]
        values = np.frombuffer(bytes(cloud.data), dtype="<f4").reshape(-1, 4)
        assert len(values) == stats["cloud_points"]
        classes = set(np.rint(values[:, 3]).astype(int).tolist())
        assert classes <= {0, 1, 2}
        assert 0 in classes
        assert stats["obstacle_points"] > 0

        save = node.create_client(Trigger, "/map_tuner/save")
        assert save.wait_for_service(timeout_sec=5.0)
        response = _call(rclpy, node, save, Trigger.Request(), 30)
        assert response.success, response.message

        assert (tmp_path / "node_map.pgm").read_bytes() == \
            (tmp_path / "cli_map.pgm").read_bytes()
        cli_lines = (tmp_path / "cli_map.yaml").read_text(
            encoding="utf-8").splitlines()
        node_lines = (tmp_path / "node_map.yaml").read_text(
            encoding="utf-8").splitlines()
        assert len(cli_lines) == len(node_lines)
        for cli_line, node_line in zip(cli_lines, node_lines):
            if cli_line.startswith("image:"):
                assert node_line.endswith("node_map.pgm")
            else:
                assert cli_line == node_line

        old_seq = stats["seq_published"]
        old_width = stats["width"]
        set_client = node.create_client(
            SetParameters, "/map_tuner/set_parameters")
        assert set_client.wait_for_service(timeout_sec=5.0)
        request = SetParameters.Request()
        request.parameters.append(ParameterMsg(
            name="resolution",
            value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=0.1)))
        response = _call(rclpy, node, set_client, request, 30)
        assert response.results[0].successful, response.results[0].reason
        _spin_until(
            rclpy, node,
            lambda: stats.get("seq_published", 0) > old_seq,
            30, "node did not re-render after resolution change")
        assert stats["resolution"] == pytest.approx(0.1)
        assert stats["width"] != old_width
        assert stats["state"] == "ok"

        request = SetParameters.Request()
        request.parameters.append(ParameterMsg(
            name="min_obstacle_component_cells",
            value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=10000)))
        response = _call(rclpy, node, set_client, request, 30)
        assert response.results[0].successful, response.results[0].reason
        old_seq = stats["seq_published"]
        _spin_until(
            rclpy, node,
            lambda: stats.get("seq_published", 0) > old_seq,
            30, "node did not re-render after component filter change")
        assert stats["obstacle_components"] == 0
        assert stats["occupied_cells"] == 0

        tuned_prefix = tmp_path / "node_tuned"
        request = SetParameters.Request()
        request.parameters.append(ParameterMsg(
            name="output_prefix",
            value=ParameterValue(
                type=ParameterType.PARAMETER_STRING,
                string_value=str(tuned_prefix))))
        response = _call(rclpy, node, set_client, request, 30)
        assert response.results[0].successful, response.results[0].reason
        response = _call(rclpy, node, save, Trigger.Request(), 30)
        assert response.success, response.message

        cli_tuned = tmp_path / "cli_tuned"
        result = subprocess.run(
            [str(cli), "--input", str(pcd),
             "--output-prefix", str(cli_tuned),
             "--resolution", "0.1",
             "--min-obstacle-component-cells", "10000"],
            capture_output=True, text=True, timeout=120)
        assert result.returncode == 0, result.stderr
        assert (tmp_path / "node_tuned.pgm").read_bytes() == \
            (tmp_path / "cli_tuned.pgm").read_bytes()

        request = SetParameters.Request()
        request.parameters.append(ParameterMsg(
            name="obstacle_max_height",
            value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=0.1)))
        response = _call(rclpy, node, set_client, request, 30)
        assert not response.results[0].successful
        assert "必须大于" in response.results[0].reason
        assert stats["state"] == "ok"

        request = SetParameters.Request()
        request.parameters.append(ParameterMsg(
            name="min_obstacle_component_cells",
            value=ParameterValue(
                type=ParameterType.PARAMETER_INTEGER, integer_value=0)))
        response = _call(rclpy, node, set_client, request, 30)
        assert not response.results[0].successful
        assert "不能小于 1" in response.results[0].reason
    finally:
        process.terminate()
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait(timeout=5)
        log.close()


def _make_poses(path):
    """Two 3x4 row-major matrices: translation columns inside the ground."""
    rows = [
        "1 0 0 0.6 0 1 0 1.0 0 0 1 0.0",
        "1 0 0 1.2 0 1 0 2.0 0 0 1 0.0",
    ]
    path.write_text("\n".join(rows) + "\n", encoding="utf-8")
    return path


def test_node_matches_cli_with_raycast_and_seal(ros, tmp_path):
    rclpy, node = ros
    map_tuner, cli = _binaries()
    if not map_tuner.exists() or not cli.exists():
        pytest.skip("bw_fastlio_nav2 executables are not built")

    pcd = _make_pcd(tmp_path / "synth.pcd")
    poses = _make_poses(tmp_path / "poses.txt")
    flags = [
        "--free-mode", "raycast", "--free-radius", "0.4",
        "--free-max-range", "40", "--wall-bridge-length", "0.0",
        "--wall-bridge-directions", "4", "--min-free-component-cells", "0",
        "--seal-mode", "free", "--unknown-value", "127",
        "--poses", str(poses),
    ]
    cli_prefix = tmp_path / "cli_map"
    node_prefix = tmp_path / "node_map"
    result = subprocess.run(
        [str(cli), "--input", str(pcd), "--output-prefix", str(cli_prefix)]
        + flags, capture_output=True, text=True, timeout=120)
    assert result.returncode == 0, result.stderr
    assert "seeds=2" in result.stdout, result.stdout

    log = open(tmp_path / "node.log", "w", encoding="utf-8")
    process = subprocess.Popen(
        [str(map_tuner), "--ros-args",
         "-p", "input_path:=" + str(pcd),
         "-p", "output_prefix:=" + str(node_prefix),
         "-p", "free_mode:=raycast",
         "-p", "free_radius:=0.4",
         "-p", "wall_bridge_length:=0.0",
         "-p", "min_free_component_cells:=0",
         "-p", "seal_mode:=free",
         "-p", "unknown_value:=127",
         "-p", "poses_file:=" + str(poses)],
        stdout=log, stderr=subprocess.STDOUT, env=os.environ.copy())
    try:
        stats = {}
        qos = QoSProfile(depth=1)
        qos.reliability = ReliabilityPolicy.RELIABLE
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        node.create_subscription(
            String, "/map_tuner/stats",
            lambda msg: stats.update(json.loads(msg.data)), qos)
        _spin_until(rclpy, node, lambda: stats.get("state") == "ok", 40,
                    "node did not render the synthetic map")
        save = node.create_client(Trigger, "/map_tuner/save")
        assert save.wait_for_service(timeout_sec=5.0)
        response = _call(rclpy, node, save, Trigger.Request(), 30)
        assert response.success, response.message
    finally:
        process.terminate()
        process.wait(timeout=20)
        log.close()

    cli_bytes = (tmp_path / "cli_map.pgm").read_bytes()
    node_bytes = (tmp_path / "node_map.pgm").read_bytes()
    assert node_bytes == cli_bytes
    # 127 must be the unknown byte and 0 the occupied byte.
    assert set(cli_bytes[cli_bytes.index(b"255\n") + 4:]) <= {0, 127, 254}
