"""Unit tests for the parameter metadata shared by panel and tests."""

from rqt_bw_map_tuner import param_spec as ps

CLI_EXEMPT = {"frame_id", "occupied_thresh", "free_thresh", "auto_render"}


def test_names_are_unique_and_complete():
    names = [spec["name"] for spec in ps.PARAMETERS]
    assert len(names) == len(set(names))
    assert ps.PARAMETER_NAMES == tuple(names)
    assert set(ps.SPEC_BY_NAME) == set(names)
    assert len(names) == 39


def test_every_group_is_ordered_and_used():
    groups = {spec["group"] for spec in ps.PARAMETERS}
    assert groups == set(ps.GROUP_ORDER)
    for group in ps.GROUP_ORDER:
        assert ps.specs_by_group(group)
        assert ps.GROUP_HINTS[group]


def test_defaults_are_inside_ranges():
    for spec in ps.PARAMETERS:
        assert spec["label"]
        assert ps.tooltip_for(spec)
        if spec["type"] in (ps.DOUBLE, ps.INT):
            assert spec["min"] <= spec["default"] <= spec["max"], spec["name"]
            assert spec["step"] > 0
            assert spec["max"] > spec["min"]


def test_cli_flags_are_unique_and_cover_expected_parameters():
    flags = [spec["cli"] for spec in ps.PARAMETERS if spec.get("cli")]
    assert len(flags) == len(set(flags))
    for flag in flags:
        assert flag.startswith("--")
    mapped = {spec["name"] for spec in ps.PARAMETERS if spec.get("cli")}
    assert mapped == set(ps.PARAMETER_NAMES) - CLI_EXEMPT


def test_cli_value_formatting():
    assert ps.cli_value("resolution", 0.05) == "0.05"
    assert ps.cli_value("voxel_leaf_size", 0.1) == "0.1"
    assert ps.cli_value("slope_smoothing", False) == "false"
    assert ps.cli_value("slope_smoothing", True) == "true"
    assert ps.cli_value("iterations", 500) == "500"


def test_build_cli_command_quotes_paths_and_uses_defaults():
    values = {name: ps.SPEC_BY_NAME[name]["default"]
              for name in ps.PARAMETER_NAMES}
    values["input_path"] = "/tmp/my map/map.pcd"
    values["output_prefix"] = "/tmp/my map/out"
    command = ps.build_cli_command(values)
    assert command.startswith(
        "ros2 run bw_fastlio_nav2 pcd_to_nav2_map --input ")
    assert "'/tmp/my map/map.pcd'" in command
    assert "--output-prefix '/tmp/my map/out'" in command
    assert "--resolution 0.05" in command
    for exempt in CLI_EXEMPT:
        assert ps.SPEC_BY_NAME[exempt].get("cli") is None


def test_guess_poses_file_prefers_the_pgo_batch_file(tmp_path):
    cloud = tmp_path / "map_consistent.pcd"
    cloud.write_bytes(b"")
    assert ps.guess_poses_file(cloud) == ""
    assert ps.guess_poses_file("") == ""
    assert ps.guess_poses_file(None) == ""

    (tmp_path / "trajectory.txt").write_text("")
    assert ps.guess_poses_file(str(cloud)) == str(tmp_path / "trajectory.txt")

    # optimized_poses_batch.txt comes first in POSE_FILE_CANDIDATES.
    (tmp_path / "optimized_poses_batch.txt").write_text("")
    assert ps.guess_poses_file(str(cloud)) == str(
        tmp_path / "optimized_poses_batch.txt")


def _assert_preset(preset, values):
    assert set(values) == set(ps.PARAMETER_NAMES)
    for name, value in preset.items():
        spec = ps.SPEC_BY_NAME[name]
        if spec["type"] in (ps.DOUBLE, ps.INT):
            assert spec["min"] <= value <= spec["max"], name
        assert values[name] == value
    assert values["input_path"] == ps.SPEC_BY_NAME["input_path"]["default"]


def test_wall_preset_is_valid_and_builds_the_expected_cli():
    values = ps.wall_preset_values()
    _assert_preset(ps.WALL_PRESET, values)
    assert ps.cli_value("min_obstacle_component_cells", 15) == "15"

    command = ps.build_cli_command(values)
    for fragment in (
            "--voxel-size 0.02",
            "--max-height 2.2",
            "--outlier-min-neighbors 0",
            "--min-obstacle-neighbors 1",
            "--occupied-radius 0",
            "--padding 0",
            "--min-obstacle-component-cells 15"):
        assert fragment in command, fragment


def test_nav_preset_matches_the_production_launch():
    values = ps.nav_preset_values()
    _assert_preset(ps.NAV_PRESET, values)

    command = ps.build_cli_command(values)
    for fragment in (
            "--voxel-size 0.08",
            "--classification-threshold 0.18",
            "--outlier-min-neighbors 6",
            "--occupied-radius 0",
            "--obstacle-cluster-radius 0.1",
            "--min-obstacle-component-cells 20",
            "--free-radius 0.4",
            "--free-mode raycast",
            "--free-max-range 40",
            "--free-max-offset 4",
            "--free-islands enclosed",
            "--free-island-wall-ratio 0.4",
            "--free-island-max-area 25",
            "--min-free-component-cells 100",
            "--seal-mode free",
            "--wall-bridge-length 0"):
        assert fragment in command, fragment


def test_bbs_preset_keeps_the_raw_obstacle_layer():
    values = ps.bbs_preset_values()
    _assert_preset(ps.BBS_PRESET, values)

    assert values["obstacle_cluster_radius"] == 0.0
    assert values["min_obstacle_component_cells"] == 1
    assert values["free_radius"] == 0.08
    assert values["free_mode"] == "euclid"
    assert values["seal_mode"] == "off"

    command = ps.build_cli_command(values)
    for fragment in (
            "--classification-threshold 0.18",
            "--outlier-min-neighbors 6",
            "--occupied-radius 0",
            "--obstacle-cluster-radius 0",
            "--min-obstacle-component-cells 1",
            "--free-radius 0.08",
            "--free-mode euclid",
            "--seal-mode off"):
        assert fragment in command, fragment
