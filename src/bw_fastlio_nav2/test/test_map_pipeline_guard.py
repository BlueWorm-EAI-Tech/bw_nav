"""Prevent mixing a new PGO export with old reconstruction/occupancy files."""

import os
from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from map_pipeline_guard import (  # noqa: E402
    require_default_maps_current,
    require_reconstruction_current,
)


def stamp(path, seconds):
    os.utime(path, ns=(seconds * 10**9, seconds * 10**9))


@pytest.fixture
def maps(tmp_path):
    session = tmp_path / "maps/pgo_session"
    grids = tmp_path / "maps/nav2/pgm_v2"
    session.mkdir(parents=True)
    grids.mkdir(parents=True)
    pcd, poses, consistent = [session / name for name in (
        "map_batch.pcd", "optimized_poses_batch.txt", "map_consistent.pcd")]
    for path, age in ((pcd, 10), (poses, 9), (consistent, 20)):
        path.write_text("fixture")
        stamp(path, age)
    outputs = []
    for name in ("mid360_pgo_csf", "mid360_pgo_bbs"):
        image, metadata = grids / f"{name}.pgm", grids / f"{name}.yaml"
        image.write_bytes(b"P5\n1 1\n255\n\x00")
        metadata.write_text(f"image: {name}.pgm\n")
        stamp(image, 30)
        stamp(metadata, 31)
        outputs.append(metadata)
    return pcd, poses, consistent, *outputs


def test_current_pipeline_is_accepted(maps):
    pcd, poses, consistent, nav, bbs = maps
    require_reconstruction_current(consistent, poses)
    require_default_maps_current(pcd, nav, bbs)


@pytest.mark.parametrize("source_index", [0, 1])
def test_new_batch_requires_reconstruction_even_if_grids_were_regenerated(maps, source_index):
    pcd, poses, consistent, nav, bbs = maps
    stamp(maps[source_index], 25)  # grids are newer, reconstruction is older
    with pytest.raises(RuntimeError, match="step 3"):
        require_reconstruction_current(consistent, poses)
    with pytest.raises(RuntimeError, match="step 3"):
        require_default_maps_current(pcd, nav, bbs)


@pytest.mark.parametrize("index", [3, 4])
def test_old_pgm_is_rejected_even_when_its_yaml_was_touched(maps, index):
    pcd, _, _, nav, bbs = maps
    stamp(maps[index].with_suffix(".pgm"), 15)
    with pytest.raises(RuntimeError, match="step 4"):
        require_default_maps_current(pcd, nav, bbs)


def test_rebuilding_three_dimensional_map_requires_regenerating_grids(maps):
    pcd, _, consistent, nav, bbs = maps
    stamp(consistent, 40)
    with pytest.raises(RuntimeError, match="step 4"):
        require_default_maps_current(pcd, nav, bbs)


def test_runtime_only_export_does_not_require_source_session(maps):
    pcd, poses, consistent, nav, bbs = maps
    poses.unlink()
    consistent.unlink()
    require_default_maps_current(pcd, nav, bbs)


def test_missing_image_is_reported(maps):
    pcd, _, _, nav, bbs = maps
    bbs.with_suffix(".pgm").unlink()
    with pytest.raises(RuntimeError, match="Map image does not exist"):
        require_default_maps_current(pcd, nav, bbs)


def test_custom_map_pairs_are_not_subject_to_default_pipeline_layout(maps, tmp_path):
    pcd, poses, _, nav, bbs = maps
    custom = tmp_path / "custom.pcd"
    custom.write_text("fixture")
    require_reconstruction_current(custom, poses)
    require_default_maps_current(custom, nav, bbs)
    require_default_maps_current(pcd, tmp_path / "custom_nav.yaml", tmp_path / "custom_bbs.yaml")
