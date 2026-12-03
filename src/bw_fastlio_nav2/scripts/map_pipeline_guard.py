"""Catch stale products in the workspace's default PGO mapping pipeline."""

from pathlib import Path

import yaml


def require_reconstruction_current(pcd_map, poses):
    pcd_map, poses = Path(pcd_map).resolve(), Path(poses).resolve()
    # Custom map/trajectory pairs need not follow this workspace's pipeline.
    if pcd_map.name != "map_consistent.pcd" or pcd_map.parent != poses.parent:
        return
    sources = [poses, pcd_map.parent / "map_batch.pcd"]
    newer = [p for p in sources if p.is_file() and
             p.stat().st_mtime_ns > pcd_map.stat().st_mtime_ns]
    if newer:
        raise RuntimeError(
            f"Stale reconstruction: {pcd_map} predates {newer[0]}. "
            "Repeat README step 3 (rebuild_pgo_consistent_map), confirm it "
            "succeeds, then repeat step 4 (generate_nav2_maps.launch.py)."
        )


def require_default_maps_current(pcd_map, map_yaml, relocalization_yaml):
    pcd_map = Path(pcd_map).resolve()
    if pcd_map.name != "map_batch.pcd" or pcd_map.parent.name != "pgo_session":
        return
    grid_directory = pcd_map.parent.parent / "nav2" / "pgm_v2"
    grids = [Path(p).resolve() for p in (map_yaml, relocalization_yaml)]
    grids = [p for p in grids if p.parent == grid_directory and p.name in {
        "mid360_pgo_csf.yaml", "mid360_pgo_bbs.yaml"}]
    if not grids:
        return
    consistent = pcd_map.parent / "map_consistent.pcd"
    poses = pcd_map.parent / "optimized_poses_batch.txt"
    # Exported deployments may contain just the runtime maps. Check the
    # reconstruction too when the source session is available.
    if consistent.is_file() and poses.is_file():
        require_reconstruction_current(consistent, poses)
    sources = [p for p in (pcd_map, consistent, poses) if p.is_file()]
    newest = max(sources, key=lambda p: p.stat().st_mtime_ns)
    for grid in grids:
        metadata = yaml.safe_load(grid.read_text()) or {}
        image = grid.parent / metadata["image"]
        if not image.is_file():
            raise RuntimeError(f"Map image does not exist: {image}")
        for output in (grid, image):
            if output.stat().st_mtime_ns < newest.stat().st_mtime_ns:
                raise RuntimeError(
                    f"Stale occupancy map: {output} predates {newest}. "
                    "Repeat README step 4 (generate_nav2_maps.launch.py) "
                    "before starting localization."
                )
