"""Generate both Nav2 occupancy grids from one consistent point cloud.

Two maps, on purpose:

  mid360_pgo_csf -- the navigation map.  Obstacle cells under the robot's
      swept footprint are cleared first (the trajectory proves the chassis was
      there, so returns there are CSF residue, dynamic objects or self
      returns), then free space is ray-cast from the trajectory, obstacle
      returns are grouped into solid clusters (a 0.10 m disk closing),
      isolated blobs below 20 cells are removed, a 4 m geodesic cap around the
      path is applied, wall-enclosed rooms are kept as unreachable free
      islands, and every remaining free/unknown boundary is sealed with a
      wall.  The planner sees a closed world it cannot cut corners in.

  mid360_pgo_bbs -- the map the global (BBS) relocaliser scores scans against.
      The raw, thin obstacle layer and no sealing: sealed cells are invented
      walls up to several metres away from any real return, and BBS only reads
      the occupied layer, so they would pull scan endpoints towards places that
      do not exist.  Clustering is nav-only for the same reason: the BBS
      distance field wants the exact returns, not merged blobs.

Wall bridging is off on purpose.  The 1D closing connects any two obstacle
cells within 2*length along four fixed directions; on dense recordings the
walls are already continuous, so it mostly chains unrelated clutter dots into
long thin synthetic walls (and smears obstacle blobs) instead of repairing real
gaps.  Neither map uses it; the nav map instead groups each object cluster with
a disk closing, which by construction only fills gaps narrower than 2*radius and
cannot draw long lines between separate objects.

Both runs share the CSF / projection parameters that were tuned on
maps/pgo_session/map_consistent.pcd.

Usage:
  ros2 launch bw_fastlio_nav2 generate_nav2_maps.launch.py
  ros2 launch bw_fastlio_nav2 generate_nav2_maps.launch.py \
      pcd_map:=/abs/map.pcd poses:=/abs/poses.txt output_dir:=/abs/out
"""

import os
import sys
from pathlib import Path

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from bw_utils.dds_scope import launch_scope
from launch.actions import DeclareLaunchArgument, OpaqueFunction, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch.actions import ExecuteProcess

_LAUNCH_DIR = Path(__file__).resolve().parent
if str(_LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(_LAUNCH_DIR))

from urdf_model import resolve_urdf_model

# Ground segmentation / projection parameters, tuned on map_consistent.pcd.
COMMON = [
    "--voxel-size", "0.08",
    "--cloth-resolution", "0.2",
    "--rigidness", "3",
    "--iterations", "500",
    "--classification-threshold", "0.18",
    "--time-step", "0.65",
    "--slope-smoothing", "false",
    "--min-height", "0.25",
    "--max-height", "1.8",
    "--ground-reference-radius", "0.75",
    "--ground-reference-neighbors", "5",
    "--outlier-radius", "0.2",
    "--outlier-min-neighbors", "6",
    "--resolution", "0.05",
    "--padding", "1",
    "--occupied-radius", "0",
    "--min-obstacle-neighbors", "2",
    # Keep the raw obstacle layer: bridging invents thin walls between clutter
    # dots and smears obstacle blobs (see the module docstring).
    "--wall-bridge-length", "0.0",
    "--wall-bridge-directions", "4",
    "--unknown-value", "127",
]

NAV_ONLY = [
    # Join the returns of one object (chair legs, desk clutter) into a solid
    # blob, then drop the leftover specks that are only a few cells across.
    # 20 cells sits in the size gap of this recording: after clustering the
    # leftovers top out at 19 cells, and a floor of 10 still kept a handful of
    # 10-16 cell specks (several inside free space or across a doorway).  The
    # next component is 23 cells with 42 returns 0.18-0.60 m high.  Small
    # blobs in unknown space cannot affect planning either -- unknown is
    # impassable in nav2_omni.yaml.
    "--obstacle-cluster-radius", "0.10",
    "--min-obstacle-component-cells", "20",
    "--free-radius", "0.4",
    "--free-mode", "raycast",
    "--free-max-range", "40",
    "--free-max-offset", "4",
    "--free-islands", "enclosed",
    "--free-island-wall-ratio", "0.4",
    "--free-island-max-area", "25",
    "--min-free-component-cells", "100",
    "--seal-mode", "free",
]

# Only walls matter for BBS; the free layer is irrelevant there, so keep it
# cheap (a 5 cm disk around the floor) and skip ray casting entirely.
BBS_ONLY = [
    "--min-obstacle-component-cells", "1",
    "--free-radius", "0.08",
    "--free-mode", "euclid",
    "--seal-mode", "off",
]

_FOOTPRINT_MODULE = None


def _footprint_module():
    """Import urdf_footprint.py from the source tree or the share directory."""
    global _FOOTPRINT_MODULE
    if _FOOTPRINT_MODULE is not None:
        return _FOOTPRINT_MODULE
    script_dir = Path(__file__).resolve().parents[1] / "scripts"
    if not (script_dir / "urdf_footprint.py").is_file():
        try:
            script_dir = (
                Path(get_package_share_directory("bw_fastlio_nav2")) / "scripts"
            )
        except Exception:
            script_dir = None
    if script_dir is None or not (script_dir / "urdf_footprint.py").is_file():
        raise RuntimeError("urdf_footprint.py is not installed")
    if str(script_dir) not in sys.path:
        sys.path.insert(0, str(script_dir))
    import urdf_footprint

    _FOOTPRINT_MODULE = urdf_footprint
    return urdf_footprint


def _installed_urdf_dirs():
    """URDF directories of the installed description packages (Pro optional)."""
    directories = []
    for package in ("bw_pro_description", "bw_std_description"):
        try:
            directories.append(Path(get_package_share_directory(package)) / "urdf")
        except PackageNotFoundError:
            continue
    return directories


def _robot_urdf_path(context):
    """Same model the navigation bringup feeds to the costmap."""
    argument = LaunchConfiguration("robot_urdf").perform(context).strip()
    if argument:
        return Path(argument).expanduser()
    model = LaunchConfiguration("urdf_model").perform(context).strip()
    if model:
        try:
            return resolve_urdf_model(model, _installed_urdf_dirs())
        except ValueError as exc:
            raise RuntimeError(str(exc)) from exc
    urdf_dir = Path(get_package_share_directory("bw_std_description")) / "urdf"
    nav_urdf = urdf_dir / "std_v6_nav.urdf"
    return nav_urdf if nav_urdf.is_file() else urdf_dir / "std_v6.urdf"


def _carve_radius(context):
    """Radius cleared around the trajectory, from the same URDF as the costmap.

    mid360_nav2_localization.launch.py injects the unpadded hull returned by
    urdf_footprint.compute_polygon into both costmaps.  The largest disc
    centred on base_footprint that fits inside that hull is the width nav2
    calls the robot radius, so deriving it from the same model keeps the map
    and the costmap from disagreeing about how wide the robot is.

    carve_trajectory_radius: negative (default) derives it from the URDF,
    0 disables the step, a positive value overrides the model in metres.
    """
    override = float(
        LaunchConfiguration("carve_trajectory_radius").perform(context))
    if override > 0.0:
        return override
    if override == 0.0:
        return 0.0
    logger = get_logger("generate_nav2_maps")
    try:
        module = _footprint_module()
        hull = module.compute_polygon(
            _robot_urdf_path(context), padding=0.0, log=logger.info)
        radius = float(module.inscribed_radius(hull["hull"]))
    except Exception as error:  # missing package, unreadable mesh, bad model
        logger.warning(f"trajectory carve stays off ({error})")
        return 0.0
    logger.info(
        f"trajectory carve radius from {hull['urdf']}: {radius:.4f} m")
    return radius


def _resolve(context, name):
    raw = LaunchConfiguration(name).perform(context)
    return Path(os.path.expanduser(raw)).resolve()


def _launch(context):
    pcd_map = _resolve(context, "pcd_map")
    poses = _resolve(context, "poses")
    output_dir = _resolve(context, "output_dir")
    for label, path in (("pcd_map", pcd_map), ("poses", poses)):
        if not path.is_file():
            raise RuntimeError(f"{label} does not exist: {path}")
    output_dir.mkdir(parents=True, exist_ok=True)

    nav_prefix = str(output_dir / "mid360_pgo_csf")
    bbs_prefix = str(output_dir / "mid360_pgo_bbs")
    carve_radius = _carve_radius(context)

    # pcd_to_nav2_map is a plain CLI, not a ROS node: launch it as a process so
    # that no --ros-args / __node:= remapping is appended to its argv.
    executable = str(
        Path(get_package_prefix("bw_fastlio_nav2")) / "lib" / "bw_fastlio_nav2" / "pcd_to_nav2_map"
    )
    nav_map = ExecuteProcess(
        cmd=[executable, "--input", str(pcd_map), "--output-prefix", nav_prefix,
             "--poses", str(poses),
             "--carve-trajectory-radius", f"{carve_radius:.6g}"]
        + COMMON + NAV_ONLY,
        name="pcd_to_nav2_map_nav",
        output="screen",
    )
    bbs_map = ExecuteProcess(
        cmd=[executable, "--input", str(pcd_map), "--output-prefix", bbs_prefix]
        + COMMON + BBS_ONLY,
        name="pcd_to_nav2_map_bbs",
        output="screen",
        condition=IfCondition(LaunchConfiguration("bbs")),
    )
    return [nav_map, bbs_map]


def generate_launch_description():
    share = get_package_share_directory("bw_fastlio_nav2")
    workspace = next((p for p in Path(share).resolve().parents
                      if (p / "src").is_dir() and (p / "install.sh").is_file()),
                     Path(share).resolve().parents[3])
    return LaunchDescription([
        DeclareLaunchArgument(
            "pcd_map",
            default_value=str(workspace / "maps/pgo_session/map_consistent.pcd"),
            description="Consistent point cloud to rasterise.",
        ),
        DeclareLaunchArgument(
            "poses",
            default_value=str(workspace / "maps/pgo_session/optimized_poses_batch.txt"),
            description="Trajectory used to seed the ray casting free space.",
        ),
        DeclareLaunchArgument(
            "robot_urdf",
            default_value="",
            description=(
                "URDF used for the trajectory carve radius. Empty uses the "
                "same std_v6_nav.urdf / std_v6.urdf the navigation costmap "
                "footprint is derived from."
            ),
        ),
        DeclareLaunchArgument(
            "urdf_model",
            default_value="std",
            description=(
                "Short URDF model name: pro, std, or any <name>.urdf stem in "
                "bw_pro_description/bw_std_description. Used only when "
                "robot_urdf is empty; empty keeps the current default."
            ),
        ),
        DeclareLaunchArgument(
            "carve_trajectory_radius",
            default_value="-1.0",
            description=(
                "Metres cleared around the trajectory. Negative derives the "
                "footprint's inscribed radius from robot_urdf (the same "
                "number nav2 uses as the robot radius), 0 disables, positive "
                "overrides the model."
            ),
        ),
        DeclareLaunchArgument(
            "output_dir",
            default_value=str(workspace / "maps/nav2/pgm_v2"),
            description="Where mid360_pgo_csf.* and mid360_pgo_bbs.* are written.",
        ),
        DeclareLaunchArgument(
            "bbs",
            default_value="true",
            description="Also generate the relocalisation map.",
        ),
        SetEnvironmentVariable('ROS_DOMAIN_ID', os.environ.get('ROS_DOMAIN_ID') or '42'),
        *launch_scope(),
        OpaqueFunction(function=_launch),
    ])
