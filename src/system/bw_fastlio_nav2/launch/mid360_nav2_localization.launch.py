"""MID360 3D localization, automatic relocalization, Nav2 and chassis bridge."""

import os
import json
import atexit
import sys
import math
import tempfile
from xml.etree import ElementTree as ET
from pathlib import Path

import yaml

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from bw_utils import get_robot_sn
from bw_utils.robot_profile import (
    load_robot_profile,
    normalize_robot_version,
    robot_profile_to_pelvis_params,
)
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
    SetEnvironmentVariable,
    TimerAction,
    LogInfo,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import FrontendLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.descriptions import Parameter
from nav2_common.launch import RewrittenYaml

_LAUNCH_DIR = Path(__file__).resolve().parent
if str(_LAUNCH_DIR) not in sys.path:
    sys.path.insert(0, str(_LAUNCH_DIR))

from nav_domain_manager import discover, reserve, middleware_for
from urdf_model import resolve_urdf_model


def _as_bool(context, name):
    return LaunchConfiguration(name).perform(context).lower() in ("true", "1", "yes")


def _load_bw_bt_points(points_file, names):
    # Resolve bw_bt point names from the JSON written by ./points.
    resolved = {key: None for key in names}
    path = Path(points_file).expanduser()
    data = None
    message = None
    try:
        data = json.loads(path.read_text(encoding='utf-8'))
    except FileNotFoundError:
        message = f"点位文件不存在：{path}；bw_bt 巡逻点保持未配置"
    except (OSError, json.JSONDecodeError) as exc:
        message = f"点位文件无法读取：{path}：{exc}；bw_bt 巡逻点保持未配置"
    if message is None and not isinstance(data, dict):
        message = f"点位文件格式错误（顶层必须是 JSON 对象）：{path}；bw_bt 巡逻点保持未配置"
    if message:
        get_logger('bw_bt').error(message)
        data = None
    for key, raw_name in names.items():
        name = str(raw_name).strip()
        if not name:
            continue
        point = data.get(name) if isinstance(data, dict) else None
        try:
            if not isinstance(point, dict):
                raise ValueError('未找到该名称')
            if point.get('frame_id') != 'map' or point.get('child_frame_id') != 'base_footprint':
                raise ValueError(
                    f"frame_id/child_frame_id={point.get('frame_id')!r}/{point.get('child_frame_id')!r}")
            x, y = float(point['x']), float(point['y'])
            if 'yaw_rad' in point:
                yaw = float(point['yaw_rad'])
            else:
                qx, qy, qz, qw = (float(point[k]) for k in ('qx', 'qy', 'qz', 'qw'))
                yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            if not all(math.isfinite(value) for value in (x, y, yaw)):
                raise ValueError('坐标不是有限数值')
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            get_logger('bw_bt').error(
                f"巡逻点 {key}='{name}' 读取失败（{path}）：{exc}；该项保持未配置")
            continue
        resolved[key] = [x, y, yaw]
        get_logger('bw_bt').info(
            f"巡逻点 {key} <- {name}: x={x:.3f} y={y:.3f} yaw={yaw:.3f}")
    return resolved


def _visualization_actions(context, integration_share, use_sim_time):
    if _as_bool(context, "foxglove"):
        try:
            bridge_share = get_package_share_directory("foxglove_bridge")
        except PackageNotFoundError as exc:
            raise RuntimeError(
                "foxglove:=true requires foxglove_bridge; install ros-humble-foxglove-bridge."
            ) from exc
        layout = 'mid360_nav2.foxglove.json'
        preview = [Node(package='bw_fastlio_nav2', executable='foxglove_preview.py',
                        output='screen')]
        # Keep raw cloud/grid channels out of the WebSocket even with a cached layout.
        # Client publishers and service names are independent of this display list.
        channels = [
            '^/(tf|tf_static|map|map_metadata|robot_description|nav2_odom|Odometry)$',
            '^/(plan|received_global_plan|local_plan|goal_pose|initialpose|clicked_point|waypoints)$',
            '^/(cmd_vel|cmd_vel_nav|cmd_vel_safe|speed_limit|behavior_tree_log)$',
            '^/(nav/preview/.*|nav/viz/.*|planning_zones/markers|esdf_work/recovery_path)$',
            '^/(localization/pose_with_covariance|odom_bridge_pose|nav/control_ready|nav/control_clear)$',
            '^/.*/_action/status$',
        ]
        bridge_limits = {'topic_whitelist': repr(channels), 'message_backlog_size': '48'}
        # Scope the included XML's launch arguments to avoid overriding Nav2's.
        return [*preview, Node(package="bw_fastlio_nav2", executable="nav_collision_markers.py",
                     name="nav_collision_markers", output="screen",
                     parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}]),
                LogInfo(msg=f"Foxglove layout: {integration_share}/config/{layout}"),
                GroupAction(actions=[IncludeLaunchDescription(
            FrontendLaunchDescriptionSource(os.path.join(
                bridge_share, "launch", "foxglove_bridge_launch.xml"
            )),
            launch_arguments={
                **bridge_limits,
                "address": LaunchConfiguration("foxglove_address"),
                "port": LaunchConfiguration("foxglove_port"), "use_sim_time": use_sim_time,
                # Allow only the description package mesh directories (V6
                # also uses uppercase .STL). Pro paths include version dots.
                "asset_uri_allowlist": (
                    "['^package://bw_std_description/meshes/([A-Za-z0-9_-]+/)*"
                    "[A-Za-z0-9_-]+[.]([sS][tT][lL]|dae|glb|gltf|obj)$', "
                    "'^package://bw_pro_description/meshes/(1[.]0|2[.]0(_fast)?)/"
                    "([A-Za-z0-9_-]+/)*[A-Za-z0-9_.-]+[.][sS][tT][lL]$']"
                ),
            }.items(),
        )])]
    if not _as_bool(context, "rviz"):
        return []
    return [Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", os.path.join(integration_share, "rviz", "mid360_nav2.rviz")],
        output="screen",
    )]


def _minco_goal_overrides(context, params_path):
    """Build scoped goal-checker and pose-feedback overrides for MINCO."""
    def positive_arg(name, maximum=None):
        raw = LaunchConfiguration(name).perform(context)
        try:
            value = float(raw)
        except ValueError as exc:
            raise RuntimeError(f"{name} must be a positive finite number, got {raw!r}") from exc
        if not math.isfinite(value) or value <= 0.0 or (maximum is not None and value > maximum):
            bound = f" and at most {maximum:g}" if maximum is not None else ""
            raise RuntimeError(f"{name} must be positive, finite{bound}, got {raw!r}")
        return value

    xy = positive_arg("minco_xy_goal_tolerance")
    yaw = math.radians(positive_arg("minco_yaw_goal_tolerance_deg", 180.0))
    if yaw == 0.0:
        raise RuntimeError("minco_yaw_goal_tolerance_deg is too small to convert to radians")

    # Humble RewrittenYaml only replaces existing dotted paths. Reject incompatible
    # custom parameter files rather than silently ignoring the goal checker overrides.
    data = yaml.safe_load(params_path.read_text())
    try:
        controller = data["controller_server"]["ros__parameters"]
        checker = controller["goal_checker"]
        if ("goal_checker" not in controller["goal_checker_plugins"] or
                controller["FollowPath"]["plugin"] is None or
                checker["plugin"] not in ("nav2_controller::SimpleGoalChecker",
                                          "nav2_controller/SimpleGoalChecker") or
                not all(key in checker for key in ("xy_goal_tolerance", "yaw_goal_tolerance", "stateful"))):
            raise KeyError("incompatible goal checker")
    except (KeyError, TypeError) as exc:
        raise RuntimeError(
            f"MINCO requires {params_path} to define FollowPath and the SimpleGoalChecker "
            "goal_checker with xy_goal_tolerance, yaw_goal_tolerance and stateful."
        ) from exc

    # Humble's converter recognizes a float only if the string contains a dot.
    def float_text(value):
        mantissa, separator, exponent = repr(value).partition("e")
        if "." not in mantissa:
            mantissa += ".0"
        return mantissa + separator + exponent

    prefix = "controller_server.ros__parameters."
    overrides = {
        prefix + "FollowPath.plugin": "bw_minco_navigation/MincoController",
        prefix + "goal_checker.xy_goal_tolerance": float_text(xy),
        prefix + "goal_checker.yaw_goal_tolerance": float_text(yaw),
        prefix + "goal_checker.stateful": "false",
    }
    smooth = _as_bool(context, "minco_smooth_pose")
    if "smooth_pose" in controller["FollowPath"]:
        overrides[prefix + "FollowPath.smooth_pose"] = "true" if smooth else "false"
    elif smooth:
        raise RuntimeError(
            f"{params_path} must define controller_server.ros__parameters.FollowPath.smooth_pose "
            "to enable minco_smooth_pose (Humble only rewrites existing keys)."
        )
    return overrides


def _costmap_footprint_rewrites(footprint):
    # RewrittenYaml also matches leaf names. A bare `footprint` would overwrite
    # the recovery plugin's double array with the Costmap2D polygon string.
    return {f"{name}.{name}.ros__parameters.footprint": footprint
            for name in ("global_costmap", "local_costmap")} if footprint else {}


def _esdf_minco_params(params_path, footprint, fov_margin):
    """Inject lists as typed YAML; Humble RewrittenYaml cannot add or rewrite them."""
    data = yaml.safe_load(params_path.read_text())
    local = data["local_costmap"]["local_costmap"]["ros__parameters"]
    if (local['global_frame'], local['robot_base_frame']) != ('camera_init', 'base_footprint'):
        raise RuntimeError('MINCO ESDF expects local costmap frames camera_init / base_footprint')
    polygon = yaml.safe_load(footprint or local['footprint']) if isinstance(
        footprint or local['footprint'], str) else local['footprint']
    if (not isinstance(polygon, list) or len(polygon) < 3 or any(
            not isinstance(point, list) or len(point) != 2 or
            not all(isinstance(v, (int, float)) and math.isfinite(v) for v in point)
            for point in polygon)):
        raise RuntimeError('MINCO ESDF requires a valid measured costmap footprint')
    data['controller_server']['ros__parameters']['FollowPath']['esdf_enabled'] = True
    bt = data['bt_navigator']['ros__parameters']
    bt['plugin_lib_names'] = list(dict.fromkeys([
        *[x for x in bt['plugin_lib_names'] if x not in (
            'nav2_spin_action_bt_node', 'nav2_back_up_action_bt_node', 'nav2_drive_on_heading_bt_node')],
        'esdf_forward_recovery_bt_node']))
    behavior = data['behavior_server']['ros__parameters']
    behavior.update(local_frame='camera_init', robot_base_frame='base_footprint',
                    cycle_frequency=20.0, behavior_plugins=['esdf_forward_recovery', 'wait'])
    behavior['esdf_forward_recovery'] = {
        'plugin': 'esdf_forward_recovery/ForwardRecovery', 'sensor_frame': 'esdf_recovery_fov',
        'split_sensor_clock': True, 'lease_topic': '/nav/esdf_recovery_lease',
        'odom_topic': '/nav2_odom', 'fov_margin_deg': fov_margin,
        'footprint': [float(v) for xy in polygon for v in xy],
    }
    with tempfile.NamedTemporaryFile(mode='w', prefix='bw_esdf_minco_', suffix='.yaml', delete=False) as tmp:
        yaml.safe_dump(data, tmp, sort_keys=False)
        return tmp.name


def _esdf_sensor_actions(context, fast_lio_share, use_sim_time):
    # No FOV cloud is used as timestamp witness. The self-filter preserves the
    # FAST-LIO acquisition header; recovery retains its independent forward gate.
    get_package_share_directory('esdf_rogmap')
    cfg = yaml.safe_load((Path(fast_lio_share) / 'config/mid360.yaml').read_text())
    mapping = cfg['/**']['ros__parameters']['mapping']
    if mapping['extrinsic_est_en']:
        raise RuntimeError('MINCO ESDF requires fixed calibrated laser extrinsics')
    origin = [float(v) for v in mapping['extrinsic_T']]
    if len(origin) != 3 or not all(math.isfinite(v) for v in origin):
        raise RuntimeError('Invalid FAST-LIO laser origin')
    quat = (0.0, 0.0, 0.0, 1.0)
    actions = [
        Node(package='tf2_ros', executable='static_transform_publisher', name='esdf_recovery_fov_tf',
             arguments=[*sum(([flag, str(v)] for flag, v in zip(
                 ('--x','--y','--z','--qx','--qy','--qz','--qw'), (*origin, *quat))), []),
                 '--frame-id','body','--child-frame-id','esdf_recovery_fov']),
        Node(package='esdf_rogmap', executable='esdf_mapper', name='esdf_mapper', output='screen',
             parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool),
                          'input_mode': 'direct_stamped',
                           'cloud_topic': '/cloud_self_filtered',
                          # Only the translation is used by the mapper. This TF
                          # shares the calibrated origin with the recovery FOV.
                          'laser_frame': 'esdf_recovery_fov'}]),
    ]
    return actions, 5.0


def _plugin_package(plugin):
    """Package of a pluginlib class name in ``pkg/Class`` or ``pkg::Class`` form."""
    text = str(plugin)
    for separator in ("/", "::"):
        if separator in text:
            return text.split(separator, 1)[0].strip()
    return ""


def _costmap_layer_packages(params_path):
    """Package names behind every costmap layer in a params file."""
    try:
        data = yaml.safe_load(Path(params_path).read_text()) or {}
    except (OSError, yaml.YAMLError):
        return set()
    packages = set()
    for node in ("global_costmap", "local_costmap"):
        params = (data.get(node) or {}).get(node, {}).get("ros__parameters", {})
        for layer in [*params.get("plugins", []), *params.get("filters", [])]:
            packages.add(_plugin_package((params.get(layer) or {}).get("plugin", "")))
    packages.discard("")
    return packages


def _package_available(package):
    try:
        get_package_share_directory(package)
    except Exception:  # PackageNotFoundError and unusable prefixes alike
        return False
    return True


def _require_layer_packages(params_path):
    """Fail before bringup when a costmap layer plugin package is absent.

    pluginlib reports a missing package only while a costmap configures, inside
    a lifecycle transition, and the message names the plugin class rather than
    the ROS package to install; the bringup then leaves half configured nodes
    behind (and, once the layer stack aborts, warns that no inflation layer is
    present). Check the ament index up front so the operator gets the command.
    """
    missing = [
        package for package in sorted(_costmap_layer_packages(params_path))
        if not _package_available(package)
    ]
    if not missing:
        return
    distro = os.environ.get("ROS_DISTRO", "humble")
    commands = "\n".join(
        f"  sudo apt install ros-{distro}-{package.replace('_', '-')}"
        for package in missing)
    raise RuntimeError(
        f"{params_path} selects costmap layers from missing package(s): "
        f"{', '.join(missing)}\n"
        f"Install them in the environment that runs Nav2:\n{commands}")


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
    """Absolute path of the URDF describing the chassis that is running."""
    argument = LaunchConfiguration("robot_urdf").perform(context).strip()
    if argument:
        return Path(argument).expanduser()
    model = LaunchConfiguration("urdf_model").perform(context).strip()
    if model:
        try:
            return resolve_urdf_model(model, _installed_urdf_dirs())
        except ValueError as exc:
            raise RuntimeError(str(exc)) from exc
    try:
        pro_share = get_package_share_directory("bw_pro_description")
    except PackageNotFoundError:
        # Existing STD deployments do not require the optional Pro package.
        urdf_dir = Path(get_package_share_directory("bw_std_description")) / "urdf"
        nav_urdf = urdf_dir / "std_v6_nav.urdf"
        return nav_urdf if nav_urdf.is_file() else urdf_dir / "std_v6.urdf"
    pro_urdf = Path(pro_share) / "urdf" / "pro_2_0_fast.urdf"
    if not pro_urdf.is_file():
        raise RuntimeError(f"Pro description is installed but its URDF is missing: {pro_urdf}")
    return pro_urdf


_FOOTPRINT_MODULES = {}
_FOOTPRINT_HULLS = {}


def _footprint_module():
    """Import urdf_footprint.py from the source tree or the share directory."""
    cached = _FOOTPRINT_MODULES.get("module")
    if cached is not None:
        return cached
    script_dir = Path(__file__).resolve().parents[1] / "scripts"
    if not (script_dir / "urdf_footprint.py").is_file():
        # Copied (non symlink) install: use the copy in the package share dir.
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

    _FOOTPRINT_MODULES["module"] = urdf_footprint
    return urdf_footprint


def _hull_polygon(context):
    """Convex hull of the chassis in base_footprint, before any padding.

    Links matching ``footprint_exclude_links`` are left out, so folded arms do
    not extend the navigation hull.  The hull is cached so the costmap
    footprint and the collision_monitor polygon share one parse of the meshes.
    """
    urdf_path = _robot_urdf_path(context)
    exclude_links = _footprint_exclude_links(context)
    key = (str(urdf_path), exclude_links)
    if key not in _FOOTPRINT_HULLS:
        _FOOTPRINT_HULLS[key] = _footprint_module().compute_polygon(
            urdf_path, padding=0.0, exclude_links=exclude_links)
    return _FOOTPRINT_MODULES["module"], _FOOTPRINT_HULLS[key]


def _footprint_exclude_links(context):
    text = LaunchConfiguration("footprint_exclude_links").perform(context).strip()
    return tuple(pattern.strip() for pattern in text.split(",") if pattern.strip())


def _costmap_footprint(context):
    """Derive the Nav2 footprint from the URDF, or "" to keep the YAML value.

    Nav2 accepts only a flat vertex list, so the convex hull of every collision
    mesh is computed here at launch time and injected through RewrittenYaml.
    Any failure is reported and leaves the footprint from the parameter file in
    place, so a broken model never blocks navigation.
    """
    override = LaunchConfiguration("costmap_footprint").perform(context).strip()
    if override:
        return override
    if not _as_bool(context, "costmap_footprint_from_urdf"):
        return ""
    padding = float(LaunchConfiguration("costmap_footprint_padding").perform(context))
    logger = get_logger("mid360_nav2_localization")
    try:
        module, hull = _hull_polygon(context)
        polygon = module.offset_convex(hull["hull"], padding)
    except Exception as exc:  # missing package, unreadable mesh, bad model
        logger.warning(f"Costmap footprint stays as configured ({exc})")
        return ""
    logger.info(
        f"Costmap footprint from {hull['urdf']}: {len(polygon)} vertices, "
        f"{abs(module.signed_area(polygon)):.4f} m^2, padding {padding:.3f} m")
    return module.format_footprint(polygon)


def _collision_monitor_polygon(context):
    """Flat RadarStopZone points list, or None to keep the YAML value.

    collision_monitor declares ``points`` as a double array, which a parameter
    file rewrite cannot express (RewrittenYaml only replaces scalars), so the
    polygon travels as a command line parameter override on the node instead.
    """
    override = LaunchConfiguration("collision_monitor_polygon").perform(context).strip()
    if override:
        text = override.replace("[", " ").replace("]", " ").replace(",", " ")
        return [float(item) for item in text.split()]
    if not _as_bool(context, "collision_monitor_polygon_from_urdf"):
        return None
    padding = float(
        LaunchConfiguration("collision_monitor_polygon_padding").perform(context))
    logger = get_logger("mid360_nav2_localization")
    try:
        module, hull = _hull_polygon(context)
        polygon = module.offset_convex(hull["hull"], padding)
    except Exception as exc:
        logger.warning(f"RadarStopZone polygon stays as configured ({exc})")
        return None
    logger.info(
        f"RadarStopZone polygon from {hull['urdf']}: {len(polygon)} vertices, "
        f"{abs(module.signed_area(polygon)):.4f} m^2, padding {padding:.3f} m")
    # boost::geometry treats a clockwise ring as the positive orientation, so
    # hand collision_monitor the clockwise winding of the (counter clockwise)
    # hull and let bg::correct() be a no-op.
    return [float(value) for point in polygon[::-1] for value in point]


def _launch_setup(context):
    integration_share = get_package_share_directory("bw_fastlio_nav2")
    bt_share = Path(__file__).resolve().parents[1] / "behavior_trees"
    localization_share = get_package_share_directory("lidar_localization_ros2")
    fast_lio_share = get_package_share_directory("fast_lio")
    livox_share = get_package_share_directory("livox_ros_driver2")
    nav2_share = get_package_share_directory("nav2_bringup")

    pcd_map = Path(LaunchConfiguration("pcd_map").perform(context)).expanduser().resolve()
    map_yaml = Path(LaunchConfiguration("map_yaml").perform(context)).expanduser().resolve()
    relocalization_yaml = Path(
        LaunchConfiguration("relocalization_yaml").perform(context)
    ).expanduser().resolve()
    localization_params = Path(
        LaunchConfiguration("localization_params").perform(context)
    ).expanduser().resolve()
    nav2_params = Path(LaunchConfiguration("nav2_params").perform(context)).expanduser().resolve()
    for label, path in (
        ("pcd_map", pcd_map),
        ("map_yaml", map_yaml),
        ("relocalization_yaml", relocalization_yaml),
        ("localization_params", localization_params),
        ("nav2_params", nav2_params),
    ):
        if not path.is_file():
            raise RuntimeError(f"{label} does not exist: {path}")

    # Costmap plugins are loaded inside a lifecycle transition, so a missing
    # package aborts the bringup with an unrelated looking pluginlib error.
    _require_layer_packages(nav2_params)

    rewrites = {
        "default_nav_to_pose_bt_xml": os.path.join(
            str(bt_share),
            "navigate_to_pose_forward_only.xml",
        ),
        "default_nav_through_poses_bt_xml": os.path.join(
            integration_share,
            "behavior_trees",
            "navigate_through_poses_forward_only.xml",
        ),
    }
    use_minco = LaunchConfiguration("controller_mode").perform(context) == "minco"
    use_esdf = use_minco and _as_bool(context, "minco_esdf")
    if use_minco:
        rewrites.update(_minco_goal_overrides(context, nav2_params))
    footprint = _costmap_footprint(context)
    rewrites.update(_costmap_footprint_rewrites(footprint))

    use_sim_time = LaunchConfiguration("use_sim_time")
    esdf_actions = []
    nav_source = str(nav2_params)
    if use_esdf:
        esdf_actions, margin = _esdf_sensor_actions(context, fast_lio_share, use_sim_time)
        nav_source = _esdf_minco_params(nav2_params, footprint, margin)
        for param, tree in (("default_nav_to_pose_bt_xml", "navigate_to_pose_esdf_minco.xml"),
                            ("default_nav_through_poses_bt_xml", "navigate_through_poses_esdf_minco.xml")):
            rewrites[param] = str(bt_share / tree)

    navigation_params = RewrittenYaml(
        source_file=nav_source,
        param_rewrites=rewrites,
        convert_types=True,
    )

    # collision_monitor reads RadarStopZone.points as a double array, which the
    # YAML rewrite cannot produce, so the URDF outline is passed as a node
    # parameter override. The same hull feeds both, only the margin differs.
    stop_zone = _collision_monitor_polygon(context)
    collision_parameters = [navigation_params]
    if stop_zone:
        # A dict would be dumped to a temporary YAML file with a Python tuple
        # tag, which rclcpp refuses to parse; Parameter expands to
        # "-p RadarStopZone.points:=..." and wins over the parameter file.
        collision_parameters.append(Parameter("RadarStopZone.points", stop_zone))

    protocol = LaunchConfiguration("protocol_version").perform(context).lower()
    if protocol not in ("v2", "v3"):
        raise RuntimeError(
            "protocol_version must be either v2 or v3"
        )

    # The serial node speaks one more dialect than the Nav2 bridge does:
    # v3_chassis (standalone chassis payloads 0x21/0x22). Keep it on a separate
    # argument so protocol_version can stay v2/v3 for the bridge.
    mantis_protocol = (
        LaunchConfiguration("mantis_protocol_version").perform(context).strip().lower()
    )
    if mantis_protocol not in ("v1", "v2", "v3", "v3_chassis"):
        raise RuntimeError(
            "mantis_protocol_version must be one of v1, v2, v3, v3_chassis"
        )

    arm_preset = _as_bool(context, "v3_arm_preset")
    if arm_preset and mantis_protocol != "v3":
        raise RuntimeError("v3_arm_preset requires mantis_protocol_version:=v3")

    robot_version = normalize_robot_version(
        LaunchConfiguration("robot_version").perform(context)
    )
    robot_profile = load_robot_profile(robot_version)
    pelvis_params = robot_profile_to_pelvis_params(robot_profile)
    robot_sn = str(get_robot_sn()).strip().strip("/")
    auto_relocalization = LaunchConfiguration("auto_relocalization")

    # MID-360, MID-360S and MID-360L use separate driver launches and configs.
    # install.sh selects the detected model; without it the default stays 360S.
    livox_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(livox_share, "launch_ROS2", "msg_MID360l_launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("start_lidar")),
    )

    fast_lio = Node(
        package="fast_lio",
        executable="fastlio_mapping",
        name="laser_mapping",
        output="screen",
        condition=IfCondition(LaunchConfiguration("start_fastlio")),
        parameters=[
            os.path.join(fast_lio_share, "config", "mid360.yaml"),
            {
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "preprocess.blind": 0.0,
                # The mapping profile keeps these enabled to build the world
                # map. Navigation only consumes odometry and the registered
                # body cloud, while the single-threaded FAST-LIO node would
                # otherwise accumulate, serialize, and publish an ever-growing
                # map every second, stalling LiDAR callbacks on Jetson.
                "publish.map_en": False,
                "publish.path_en": False,
                "pcd_save.pcd_save_en": False,
            },
        ],
    )

    # The measured mounting is base_footprint -> body = (0.14, 0, 0.18)
    # on the v6 flat-top chassis, with aligned axes, so publish its inverse.
    body_to_base = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="body_to_base_footprint",
        arguments=[
            "--x", LaunchConfiguration("body_to_base_x"),
            "--y", LaunchConfiguration("body_to_base_y"),
            "--z", LaunchConfiguration("body_to_base_z"),
            "--roll", LaunchConfiguration("body_to_base_roll"),
            "--pitch", LaunchConfiguration("body_to_base_pitch"),
            "--yaw", LaunchConfiguration("body_to_base_yaw"),
            "--frame-id", "body",
            "--child-frame-id", "base_footprint",
        ],
    )

    planar_odom = Node(
        package="bw_fastlio_nav2",
        executable="fastlio_planar_odom.py",
        name="fastlio_planar_odom",
        output="screen",
        parameters=[{
            "input_topic": "/Odometry",
            "output_topic": "/nav2_odom",
            "base_frame_id": "base_footprint",
            "body_to_base_x": ParameterValue(
                LaunchConfiguration("body_to_base_x"), value_type=float
            ),
            "body_to_base_y": ParameterValue(
                LaunchConfiguration("body_to_base_y"), value_type=float
            ),
            "body_to_base_z": ParameterValue(
                LaunchConfiguration("body_to_base_z"), value_type=float
            ),
            "body_to_base_yaw": ParameterValue(
                LaunchConfiguration("body_to_base_yaw"), value_type=float
            ),
            "filter_alpha": 0.35,
            "max_pose_step_m": 0.40,
            "max_yaw_step_rad": 0.60,
            "max_linear_speed_mps": 1.0,
            "max_angular_speed_rad_s": 1.2,
        }],
    )

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                localization_share, "launch", "mid360_legged_localization.launch.py"
            )
        ),
        launch_arguments={
            "localization_param_dir": str(localization_params),
            "map_path": str(pcd_map),
            "registration_method": LaunchConfiguration("registration_method"),
            "ndt_num_threads": LaunchConfiguration("ndt_num_threads"),
            "global_frame_id": "map",
            "odom_frame_id": "camera_init",
            "base_frame_id": "body",
            "use_sim_time": use_sim_time,
            "enable_map_odom_tf": "true",
            "cloud_topic": "/cloud_registered_body",
            "imu_topic": "/livox/imu",
            "use_imu_preintegration": "false",
            "use_continuous_time_deskew": "false",
            "set_initial_pose": LaunchConfiguration("set_initial_pose"),
            "initial_pose_x": LaunchConfiguration("initial_pose_x"),
            "initial_pose_y": LaunchConfiguration("initial_pose_y"),
            "initial_pose_z": LaunchConfiguration("initial_pose_z"),
            "initial_pose_qx": LaunchConfiguration("initial_pose_qx"),
            "initial_pose_qy": LaunchConfiguration("initial_pose_qy"),
            "initial_pose_qz": LaunchConfiguration("initial_pose_qz"),
            "initial_pose_qw": LaunchConfiguration("initial_pose_qw"),
            "publish_lidar_tf": "false",
            "publish_imu_tf": "false",
        }.items(),
    )

    if _as_bool(context, "foxglove"):
        # The localizer's optional PointCloud2 input also advertises /map to
        # DDS. Keep /map unambiguous for Foxglove and preserve Nav2's grid topic.
        # This bringup still loads the PCD from map_path.
        localization = GroupAction(actions=[
            SetRemap(src="/map", dst="/localization/map_cloud"),
            localization,
        ])

    # Temporary start-up aid: publish the saved "start" point once so the
    # localizer has a deterministic initial pose before Nav2 starts.
    start_pose_publisher = Node(
        package="bw_fastlio_nav2",
        executable="publish_start_pose.py",
        name="publish_start_pose",
        output="screen",
        condition=IfCondition(LaunchConfiguration("publish_start_pose")),
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "points_file": LaunchConfiguration("start_pose_points_file"),
            "point_name": LaunchConfiguration("start_pose_point"),
            "initialpose_topic": "/initialpose",
            "global_frame": "map",
            "point_child_frame": "base_footprint",
            "body_to_base_x": ParameterValue(
                LaunchConfiguration("body_to_base_x"), value_type=float),
            "body_to_base_y": ParameterValue(
                LaunchConfiguration("body_to_base_y"), value_type=float),
            "body_to_base_z": ParameterValue(
                LaunchConfiguration("body_to_base_z"), value_type=float),
            "wait_timeout_sec": 120.0,
            "position_std_m": 0.5,
            "yaw_std_rad": 0.25,
        }],
    )

    # Patchwork++ runs on each body-frame scan. Keeping the cloud in body makes
    # the ray-clearing origin follow the lidar; /Laser_map is never used by the
    # online dynamic layer.
    live_obstacles = Node(
        package="bw_fastlio_nav2",
        executable="laser_map_ground_grid",
        name="live_ground_obstacle_segmentation",
        output="screen",
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "input_topic": "/cloud_registered_body",
            "grid_topic": "/obstacle_grid_live",
            "ground_topic": "/ground_points_live",
            "obstacle_topic": "/obstacle_points_live",
            "restamp_output_to_now": False,
            "voxel_leaf_size": 0.05,
            # ground_relative = z_body + sensor_height (patchwork hpp:144).
            # /cloud_registered_body is in the FAST-LIO body/IMU frame, not the
            # lidar frame. The lidar is 0.04412 m above body; measured lidar
            # height is ~0.34 m above the floor, so body height is ~0.296 m.
            "sensor_height": 0.296,
            "num_iter": 3,
            "num_lpr": 20,
            "num_min_points": 10,
            "seed_threshold": 0.12,
            "distance_threshold": 0.02,
            "vertical_seed_threshold": 0.25,
            "vertical_distance_threshold": 0.02,
            "min_range": 0.05,
            "max_range": 15.0,
            "uprightness_threshold": 0.866,
            "enable_reflected_noise_removal": False,
            "enable_vertical_plane_fitting": True,
            "enable_temporal_ground_revert": True,
            # Ground-relative height band. Measured from the URDF meshes: the
            # chassis top is 0.0455 + 0.175 = 0.220 m, the lidar sits at 0.18 m
            # and its housing reaches ~0.24 m. So for this base "above the lidar"
            # and "above the body" are the same line, and the band is
            # 0.03..0.30 m: floor to a few cm above the sensor. Anything higher
            # (table tops, ceilings, signage) cannot be hit by this robot and
            # must not create costmap obstacles.
            "obstacle_min_height": 0.03,
            "obstacle_max_height": 0.30,
            # Keep these independently tunable. The defaults were selected
            # from side-by-side tests on the dense MID360 body-frame cloud.
            "outlier_radius": ParameterValue(
                LaunchConfiguration("live_outlier_radius"), value_type=float
            ),
            "outlier_min_neighbors": ParameterValue(
                LaunchConfiguration("live_outlier_min_neighbors"), value_type=int
            ),
            "resolution": 0.05,
            "min_obstacle_neighbors": 3,
            # The input is already 10 Hz. Throttling on receive time at the
            # input period drops every frame that arrives a few ms early:
            # delivery jitter turned the 10 Hz body cloud into ~6 Hz on the
            # Orin (4 Hz under full load), so the obstacle stream must not be
            # rate-limited here. One frame costs ~3 ms.
            "min_update_period_sec": 0.0,
        }],
    )

    global_localization = Node(
        package="lidar_localization_ros2",
        executable="global_localization_node.py",
        name="global_localization_node",
        output="screen",
        condition=IfCondition(auto_relocalization),
        parameters=[{
            "occupancy_yaml": str(relocalization_yaml),
            "cloud_topic": "/cloud_registered_body",
            "global_frame_id": "map",
            "map_path": str(pcd_map),
            "enable_registration_scoring": True,
            "registration_score_gate": 4.0,
            # Publish the NDT-refined winner, but only when its BBS occupancy
            # score does not regress. The guard keeps a bad refinement from
            # replacing a coarse cell that was already the better pose.
            "registration_refine_candidates": True,
            "registration_refine_bbs_guard": True,
            "registration_refine_bbs_margin": 0.01,
            "independent_sampling": True,
            "sampling_seed": 0,
            "registration_seed_z_m": ParameterValue(
                LaunchConfiguration("global_seed_z"), value_type=float
            ),
            "ndt_scan_voxel_leaf_size": 0.5,
            "ndt_target_voxel_leaf_size": 0.2,
            # Global candidate scorer only; tracking keeps its configured crop.
            "ndt_local_map_radius": ParameterValue(
                LaunchConfiguration("g2_ndt_local_map_radius"), value_type=float
            ),
            "angular_resolution_deg": 10.0,
            "max_scan_points": 1024,
            "pyramid_depth": 4,
            "max_candidates": 8,
            "nms_radius_m": 2.0,
            "use_cpp_backend": True,
            # Split the C++ BBS yaw search across cores: -1 uses all but one,
            # 0 restores the sequential reference, >0 sets the exact count.
            "bbs_num_threads": ParameterValue(
                LaunchConfiguration("g2_bbs_num_threads"), value_type=int
            ),
            "bbs_local_candidates": ParameterValue(
                LaunchConfiguration("g2_bbs_local_candidates"), value_type=int
            ),
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    startup_initialization = Node(
        package="lidar_localization_ros2",
        executable="startup_initialization_node.py",
        name="startup_initialization",
        output="screen",
        condition=IfCondition(auto_relocalization),
        parameters=[{
            "map_path": str(pcd_map),
            "pose_state_path": LaunchConfiguration("pose_state_path"),
            "restore_saved_pose": ParameterValue(
                LaunchConfiguration("restore_saved_pose"), value_type=bool
            ),
            "initial_pose_preconfigured": ParameterValue(
                LaunchConfiguration("set_initial_pose"), value_type=bool
            ),
            # Preserve this deployment's stationary multi-scan startup policy.
            "enable_odom_motion_compensation": False,
            # NDT fitness is a coarse distinctiveness gate: reject a top
            # candidate that is not at least 20% better than the best candidate
            # at another place (ratio 0.8).  The previous 0.5 required the top
            # to be 2x better, but on the PGO map the correct pose's fitness is
            # 0.44-0.65 while a 4.6 m-away alternative sits at 0.67-0.97, so
            # every query was rejected as ambiguous.  The 2.0 m separation lets
            # adjacent hypotheses count as the same place; the 0.03 score
            # margin below is the fallback when no NDT-scored alternative
            # exists.
            "max_registration_fitness_ratio": 0.8,
            "registration_alternative_min_separation_m": 2.0,
            "saved_pose_max_age_sec": 86400.0,
            "saved_pose_score_threshold": 0.6,
            "saved_pose_max_refine_displacement_m": 2.0,
            "enable_global_initialization": True,
            "require_global_registration_scoring": True,
            "require_candidate_fitness": True,
            # 0.4 rejected every candidate in the 2026-11-12 bag: the correct
            # pose's NDT fitness was 0.44-0.65 (and 0.58-0.93 on raw Livox
            # frames), so startup stopped with "no candidate passed
            # BBS/fitness quality gates" on all 8 attempts.  1.0 still rejects
            # the 1.0-3.8 fitness aliases and leaves the NDT ratio gate and
            # multi-scan consensus to disambiguate.
            "max_candidate_registration_fitness": ParameterValue(
                LaunchConfiguration("g2_startup_max_candidate_fitness"), value_type=float
            ),
            "min_query_input_points": 500,
            "min_query_scan_points": 150,
            "min_candidate_bbs_score": 0.15,
            "cloud_topic": "/cloud_registered_body",
            "pose_topic": "/localization/pose_with_covariance",
            "alignment_status_topic": "/alignment_status",
            "initialpose_topic": "/initialpose",
            "query_service": "/global_localization_node/query",
            "global_frame_id": "map",
            "default_z_m": ParameterValue(
                LaunchConfiguration("global_seed_z"), value_type=float
            ),
            "min_candidate_score": 0.15,
            # The current PGO map contains similar corridor hypotheses whose
            # registration scores are often only 0.04 apart. Keep a per-scan
            # ambiguity gate, then rely on a much tighter multi-scan pose
            # consensus to reject the occasional alias.
            "min_score_margin": 0.03,
            "query_timeout_sec": 45.0,
            "verification_fitness_threshold": 80.0,
            "verification_samples": 3,
            "global_consensus_samples": 2,
            "global_consensus_translation_m": 0.50,
            "global_consensus_yaw_deg": 15.0,
            "max_global_attempts": 8,
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    reinit_supervisor = Node(
        package="lidar_localization_ros2",
        executable="reinitialization_supervisor_node.py",
        name="reinitialization_supervisor_node",
        output="screen",
        condition=IfCondition(auto_relocalization),
        parameters=[{
            "query_service": "/global_localization_node/query",
            "alignment_status_topic": "/alignment_status",
            "initialpose_topic": "/initialpose",
            "global_frame_id": "map",
            "min_candidate_score": 0.15,
            # Same evidence and gate as the startup block above: on the PGO map
            # the correct pose scores 0.44-0.65 and a 4.6 m-away alternative
            # 0.67-0.97, so the old 0.5 ratio / 5.0 m separation withheld the
            # correct recovery answer.  0.8 / 2.0 matches startup.
            "max_registration_fitness_ratio": 0.8,
            "registration_alternative_min_separation_m": 2.0,
            "max_attempts": 4,
            "query_timeout_sec": 45.0,
            "settle_timeout_sec": 20.0,
            "recovery_confirmation_samples": 3,
            "recovery_fitness_threshold": 4.0,
            "confirm_cross_check": True,
            "use_odom_bridge_candidate": True,
            "odom_bridge_max_attempts": 1,
            "reset_default_z_m": ParameterValue(
                LaunchConfiguration("global_seed_z"), value_type=float
            ),
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[
            str(nav2_params),
            {
                "yaml_filename": str(map_yaml),
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            },
        ],
    )
    map_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        # RViz's Navigation panel looks for this standard manager name when
        # displaying its Localization state. The 3D localizer is independently
        # lifecycle-activated by its own launch file; this manager owns the map.
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "autostart": True,
            "node_names": ["map_server"],
        }],
    )
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(nav2_share, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "autostart": "true",
            "params_file": navigation_params,
            "use_composition": "False",
            "use_respawn": "False",
        }.items(),
    )

    collision_monitor = Node(
        package="nav2_collision_monitor",
        executable="collision_monitor",
        name="collision_monitor",
        output="screen",
        emulate_tty=True,
        parameters=collision_parameters,
    )
    collision_lifecycle = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_collision_monitor",
        output="screen",
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "autostart": True,
            "node_names": ["collision_monitor"],
        }],
    )

    navigation_startup_gate = Node(
        package="bw_fastlio_nav2",
        executable="navigation_startup_gate.py",
        name="navigation_startup_gate",
        output="screen",
        parameters=[{
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            "pose_topic": "/localization/pose_with_covariance",
            "global_frame": "map",
            "odom_frame": "camera_init",
            "base_frame": "base_footprint",
            "stable_samples": 3,
            "stable_hold_sec": 0.5,
            "require_startup_verification": ParameterValue(
                auto_relocalization, value_type=bool
            ),
            "startup_status_topic": "/startup_initialization/status",
            "startup_timeout_sec": 600.0,
        }],
    )

    navigation_actions = [navigation, collision_monitor, collision_lifecycle]

    def start_navigation_after_localization(event, launch_context):
        if launch_context.is_shutdown:
            return []
        if event.returncode != 0:
            get_logger("navigation_startup_gate").error(
                "Navigation startup gate failed; Nav2 remains stopped "
                f"(exit code {event.returncode})"
            )
            return []
        return navigation_actions

    navigation_startup_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=navigation_startup_gate,
            on_exit=start_navigation_after_localization,
        )
    )

    def arg(key):
        return LaunchConfiguration(key).perform(context).strip()

    chassis_backend = arg('chassis_backend')
    if chassis_backend == 'auto':
        chassis_backend = 'serial' if _as_bool(context, 'start_serial') else 'sdk'
    motion = _as_bool(context, 'enable_motion') and chassis_backend != 'none'
    serial_params = {
            "port_name": arg("port_name"),
            "baud_rate": int(arg("baud_rate")),
            "publish_frequency": int(arg("serial_frequency")),
            "serial_command_diagnostics": True,
            "chassis_cmd_vel_timeout_sec": 0.25,
            "protocol_version": mantis_protocol,
            "v3_arm_preset": arm_preset,
            "robot_version": robot_profile.robot_version,
            "pelvis_startup_init_enabled": False,
            **pelvis_params,
    }
    relay_params = {
            "enable_motion": motion,
            "shutdown_mode": int(arg('shutdown_mode')),
            "input_topic": "/cmd_vel",
            "use_sim_time": _as_bool(context, "use_sim_time"),
            "esdf_recovery_enabled": use_esdf,
            "esdf_recovery_lease_topic": "/nav/esdf_recovery_lease",
            "power_service": "set_ctrl_src",
            "command_timeout_sec": 0.25,
            "escape_topic": "/escape_cmd_vel",
            "linear_scale": float(
                LaunchConfiguration("linear_scale").perform(context)
            ),
            # Sideways speed gets the same m/s -> normalised conversion.
            "lateral_scale": 3.0,
            # Look-ahead bumper: sweep the direction the command points at and
            # brake before contact. Everything else in the stack is either blind
            # (RPP's use_collision_detection cannot be enabled, the body already
            # sits inside the lethal+inscribed band of a 1 m corridor) or
            # last-moment (RadarStopZone is hull + 5 cm, so the first reaction
            # is the impact). Only lethal cells count, so the 253 band along a
            # corridor does not pin the base in place.
            "bumper_enabled": True,
            "bumper_costmap_topic": "/local_costmap/costmap",
            "bumper_stop_m": 0.28,
            "bumper_slow_m": 0.90,
            "bumper_half_width_m": 0.32,
            "bumper_blocked_cost": 100,
    }
    # Native Nav2 action names stay unchanged; guard observes status only.
    backend_config = dict(sn=robot_sn, backend=chassis_backend, motion=motion,
                          timeout=float(arg('sdk_startup_timeout')),
                          rate=float(arg('feedback_bridge_rate')), teleop=arg('teleop_domain_id'),
                          serial=serial_params, relay=relay_params)
    backend_manager = Node(package='bw_fastlio_nav2', executable='chassis_backend_manager.py',
                           arguments=[json.dumps(backend_config)], output='screen',
                           sigterm_timeout='10', sigkill_timeout='5')
    guard = Node(package='bw_fastlio_nav2', executable='nav_control_guard.py', output='screen',
                 parameters=[{'use_sim_time': ParameterValue(use_sim_time, value_type=bool)}])

    # Drives the robot out of a corner when Nav2 asks for motion and the base
    # has not moved for a second and a half. It bypasses collision_monitor,
    # which is the only way out: the monitor holds /cmd_vel_safe at zero for as
    # long as an obstacle point stays inside RadarStopZone, and the point stays
    # there while the robot is stuck. Bounded to a few seconds and one short
    # leg in the freest direction of the local costmap.
    escape_node = Node(
        package="bw_fastlio_nav2",
        executable="escape_node.py",
        name="escape_node",
        namespace=robot_sn,
        output="screen",
        emulate_tty=True,
        parameters=[{
            "costmap_topic": "/local_costmap/costmap",
            "odom_topic": "/nav2_odom",
            "cmd_topic": "/cmd_vel",
            "output_topic": "/escape_cmd_vel",
            "trigger_sec": 1.5,
            # Escape may use the full envelope the base tracks, not the old
            # 0.12 m/s crawl that cleared 0.24 m per attempt. 0.30 m/s is the
            # same command Nav2 sends, and nav_cmd_relay's linear_scale 3.0
            # applies to it identically.
            "drive_speed": 0.30,
            "turn_vel": 1.00,
            "drive_sec": 0.70,
            # Must stay >= drive_sec * drive_speed + abort_free_m (0.21+0.30);
            # the node raises at startup if it does not.
            "min_free_m": 0.55,
            "abort_free_m": 0.30,
            # Omni base: leave a corner sideways instead of rotating in place.
            "use_lateral_motion": True,
            "lateral_speed": 0.20,
            # Back out first: the corridor behind is the one the robot came in
            # through, so it is already known to be clear.
            "prefer_reverse": True,
        }],
    )

    visualization_actions = _visualization_actions(context, integration_share, use_sim_time)

    # The URDF supplies links below base_footprint; the navigation pose is
    # independent of arm feedback and still comes from FAST-LIO.
    robot_state_publisher = None
    robot_joint_states = None
    self_filter = None
    if _as_bool(context, "use_robot_model"):
        robot_description = ""
        urdf_path = None
        try:
            urdf_path = _robot_urdf_path(context)
            robot_description = urdf_path.read_text(encoding="utf-8")
            model_name = ET.fromstring(robot_description).get("name")
        except Exception as exc:  # missing package or unreadable file
            get_logger("mid360_nav2_localization").warning(
                "Robot model disabled (%s); RViz will show no robot body", exc
            )
        else:
            collision_links = [link.get("name") for link in ET.fromstring(robot_description).findall("link")
                               if link.find("collision") is not None]
            self_filter_params = {
                "robot_description": ParameterValue(robot_description, value_type=str),
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
                "in_pointcloud_topic": "/obstacle_points_live",
                "lidar_sensor_type": 0,
                "sensor_frame": "",
                "min_sensor_dist": 0.0,
                "keep_organized": False,
                "zero_for_removed_points": False,
                "self_see_links.names": collision_links,
                "max_queue_size": 1,
                "transform_timeout": 0.1,
            }
            self_filter = Node(
                package="robot_self_filter", executable="self_filter", name="self_filter",
                output="screen", parameters=[self_filter_params],
                remappings=[("/cloud_out", "/cloud_self_filtered")],
            )
            use_feedback = model_name == "pro_2_0" and mantis_protocol == "v3"
            robot_state_publisher = Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description,
                             "use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
                remappings=[("joint_states", "/nav/robot_model_joint_states")] if use_feedback else [],
            )
            if use_feedback:
                # A private input to robot_state_publisher prevents the old zero
                # JointState publisher or a teleop stream overwriting feedback TF.
                feedback_topic = f"/{robot_sn}/joint_states_fdb_V3" if robot_sn else "/joint_states_fdb_V3"
                robot_joint_states = Node(
                    package="bw_fastlio_nav2", executable="pro_feedback_joint_states.py",
                    name="pro_feedback_joint_states", output="screen",
                    parameters=[{"feedback_topic": feedback_topic, "align_to_odom": True}],
                )
            else:
                robot_joint_states = Node(
                    package="joint_state_publisher", executable="joint_state_publisher",
                    name="joint_state_publisher", output="screen", arguments=[str(urdf_path)],
                )

    if self_filter is None:
        raise RuntimeError("The model self-filter requires use_robot_model:=true and a valid URDF")

    # These are not a dependency graph: every node except Nav2 waits for its
    # topics, services or TF on its own.  The original 2/4/6/7/8 s staging kept
    # the one-time map loads and the relocalization verification from
    # overlapping the LiDAR driver's spin-up.  All-at-once is now the default
    # (verified on the NUC); pass startup_all_at_once:=false to restore the
    # staged timers.  Nav2 still starts only after the gate exits either way.
    #
    # The one sequence worth keeping in mind is startup_initialization: it
    # publishes the saved /initialpose once, after its first LiDAR scan.  At
    # t=0 that scan is still ~3.3 s away (the driver's spin-up), so the
    # localizer is already active and subscribed before the message is sent.
    if _as_bool(context, "startup_all_at_once"):
        startup_actions = [
            fast_lio,
            localization,
            start_pose_publisher,
            live_obstacles,
            global_localization,
            startup_initialization,
            reinit_supervisor,
            map_server,
            # nav2_lifecycle_manager runs its autostart pass as soon as it is
            # up and does not retry a failed configure call.  map_server is
            # first in this list, but give it 0.5 s so its lifecycle services
            # are up even under a cold-start CPU spike.
            TimerAction(period=0.5, actions=[map_lifecycle]),
            navigation_startup_gate,
            *visualization_actions,
        ]
    else:
        startup_actions = [
            TimerAction(period=2.0, actions=[fast_lio]),
            TimerAction(period=4.0, actions=[localization, live_obstacles]),
            TimerAction(
                period=6.0,
                actions=[
                    global_localization,
                    startup_initialization,
                    start_pose_publisher,
                    reinit_supervisor,
                ],
            ),
            TimerAction(
                period=7.0,
                actions=[map_server, map_lifecycle, navigation_startup_gate],
            ),
            *([TimerAction(period=8.0, actions=visualization_actions)] if visualization_actions else []),
        ]

    planning_zones = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("bw_planning_zones"), "launch", "planning_zones.launch.py"
        )),
        launch_arguments={
            "map_yaml": str(map_yaml),
            "zones_file": LaunchConfiguration("planning_zones_file").perform(context),
            "use_sim_time": use_sim_time,
        }.items(),
    )
    external = discover(robot_sn, arg('teleop_domain_id'))
    rmw = middleware_for(robot_sn)
    nav_id, release = reserve(robot_sn, arg('nav_domain_id'), external, rmw=rmw)
    atexit.register(release)
    # bw_bt patrol supervisor: same navigation domain as this launch. Its
    # command/status server domain defaults to the external domain the bridge
    # uses (teleop/task side), unless explicitly overridden.
    bw_bt_launch = []
    try:
        bw_bt_share = get_package_share_directory('bw_bt')
        bw_bt_source = Path(bw_bt_share) / 'config' / 'bw_bt.yaml'
        bw_bt_cfg = yaml.safe_load(bw_bt_source.read_text(encoding='utf-8'))
        if not isinstance(bw_bt_cfg, dict):
            raise ValueError(f'{bw_bt_source} 顶层必须是 YAML 映射')
        server_arg = arg('bw_bt_server_domain_id').strip()
        if server_arg.lower() == 'auto':
            bw_bt_server = int(external) if external is not None else 0
        else:
            bw_bt_server = int(server_arg)
        names = {'patrol_a': arg('bw_bt_patrol_a'),
                 'patrol_b': arg('bw_bt_patrol_b'),
                 'standby': arg('bw_bt_standby')}
        points = _load_bw_bt_points(arg('bw_bt_points_file'), names)
        bw_bt_cfg['nav_domain_id'] = int(nav_id)
        bw_bt_cfg['server_domain_id'] = bw_bt_server
        bw_bt_cfg['execution_actions'] = (
            ['/compute_path_to_pose', '/compute_path_through_poses', '/smooth_path', '/follow_path', '/wait', '/esdf_forward_recovery']
            if use_esdf else
            ['/compute_path_to_pose', '/compute_path_through_poses', '/smooth_path', '/follow_path', '/backup', '/spin', '/wait', '/drive_on_heading']
        )
        for key in ('patrol_a', 'patrol_b', 'standby'):
            bw_bt_cfg[key] = points.get(key)
        if not str(bw_bt_cfg.get('robot_sn', '')).strip():
            bw_bt_cfg['robot_sn'] = robot_sn
        if bw_bt_server == int(nav_id):
            raise ValueError(f'bw_bt 服务域 {bw_bt_server} 与导航域 {nav_id} 相同')
        with tempfile.NamedTemporaryFile(mode='w', prefix='bw_bt_', suffix='.yaml',
                                         delete=False, encoding='utf-8') as stream:
            yaml.safe_dump(bw_bt_cfg, stream, sort_keys=False, allow_unicode=True)
            bw_bt_config_path = Path(stream.name)
        atexit.register(bw_bt_config_path.unlink, missing_ok=True)
        get_logger('bw_bt').info(
            f'bw_bt: nav_domain={nav_id}, server_domain={bw_bt_server}, '
            f'patrol_a={names["patrol_a"]}->{bw_bt_cfg["patrol_a"]}, '
            f'patrol_b={names["patrol_b"]}->{bw_bt_cfg["patrol_b"]}, '
            f'standby={names["standby"]}->{bw_bt_cfg["standby"]}')
        bw_bt_launch = [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(bw_bt_share, 'launch', 'bw_bt.launch.py')),
            launch_arguments={'config': str(bw_bt_config_path)}.items(),
        )]
    except Exception as exc:
        get_logger('bw_bt').error(f'bw_bt 未启动：{exc}')
    return [
        SetEnvironmentVariable('ROS_DOMAIN_ID', str(nav_id)),
        SetEnvironmentVariable('RMW_IMPLEMENTATION', rmw),
        LogInfo(msg=f'{robot_sn} navigation domain={nav_id}, external={external}, RMW={rmw}, backend={chassis_backend}, motion={motion}'),
        planning_zones,
        livox_driver,
        body_to_base,
        *esdf_actions,
        self_filter,
        *([robot_state_publisher] if robot_state_publisher else []),
        *([robot_joint_states] if robot_joint_states else []),
        planar_odom,
        *([guard] if chassis_backend != 'none' else []),
        backend_manager,
        *bw_bt_launch,
        # Do not let independent escape commands bypass MINCO's limits/checks.
        *([] if use_minco else [escape_node]),
        navigation_startup_handler,
        *startup_actions,
    ]


def generate_launch_description():
    package_share = get_package_share_directory("bw_fastlio_nav2")
    workspace = next((p for p in Path(package_share).resolve().parents
                      if (p / "src").is_dir() and (p / "install.sh").is_file()),
                     Path(package_share).resolve().parents[3])
    return LaunchDescription([
        # Fast DDS shared-memory endpoints can survive an unclean shutdown and
        # silently drop local lifecycle service replies. Keep this all-local
        # navigation graph on UDP so Nav2 startup cannot hang in change_state().
        SetEnvironmentVariable("FASTDDS_BUILTIN_TRANSPORTS", "UDPv4"),
        DeclareLaunchArgument(
            "pcd_map",
            default_value=str(workspace / "maps/pgo_session/map_consistent.pcd"),
        ),
        DeclareLaunchArgument(
            "map_yaml",
            default_value=str(workspace / "maps/nav2/pgm_v2/mid360_pgo_csf.yaml"),
        ),
        DeclareLaunchArgument(
            "planning_zones_file", default_value="",
            description="Optional zone configuration; defaults to <map>.planning_zones.yaml",
        ),
        DeclareLaunchArgument(
            "relocalization_yaml",
            default_value=str(workspace / "maps/nav2/pgm_v2/mid360_pgo_bbs.yaml"),
            description=(
                "Occupancy grid used by the global (BBS) relocalizer. Kept "
                "separate from map_yaml: the navigation map seals every gap and "
                "walls off rooms whose door was never observed, which is good "
                "for the planner but adds invented walls to the scan-matching "
                "affinity field."
            ),
        ),
        DeclareLaunchArgument(
            "localization_params",
            default_value=os.path.join(package_share, "config", "mid360_localization.yaml"),
        ),
        DeclareLaunchArgument(
            "nav2_params",
            default_value=os.path.join(package_share, "config", "nav2_omni.yaml"),
        ),
        DeclareLaunchArgument(
            "controller_mode",
            default_value="minco",
            choices=["rpp", "minco"],
            description="Select the controller: MINCO by default, or rpp for the legacy RPP controller.",
        ),
        DeclareLaunchArgument(
            "minco_esdf",
            default_value="false",
            choices=["true", "false"],
            description="Use ESDF optimization and ESDF recovery with MINCO; default off restores ESDF-free MINCO.",
        ),
        DeclareLaunchArgument(
            "minco_xy_goal_tolerance",
            default_value="0.05",
            description="MINCO-only goal position tolerance in meters.",
        ),
        DeclareLaunchArgument(
            "minco_yaw_goal_tolerance_deg",
            default_value="5",
            description="MINCO-only goal heading tolerance in degrees.",
        ),
        DeclareLaunchArgument(
            "minco_smooth_pose", default_value="false", choices=["true", "false"],
            description="Smooth only MINCO's control feedback; keep raw TF and goal checking.",
        ),
        DeclareLaunchArgument(
            "pose_state_path",
            default_value="~/.ros/bw_fastlio_nav2/mid360_verified_pose.json",
        ),
        DeclareLaunchArgument("registration_method", default_value="NDT_OMP"),
        DeclareLaunchArgument("ndt_num_threads", default_value="4"),
        DeclareLaunchArgument("global_seed_z", default_value="0.0"),
        # BBS yaw-shard parallelism: -1 = all but one core, 0 = sequential.
        DeclareLaunchArgument("g2_bbs_num_threads", default_value="-1"),
        DeclareLaunchArgument(
            "g2_ndt_local_map_radius", default_value="150.0",
            description="Global NDT candidate target crop in meters; 0 uses the full map.",
        ),
        DeclareLaunchArgument(
            "g2_startup_max_candidate_fitness", default_value="1.0",
            description="Maximum G2 NDT candidate mean squared distance at startup (m^2).",
        ),
        DeclareLaunchArgument("g2_bbs_local_candidates", default_value="0"),
        DeclareLaunchArgument("set_initial_pose", default_value="false"),
        DeclareLaunchArgument("initial_pose_x", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_y", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_z", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_qx", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_qy", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_qz", default_value="0.0"),
        DeclareLaunchArgument("initial_pose_qw", default_value="1.0"),
        DeclareLaunchArgument("auto_relocalization", default_value="true"),
        DeclareLaunchArgument("restore_saved_pose", default_value="false"),
        DeclareLaunchArgument("publish_start_pose", default_value="true"),
        DeclareLaunchArgument("start_pose_point", default_value="start"),
        DeclareLaunchArgument(
            "start_pose_points_file",
            default_value=str(workspace / "maps/points.json"),
        ),
        DeclareLaunchArgument(
            "bw_bt_points_file",
            default_value=str(workspace / "maps/points.json"),
            description="Point file written by ./points for bw_bt patrol goals",
        ),
        DeclareLaunchArgument("bw_bt_patrol_a", default_value="p1",
                              description="Named point from ./points used as patrol point A"),
        DeclareLaunchArgument("bw_bt_patrol_b", default_value="p2",
                              description="Named point from ./points used as patrol point B"),
        DeclareLaunchArgument("bw_bt_standby", default_value="standby",
                              description="Named point from ./points used as the standby pose"),
        DeclareLaunchArgument("bw_bt_server_domain_id", default_value="auto",
                              description="bw_bt command/status domain; auto = bridge external domain"),
        DeclareLaunchArgument("start_lidar", default_value="true"),
        DeclareLaunchArgument("start_fastlio", default_value="true"),
        DeclareLaunchArgument(
            "startup_all_at_once",
            default_value="true",
            description=(
                "Start every non-Nav2 node immediately. This is the default; "
                "pass false to restore the staged 2/4/6/7/8 s timers. Nav2 "
                "still waits for the startup gate either way."
            ),
        ),
        DeclareLaunchArgument('start_serial', default_value='false', description='Legacy: only used by chassis_backend:=auto'),
        DeclareLaunchArgument('chassis_backend', default_value='sdk', choices=['sdk','serial','none','auto'],
                              description='SDK with initial feedback fallback, standalone serial, or external management (none)'),
        DeclareLaunchArgument('nav_domain_id', default_value='auto'),
        DeclareLaunchArgument('teleop_domain_id', default_value='auto'),
        DeclareLaunchArgument('shutdown_mode', default_value='0', choices=['0','1'],
                              description='0: power off and release; 1: stop without requesting power off or release'),
        DeclareLaunchArgument('sdk_startup_timeout', default_value='30.0'),
        DeclareLaunchArgument('feedback_bridge_rate', default_value='0.0'),
        DeclareLaunchArgument('foxglove_address', default_value='0.0.0.0',
                              description='Navigation Foxglove bind address; use 127.0.0.1 for local access only.'),
        DeclareLaunchArgument('foxglove_port', default_value='8766'),
        DeclareLaunchArgument("enable_motion", default_value="false"),
        # The chassis turns linear.x into roughly a third of that in metres per
        # second: 0.30 in -> 0.097 m/s out, 0.50 in -> 0.171 m/s out, the same
        # slope in every bag recorded so far. MPPI plans in m/s, so a 0.30 m/s
        # command has to leave here as ~0.88 or the arc it drew is three times
        # wider than the one the base actually drives.
        DeclareLaunchArgument("linear_scale", default_value="1.0"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "foxglove", default_value="false", choices=["true", "false"],
            description="Start Foxglove Bridge on foxglove_address:foxglove_port instead of RViz.",
        ),
        DeclareLaunchArgument("use_robot_model", default_value="true"),
        DeclareLaunchArgument("robot_urdf", default_value=""),
        DeclareLaunchArgument(
            "urdf_model",
            default_value="std",
            description=(
                "Short URDF model name: pro, std, or any <name>.urdf stem in "
                "bw_pro_description/bw_std_description. Used only when "
                "robot_urdf is empty; empty keeps the current default."
            ),
        ),
        # The costmaps now run on a fixed 0.10 m planning radius from the YAML
        # (robot_radius), matching the reference nav2_params.yaml: the hull's
        # 0.251 m inscribed band made SmacPlanner reject any start pose that
        # drifted a few centimetres towards an obstacle. Physical safety is not
        # Both costmaps load their footprint dynamically: the convex hull of the
        # URDF is computed at launch time and injected through RewrittenYaml, so
        # the outline follows the model instead of a hand-typed polygon.
        # Set costmap_footprint_from_urdf:=false to keep the YAML value.
        DeclareLaunchArgument("costmap_footprint_from_urdf", default_value="true"),
        # Only used when the footprint comes from the URDF; with the fixed
        # radius in the YAML the padding is applied on top of 0.10 m instead.
        DeclareLaunchArgument("costmap_footprint_padding", default_value="0.0"),
        DeclareLaunchArgument("costmap_footprint", default_value=""),
        DeclareLaunchArgument(
            "footprint_exclude_links",
            default_value=(
                "L_Shoulder*,L_Elbow*,L_Wrist*,L_Hand*,"
                "R_Shoulder*,R_Elbow*,R_Wrist*,R_Hand*"
            ),
            description=(
                "Comma-separated fnmatch patterns of URDF links left out of the "
                "navigation and RadarStopZone hull. The default drops the Pro "
                "arm chains so folded arms add no forward extension; an empty "
                "value keeps every collision link."
            ),
        ),
        # The stop polygon has its own margin, so it gets its own arguments.
        DeclareLaunchArgument(
            "collision_monitor_polygon_from_urdf", default_value="true"),
        DeclareLaunchArgument(
            # 0.05, not 0.12. Hull half width is 0.313 m and the narrowest
            # mapped passage leaves 0.447 m from the centreline to a wall, i.e.
            # 0.134 m of margin. A 0.12 ring is 0.433 m half width: it fits a
            # 1.0 m corridor with 14 mm to spare and stops the robot dead in
            # the middle of a passage as soon as it drifts 2 cm off centre,
            # without touching anything. 0.05 leaves 0.084 m of tolerance.
            "collision_monitor_polygon_padding", default_value="0.05"),
        DeclareLaunchArgument("collision_monitor_polygon", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("robot_version", default_value="2.0"),
        DeclareLaunchArgument("protocol_version", default_value="v3"),
        DeclareLaunchArgument("mantis_protocol_version", default_value="v3"),
        DeclareLaunchArgument("v3_arm_preset", default_value="false", choices=["true", "false"],
                              description="Seed full-body V3 TX arm positions; does not enable the arms."),
        DeclareLaunchArgument("port_name", default_value="/dev/bw_chassis"),
        # USB CDC ignores the UART baud, but 4 Mbps is the highest standard
        # termios value that can carry a 254-byte V2 frame within a 1 ms cycle.
        DeclareLaunchArgument("baud_rate", default_value="4000000"),
        DeclareLaunchArgument("serial_frequency", default_value="1000"),
        # Pro 2.0 measured lidar pose: ~0.10 m ahead of base_footprint and
        # ~0.34 m above the floor. The lidar is at body +
        # (extrinsic_T: -0.011,-0.02329,0.04412).
        # Self-filter arm alignment: -0.193 left a few arm-surface points above
        # the forearm collision meshes; -0.18 (1.3 cm higher) matches the
        # measured lidar height better. Raising further (e.g. -0.10) made the
        # wrist/forearm underside reappear, so this is the usable calibration.
        # Thus body -> base_footprint is:
        DeclareLaunchArgument("body_to_base_x", default_value="-0.111"),
        DeclareLaunchArgument("body_to_base_y", default_value="-0.023"),
        DeclareLaunchArgument("body_to_base_z", default_value="-0.18"),
        DeclareLaunchArgument("body_to_base_roll", default_value="0.0"),
        DeclareLaunchArgument("body_to_base_pitch", default_value="0.0"),
        DeclareLaunchArgument("body_to_base_yaw", default_value="0.0"),
        DeclareLaunchArgument("live_outlier_radius", default_value="0.20"),
        DeclareLaunchArgument("live_outlier_min_neighbors", default_value="2"),
        OpaqueFunction(function=_launch_setup),
    ])
