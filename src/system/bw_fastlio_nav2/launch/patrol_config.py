"""Build a two-point bw_bt configuration from the active Nav2 behavior server."""
import json
import math
from pathlib import Path

import yaml


def _load_bw_bt_points(points_file, names, logger):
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
        logger.error(message)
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
            if any(isinstance(point.get(k), bool) for k in ('x', 'y', 'yaw_rad', 'qx', 'qy', 'qz', 'qw')):
                raise ValueError('布尔值不是坐标')
            x, y = float(point['x']), float(point['y'])
            if 'yaw_rad' in point:
                yaw = float(point['yaw_rad'])
            else:
                qx, qy, qz, qw = (float(point[k]) for k in ('qx', 'qy', 'qz', 'qw'))
                norm = math.hypot(qx, qy, qz, qw)
                if not math.isfinite(norm) or norm < 1e-9:
                    raise ValueError('无效四元数')
                qx, qy, qz, qw = (v / norm for v in (qx, qy, qz, qw))
                yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
            if not all(math.isfinite(value) for value in (x, y, yaw)):
                raise ValueError('坐标不是有限数值')
        except (KeyError, TypeError, ValueError, OverflowError) as exc:
            logger.error(
                f"巡逻点 {key}='{name}' 读取失败（{path}）：{exc}；该项保持未配置")
            continue
        resolved[key] = [x, y, yaw]
        logger.info(
            f"巡逻点 {key} <- {name}: x={x:.3f} y={y:.3f} yaw={yaw:.3f}")
    return resolved


def build_patrol_config(source, nav_source, sn, nav_id, server, points_file, names, logger):
    config = yaml.safe_load(Path(source).read_text(encoding='utf-8'))
    if not isinstance(config, dict) or not {'patrol_a', 'patrol_b', 'execution_actions'} <= config.keys():
        raise ValueError('Use start_bw_bt:=false with an independent multi-point patrol host')
    if not 0 <= nav_id <= 232 or not 0 <= server <= 232 or nav_id == server:
        raise ValueError('Patrol requires distinct navigation and command domains in 0..232')
    nav = yaml.safe_load(Path(nav_source).read_text(encoding='utf-8'))
    plugins = nav['behavior_server']['ros__parameters']['behavior_plugins']
    if not isinstance(plugins, list) or not all(isinstance(p, str) and p.strip('/') for p in plugins):
        raise ValueError('Invalid Nav2 behavior_plugins')
    # Each behavior plugin exposes its own action under its configured name.
    actions = ['/compute_path_to_pose', '/compute_path_through_poses', '/smooth_path', '/follow_path']
    actions.extend('/' + name.lstrip('/') for name in plugins)
    config.update(require_control_guard=True, robot_sn=sn, nav_domain_id=nav_id, server_domain_id=server,
                  execution_actions=list(dict.fromkeys(actions)))
    config.update(_load_bw_bt_points(points_file, names, logger))
    return config
