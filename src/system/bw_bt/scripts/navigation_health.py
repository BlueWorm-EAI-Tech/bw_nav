"""定位只依赖真实地图和传感器。运动还必须通过原有底盘防护。"""
import math
import re
import time


def aligned(grid, geometry):
    info = grid.info
    return (grid.header.frame_id == 'map'
            and (info.width, info.height) == (geometry['width'], geometry['height'])
            and abs(info.resolution - geometry['resolution']) <= 1e-6
            and abs(info.origin.orientation.w) >= .999999
            and math.dist([info.origin.position.x, info.origin.position.y], geometry['origin'][:2]) <= 1e-4)


def zones_applied(mask, costs):
    # 规划层只保留未知格，其余禁行区必须为致命障碍。按连续区段检查，避免逐格 Python 回调。
    if len(costs) != len(mask):
        return False
    for run in re.finditer(b'\\x64+', mask):
        start, end = run.span()
        if costs.count(100, start, end) + costs.count(255, start, end) != end - start:
            return False
    return True


def localization_issue(host, manifest, now):
    if not manifest:
        return '尚未启用地图'
    key = manifest['snapshot_id']
    if not ((host.loaded == key and now - host.loaded_time < 1.)
            or (host.guard == key and now - host.guard_time <= .4)):
        return '等待导航服务加载指定快照'
    if not host.grid or host.digest != manifest['occupancy_digest']:
        return '等待导航地图栅格校验'
    if not host.mask or host.mask_digest != manifest['mask_digest']:
        return '等待禁行区校验'
    g = manifest['geometry']
    if not aligned(host.grid, g) or not aligned(host.mask, g):
        return '导航地图或禁行区坐标不匹配'
    if not host.pose or now - host.align > 1:
        return '等待激光雷达定位收敛和坐标变换'
    if now - host.odom > .5:
        return '等待实时里程计'
    return ''


def activation_issue(host, manifest, now):
    issue = localization_issue(host, manifest, now)
    if issue:
        return issue
    if not host.costmap or now - host.cost_time > 2 or not aligned(host.costmap, manifest['geometry']):
        return '等待全局规划地图和禁行区生效'
    if not host.planner.server_is_ready() or not host.action.server_is_ready():
        return '等待路径规划和导航服务'
    return ''


def patrol_ready(host, manifest):
    now = time.monotonic()
    return bool(manifest and host.guard == manifest['snapshot_id'] and now - host.guard_time <= .4
                and not activation_issue(host, manifest, now))
