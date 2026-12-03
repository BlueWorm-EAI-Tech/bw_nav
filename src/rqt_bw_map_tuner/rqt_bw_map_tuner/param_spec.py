"""Parameter metadata for the map tuner panel.

The authoritative list lives in
``bw_fastlio_nav2/src/map_tuner_node.cpp`` (ROS parameters) and
``bw_fastlio_nav2/src/pcd_to_nav2_map.cpp`` (CLI flags).  This module mirrors
both so the panel can build its widgets, generate the equivalent
``pcd_to_nav2_map`` command line and keep the tests honest.
"""

from __future__ import annotations

import shlex
from pathlib import Path

DOUBLE = "double"
INT = "int"
BOOL = "bool"
STRING = "string"

GROUP_IO = "输入与输出"
GROUP_CSF = "地面分割（CSF）"
GROUP_OBSTACLES = "障碍提取"
GROUP_GRID = "栅格投影"
GROUP_FREE = "自由空间与缺口封口"

GROUP_ORDER = (GROUP_IO, GROUP_CSF, GROUP_OBSTACLES, GROUP_GRID, GROUP_FREE)

GROUP_HINTS = {
    GROUP_IO: "点云输入、保存前缀和渲染触发方式。",
    GROUP_CSF: "体素降采样后由 CSF 布料模拟分离地面；参数含义见各提示。",
    GROUP_OBSTACLES: "把离地点与局部地面高度比较，提取真实障碍。",
    GROUP_GRID: "投影到二维栅格、膨胀与 PGM/YAML 输出。",
    GROUP_FREE: "用轨迹做射线投射决定自由空间，再把墙面断口桥接、"
                "把自由区边界封成占据；这一组决定「缺口」补不补。",
}


def _double(name, label, group, default, minimum, maximum, step,
            decimals=3, unit="m", cli=None, tooltip=""):
    return {
        "name": name, "label": label, "type": DOUBLE, "group": group,
        "default": default, "min": minimum, "max": maximum, "step": step,
        "decimals": decimals, "unit": unit, "cli": cli, "tooltip": tooltip,
    }


def _int(name, label, group, default, minimum, maximum, cli=None,
         tooltip=""):
    return {
        "name": name, "label": label, "type": INT, "group": group,
        "default": default, "min": minimum, "max": maximum, "step": 1,
        "decimals": 0, "unit": "", "cli": cli, "tooltip": tooltip,
    }


def _bool(name, label, group, default, cli=None, tooltip=""):
    return {
        "name": name, "label": label, "type": BOOL, "group": group,
        "default": default, "unit": "", "cli": cli, "tooltip": tooltip,
    }


def _string(name, label, group, default, cli=None, tooltip="", choices=None):
    return {
        "name": name, "label": label, "type": STRING, "group": group,
        "default": default, "unit": "", "cli": cli, "tooltip": tooltip,
        "choices": tuple(choices) if choices else None,
    }


PARAMETERS = [
    _string("input_path", "输入 PCD", GROUP_IO, "", cli="--input",
            tooltip="三维一致性点云（PCD）。修改后节点会自动重新载入并渲染。"),
    _string("output_prefix", "输出前缀", GROUP_IO, "",
            cli="--output-prefix",
            tooltip="保存 PGM/YAML 的前缀（不含扩展名）。留空则保存时询问。"),
    _string("frame_id", "坐标系", GROUP_IO, "map",
            tooltip="发布 OccupancyGrid 时使用的 frame_id。"),
    _bool("auto_render", "参数变化自动渲染", GROUP_IO, True,
          tooltip="关闭后调参只应用参数，需要点击「渲染」或按 R 才重算。"),

    _double("voxel_leaf_size", "体素降采样", GROUP_CSF, 0.08, 0.01, 1.0,
            0.01, cli="--voxel-size",
            tooltip="越小保留细节越多、渲染越慢。"),
    _double("cloth_resolution", "布料分辨率", GROUP_CSF, 0.20, 0.02, 2.0,
            0.01, cli="--cloth-resolution",
            tooltip="CSF 布料网格间距，影响地面起伏跟踪能力。"),
    _int("rigidness", "布料刚性", GROUP_CSF, 3, 1, 3, cli="--rigidness",
         tooltip="1 最柔软（起伏地形），3 最刚性（平整地面）。"),
    _int("iterations", "迭代次数", GROUP_CSF, 500, 10, 5000,
         cli="--iterations",
         tooltip="CSF 模拟迭代次数；越大越稳定也越慢。"),
    _double("classification_threshold", "地面分类阈值", GROUP_CSF, 0.12, 0.0,
            2.0, 0.01, cli="--classification-threshold",
            tooltip="点到布料距离小于该值判定为地面。"),
    _double("time_step", "时间步长", GROUP_CSF, 0.65, 0.01, 2.0, 0.01,
            cli="--time-step",
            tooltip="CSF 粒子下落步长；过大会穿透地面。"),
    _bool("slope_smoothing", "坡度平滑", GROUP_CSF, False,
          cli="--slope-smoothing",
          tooltip="对布料做坡度平滑，适合斜坡场地。"),

    _double("obstacle_min_height", "障碍最小高度", GROUP_OBSTACLES, 0.25, 0.0,
            3.0, 0.01, cli="--min-height",
            tooltip="低于该高度的离地点视为噪声或地面起伏。"),
    _double("obstacle_max_height", "障碍最大高度", GROUP_OBSTACLES, 1.80, 0.0,
            10.0, 0.01, cli="--max-height",
            tooltip="高于该高度的离地点忽略（例如天花板、树枝）。"),
    _double("ground_reference_radius", "地面参考半径", GROUP_OBSTACLES, 0.75,
            0.05, 5.0, 0.05, cli="--ground-reference-radius",
            tooltip="为每个离地点搜索地面点、估算局部地面的半径。"),
    _int("ground_reference_neighbors", "地面参考近邻数", GROUP_OBSTACLES, 5, 1,
         50, cli="--ground-reference-neighbors",
         tooltip="取邻域内地面点高度的中位数作为参考高度。"),
    _double("outlier_radius", "离群点半径", GROUP_OBSTACLES, 0.20, 0.0, 2.0,
            0.01, cli="--outlier-radius",
            tooltip="障碍点半径滤波的搜索半径；0 表示关闭滤波。"),
    _int("outlier_min_neighbors", "离群点最少邻居", GROUP_OBSTACLES, 2, 0, 50,
         cli="--outlier-min-neighbors",
         tooltip="半径内邻居少于此数的障碍点被剔除。"),

    _double("resolution", "栅格分辨率", GROUP_GRID, 0.05, 0.01, 0.5, 0.005,
            cli="--resolution",
            tooltip="每个栅格边长（米）。导航常用 0.05。"),
    _double("padding", "边界留白", GROUP_GRID, 1.0, 0.0, 20.0, 0.5, decimals=2,
            cli="--padding", tooltip="地图四周额外保留的空白范围。"),
    _double("occupied_radius", "占据膨胀半径", GROUP_GRID, 0.08, 0.0, 1.0,
            0.01, cli="--occupied-radius",
            tooltip="障碍栅格的膨胀半径，用于给代价地图留安全距离。"),
    _double("free_radius", "自由膨胀半径", GROUP_GRID, 0.25, 0.0, 2.0, 0.01,
            cli="--free-radius",
            tooltip="euclid 模式：整体圆盘膨胀半径（旧语义，会绕过墙）。"
                    "geodesic/raycast 模式：沿无遮挡路径的外扩量，用来补掉"
                    "射线之间的缝隙；raycast 取 0.4 时轨迹余量中位 0.70 m。"),
    _int("min_obstacle_neighbors", "占据最少邻居", GROUP_GRID, 2, 1, 9,
         cli="--min-obstacle-neighbors",
         tooltip="3×3 邻域内障碍点计数达到该值才标记占据。"),
    _double("obstacle_cluster_radius", "障碍聚团半径", GROUP_GRID, 0.0, 0.0,
            0.5, 0.01, cli="--obstacle-cluster-radius",
            tooltip="对占据层做圆盘闭运算，把同一物体的多个回波（椅腿、桌角）"
                    "并成一个实心团；只能填比 2×半径更窄的缝，不会画出长线。"
                    "0 关闭。生产导航图用 0.10。"),
    _int("min_obstacle_component_cells", "连通域最小格数", GROUP_GRID, 1, 1,
         10000, cli="--min-obstacle-component-cells",
         tooltip="占据区 8 连通块小于该格数即删除；点级过滤会把稀疏墙打碎，"
                 "改在连通域层面去噪可保住整条墙。在聚团之后执行，生产导航"
                 "图用 20，BBS 重定位图用 1。"),
    _double("occupied_thresh", "YAML 占据阈值", GROUP_GRID, 0.65, 0.0, 1.0,
            0.05, decimals=2, unit="",
            tooltip="只写入 YAML（供 Nav2 使用），不改变 PGM 像素。"),
    _double("free_thresh", "YAML 自由阈值", GROUP_GRID, 0.196, 0.0, 1.0, 0.001,
            decimals=3, unit="",
            tooltip="只写入 YAML，必须小于占据阈值。与 CLI 一样用 0.196，"
                    "保证未知像素 127 映射到 0.502 后落在两个阈值之间。"),

    _string("free_mode", "自由空间模型", GROUP_FREE, "geodesic",
            cli="--free-mode", choices=("euclid", "geodesic", "raycast"),
            tooltip="euclid 是旧的圆盘膨胀（会绕过墙）；geodesic 受墙阻挡；"
                    "raycast 从轨迹位姿投射射线、遇占据即停，只有它能从稀疏"
                    "地面恢复房间形状。生产图用 raycast。"),
    _double("free_max_range", "射线最远距离", GROUP_FREE, 40.0, 1.0, 100.0, 1.0,
            cli="--free-max-range",
            tooltip="从位姿出发的射线最长走多远，超过就停在已知边界。"),
    _double("free_max_offset", "free 离轨迹最远距离", GROUP_FREE, 0.0, 0.0, 20.0, 0.5,
            cli="--free-max-offset",
            tooltip="0 关闭。按 free 内的测地距离封顶：只保留从轨迹出发沿可通行"
                    "空间 4 m 内的格子。射线会穿过地图上没墙的洞继续刷 free，"
                    "这个上限把拐角内侧那种大扇面切掉。生产图用 4。"),
    _string("free_islands", "保留被墙围住的房间", GROUP_FREE, "off",
            cli="--free-islands", choices=("off", "enclosed"),
            tooltip="enclosed：cap 之外、主要被真实墙围住的块保留为 free 孤岛，"
                    "并把它与可达区之间那道洪水编出来的门堵上。房间在、但不连通。"),
    _double("free_island_wall_ratio", "孤岛墙占比下限", GROUP_FREE, 0.5, 0.0, 1.0, 0.05,
            cli="--free-island-wall-ratio",
            tooltip="候选孤岛的边界里接触真实墙的比例下限。只卡比例会把大空区"
                    "也当成房间，必须配合下面的面积上限。"),
    _double("free_island_max_area", "孤岛最大面积", GROUP_FREE, 25.0, 0.0, 200.0, 1.0,
            cli="--free-island-max-area",
            tooltip="m²。超过这个面积的块即使墙占比达标也不保留（那是空区不是房间）。"),
    _string("poses_file", "轨迹位姿文件", GROUP_FREE, "", cli="--poses",
            tooltip="raycast 的种子。每行 12 个数（3×4 行主序），取第 4、8 个"
                    "作为 x、y。留空时自动在 PCD 同目录查找 "
                    "optimized_poses_batch.txt / optimized_poses.txt / "
                    "odom_poses.txt / poses.txt / trajectory.txt。"),
    _double("wall_bridge_length", "补墙长度", GROUP_FREE, 0.0, 0.0, 2.0, 0.05,
            cli="--wall-bridge-length",
            tooltip="沿水平/垂直/两条对角方向做一维闭运算，把断开的墙线连上。"
                    "只在墙有真实缺口时有用（老录制用 0.3 m）；点云密集时它会把"
                    "杂物点两两串成细长假墙、把障碍涂成实心团，生产图现用 0。"),
    _int("wall_bridge_directions", "补墙方向数", GROUP_FREE, 4, 4, 8,
         cli="--wall-bridge-directions",
         tooltip="4 只走水平/垂直/45°；8 会加 2:1 斜率方向，实测会把零散点连成"
                 "蜘蛛网，不建议。"),
    _int("wall_bridge_min_component_cells", "补墙块最小格数", GROUP_FREE, 0, 0,
         5000, cli="--wall-bridge-min-component-cells",
         tooltip="只删除「是补出来的、且所在连通块仍小于该值」的格子，原始点云格"
                 "永远保留。实测这个判据抓不到蜘蛛网，默认 0 关闭。"),
    _int("min_free_component_cells", "自由区最小格数", GROUP_FREE, 0, 0, 5000,
         cli="--min-free-component-cells",
         tooltip="删掉小于该格数的自由连通块，用来清掉远处的孤立小团。"
                 "0.05 m 栅格下 100 格 = 0.25 m²。"),
    _string("seal_mode", "边界封口", GROUP_FREE, "off",
            cli="--seal-mode", choices=("off", "free"),
            tooltip="free 会把与自由区相邻的未知格改成占据，使自由区边界全部"
                    "是实体墙，任何把未知当可通行的消费者都不会漏出去。"),
    _int("unknown_value", "未知像素值", GROUP_FREE, 127, 1, 254,
         cli="--unknown-value",
         tooltip="PGM 里未知格写什么。127 对应概率 0.502，稳落在两个阈值之间；"
                 "旧值 205 对应 0.196078，靠 free_thresh 必须小于 0.196 才没被"
                 "当成 free。"),
]

PARAMETER_NAMES = tuple(spec["name"] for spec in PARAMETERS)
SPEC_BY_NAME = {spec["name"]: spec for spec in PARAMETERS}

# Files the PGO pipeline leaves next to map_consistent.pcd.  The first match
# wins; the list is also mirrored by map_tuner_node.cpp.
POSE_FILE_CANDIDATES = (
    "optimized_poses_batch.txt",
    "optimized_poses.txt",
    "odom_poses.txt",
    "poses.txt",
    "trajectory.txt",
)


def guess_poses_file(input_path):
    """Return the pose file next to *input_path*, or ``""`` if none exists."""
    text = str(input_path or "").strip()
    if not text:
        return ""
    directory = Path(text).expanduser().parent
    for name in POSE_FILE_CANDIDATES:
        candidate = directory / name
        if candidate.is_file():
            return str(candidate)
    return ""

# Wall-focused mapping recipe from the current PGO workflow.  Only the values
# that differ from the CLI defaults are listed; resolution 0.05, cloth 0.20,
# obstacle_min_height 0.25 and free_radius 0.25 stay at their defaults.
WALL_PRESET = {
    "voxel_leaf_size": 0.02,
    "obstacle_max_height": 2.20,
    "outlier_min_neighbors": 0,
    "min_obstacle_neighbors": 1,
    "occupied_radius": 0.0,
    "padding": 0.0,
    "min_obstacle_component_cells": 15,
}

# Production navigation map: COMMON + NAV_ONLY from
# bw_fastlio_nav2/launch/generate_nav2_maps.launch.py.  Only values that differ
# from the CLI defaults are listed.  This is the recipe that produces
# mid360_pgo_csf.pgm: obstacle clustering + >=20-cell speck removal, ray-cast
# free space from the trajectory, wall-enclosed islands and boundary sealing.
NAV_PRESET = {
    "classification_threshold": 0.18,
    "outlier_min_neighbors": 6,
    "occupied_radius": 0.0,
    "obstacle_cluster_radius": 0.10,
    "min_obstacle_component_cells": 20,
    "free_radius": 0.4,
    "free_mode": "raycast",
    "free_max_offset": 4.0,
    "free_islands": "enclosed",
    "free_island_wall_ratio": 0.4,
    "min_free_component_cells": 100,
    "seal_mode": "free",
}

# BBS relocalisation map: COMMON + BBS_ONLY from the same launch file.  Same
# ground segmentation as the nav map, but the raw obstacle layer is kept
# (no clustering, no speck removal) and the free layer is a cheap euclid disk
# because the BBS distance field only consumes occupied cells.
BBS_PRESET = {
    "classification_threshold": 0.18,
    "outlier_min_neighbors": 6,
    "occupied_radius": 0.0,
    "free_radius": 0.08,
    "free_mode": "euclid",
}


def preset_values(preset):
    """Return a full parameter mapping with *preset* applied on top of defaults."""
    values = {spec["name"]: spec["default"] for spec in PARAMETERS}
    values.update(preset)
    return values


def wall_preset_values():
    """Return a full parameter mapping with the wall preset applied."""
    return preset_values(WALL_PRESET)


def nav_preset_values():
    """Return the production navigation-map recipe."""
    return preset_values(NAV_PRESET)


def bbs_preset_values():
    """Return the BBS relocalisation-map recipe."""
    return preset_values(BBS_PRESET)


def specs_by_group(group):
    return [spec for spec in PARAMETERS if spec["group"] == group]


def tooltip_for(spec):
    lines = [spec.get("tooltip", "")]
    if spec["type"] in (DOUBLE, INT):
        lines.append(
            "范围 [{:g}, {:g}]，步长 {:g}{}".format(
                spec["min"], spec["max"], spec["step"],
                " m" if spec["unit"] == "m" else ""))
    lines.append("默认 {}".format(format_value(spec["name"], spec["default"])))
    return "\n".join(line for line in lines if line)


def format_value(name, value):
    spec = SPEC_BY_NAME[name]
    if spec["type"] == BOOL:
        return "true" if value else "false"
    if spec["type"] == INT:
        return str(int(value))
    if spec["type"] == DOUBLE:
        return "{:.{}f}".format(float(value), spec.get("decimals", 3))
    return str(value)


def cli_value(name, value):
    """Format a value the way pcd_to_nav2_map expects it."""
    spec = SPEC_BY_NAME[name]
    if spec["type"] == BOOL:
        return "true" if value else "false"
    if spec["type"] == INT:
        return str(int(value))
    if spec["type"] == DOUBLE:
        text = "{:g}".format(float(value))
        return text if text != "-0" else "0"
    return str(value)


def build_cli_command(values):
    """Return the equivalent pcd_to_nav2_map invocation for *values*."""
    parts = ["ros2", "run", "bw_fastlio_nav2", "pcd_to_nav2_map"]
    for spec in PARAMETERS:
        cli = spec.get("cli")
        if not cli:
            continue
        if spec["name"] == "poses_file" and not str(
                values.get("poses_file", "")).strip():
            # Empty --poses would make the CLI try to open "".
            continue
        parts.append(cli)
        parts.append(cli_value(
            spec["name"], values.get(spec["name"], spec["default"])))
    return " ".join(shlex.quote(part) for part in parts)
