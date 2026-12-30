#!/usr/bin/env bash
# 单终端完成 MID-360 扫描、全局 PGO、三维重建和 Nav2 双栅格生成。
set -eo pipefail

fail() {
    echo "建图失败：$*" >&2
    exit 1
}

# 从同一套栅格生成对比图。Agg 不依赖桌面，SSH 和 --no-rviz 下也能使用。
generate_preview() {
    python3 - "$1" <<'PY'
from pathlib import Path
import sys
import tempfile

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from PIL import Image
import yaml

directory = Path(sys.argv[1])
panels = [
    ("mid360_pgo_csf", "Nav2 Navigation Map (CSF)"),
    ("mid360_pgo_bbs", "Relocalization Map (BBS)"),
]
fig, axes = plt.subplots(1, 2, figsize=(16, 7))
for ax, (name, title) in zip(axes, panels):
    metadata = yaml.safe_load((directory / f"{name}.yaml").read_text(encoding="utf-8"))
    resolution = float(metadata["resolution"])
    with Image.open(directory / f"{name}.pgm") as image:
        width, height = image.size
        ax.imshow(image, cmap="gray", vmin=0, vmax=255, interpolation="nearest")
    ax.set_title(f"{title}\n{width} x {height} | {resolution:g} m/cell")
    ax.axis("off")

fig.tight_layout()
# 单独刷新预览时，写完再替换，避免导出过程中读到不完整的 PNG。
with tempfile.NamedTemporaryFile(dir=directory, delete=False) as stream:
    temporary = Path(stream.name)
try:
    fig.savefig(temporary, format="png", dpi=160, bbox_inches="tight")
    temporary.replace(directory / "map_preview.png")
finally:
    temporary.unlink(missing_ok=True)
PY
}

rviz=true
web=false
z_max=15.0
preview_only=false
while (( $# )); do
    case "$1" in
        --no-rviz) rviz=false ;;
        --web) web=true; rviz=false ;;
        --preview-only) preview_only=true ;;
        --z-max)
            [[ ${2:-} =~ ^[0-9]+([.][0-9]+)?$ && $2 =~ [1-9] ]] ||
                fail "--z-max 需要正数，单位为米"
            z_max=$2
            shift
            ;;
        -h|--help)
            echo "用法：bash mapping.sh [--no-rviz] [--z-max 米]"
            echo "      bash mapping.sh --preview-only  从现有地图重新生成 PNG，不启动雷达"
            echo "      --web  供本机建图服务调用，必须显式确认才替换地图"
            echo "默认启动 RViz，保留高度上限 15.0 米。扫描结束并停车后按回车，Ctrl+C 取消。"
            exit 0
            ;;
        *) fail "未知参数 $1，请查看 bash mapping.sh --help" ;;
    esac
    shift
done

[[ $web == false || $preview_only == false ]] || fail "网页建图不能同时使用 --preview-only"
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
final_session=$PWD/maps/pgo_session
final_grids=$PWD/maps/nav2/pgm_v2
if [[ $preview_only == true ]]; then
    [[ -d $final_grids ]] || fail "未找到已有栅格目录 $final_grids"
else
    [[ -r install/setup.bash ]] || fail "未找到 install/setup.bash，请先在工作空间运行 ./install.sh"
    # colcon 的环境脚本可能引用未设置的变量。
    source install/setup.bash
    command -v ros2 >/dev/null || fail "未找到 ros2，请检查 ROS 2 Humble 环境"
    # 启动、节点检查、PGO 服务调用及重建必须在同一台机器的回环接口上进行。
    export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
    local_ros=(python3 -m bw_utils.dds_scope ros2)
    mkdir -p maps/runs maps/nav2 "$HOME/.ros/bw_nav"
    # 与独立导航域共享互斥锁，直到地图切换或回滚完成。仅刷新预览无需加锁。
    exec 8>>"$HOME/.ros/bw_nav/navigation.lock"
    flock -n 8 || fail "同一用户已有导航或建图任务在运行"
    export BW_MAPPING_LOCK_FD=8
fi
set -u
exec 9>maps/.mapping.lock
flock -n 9 || fail "当前工作空间已有建图脚本在运行"

# 只在宿主服务模式检查同域冲突，不自动停止导航或接管底盘。
check_idle() {
    local stage=$1 domain=${ROS_DOMAIN_ID:-0} nodes node sn conflicts=''
    nodes=$(timeout 12 "${local_ros[@]}" node list --no-daemon --spin-time 2) ||
        fail "${stage}无法确认 ROS 节点状态（ROS_DOMAIN_ID=$domain）"
    if ! sn=$(python3 -c 'from bw_utils import get_robot_sn; print(get_robot_sn())') ||
        [[ ! $sn =~ ^BW_[A-Z0-9]{8}$ ]]; then
        sn=''
        echo "警告：无法确认本机 SN，按同域全部节点检查冲突。" >&2
    fi
    while IFS= read -r node; do
        [[ $node =~ /(laser_mapping|global_localization_node|map_server|controller_server|bt_navigator|laserPGO|pgo_node)$ ]] || continue
        # 只跳过顶层命名空间明确属于其他机器人的节点。无前缀和未知前缀仍需保护。
        if [[ -n $sn && $node =~ ^/BW_[A-Z0-9]{8}/ && $node != "/$sn/"* ]]; then
            continue
        fi
        conflicts+="${conflicts:+, }$node"
    done <<<"$nodes"
    if [[ -n $conflicts ]]; then
        local context="ROS_DOMAIN_ID=$domain，本机 SN=${sn:-未知}"
        # 宿主服务只回传一行、最多 300 个字符，长列表完整保留在服务日志。
        if (( ${#conflicts} > 200 )); then
            printf '%s冲突节点（%s）：%s\n' "$stage" "$context" "$conflicts" >&2
            local summary=${conflicts:0:200}
            conflicts="${summary%, *}…（完整列表见建图服务日志）"
        fi
        fail "${stage}检测到导航或建图节点（$context）：$conflicts。请先停止导航和其他建图任务"
    fi
}
if [[ $web == true ]]; then
    check_idle "扫描前"
fi

if [[ $preview_only == true ]]; then
    generate_preview "$final_grids" || fail "生成 PNG 失败，请检查栅格文件和 Python 依赖"
    echo "PNG 预览图      $final_grids/map_preview.png"
    exit 0
fi

# PGO 启动会清空 Scans，只有整套地图生成成功后才替换导航使用的目录。
run=$(mktemp -d "$PWD/maps/runs/$(date +%Y%m%d-%H%M%S)-XXXXXX")
session=$run/pgo_session
grids=$run/pgm_v2
poses=$session/optimized_poses_batch.txt
cloud=$session/map_consistent.pcd
mapper_pid=

stop_mapper() {
    [[ -n $mapper_pid ]] || return 0
    # 模拟终端 Ctrl+C，只通知本次 launch 的进程组，等待节点关闭文件。
    local pid=$mapper_pid signal tick
    for signal in INT TERM KILL; do
        kill -s "$signal" -- "-$pid" 2>/dev/null || break
        for ((tick=0; tick<20; tick++)); do
            kill -0 -- "-$pid" 2>/dev/null || break 2
            sleep 1
        done
    done
    wait "$pid" 2>/dev/null || true
    mapper_pid=
    if kill -0 -- "-$pid" 2>/dev/null; then
        fail "进程组 $pid 未完全停止"
    fi
}

cleanup() {
    local status=$?
    trap '' INT TERM HUP
    stop_mapper
    if (( status != 0 )); then
        echo "本次数据和日志保留在 $run" >&2
    fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
trap 'exit 129' HUP

check_mapper() {
    kill -0 "$mapper_pid" 2>/dev/null || fail "建图进程提前退出，请检查 $run/mapping.log"
}

wait_for_enter() {
    while true; do
        check_mapper
        if IFS= read -r -t 2; then
            check_mapper
            return
        else
            (( $? > 128 )) || fail "终端输入已关闭"
        fi
    done
}

echo "[1/4] 保持机器人静止，等待第一帧。ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
echo "建图日志：$run/mapping.log"
# 仅启动后台任务时启用作业控制，使它有独立的进程组并接收 SIGINT。
set -m
"${local_ros[@]}" launch bw_fastlio_nav2 mid360_pgo_mapping.launch.py \
    save_directory:="$session" rviz:="$rviz" </dev/null >"$run/mapping.log" 2>&1 9>&- &
mapper_pid=$!
set +m
deadline=$((SECONDS + 90))
until [[ -s $session/Scans/000000.pcd ]]; do
    check_mapper
    (( SECONDS < deadline )) || fail "90 秒未收到关键帧，请检查雷达、网络和建图日志"
    sleep 1
done

echo "已开始记录。请遥控机器人缓慢扫描，覆盖目标区域，尽量走闭环。"
if [[ $web == true ]]; then
    echo "BW_MAP scanning"
fi
echo "扫描完成并停车后按回车，Ctrl+C 取消。"
while true; do
    wait_for_enter
    scans=("$session"/Scans/*.pcd)
    (( ${#scans[@]} >= 2 )) && break
    [[ $web == false ]] || fail "不足两个关键帧，请重新建图并扩大扫描范围"
    echo "重建至少需要两个关键帧，请继续扫描，停车后再按回车。"
done

echo "[2/4] 正在执行全局 PGO，请保持静止。"
while true; do
    # Humble 的 CLI 即使收到 success=False 也可能返回退出码 0。
    if ! timeout --foreground 600 "${local_ros[@]}" service call /pgo_batch_optimize std_srvs/srv/Trigger '{}' \
        2>&1 | tee "$run/pgo.log"; then
        echo "PGO 服务调用失败或超时。" >&2
    elif ! grep -Eq '(^[[:space:]]*success:[[:space:]]*(true|True)[[:space:]]*$|Trigger_Response\(success=True,)' "$run/pgo.log"; then
        echo "PGO 未返回成功，请检查 $run/pgo.log" >&2
    elif [[ ! -s $poses || ! -s $session/map_batch.pcd ]]; then
        echo "本次 PGO 缺少位姿或点云，请检查磁盘空间和 ROS_DOMAIN_ID。" >&2
    else
        break
    fi
    # 位姿图仍在 PGO 节点内存中，允许重试而无需重新扫描。
    echo "请保持停车，按回车重试 PGO，或按 Ctrl+C 取消。"
    [[ $web == false ]] || fail "PGO 优化失败，请检查雷达和扫描范围"
    wait_for_enter
done
stop_mapper

echo "[3/4] 正在重建三维地图，高度上限 $z_max 米。"
"${local_ros[@]}" run bw_fastlio_nav2 rebuild_pgo_consistent_map \
    --scans-directory "$session/Scans" --poses "$poses" --output "$cloud" \
    --voxel-size 0.05 --min-observations 2 --max-range 60 \
    --z-min -0.60 --z-max "$z_max"
[[ -s $cloud ]] || fail "未生成 $cloud"

echo "[4/4] 正在生成 Nav2 导航栅格和 BBS 重定位栅格。"
"${local_ros[@]}" launch bw_fastlio_nav2 generate_nav2_maps.launch.py \
    pcd_map:="$cloud" poses:="$poses" output_dir:="$grids"
for file in "$grids"/mid360_pgo_{csf,bbs}.{pgm,yaml}; do
    [[ -s $file ]] || fail "栅格文件缺失或为空：$file"
done
echo "正在生成 PNG 对比预览图。"
if ! generate_preview "$grids"; then
    [[ $web == false ]] || fail "无法生成预览，请检查 Python 依赖"
    echo "警告：PNG 生成失败，继续保存地图。可用 bash mapping.sh --preview-only 重试。" >&2
fi

if [[ $web == true ]]; then
    [[ -s $grids/map_preview.png ]] || fail "缺少预览图"
    echo "BW_MAP preview $grids/map_preview.png"
    IFS= read -r -t 900 answer && [[ $answer == confirm ]] || fail "未确认地图，保留原图"
    check_idle "保存前"
fi

# 同一文件系统内移动目录。切换期间避免 Ctrl+C 留下新旧混用的地图。
trap '' INT TERM HUP
mkdir "$run/previous"
publish_maps() {
    local path
    for path in "$final_session" "$final_grids"; do
        if [[ -e $path || -L $path ]]; then
            mv -T "$path" "$run/previous/${path##*/}" || return 1
        fi
    done
    mv -T "$session" "$final_session" || return 1
    mv -T "$grids" "$final_grids"
}
if ! publish_maps; then
    if [[ ! -e $session ]]; then
        mv -T "$final_session" "$session"
    fi
    for path in "$final_session" "$final_grids"; do
        backup=$run/previous/${path##*/}
        if [[ -e $backup || -L $backup ]]; then
            mv -T "$backup" "$path"
        fi
    done
    fail "切换地图失败，请检查 $run/previous"
fi
echo
echo "建图完成"
if [[ -s $final_grids/map_preview.png ]]; then
    echo "  PNG 预览图      $final_grids/map_preview.png"
fi
echo "  三维定位点云    $final_session/map_consistent.pcd"
echo "  Nav2 导航地图   $final_grids/mid360_pgo_csf.yaml"
echo "                  $final_grids/mid360_pgo_csf.pgm"
echo "  BBS 重定位地图  $final_grids/mid360_pgo_bbs.yaml"
echo "                  $final_grids/mid360_pgo_bbs.pgm"
echo
echo "  扫描关键帧      $final_session/Scans/"
echo "  PGO 优化位姿    $final_session/optimized_poses_batch.txt"
echo "  PGO 优化点云    $final_session/map_batch.pcd"
echo "  建图日志        $run/mapping.log"
echo "  PGO 日志        $run/pgo.log"
if [[ -e $run/previous/pgo_session || -e $run/previous/pgm_v2 ]]; then
    echo "  旧地图备份      $run/previous/"
fi
echo "启动导航前请核对新地图中的点位和禁行区。"
