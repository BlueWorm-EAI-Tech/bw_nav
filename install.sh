#!/usr/bin/env bash
# =============================================================================
#  install.sh — nav_1 一键部署（雷达相关模块位于 installer/）
#
#  流程：
#    1. 检查依赖            列出缺失的 apt / Python / 第三方库
#    2. 安装缺失依赖        先确认，再安装
#    3. 获取雷达和主机 IP   并行发现雷达；询问是否经 SDK 修改雷达 IP；
#                           主机地址可自动分配或手动输入；Wi-Fi 冲突时可迁移
#    4. 写入雷达配置        先确认，再改 Livox 配置（.bak 备份）；按型号选择驱动 launch
#    5. 获取底盘串口        自动发现 /dev/ttyACM*、/dev/ttyUSB*
#    6. 编写串口 udev 规则  先确认，再写规则并立即生效
#    7. 编译工作空间        colcon build（递归发现生产包）
#    8. 配置 DDS（可选）    选择 fastdds / cyclonedds 并持久化
#    9. 输出结果            汇总，并应用 DDS（source 模式）或打印切换命令
#
#  用法见 ./install.sh --help
# =============================================================================

# 本脚本使用 bash 语法：从 zsh / sh 直接调用（如 `zsh install.sh`）时，
# 自动改用 bash 重新执行；从非 Bash shell 中 source 时只提示，不替换当前 shell。
if [ -z "${BASH_VERSION:-}" ]; then
  case "${ZSH_EVAL_CONTEXT:-}" in
    *:file*)
      printf '这是 bash 脚本，请直接运行：bash %s\n' "$0" >&2
      return 1 ;;
  esac
  if [ -f "$0" ]; then
    exec bash "$0" "$@"
  fi
  printf '这是 bash 脚本，请用 bash 运行：bash install.sh\n' >&2
  return 1 2>/dev/null || exit 1
fi

# source 模式只在调用者中应用 DDS；安装、日志、选项和 trap 都留在子进程。
if [[ ${BASH_SOURCE[0]} != "$0" ]]; then
  _bw_nav_install_in_current_shell() {
    local report selected="" status=0
    if ! report="$(mktemp)"; then
      unset -f _bw_nav_install_in_current_shell
      return 1
    fi
    BW_NAV_INSTALL_REPORT_DDS=1 bash -- "${BASH_SOURCE[0]}" "$@" 3>"$report" || status=$?
    IFS= read -r selected < "$report" || true
    [[ -O $report ]] && rm -f -- "$report"
    case "$selected" in
      rmw_fastrtps_cpp|rmw_cyclonedds_cpp)
        export RMW_IMPLEMENTATION="$selected"
        printf '当前终端 DDS 已切换：%s\n' "$RMW_IMPLEMENTATION"
        ;;
    esac
    unset -f _bw_nav_install_in_current_shell
    return "$status"
  }
  _bw_nav_install_in_current_shell "$@"
  return $?
fi

set -Eeuo pipefail

SCRIPT_PATH="$(readlink -f -- "${BASH_SOURCE[0]}")"
SCRIPT_DIR="$(dirname -- "$SCRIPT_PATH")"
SCRIPT_NAME="$(basename -- "$SCRIPT_PATH")"
SCRIPT_VERSION="2026-11-12.1"
WS="$SCRIPT_DIR"
MIGRATION_STATE="$WS/.lidar-network-migration.json"
# MID-360、MID-360S、MID-360L 各有独立的驱动 launch 和配置块。
# 识别型号后，更新导航和建图 launch 的驱动引用。
LIDAR_DRIVER_LAUNCH_FILES=(
  "$WS/src/system/bw_fastlio_nav2/launch/mid360_nav2_localization.launch.py"
  "$WS/src/system/bw_fastlio_nav2/launch/mid360_pgo_mapping.launch.py"
)

# ----------------------------------------------------------------------------
# 依赖清单（适配 src/ 五分类生产包及其运行依赖）
# ----------------------------------------------------------------------------
BASE_APT=(
  build-essential cmake git curl wget unzip pkg-config ca-certificates lsb-release util-linux
  iproute2 iputils-arping
  python3-pip python3-dev python3-setuptools python3-wheel python3-colcon-common-extensions
  python3-pil python3-shapely python3-tk python3-yaml
  pybind11-dev libeigen3-dev libpcl-dev libboost-all-dev libyaml-cpp-dev
  libapr1-dev libaprutil1-dev libopencv-dev python3-pyqt5
  libbullet-dev libassimp-dev libfmt-dev libtinyxml2-dev
)
ROS_APT=(
  ros-humble-domain-bridge ros-humble-rmw-cyclonedds-cpp
  ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-nav2-common
  ros-humble-nav2-map-server ros-humble-nav2-costmap-2d ros-humble-nav2-collision-monitor
  ros-humble-nav2-lifecycle-manager ros-humble-nav2-mppi-controller
  ros-humble-nav2-smac-planner ros-humble-nav2-util ros-humble-nav2-bt-navigator
  ros-humble-bondcpp ros-humble-serial-driver ros-humble-spatio-temporal-voxel-layer
  ros-humble-gtsam ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-cv-bridge
  ros-humble-tf2-eigen ros-humble-tf2-sensor-msgs ros-humble-tf2-geometry-msgs
  ros-humble-tf2-tools ros-humble-rviz2 ros-humble-robot-state-publisher
  ros-humble-joint-state-publisher ros-humble-xacro ros-humble-urdf
  ros-humble-ros2launch ros-humble-rqt-gui ros-humble-rqt-gui-py
  ros-humble-python-qt-binding ros-humble-pybind11-vendor ros-humble-rosbag2
  ros-humble-rosbag2-py ros-humble-octomap-server
  ros-humble-foxglove-bridge ros-humble-resource-retriever ros-humble-tinyxml2-vendor
  ros-humble-nav2-behavior-tree ros-humble-nav2-core ros-humble-nav2-msgs
)

PY_MODULES=(numpy scipy yaml PIL matplotlib rosbags PyQt5)
declare -A PY_PIP_NAME=(
  [numpy]="numpy==1.24.4" [scipy]="scipy" [yaml]="PyYAML" [PIL]="Pillow"
  [matplotlib]="matplotlib" [rosbags]="rosbags"
)

BUILD_PACKAGES=(
  bw_interface bw_utils bw_bringup bw_serial fast_lio fastlio_lc_pgo ndt_omp_ros2
  lidar_localization_ros2 livox_ros_driver2 bw_planning_zones bw_fastlio_nav2 bw_std_description
  bw_pro_description bw_minco_navigation esdf_rogmap robot_self_filter bw_bt
)

LIVOX_SDK_REF="c0796f04c143143899c87a773d9f6b7136453c0b"
LIVOX_STATIC_LIB="/usr/local/lib/liblivox_lidar_sdk_static.a"
LIVOX_HEADER="/usr/local/include/livox_lidar_api.h"
PIP_INDEX="https://pypi.tuna.tsinghua.edu.cn/simple"
PIP_INDEX_FALLBACK="https://pypi.org/simple"
SUBNET=""                              # 当前雷达 /24 前缀，迁移后同步更新
LIDAR_UDP_PORT="${LIDAR_UDP_PORT:-56000}"  # Livox-SDK2 雷达发现端口
LINK_NAME="bw_chassis"
UDEV_RULE="/etc/udev/rules.d/99-bw-nav-serial.rules"

# ----------------------------------------------------------------------------
# 运行参数 / 状态
# ----------------------------------------------------------------------------
ASSUME_YES=false
DRY_RUN=false
CHECK_ONLY=false
BUILD_ONLY=false
DDS_ONLY=false
JOBS="$(nproc 2>/dev/null || echo 4)"
# lidar_localization 组件每个 TU 的编译峰值约 2.9 GiB（PCL/rclcpp/Eigen 模板
# 在 -O3 下全部展开，-O 级别几乎不影响），最重的 component_subscribers.cpp
# 约 4.5 GiB。colcon 在环境无 MAKEFLAGS 时会自动给 make 追加 -j$(nproc)；
# 15 GiB 的 NUC 上 16 个重型 TU 同时展开必然耗尽内存并整机卡死。
JOBS_MEM_TU_TYPICAL_MIB=3072
JOBS_MEM_TU_WORST_MIB=4608
JOBS_MEM_RESERVE_MIB=2048
HOST_IP_ARG=""
LIDAR_IP_ARG=""
LIDAR_MODEL_ARG=""
SERIAL_ARG=""

HOST_IP=""
HOST_CIDR=""
HOST_IFACE=""
HOST_IP_MODE=""
WIRELESS_IGNORED=()
LOCAL_IPS=()          # 本机所有 IPv4，用来把“自己”从雷达候选里剔掉
LIDAR_IP=""
LIDAR_MODEL=""
LIDAR_DEV_TYPE=""
LIDAR_SN=""
LIDAR_IFACE=""
LIDAR_IP_CHANGED=false   # 用户在本轮显式改过雷达 IP：不再自动迁移网段
SERIAL_DEV=""
SERIAL_VID=""
SERIAL_PID=""
SERIAL_NO=""
SERIAL_MODEL=""
SERIAL_PORT_PATH=""

LOG_FILE=""
SUDO_READY=false
SUDO_KEEPALIVE_PID=""

MISSING_APT=()
MISSING_PIP=()
NEED_LIVOX=false
NEED_GTSAM=false
APT_INSTALLED=0
PIP_INSTALLED=0
CONFIG_CHANGED=()
UDEV_WRITTEN=false
BUILD_RESULT="未执行"
BUILD_FAILED_PKGS=""
ERRORS=()
SKIPPED=()

# ----------------------------------------------------------------------------
# 输出
# ----------------------------------------------------------------------------
if [[ -t 1 ]]; then
  C_RED=$'\033[31m'; C_GRN=$'\033[32m'; C_YEL=$'\033[33m'; C_CYA=$'\033[36m'
  C_DIM=$'\033[2m'; C_BLD=$'\033[1m'; C_RST=$'\033[0m'
else
  C_RED=""; C_GRN=""; C_YEL=""; C_CYA=""; C_DIM=""; C_BLD=""; C_RST=""
fi

ts() { date +%H:%M:%S; }
hr() { printf '%s\n' "${C_DIM}────────────────────────────────────────────────────────────${C_RST}"; }
act() { printf '%s\n' "[$(ts)] ${C_CYA}→${C_RST} $*"; }
ok() { printf '%s\n' "[$(ts)] ${C_GRN}✓${C_RST} $*"; }
warn() { printf '%s\n' "[$(ts)] ${C_YEL}!${C_RST} $*"; }
err() { printf '%s\n' "[$(ts)] ${C_RED}✗${C_RST} $*" >&2; }
skip() { printf '%s\n' "[$(ts)] ${C_DIM}↷${C_RST} $*"; }
info() { printf '%s\n' "[$(ts)] ${C_DIM}·${C_RST} $*"; }

step() {
  printf '\n'
  hr
  printf '%s\n' "[$(ts)] ${C_BLD}步骤 $1/$2  $3${C_RST}"
  hr
}

usage() {
  cat <<EOF
${SCRIPT_NAME} — nav_1 一键部署

流程：检查依赖 → 安装缺失依赖 → 获取雷达和主机 IP（发现后可选择经 SDK
      修改雷达 IP）→ 写入雷达配置（含按型号切换 MID-360 / MID-360S / MID-360L 驱动
      launch）→ 获取串口 → 编写 udev 规则 → 编译 → 配置 DDS（可选）→ 输出结果

用法：
  ./${SCRIPT_NAME} [选项]
  source ./${SCRIPT_NAME} [选项]     # 在当前 Bash 终端自动应用所选 DDS

直接运行时，若修改了 DDS，请在原终端执行脚本输出的 export 命令。

选项：
  -y, --yes             所有确认都取默认值（雷达 IP 修改、DDS 配置取“不修改”）
      --dds-only        仅配置 DDS，不扫描硬件、不重新编译
      --prepare-opt     单独使用。首次复制源码和地图到 /opt/bw_nav，保留原目录
      --build-only      使用已有依赖重新编译，不配置硬件、网络或 DDS
      --check           只检查依赖，不安装、不写配置、不编译
      --dry-run         只打印将要执行的动作，不改系统
      --host-ip <ip>    主机在雷达网段的 IP（不填则现场探测或询问）
      --lidar-ip <ip>   雷达 IP（不填则现场发现或询问，网段由它推导）
      --lidar-model <m> 雷达型号 MID360 / MID360S / MID360L（不填则自动探测；探测不到时用）
      --serial <dev>    直接指定底盘串口，如 /dev/ttyACM0
      --link-name <n>   udev 固定串口名（默认 ${LINK_NAME}）
      --jobs <n>        编译并行度上限（默认 CPU 核数：${JOBS}，按可用内存自动下调）
  -h, --help            显示本帮助

网络：各有线接口并行广播发现，不限制雷达 IPv4 网段（不跨路由器）。
      侦测到雷达 IP 后会询问是否修改：选择“是”需输入目标 IP；同网段直接
      经 SDK 改写并验证，跨网段会一并迁移有线主机地址并持久化。
      雷达网段与任一无线网卡网段相同时，询问是否把雷达和有线主机一起迁移到
      未占用的私有 /24 网段（优先 192.168.10.x）；有线连接通过 NetworkManager
      持久化，无线保持不变。
      请先停止 Livox 驱动；--dry-run 只预览，不向雷达写入命令。

示例：
  ./${SCRIPT_NAME}                                   # 正常部署，逐步确认
  ./${SCRIPT_NAME} --check                           # 只体检
  ./${SCRIPT_NAME} -y --dry-run                      # 演练
  ./${SCRIPT_NAME} --lidar-ip <雷达IP> --host-ip <本机在雷达网段的IP>
EOF
}

parse_args() {
  while (( $# > 0 )); do
    case "$1" in
      -y|--yes) ASSUME_YES=true; shift ;;
      --check) CHECK_ONLY=true; shift ;;
      --build-only) BUILD_ONLY=true; shift ;;
      --dds-only) DDS_ONLY=true; shift ;;
      --dry-run) DRY_RUN=true; shift ;;
      --host-ip) HOST_IP_ARG="${2:?--host-ip 需要 IP}"; shift 2 ;;
      --lidar-ip) LIDAR_IP_ARG="${2:?--lidar-ip 需要 IP}"; shift 2 ;;
      --lidar-model) LIDAR_MODEL_ARG="${2:?--lidar-model 需要 MID360、MID360S 或 MID360L}"; shift 2 ;;
      --serial) SERIAL_ARG="${2:?--serial 需要设备路径}"; shift 2 ;;
      --link-name) LINK_NAME="${2:?--link-name 需要名称}"; shift 2 ;;
      --jobs) JOBS="${2:?--jobs 需要数字}"; shift 2 ;;
      -h|--help) usage; exit 0 ;;
      *) err "未知参数：$1（--help 查看用法）"; exit 2 ;;
    esac
  done
  [[ $JOBS =~ ^[1-9][0-9]*$ ]] || { err "--jobs 需要正整数：$JOBS"; exit 2; }
  if $BUILD_ONLY && { $CHECK_ONLY || $DDS_ONLY; }; then
    err "--build-only 不能与 --check 或 --dds-only 同时使用"
    exit 2
  fi
  if [[ -n $LIDAR_MODEL_ARG ]]; then
    if ! LIDAR_MODEL="$(normalize_lidar_model "$LIDAR_MODEL_ARG")"; then
      err "无法识别 --lidar-model：${LIDAR_MODEL_ARG}（可选 MID360 / MID360S / MID360L）"
      exit 2
    fi
  fi
}

# 按当前可用内存给出安全的 make 并行度，--jobs 作为上限。
# 峰值模型：最重的一个 TU + 其余 (n-1) 个普通 TU 必须能同时装进可用内存。
safe_make_jobs() {
  local jobs="$JOBS" avail_mib=0 mem_jobs
  avail_mib=$(awk '/MemAvailable:/ {print int($2 / 1024)}' /proc/meminfo 2>/dev/null || echo 0)
  if (( avail_mib < JOBS_MEM_RESERVE_MIB + JOBS_MEM_TU_WORST_MIB )); then
    mem_jobs=1
  else
    mem_jobs=$(( 1 + (avail_mib - JOBS_MEM_RESERVE_MIB - JOBS_MEM_TU_WORST_MIB) / JOBS_MEM_TU_TYPICAL_MIB ))
  fi
  if (( mem_jobs < jobs )); then
    jobs=$mem_jobs
  fi
  printf '%s' "$jobs"
}

# ----------------------------------------------------------------------------
# 交互
# ----------------------------------------------------------------------------
ask() { # ask "提示" [默认值] -> stdout
  local prompt="$1" def="${2-}" ans=""
  if $ASSUME_YES || [[ ! -t 0 ]]; then
    printf '%s' "$def"
    return 0
  fi
  if [[ -w /dev/tty && -r /dev/tty ]]; then
    printf '%s' "$prompt" > /dev/tty
    IFS= read -r ans < /dev/tty || ans=""
  else
    printf '%s' "$prompt"
    IFS= read -r ans || ans=""
  fi
  [[ -n $ans ]] || ans="$def"
  printf '%s' "$ans"
}

confirm() { # confirm "问题" [Y|N]
  local prompt="$1" def="${2:-Y}" ans
  if $ASSUME_YES; then
    printf '%s\n' "[$(ts)] ${C_DIM}?${C_RST} ${prompt} ${C_DIM}[自动回答 ${def}]${C_RST}" >&2
    [[ $def == [Yy]* ]]
    return
  fi
  ans="$(ask "${prompt} [$([[ $def == [Yy]* ]] && echo 'Y/n' || echo 'y/N')] " "$def")"
  [[ -n $ans ]] || ans="$def"
  [[ $ans == [Yy]* || $ans == 是 || $ans == 好 ]]
}

# ----------------------------------------------------------------------------
# sudo
# ----------------------------------------------------------------------------
cleanup() {
  if [[ -n $SUDO_KEEPALIVE_PID ]]; then
    kill "$SUDO_KEEPALIVE_PID" 2>/dev/null || true
  fi
}

ensure_sudo() {
  $DRY_RUN && return 0
  [[ $EUID -eq 0 ]] && return 0
  $SUDO_READY && return 0
  command -v sudo >/dev/null 2>&1 || { err "需要 root 或 sudo 才能继续"; exit 1; }
  info "需要管理员权限，请输入 sudo 密码（只问这一次）"
  sudo -v || { err "sudo 认证失败"; exit 1; }
  SUDO_READY=true
  ( while kill -0 "$$" 2>/dev/null; do sudo -n true 2>/dev/null || true; sleep 50; done ) &
  SUDO_KEEPALIVE_PID=$!
}

run_root() {
  if $DRY_RUN; then act "[dry-run] sudo $*"; return 0; fi
  if [[ $EUID -eq 0 ]]; then "$@"; else ensure_sudo; sudo "$@"; fi
}

run_root_shell() { # run_root_shell "命令字符串"（用于重定向/管道）
  if $DRY_RUN; then act "[dry-run] (root) $1"; return 0; fi
  if [[ $EUID -eq 0 ]]; then bash -c "$1"; else ensure_sudo; sudo bash -c "$1"; fi
}

# ----------------------------------------------------------------------------
# 小工具
# ----------------------------------------------------------------------------
pkg_installed() { dpkg-query -W -f='${Status}' "$1" 2>/dev/null | grep -q 'install ok installed'; }

py_ok() { python3 -c "import $1" >/dev/null 2>&1; }

numpy_ok() {
  python3 - <<'PY' >/dev/null 2>&1
import sys
try:
    import numpy as np
except Exception:
    sys.exit(1)
sys.exit(0 if np.__version__.split(".")[0] == "1" else 1)
PY
}

livox_ok() { # MID-360L 需要 SDK 1.5.2 起的头文件和静态库。
  [[ -f $LIVOX_STATIC_LIB && -f $LIVOX_HEADER ]] &&
    grep -Eq 'kLivoxLidarTypeMid360l[[:space:]]*=[[:space:]]*41' "${LIVOX_HEADER%/*}/livox_lidar_def.h" 2>/dev/null &&
    nm -g --defined-only "$LIVOX_STATIC_LIB" 2>/dev/null |
      awk '$NF == "SetLivoxLidarPclFreqMod" { found=1 } END { exit !found }'
}

gtsam_ok() {
  pkg_installed ros-humble-gtsam && return 0
  local d
  for d in /opt/ros/humble /usr/local; do
    [[ -n "$(find "$d" -name GTSAMConfig.cmake -print -quit 2>/dev/null)" ]] && return 0
  done
  return 1
}

valid_ipv4() {
  local ip="$1" o x
  [[ $ip =~ ^([0-9]{1,3}\.){3}[0-9]{1,3}$ ]] || return 1
  IFS='.' read -r -a o <<<"$ip"
  for x in "${o[@]}"; do (( x >= 0 && x <= 255 )) || return 1; done
  return 0
}

on_subnet() { [[ -n ${SUBNET:-} && $1 == "${SUBNET}."* ]]; }

# ----------------------------------------------------------------------------
# 步骤 1：检查依赖
# ----------------------------------------------------------------------------
check_apt_list() {
  local p
  for p in "$@"; do
    pkg_installed "$p" || MISSING_APT+=("$p")
  done
}

check_python() {
  local m
  for m in "${PY_MODULES[@]}"; do
    case "$m" in
      numpy) numpy_ok || MISSING_PIP+=("numpy") ;;
      *) py_ok "$m" || MISSING_PIP+=("$m") ;;
    esac
  done
}

check_dependencies() {
  step 1 9 "检查依赖"

  act "检查系统与 ROS 2"
  info "系统：$( (. /etc/os-release 2>/dev/null && echo "${PRETTY_NAME:-unknown}") || uname -s)  内核：$(uname -r)  Python：$(python3 -V 2>&1)"
  if [[ -f /opt/ros/humble/setup.bash ]]; then
    ok "ROS 2 Humble：/opt/ros/humble"
  else
    err "未找到 /opt/ros/humble/setup.bash，请先安装 ROS 2 Humble"
    exit 1
  fi
  if command -v colcon >/dev/null 2>&1; then ok "colcon：$(command -v colcon)"; else warn "未找到 colcon（安装步骤会补 python3-colcon-common-extensions）"; fi
  command -v python3 >/dev/null 2>&1 || { err "缺少 python3"; exit 1; }

  act "检查 apt 依赖（基础 ${#BASE_APT[@]} 个 + ROS ${#ROS_APT[@]} 个）"
  check_apt_list "${BASE_APT[@]}" "${ROS_APT[@]}"

  act "检查 Python 依赖（${#PY_MODULES[@]} 个模块）"
  check_python

  act "检查第三方库"
  if livox_ok; then
    ok "Livox-SDK2 已安装（头文件和静态库支持 MID-360L）"
  else
    NEED_LIVOX=true
    warn "Livox-SDK2 未安装或缺少 MID-360L 支持，需要安装或升级"
  fi
  if gtsam_ok; then
    ok "GTSAM 已安装"
  else
    NEED_GTSAM=true
    warn "GTSAM 未安装，fastlio_lc_pgo 无法编译"
  fi

  printf '\n'
  if (( ${#MISSING_APT[@]} == 0 )); then ok "apt 依赖：全部已安装"
  else warn "apt 依赖：缺 ${#MISSING_APT[@]} 个 → ${MISSING_APT[*]}"; fi
  if (( ${#MISSING_PIP[@]} == 0 )); then ok "Python 依赖：全部可用"
  else warn "Python 依赖：缺 ${#MISSING_PIP[@]} 个 → ${MISSING_PIP[*]}"; fi
  if (( ${#MISSING_APT[@]} + ${#MISSING_PIP[@]} == 0 )) && ! $NEED_LIVOX && ! $NEED_GTSAM; then
    ok "依赖检查通过"
  fi
}

# ----------------------------------------------------------------------------
# 步骤 2：安装缺失依赖
# ----------------------------------------------------------------------------
apt_install() {
  local -a pkgs=("$@")
  (( ${#pkgs[@]} )) || return 0
  if $DRY_RUN; then
    act "[dry-run] sudo apt-get install -y ${pkgs[*]}"
    return 0
  fi
  ensure_sudo
  info "apt-get update"
  run_root env DEBIAN_FRONTEND=noninteractive apt-get update -qq || warn "apt-get update 失败，继续用现有索引"
  info "apt-get install -y ${pkgs[*]}（如系统正在更新，自动等待 dpkg 锁，最长 600 秒）"
  if run_root env DEBIAN_FRONTEND=noninteractive apt-get -o DPkg::Lock::Timeout=600 install -y "${pkgs[@]}"; then
    ok "apt 安装完成：${#pkgs[@]} 个包"
  else
    (( ${#pkgs[@]} > 1 )) || return 1
    err "批量安装失败，改为逐个安装定位问题包"
    local p failed=0
    for p in "${pkgs[@]}"; do
      if pkg_installed "$p"; then skip "已安装：$p"; continue; fi
      if run_root env DEBIAN_FRONTEND=noninteractive apt-get -o DPkg::Lock::Timeout=600 install -y "$p"; then
        ok "已安装：$p"
      else
        err "安装失败：$p"; failed=$((failed + 1))
      fi
    done
    (( failed == 0 )) || return 1
  fi
  local p missing=0
  for p in "${pkgs[@]}"; do pkg_installed "$p" || { err "仍未安装：$p"; missing=$((missing + 1)); }; done
  (( missing == 0 )) || return 1
  APT_INSTALLED=${#pkgs[@]}
}

pip_install() {
  local -a mods=("$@") pkgs=()
  (( ${#mods[@]} )) || return 0
  local m
  for m in "${mods[@]}"; do
    if [[ $m == PyQt5 ]]; then
      apt_install python3-pyqt5 || true
      continue
    fi
    pkgs+=("${PY_PIP_NAME[$m]:-$m}")
  done
  (( ${#pkgs[@]} )) || return 0
  if $DRY_RUN; then
    act "[dry-run] python3 -m pip install --user -i ${PIP_INDEX} ${pkgs[*]}"
    return 0
  fi
  python3 -m pip --version >/dev/null 2>&1 || { err "python3 -m pip 不可用"; return 1; }
  info "pip install --user -i ${PIP_INDEX} ${pkgs[*]}"
  if ! python3 -m pip install --user -i "$PIP_INDEX" "${pkgs[@]}"; then
    warn "清华源失败，回退官方源"
    python3 -m pip install --user -i "$PIP_INDEX_FALLBACK" "${pkgs[@]}" || return 1
  fi
  PIP_INSTALLED=${#pkgs[@]}
  ok "pip 安装完成：${#pkgs[@]} 个包"
}

install_livox_sdk() {
  $NEED_LIVOX || { skip "Livox-SDK2 已安装，跳过"; return 0; }
  act "源码安装 Livox-SDK2（提交 ${LIVOX_SDK_REF}）"
  if $DRY_RUN; then
    act "[dry-run] 下载 Livox-SDK2 ${LIVOX_SDK_REF} → cmake 构建 → sudo cmake --install"
    return 0
  fi
  local tmp
  tmp="$(mktemp -d /tmp/livox-sdk2.XXXXXX)"
  local -a urls=(
    "https://ghfast.top/https://github.com/Livox-SDK/Livox-SDK2/archive/${LIVOX_SDK_REF}.tar.gz"
    "https://gh-proxy.com/https://github.com/Livox-SDK/Livox-SDK2/archive/${LIVOX_SDK_REF}.tar.gz"
    "https://github.com/Livox-SDK/Livox-SDK2/archive/${LIVOX_SDK_REF}.tar.gz"
  )
  local url got=""
  for url in "${urls[@]}"; do
    info "尝试下载：$url"
    if curl -fL --retry 2 --connect-timeout 15 -o "$tmp/sdk.tar.gz" "$url"; then
      if tar -tzf "$tmp/sdk.tar.gz" >/dev/null 2>&1; then got="$url"; break; fi
      warn "下载内容不是有效压缩包：$url"
    fi
  done
  if [[ -z $got ]]; then
    rm -rf "$tmp"
    err "Livox-SDK2 下载失败（镜像都不通）"
    return 1
  fi
  ok "下载成功：$got"
  mkdir -p "$tmp/src"
  tar -xzf "$tmp/sdk.tar.gz" -C "$tmp/src" --strip-components=1
  cmake -S "$tmp/src" -B "$tmp/build" -DCMAKE_BUILD_TYPE=Release >/dev/null
  cmake --build "$tmp/build" -j"$JOBS" >/dev/null
  ensure_sudo
  run_root cmake --install "$tmp/build" >/dev/null
  run_root ldconfig || true
  rm -rf "$tmp"
  if livox_ok; then
    ok "Livox-SDK2 安装完成：${LIVOX_STATIC_LIB}"
    NEED_LIVOX=false
  else
    err "Livox-SDK2 安装后仍未检测到支持 MID-360L 的头文件和静态库"
    return 1
  fi
}

install_missing() {
  step 2 9 "安装缺失依赖"
  if (( ${#MISSING_APT[@]} == 0 )) && (( ${#MISSING_PIP[@]} == 0 )) && ! $NEED_LIVOX; then
    ok "没有缺失依赖，跳过"
    return 0
  fi

  printf '\n'
  info "将要安装："
  (( ${#MISSING_APT[@]} )) && printf '    apt（%d 个）：%s\n' "${#MISSING_APT[@]}" "${MISSING_APT[*]}"
  (( ${#MISSING_PIP[@]} )) && printf '    pip（%d 个）：%s\n' "${#MISSING_PIP[@]}" "${MISSING_PIP[*]}"
  $NEED_LIVOX && printf '    源码：Livox-SDK2（提交 %s）\n' "$LIVOX_SDK_REF"
  printf '\n'

  if ! confirm "是否安装以上缺失依赖？" Y; then
    warn "已跳过依赖安装（后续编译可能失败）"
    SKIPPED+=("依赖安装（用户跳过）")
    return 0
  fi

  local rc=0
  (( ${#MISSING_APT[@]} )) && { apt_install "${MISSING_APT[@]}" || rc=1; }
  (( ${#MISSING_PIP[@]} )) && { pip_install "${MISSING_PIP[@]}" || rc=1; }
  install_livox_sdk || rc=1

  if (( rc == 0 )); then
    ok "缺失依赖处理完成"
  else
    err "部分依赖安装失败（见上方日志）"
    ERRORS+=("依赖安装未全部成功")
  fi
}

# 雷达相关函数共用入口脚本中的参数、工作空间和运行状态。
source "$SCRIPT_DIR/installer/lidar_discovery.sh"
source "$SCRIPT_DIR/installer/lidar_migration.sh"
source "$SCRIPT_DIR/installer/lidar_config.sh"

# ----------------------------------------------------------------------------
# 步骤 5：获取底盘串口
# ----------------------------------------------------------------------------
collect_ttys() {
  local -a devs=()
  shopt -s nullglob
  devs=(/dev/ttyACM* /dev/ttyUSB*)
  shopt -u nullglob
  ((${#devs[@]})) && printf '%s\n' "${devs[@]}"
  return 0
}

serial_info() {
  local dev="$1" props devpath
  props="$(udevadm info --query=property --name="$dev" 2>/dev/null || true)"
  SERIAL_VID="$(sed -n 's/^ID_VENDOR_ID=//p' <<<"$props")"
  SERIAL_PID="$(sed -n 's/^ID_MODEL_ID=//p' <<<"$props")"
  SERIAL_NO="$(sed -n 's/^ID_SERIAL_SHORT=//p' <<<"$props")"
  SERIAL_MODEL="$(sed -n 's/^ID_MODEL=//p' <<<"$props")"
  devpath="$(sed -n 's/^DEVPATH=//p' <<<"$props")"
  SERIAL_PORT_PATH="$(tr '/' '\n' <<<"$devpath" | grep -E '^[0-9]+-[0-9]+(\.[0-9]+)*(:[0-9]+\.[0-9]+)?$' | tail -n1 | cut -d: -f1)"
}

show_serial() {
  info "USB ID：${SERIAL_VID:-?}:${SERIAL_PID:-?}   型号：${SERIAL_MODEL:-未知}"
  info "序列号：${SERIAL_NO:-(无)}   USB 端口：${SERIAL_PORT_PATH:-(未知)}"
}

get_serial() {
  step 5 9 "获取底盘串口"
  if [[ -n $SERIAL_ARG ]]; then
    if [[ -e $SERIAL_ARG ]]; then
      SERIAL_DEV="$(readlink -f "$SERIAL_ARG")"
      serial_info "$SERIAL_DEV"
      ok "使用指定串口：$SERIAL_ARG → $SERIAL_DEV"
      show_serial
      return 0
    fi
    warn "指定的串口不存在：$SERIAL_ARG，改为自动发现"
  fi

  local -a devs=()
  mapfile -t devs < <(collect_ttys)
  local try=1
  while (( ${#devs[@]} == 0 && try <= 3 )); do
    warn "没有发现 /dev/ttyACM* 或 /dev/ttyUSB*（底盘未插？）"
    if ! confirm "请插好底盘 USB，是否重试（第 ${try}/3 次）？" Y; then break; fi
    sleep 1
    mapfile -t devs < <(collect_ttys)
    try=$((try + 1))
  done

  if (( ${#devs[@]} == 0 )); then
    warn "跳过串口与 udev 配置（可稍后重跑本脚本）"
    SKIPPED+=("串口发现（未插底盘）")
    return 0
  fi

  local dev
  if (( ${#devs[@]} == 1 )); then
    dev="${devs[0]}"
    info "发现唯一串口：$dev"
  else
    info "发现 ${#devs[@]} 个串口："
    local i n=1
    for i in "${devs[@]}"; do printf '    %d) %s\n' "$n" "$i"; n=$((n + 1)); done
    local pick
    pick="$(ask "请选择底盘串口 [1]: " "1")"
    [[ $pick =~ ^[0-9]+$ ]] && (( pick >= 1 && pick <= ${#devs[@]} )) || pick=1
    dev="${devs[$((pick - 1))]}"
  fi

  SERIAL_DEV="$(readlink -f "$dev")"
  serial_info "$SERIAL_DEV"
  ok "串口：$SERIAL_DEV"
  show_serial
}

# ----------------------------------------------------------------------------
# 步骤 6：编写串口 udev 规则
# ----------------------------------------------------------------------------
build_udev_rule() {
  local rule='SUBSYSTEM=="tty", '
  [[ -n $SERIAL_VID ]] && rule+="ATTRS{idVendor}==\"${SERIAL_VID}\", "
  [[ -n $SERIAL_PID ]] && rule+="ATTRS{idProduct}==\"${SERIAL_PID}\", "
  if [[ -n $SERIAL_NO ]]; then
    rule+="ATTRS{serial}==\"${SERIAL_NO}\", "
  elif [[ -n $SERIAL_PORT_PATH ]]; then
    rule+="KERNELS==\"${SERIAL_PORT_PATH}\", "
  fi
  rule+="SYMLINK+=\"${LINK_NAME}\", MODE=\"0666\", GROUP=\"dialout\", TAG+=\"uaccess\""
  printf '%s' "$rule"
}

setup_udev() {
  step 6 9 "编写串口 udev 规则"
  if [[ -z $SERIAL_DEV ]]; then
    skip "没有串口，跳过 udev 规则"
    return 0
  fi
  if [[ -z $SERIAL_VID || -z $SERIAL_PID ]]; then
    warn "读不到 USB VID:PID（udevadm 信息不完整），跳过规则生成"
    SKIPPED+=("udev 规则（串口信息不完整）")
    return 0
  fi

  local rule existing="" same=false
  rule="$(build_udev_rule)"
  [[ -f $UDEV_RULE ]] && existing="$(sed '/^#/d;/^$/d' "$UDEV_RULE" 2>/dev/null || true)"
  [[ $existing == "$rule" ]] && same=true

  printf '\n'
  printf '  规则文件：%s\n' "$UDEV_RULE"
  printf '  规则内容：%s\n' "$rule"
  printf '  固定名称：/dev/%s  →  %s\n' "$LINK_NAME" "$SERIAL_DEV"
  $same && printf '  %s\n' "（文件里已有完全相同的规则）"

  if $same; then
    ok "规则已存在且一致，不重复写入"
  else
    if ! confirm "是否写入 udev 规则并立即生效？" Y; then
      warn "已跳过 udev 规则；launch 里需要手动传 port_name=${SERIAL_DEV}"
      SKIPPED+=("udev 规则写入（用户跳过）")
      return 0
    fi
    if $DRY_RUN; then
      act "[dry-run] 写入 $UDEV_RULE，然后 udevadm reload/trigger"
    else
      ensure_sudo
      local content
      content="# nav_1 底盘串口固定名（install.sh 生成于 $(date '+%F %T')）
$rule"
      printf '%s\n' "$content" | run_root_shell "cat > '$UDEV_RULE'"
      ok "已写入：$UDEV_RULE"
      run_root udevadm control --reload-rules || warn "udevadm reload 失败"
      run_root udevadm trigger --subsystem-match=tty || warn "udevadm trigger 失败"
      run_root udevadm settle --timeout=5 2>/dev/null || true
      local i
      for i in 1 2 3 4 5 6; do
        [[ -e "/dev/$LINK_NAME" ]] && break
        sleep 0.5
      done
    fi
    UDEV_WRITTEN=true
  fi

  if [[ -e "/dev/$LINK_NAME" ]]; then
    ok "固定串口名已生效：/dev/${LINK_NAME} → $(readlink -f "/dev/$LINK_NAME")"
  elif $DRY_RUN; then
    info "dry-run：未真正写入，/dev/${LINK_NAME} 不会出现"
  else
    warn "规则已写好，但 /dev/${LINK_NAME} 还没出现（重新插拔底盘后生效）"
  fi
}

# ----------------------------------------------------------------------------
# 步骤 7：编译
# ----------------------------------------------------------------------------
run_build() {
  step 7 9 "编译工作空间"
  act "加载 ROS 2 Humble 环境"
  set +u
  # shellcheck disable=SC1091
  source /opt/ros/humble/setup.bash
  set -u
  ok "ROS 环境已加载"

  local -a pkgs=()
  local p discovered
  # Colcon recursively discovers packages inside all five source categories.
  if ! discovered="$(colcon list --base-paths "$WS/src" --names-only 2>/dev/null)"; then
    err "无法递归发现源码包"
    BUILD_RESULT="未执行（包发现失败）"
    ERRORS+=("colcon list 失败")
    return 0
  fi
  # 离线设备的域桥依赖随工作空间迁移，不能遗漏该设备已有的桥接功能。
  if [[ -d "$WS/.nav-deps/root/opt/ros/humble/share/domain_bridge" ]] ||
      ros2 pkg prefix domain_bridge >/dev/null 2>&1; then
    BUILD_PACKAGES+=(bw_nav_domain_bridge)
  fi
  for p in "${BUILD_PACKAGES[@]}"; do
    if [[ $'\n'"$discovered"$'\n' == *$'\n'"$p"$'\n'* ]]; then
      pkgs+=("$p")
    else
      warn "未找到生产包：$p"
    fi
  done

  if (( ${#pkgs[@]} == 0 )); then
    err "src/ 下没有找到要编译的包"
    ERRORS+=("编译未执行（未找到包）")
    BUILD_RESULT="未执行（未找到包）"
    return 0
  fi
  info "将编译 ${#pkgs[@]} 个包：${pkgs[*]}"

  livox_ok || warn "Livox-SDK2 静态库仍缺失，livox_ros_driver2 很可能编译失败"
  gtsam_ok || warn "GTSAM 仍缺失，fastlio_lc_pgo 很可能编译失败"

  local make_jobs pkg_workers
  make_jobs="$(safe_make_jobs)"
  pkg_workers="$JOBS"
  if (( make_jobs < JOBS )); then
    pkg_workers=1
    warn "可用内存有限：make 并行度 ${JOBS} → ${make_jobs}，包并行度 → 1（单个定位组件 TU 峰值约 3 GiB）"
  fi

  if $DRY_RUN; then
    act "[dry-run] MAKEFLAGS=-j${make_jobs} colcon build --symlink-install --packages-select ${pkgs[*]} --parallel-workers ${pkg_workers} --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF"
    BUILD_RESULT="dry-run（未编译）"
    return 0
  fi

  act "colcon build（make 并行 ${make_jobs}，包并行 ${pkg_workers}）"
  info "终端仅显示包级进度与耗时；编译详情保存到 $WS/log/latest_build"
  cd "$WS"
  local rc=0 saved_makeflags="${MAKEFLAGS-}"
  # 显式设置 MAKEFLAGS 后，colcon 不再自行追加 -j$(nproc)；make 会采用该值。
  export MAKEFLAGS="-j${make_jobs}"
  local -a build_cmd=(colcon build --base-paths "$WS/src" --symlink-install
    --packages-select "${pkgs[@]}" --parallel-workers "$pkg_workers"
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
    --event-handlers console_cohesion- console_direct- console_stderr-
      console_start_end+ status+ desktop_notification- terminal_title-)
  # init_log uses tee, so stdout is a pipe. A PTY keeps colcon's live package
  # elapsed-time line active without revealing compiler output. util-linux
  # script -e preserves the build exit code; package logs remain under log/.
  local build_command
  printf -v build_command '%q ' "${build_cmd[@]}"
  script --quiet --return --command "$build_command" /dev/null || rc=$?
  if [[ -n $saved_makeflags ]]; then
    export MAKEFLAGS="$saved_makeflags"
  else
    unset MAKEFLAGS
  fi

  if (( rc == 0 )); then
    ok "编译完成"
    BUILD_RESULT="成功（${#pkgs[@]} 个包）"
  else
    err "编译失败（colcon 退出码 ${rc}）"
    BUILD_RESULT="失败"
    ERRORS+=("编译失败（colcon 退出码 ${rc}）")
    if [[ -n $LOG_FILE ]]; then
      BUILD_FAILED_PKGS="$(grep -oE 'Failed[[:space:]]+<<<[[:space:]]+[A-Za-z0-9_]+' "$LOG_FILE" 2>/dev/null \
        | awk '{print $3}' | sort -u | tr '\n' ' ' || true)"
    fi
    [[ -n $BUILD_FAILED_PKGS ]] || BUILD_FAILED_PKGS="（见 $WS/log/latest_build 中各包 stderr.log）"
  fi
  return 0
}

# ----------------------------------------------------------------------------
# 步骤 8：配置 DDS（可选）
# ----------------------------------------------------------------------------
DDS_RC_BEGIN="# >>> bw_nav DDS (install.sh) >>>"
DDS_RC_END="# <<< bw_nav DDS (install.sh) <<<"
DDS_RESULT="未修改"
DDS_SELECTED_RMW=""

dds_setting_label() { # rmw 包名 → 展示名
  case "$1" in
    rmw_fastrtps_cpp|rmw_fastdds_cpp) printf 'fastdds' ;;
    rmw_cyclonedds_cpp)               printf 'cyclonedds' ;;
    *)                                printf '%s' "$1" ;;
  esac
}

dds_current_setting() { # 当前环境或 shell 配置里生效的 DDS
  local v="${RMW_IMPLEMENTATION:-}" where="当前环境" rc
  if [[ -z $v ]]; then
    for rc in "$HOME/.bashrc" "$HOME/.zshrc"; do
      [[ -f $rc ]] || continue
      v="$(sed -n 's/^[[:space:]]*export[[:space:]]\{1,\}RMW_IMPLEMENTATION=//p' "$rc" 2>/dev/null | tail -n 1)"
      if [[ -n $v ]]; then where="$rc"; break; fi
    done
  fi
  if [[ -z $v ]]; then
    printf '未设置（ROS 默认 fastdds）'
  else
    printf '%s（%s）' "$(dds_setting_label "$v")" "$where"
  fi
}

write_dds_rc() { # write_dds_rc <rcfile> <rmw>：带标记块写入，重复运行只保留一份
  local rc="$1" rmw="$2" tmp
  tmp="$(mktemp)"
  if [[ -f $rc ]]; then
    awk -v b="$DDS_RC_BEGIN" -v e="$DDS_RC_END" '
      $0 == b { in_block = 1; next }
      $0 == e { in_block = 0; next }
      !in_block { print }
    ' "$rc" > "$tmp" || { rm -f "$tmp"; return 1; }
  fi
  {
    printf '%s\n' "$DDS_RC_BEGIN"
    printf 'export RMW_IMPLEMENTATION=%s\n' "$rmw"
    printf '%s\n' "$DDS_RC_END"
  } >> "$tmp" || { rm -f "$tmp"; return 1; }
  cat "$tmp" > "$rc" || { rm -f "$tmp"; return 1; }
  rm -f "$tmp"
}

configure_dds() {
  step 8 9 "配置 DDS（可选）"
  info "当前 DDS：$(dds_current_setting)"

  if ! confirm "是否修改 DDS 实现？" N; then
    info "保持当前 DDS 不变"
    SKIPPED+=("DDS 配置（用户跳过）")
    return 0
  fi

  local ans rmw pkg label
  printf '\n'
  printf '    1) fastdds      rmw_fastrtps_cpp（ROS 2 Humble 默认）\n'
  printf '    2) cyclonedds   rmw_cyclonedds_cpp\n'
  ans="$(ask '选择 DDS [1/2，默认 2]: ' 2)"

  case "$ans" in
    2|cyclone*|Cyclone*|cyc*|Cyc*)
      label=cyclonedds; rmw=rmw_cyclonedds_cpp; pkg=ros-humble-rmw-cyclonedds-cpp ;;
    1|fast*|Fast*)
      label=fastdds; rmw=rmw_fastrtps_cpp; pkg=ros-humble-rmw-fastrtps-cpp ;;
    *)
      warn "无法识别「${ans}」，默认使用 cyclonedds"
      label=cyclonedds; rmw=rmw_cyclonedds_cpp; pkg=ros-humble-rmw-cyclonedds-cpp ;;
  esac

  if pkg_installed "$pkg"; then
    ok "RMW 包已安装：$pkg"
  else
    act "安装 RMW 包：$pkg"
    if ! apt_install "$pkg"; then
      err "安装失败：$pkg"
      ERRORS+=("DDS 依赖安装失败：$pkg")
      DDS_RESULT="失败（$pkg 未安装）"
      return 0
    fi
  fi

  local rc rc_updated=()
  for rc in "$HOME/.bashrc" "$HOME/.zshrc"; do
    [[ -f $rc ]] || continue
    if $DRY_RUN; then
      act "[dry-run] 写入 $rc：export RMW_IMPLEMENTATION=$rmw"
      continue
    fi
    if write_dds_rc "$rc" "$rmw"; then
      rc_updated+=("$rc")
    else
      warn "写入失败：$rc"
    fi
  done

  if $DRY_RUN; then
    DDS_RESULT="dry-run（$label → $rmw，未写入）"
    return 0
  fi
  if (( ${#rc_updated[@]} == 0 )); then
    err "没有可写入的 shell 配置文件（~/.bashrc / ~/.zshrc）"
    ERRORS+=("DDS 配置未写入")
    DDS_RESULT="失败（无 shell 配置文件）"
    return 0
  fi
  ok "已写入 ${rc_updated[*]}：RMW_IMPLEMENTATION=$rmw"
  DDS_SELECTED_RMW="$rmw"
  DDS_RESULT="$label（$rmw）"
}

finish_dds() {
  [[ -n $DDS_SELECTED_RMW ]] || return 0
  info '若 ROS 2 CLI 仍使用旧 DDS，切换后可执行 ros2 daemon stop。'
  if [[ ${BW_NAV_INSTALL_REPORT_DDS:-} == 1 ]]; then
    printf '%s\n' "$DDS_SELECTED_RMW" >&3
  else
    info '请在运行安装脚本的同一终端执行以下命令，使 DDS 立即生效：'
    printf '    export RMW_IMPLEMENTATION=%s\n' "$DDS_SELECTED_RMW"
  fi
}

# ----------------------------------------------------------------------------
# 步骤 9：输出结果
# ----------------------------------------------------------------------------
driver_launch_summary() { # 报告 launch 文件里当前实际使用的驱动
  local f name names=""
  for f in "${LIDAR_DRIVER_LAUNCH_FILES[@]}"; do
    [[ -f $f ]] || continue
    name="$(grep -oE 'msg_MID360[sl]?_launch\.py' "$f" | head -n 1 || true)"
    names+="${name:-未识别}"$'\n'
  done
  if [[ -z $names ]]; then
    printf '文件缺失'
  else
    printf '%s' "$(printf '%s' "$names" | sort -u | paste -sd'/' -)"
  fi
  return 0
}

print_result() {
  step 9 9 "输出结果"
  printf '\n'
  printf '  ==================== 部署结果 ====================\n'
  printf '  依赖检查      : %s\n' "$( (( ${#MISSING_APT[@]} + ${#MISSING_PIP[@]} == 0 )) && echo '通过（无缺失）' || echo "初始缺 ${#MISSING_APT[@]} 个 apt / ${#MISSING_PIP[@]} 个 pip（处理见上）" )"
  printf '  apt 安装      : %s\n' "$( (( APT_INSTALLED > 0 )) && echo "本次 ${APT_INSTALLED} 个包" || echo '无新增' )"
  printf '  pip 安装      : %s\n' "$( (( PIP_INSTALLED > 0 )) && echo "本次 ${PIP_INSTALLED} 个包" || echo '无新增' )"
  printf '  Livox-SDK2    : %s\n' "$( livox_ok && echo '已就绪' || echo '缺失' )"
  printf '  GTSAM         : %s\n' "$( gtsam_ok && echo '已就绪' || echo '缺失（fastlio_lc_pgo 会失败）' )"
  printf '  主机 IP       : %s\n' "${HOST_IP:-未配置}"
  printf '  网卡          : %s\n' "${HOST_IFACE:-未知}"
  printf '  雷达 IP       : %s\n' "${LIDAR_IP:-未探测}"
  printf '  雷达型号      : %s\n' "$( [[ -n $LIDAR_MODEL ]] && printf '%s%s' "$LIDAR_MODEL" "${LIDAR_SN:+（SN $LIDAR_SN）}" || echo '未知（未扫描到 / 手动填写）' )"
  printf '  驱动 launch   : %s\n' "$(driver_launch_summary)"
  printf '  Livox 配置    : %s\n' "$( (( ${#CONFIG_CHANGED[@]} > 0 )) && echo "${#CONFIG_CHANGED[@]} 个文件（已备份 .bak）" || echo '未改动' )"
  printf '  底盘串口      : %s\n' "${SERIAL_DEV:-未发现}"
  printf '  固定串口名    : %s\n' "$( [[ -e "/dev/$LINK_NAME" ]] && echo "/dev/${LINK_NAME} → $(readlink -f "/dev/$LINK_NAME")" || echo "/dev/${LINK_NAME}（未生效）" )"
  printf '  udev 规则     : %s\n' "$( [[ -f $UDEV_RULE ]] && echo "$UDEV_RULE" || echo '未写入' )"
  printf '  编译          : %s\n' "$BUILD_RESULT"
  [[ -n $BUILD_FAILED_PKGS ]] && printf '  失败包        : %s\n' "$BUILD_FAILED_PKGS"
  printf '  DDS 实现      : %s\n' "$DDS_RESULT"
  printf '  日志          : %s\n' "${LOG_FILE:-（无）}"
  printf '  ==================================================\n'

  if (( ${#ERRORS[@]} > 0 )); then
    printf '\n'
    warn "未完成 / 失败项："
    local e
    for e in "${ERRORS[@]}"; do printf '    ✗ %s\n' "$e"; done
  fi
  if (( ${#SKIPPED[@]} > 0 )); then
    printf '\n'
    info "已跳过："
    local s
    for s in "${SKIPPED[@]}"; do printf '    - %s\n' "$s"; done
  fi

  if ! id -nG "$(id -un)" | tr ' ' '\n' | grep -qx dialout; then
    printf '\n'
    warn "当前用户不在 dialout 组：sudo usermod -aG dialout $(id -un)，之后重新登录（或 newgrp dialout）"
  fi
}

# ----------------------------------------------------------------------------
# 主流程
# ----------------------------------------------------------------------------
init_log() {
  mkdir -p "$WS/log" 2>/dev/null || true
  if [[ -w "$WS/log" ]]; then
    LOG_FILE="$WS/log/install_$(date +%Y%m%d-%H%M%S).log"
    exec > >(tee -a "$LOG_FILE") 2>&1
  fi
}

on_error() {
  local line="$1" code="$2" file="$3"
  # 子命令 $(...) 里的失败只影响该子命令，不能当成主流程失败（否则会误报 + 重复打印汇总）
  if (( BASH_SUBSHELL > 0 )); then
    [[ ${NAV1_DEBUG:-0} == 1 ]] && err "子命令失败：${file} 第 ${line} 行，退出码 ${code}"
    return 0
  fi
  printf '\n'
  err "执行失败：${file} 第 ${line} 行，退出码 ${code}"
  [[ -n $LOG_FILE ]] && info "完整日志：${LOG_FILE}"
  print_result 2>/dev/null || true
  exit "$code"
}

main() {
  if [[ $# == 1 && $1 == --prepare-opt ]]; then
    exec python3 "$WS/installer/prepare_opt.py"
  fi
  parse_args "$@"
  init_log
  trap 'on_error "$LINENO" "$?" "${BASH_SOURCE[0]}"' ERR
  trap cleanup EXIT

  printf '\n'
  printf '%s\n' "${C_BLD}nav_1 一键部署${C_RST}  ${C_DIM}（${SCRIPT_NAME} · ${SCRIPT_VERSION}）${C_RST}"
  info "工作空间：$WS"
  info "时间：$(date '+%F %T')"
  $DRY_RUN && warn "dry-run 模式：只打印动作，不修改系统"
  [[ -n $LOG_FILE ]] && info "日志：$LOG_FILE"

  if $BUILD_ONLY; then
    run_build
    (( ${#ERRORS[@]} == 0 )) || exit 1
    exit 0
  fi

  if $DDS_ONLY && ! $CHECK_ONLY; then
    configure_dds
    info "DDS 实现：$DDS_RESULT"
    finish_dds
    (( ${#ERRORS[@]} == 0 )) || exit 1
    exit 0
  fi

  check_dependencies
  if $CHECK_ONLY; then
    printf '\n'
    if (( ${#MISSING_APT[@]} + ${#MISSING_PIP[@]} == 0 )) && ! $NEED_LIVOX && ! $NEED_GTSAM; then
      ok "依赖检查通过"
      exit 0
    fi
    warn "存在缺失依赖（不带 --check 重新运行即可安装）"
    exit 1
  fi

  install_missing
  get_ips
  write_ip_config
  select_driver_launch
  get_serial
  setup_udev
  run_build
  configure_dds
  print_result
  finish_dds

  (( ${#ERRORS[@]} == 0 )) || exit 1
  exit 0
}

main "$@"
