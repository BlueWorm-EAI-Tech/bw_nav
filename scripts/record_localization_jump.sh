#!/usr/bin/env bash
# Run in a sourced ROS 2 shell while the navigation launch is active.
set -euo pipefail

usage() {
  printf 'Usage: %s [--duration SECONDS] [--output-dir DIR] [--no-raw]\n' "$0"
  printf 'Record MID360/FAST-LIO/localization/TF data for a localization jump.\n'
}

duration=120
output_dir="$PWD/localization_records"
raw=true
while (($#)); do
  case "$1" in
    --duration|--output-dir)
      if (($# < 2)); then usage >&2; exit 2; fi
      if [[ "$1" == --duration ]]; then duration="$2"; else output_dir="$2"; fi
      shift 2 ;;
    --no-raw) raw=false; shift ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; printf 'Unknown argument: %s\n' "$1" >&2; exit 2 ;;
  esac
done
if [[ ! "$duration" =~ ^[1-9][0-9]*$ ]]; then
  printf '%s\n' '--duration must be a positive integer (seconds)' >&2
  exit 2
fi
for tool in ros2 timeout mktemp; do
  if ! command -v "$tool" >/dev/null 2>&1; then
    printf 'Missing %s; source ROS 2 and workspace install/setup.bash first.\n' "$tool" >&2
    exit 1
  fi
done

mkdir -p "$output_dir"
capture=$(mktemp -d "$output_dir/jump_$(date -u +%Y%m%dT%H%M%SZ)_XXXXXX")
printf 'Capture: %s\n' "$capture"
printf 'duration_sec=%s\nstart=%s\nROS_DISTRO=%s\nROS_DOMAIN_ID=%s\nRMW_IMPLEMENTATION=%s\n' \
  "$duration" "$(date -Ins)" "${ROS_DISTRO:-unset}" "${ROS_DOMAIN_ID:-unset}" \
  "${RMW_IMPLEMENTATION:-unset}" > "$capture/session.txt"
uname -a > "$capture/system.txt"
df -h "$capture" > "$capture/disk.txt"

if ! ros2 topic list -t > "$capture/topics.txt"; then
  printf 'Cannot discover ROS topics; check the running ROS graph. Output: %s\n' "$capture" >&2
  exit 1
fi
ros2 node list > "$capture/nodes.txt" 2> "$capture/nodes_error.txt" || true
ros2 param dump /lidar_localization > "$capture/localization_params.yaml" \
  2> "$capture/localization_params_error.txt" || true
ros2 param dump /fastlio_mapping > "$capture/fastlio_params.yaml" \
  2> "$capture/fastlio_params_error.txt" || true

topics=(
  /tf /tf_static /Odometry /nav2_odom /cloud_registered_body
  /alignment_status /localization/pose_with_covariance /pcl_pose
  /odom_bridge_pose /reinitialization_requested /initialpose
  /livox/imu
)
if "$raw"; then
  topics+=(/livox/lidar)
else
  printf 'Raw LiDAR excluded; diagnosing sensor-level faults will be limited.\n'
fi
for topic in /tf /Odometry /cloud_registered_body /alignment_status /livox/imu; do
  if ! grep -Eq "^${topic//\//\/}([[:space:]]|$)" "$capture/topics.txt"; then
    printf 'WARNING: %s is not currently advertised (bag will still wait for it).\n' "$topic" >&2
  fi
done

tegra_pid=''
stop_tegrastats() {
  if [[ -n "$tegra_pid" ]]; then
    kill "$tegra_pid" 2>/dev/null || true
    wait "$tegra_pid" 2>/dev/null || true
  fi
}
trap stop_tegrastats EXIT
if command -v tegrastats >/dev/null 2>&1; then
  tegrastats --interval 1000 > "$capture/tegrastats.log" 2>&1 &
  tegra_pid=$!
fi

printf 'Recording %s seconds. Keep navigating until the jump occurs.\n' "$duration"
set +e
timeout --signal=INT --kill-after=20s "${duration}s" \
  ros2 bag record -o "$capture/bag" "${topics[@]}" 2>&1 | tee "$capture/rosbag.log"
bag_status=${PIPESTATUS[0]}
set -e
printf 'end=%s\nbag_exit_status=%s\n' "$(date -Ins)" "$bag_status" >> "$capture/session.txt"
if [[ "$bag_status" != 0 && "$bag_status" != 124 ]]; then
  printf 'Recorder exited with %s; inspect %s/rosbag.log\n' "$bag_status" "$capture" >&2
  exit "$bag_status"
fi
if [[ ! -f "$capture/bag/metadata.yaml" ]]; then
  printf 'No completed bag metadata; inspect %s/rosbag.log\n' "$capture" >&2
  exit 1
fi
printf 'Capture saved: %s\n' "$capture"
printf 'Note the approximate jump time (including timezone) when sharing this capture.\n'
