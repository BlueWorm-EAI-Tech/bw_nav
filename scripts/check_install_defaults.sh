#!/usr/bin/env bash
# 模拟系统命令，离线验证标准地址选择、雷达迁移和 dialout 权限。
set -Eeuo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source installer/lidar_discovery.sh
source installer/lidar_migration.sh
source installer/lidar_config.sh
source installer/serial_permissions.sh
source <(grep '^LIDAR_DEFAULT_[A-Z]*=' install.sh)
tmp="$(mktemp -d)"
trap 'rm -rf -- "$tmp"' EXIT
trap 'echo "FAIL line $LINENO: $BASH_COMMAND" >&2' ERR

act() { :; }
info() { :; }
ok() { :; }
err() { echo "$*" >&2; }
warn() { echo "$*" >&2; }
ensure_sudo() { :; }
ERRORS=()
ASSUME_YES=false
DRY_RUN=false
LIDAR_IFACE=eth0
LIDAR_IP_ARG=""
HOST_IP_ARG=""
LIDAR_IP=192.168.10.156
LIDAR_SN=SERIAL
LIDAR_DEV_TYPE=35
HOST_IP=""
MIGRATION_STATE="$tmp/record"
answer=yes
mock_addresses='[]'
mock_routes='[]'
ip() {
  case "$*" in
    '-j -4 addr show') echo "$mock_addresses" ;;
    '-j -4 route show table all') echo "$mock_routes" ;;
    '-4 -o addr show'|'-4 -o addr show dev eth0') cat "$tmp/addrs" ;;
    '-4 route show exact '*) : ;;
    *) return 1 ;;
  esac
}
confirm() {
  [[ $2 == Y ]] || return 1
  echo "$1" >> "$tmp/prompts"
  [[ $answer == yes ]]
}
scan_all_radars() { echo "$LIDAR_IP|35|SERIAL|eth0"; }
arping() { :; }
ss() { :; }
livox_ok() { :; }
nmcli() {
  case "$*" in
    '-g GENERAL.CON-UUID device show eth0') echo conn-id ;;
    '-g ipv4.method connection show uuid conn-id') echo manual ;;
    *) return 1 ;;
  esac
}
verify_migrated_lidar() { [[ $* == '192.168.110.145 SERIAL eth0' ]]; }
build_lidar_ip_setter() {
  echo build >> "$tmp/calls"
  cat > "$1/set_ip" <<'MOCK'
#!/usr/bin/env bash
printf 'write %s %s %s %s\n' "$2" "$3" "$4" "$5" >> "$CALLS"
MOCK
  chmod +x "$1/set_ip"
}
export CALLS="$tmp/calls"
run_root() {
  echo "$*" >> "$tmp/calls"
  case "$*" in
    'arping '*) [[ ${busy:-} != "${!#}" ]] ;;
    'ip addr add '*) echo "2: eth0 inet $4" >> "$tmp/addrs" ;;
    'ip route add '*|'ip route del '*|'ip addr del '*|'nmcli device reapply eth0') : ;;
    'nmcli connection modify uuid conn-id '*) echo "2: eth0 inet 192.168.110.1/24" > "$tmp/addrs" ;;
    *) echo "Unexpected: $*" >&2; return 1 ;;
  esac
}

[[ $LIDAR_DEFAULT_IP == 192.168.110.145 && $LIDAR_DEFAULT_HOST == 192.168.110.1 ]]
[[ $(select_migration_subnet) == 192.168.110 ]]
mock_addresses='[{"ifname":"wlo1","addr_info":[{"family":"inet","local":"192.168.111.6","prefixlen":23}]}]'
[[ $(select_migration_subnet) != 192.168.110 ]]
mock_addresses='[{"ifname":"eth0","addr_info":[{"family":"inet","local":"192.168.110.1","prefixlen":24}]}]'
mock_routes='[{"dev":"eth0","dst":"192.168.110.0/24","protocol":"kernel"}]'
[[ $(select_migration_subnet) == 192.168.110 ]]
mock_routes='[{"dev":"tun0","dst":"192.168.0.0/16"}]'
[[ $(select_migration_subnet) == 172.16.0 ]]
mock_addresses='[]'
mock_routes='[]'
echo 'PASS subnet selection'

echo '2: eth0 inet 192.168.10.5/24' > "$tmp/addrs"
ASSUME_YES=true
offer_standard_network
ASSUME_YES=false
HOST_IP_ARG=192.168.10.9
offer_standard_network
HOST_IP_ARG=""
LIDAR_IP_ARG="$LIDAR_IP"
offer_standard_network
LIDAR_IP_ARG=""
[[ ! -e $tmp/prompts ]]
answer=no
offer_standard_network
[[ -s $tmp/prompts && ! -e $tmp/calls ]]
answer=yes
busy=192.168.110.145
if offer_standard_network; then exit 1; fi
[[ ! -e $MIGRATION_STATE && $LIDAR_IP == 192.168.10.156 ]]
if grep -q '^write' "$tmp/calls"; then exit 1; fi
busy=""
ERRORS=()
echo 'PASS manual overrides, decline and address conflict'

for original in 192.168.10.156 192.168.110.156 192.168.110.145; do
  LIDAR_IP="$original"
  HOST_IP=""
  echo "2: eth0 inet ${original%.*}.5/24" > "$tmp/addrs"
  : > "$tmp/calls"
  offer_standard_network
  [[ $LIDAR_IP == 192.168.110.145 && $HOST_IP == 192.168.110.1 && ! -e $MIGRATION_STATE ]]
  if [[ $original == "$LIDAR_IP" ]]; then
    if grep -Eq '^(build|write)' "$tmp/calls"; then exit 1; fi
  else
    grep -Fxq "write $original SERIAL 192.168.110.145 192.168.110.1" "$tmp/calls"
  fi
  if grep -q 'ip addr del 192.168.110.1/' "$tmp/calls"; then exit 1; fi
  echo "PASS migration from $original"
done
: > "$tmp/calls"
: > "$tmp/prompts"
HOST_IP=""
offer_standard_network
[[ ! -s $tmp/prompts && ! -s $tmp/calls && $HOST_IP == 192.168.110.1 ]]
save_migration_state eth0 192.168.110.156 SERIAL 35 192.168.110 192.168.110.1 192.168.110.145
[[ $(read_migration_state) == 'eth0|192.168.110.156|SERIAL|35|192.168.110|192.168.110.1|192.168.110.145' ]]
echo 'PASS repeat install and same-subnet journal'

id() {
  case "$*" in
    -un) echo "$login" ;;
    -u) echo "$uid_test" ;;
    '-u -- operator') echo 1000 ;;
    '-nG -- operator') echo "$account_groups" ;;
    -nG) echo "$session_groups" ;;
    *) return 1 ;;
  esac
}
getent() { [[ $* == 'group dialout' ]]; }
run_root() {
  [[ $* == 'usermod -aG dialout -- operator' ]] || return 1
  writes=$((writes+1))
  [[ $fail == false ]] || return 1
  account_groups+=' dialout'
}
writes=0
fail=false
uid_test=1000
login=operator
account_groups=users
session_groups=users
DRY_RUN=true
setup_dialout
[[ $writes == 0 && $DIALOUT_RESULT == *dry-run* ]]
DRY_RUN=false
setup_dialout
[[ $writes == 1 && $DIALOUT_RESULT == *重新登录* ]]
setup_dialout
[[ $writes == 1 && $DIALOUT_RESULT == *未生效* ]]
session_groups='users dialout'
setup_dialout
[[ $writes == 1 && $DIALOUT_RESULT != *重新登录* ]]
echo 'PASS dialout dry-run, add, pending session and repeat'
uid_test=0
login=root
account_groups=users
unset SUDO_UID SUDO_USER
setup_dialout
[[ $writes == 1 && $DIALOUT_RESULT == *跳过* ]]
SUDO_USER=operator
SUDO_UID=1000
setup_dialout
[[ $writes == 2 && $DIALOUT_RESULT == *operator* ]]
account_groups=users
fail=true
setup_dialout
[[ $writes == 3 && ${#ERRORS[@]} == 1 ]]
echo 'PASS direct root, sudo and usermod failure'
