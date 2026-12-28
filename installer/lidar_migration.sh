#!/usr/bin/env bash
# 由 install.sh 加载：雷达 IP 修改、网络迁移及中断恢复。

is_wifi_iface() { [[ -e "/sys/class/net/$1/wireless" ]]; }

wifi_on_subnet() { # <a.b.c>：打印与 a.b.c.0/24 网段重叠的无线地址 "iface ip/prefix"
  local subnet="$1" ifc cidr addrs=""
  [[ -n $subnet ]] || return 1
  while read -r ifc cidr; do
    [[ -n $ifc && -n $cidr ]] || continue
    is_wifi_iface "$ifc" || continue
    addrs+="$ifc $cidr"$'\n'
  done < <(ip -4 -o addr show 2>/dev/null | awk '$3 == "inet" {print $2, $4}')
  [[ -n $addrs ]] || return 1
  printf '%s' "$addrs" | python3 -c '
import ipaddress, sys
subnet = ipaddress.ip_network(sys.argv[1] + ".0/24")
found = False
for line in sys.stdin:
    parts = line.split()
    if len(parts) != 2:
        continue
    iface, cidr = parts
    try:
        network = ipaddress.ip_interface(cidr).network
    except ValueError:
        continue
    if network.overlaps(subnet):
        print(iface, cidr)
        found = True
sys.exit(0 if found else 1)
' "$subnet"
}

select_migration_subnet() {
  local addresses routes
  addresses="$(ip -j -4 addr show)" || return 1
  routes="$(ip -j -4 route show table all)" || return 1
  lidar_network_tool plan "$addresses" "$routes" "${LIDAR_DEFAULT_IP%.*}" "$LIDAR_IFACE"
}

build_lidar_ip_setter() { # <temporary directory>; use the installed SDK, not an external demo
  local dir="$1"
  cat > "$dir/set_ip.cpp" <<'CPP'
#include <arpa/inet.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <thread>
#include "livox_lidar_api.h"
#include "livox_lidar_def.h"

static uint32_t target;
static const char* serial;
static LivoxLidarIpInfo config{};
static std::atomic<bool> sent{false}, applied{false};
static std::atomic<int> result{-1};

static void rebooted(livox_status status, uint32_t, LivoxLidarRebootResponse* reply, void*) {
  result = (status == kLivoxLidarStatusSuccess && reply && reply->ret_code == 0) ? 0 : 3;
}
static void configured(livox_status status, uint32_t handle,
                       LivoxLidarAsyncControlResponse* reply, void*) {
  if (status != kLivoxLidarStatusSuccess || !reply || reply->ret_code || reply->error_key) {
    std::fprintf(stderr, "Set IP failed or acknowledgement lost (status=%d)\n", status);
    result = 2;
    return;
  }
  applied = true;
  std::puts("SET_IP_ACK_OK");
  if (LivoxLidarRequestReboot(handle, rebooted, nullptr) != kLivoxLidarStatusSuccess)
    result = 3;
}
static void online(uint32_t handle, const LivoxLidarInfo* info, void*) {
  if (!info || handle != target || std::strncmp(info->sn, serial, sizeof(info->sn)) != 0)
    return;
  if (sent.exchange(true)) return;
  if (SetLivoxLidarIp(handle, &config, configured, nullptr) != kLivoxLidarStatusSuccess)
    result = 2;
}
int main(int argc, char** argv) {
  if (argc != 6) return 64;  // config, old IP, serial, new IP, gateway
  in_addr address{};
  if (inet_pton(AF_INET, argv[2], &address) != 1) return 64;
  target = address.s_addr;
  serial = argv[3];
  if (inet_pton(AF_INET, argv[4], &address) != 1 ||
      inet_pton(AF_INET, argv[5], &address) != 1) return 64;
  std::snprintf(config.ip_addr, sizeof(config.ip_addr), "%s", argv[4]);
  std::snprintf(config.net_mask, sizeof(config.net_mask), "255.255.255.0");
  std::snprintf(config.gw_addr, sizeof(config.gw_addr), "%s", argv[5]);
  if (!LivoxLidarSdkInit(argv[1])) return 1;
  SetLivoxLidarInfoChangeCallback(online, nullptr);
  for (int i = 0; i < 300 && result.load() < 0; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  LivoxLidarSdkUninit();
  // Reboot ACK may disappear as the device restarts; the caller MUST rediscover its SN.
  if (applied.load()) return 0;
  return result.load() < 0 ? 4 : result.load();
}
CPP
  g++ -std=c++11 "$dir/set_ip.cpp" -I"$(dirname "$LIVOX_HEADER")" \
    "$LIVOX_STATIC_LIB" -pthread -o "$dir/set_ip"
}

verify_migrated_lidar() { # <new IP> <SN> <iface>
  local attempt row ip dev sn iface
  for attempt in {1..10}; do
    while IFS='|' read -r ip dev sn iface; do
      if [[ $ip == "$1" && $sn == "$2" && $iface == "$3" ]]; then return 0; fi
    done < <(scan_all_radars "$3")
    sleep 1
  done
  return 1
}

save_migration_state() { # iface, old_ip, serial, dev, new_subnet, new_host, new_lidar
  python3 - "$MIGRATION_STATE" "$@" <<'PY_STATE'
import json, os, sys, tempfile
path = sys.argv[1]
fd, temporary = tempfile.mkstemp(dir=os.path.dirname(path), prefix=".lidar-migration-")
try:
    with os.fdopen(fd, "w") as output:
        json.dump(sys.argv[2:], output)
        output.flush()
        os.fsync(output.fileno())
    os.chmod(temporary, 0o644)
    os.replace(temporary, path)
finally:
    if os.path.exists(temporary):
        os.unlink(temporary)
PY_STATE
}

read_migration_state() {
  python3 - "$MIGRATION_STATE" <<'PY_STATE'
import ipaddress, json, re, sys
with open(sys.argv[1]) as source:
    values = json.load(source)
if not isinstance(values, list) or len(values) != 7 or not all(isinstance(v, str) for v in values):
    raise ValueError("Invalid migration journal")
iface, old, serial, dev, subnet, host, lidar = values
if not re.fullmatch(r"[A-Za-z0-9_.:-]{1,15}", iface) or dev not in ("9", "35", "41"):
    raise ValueError("Invalid migration interface/device")
if not re.fullmatch(r"[!-~]{1,16}", serial) or "|" in serial:
    raise ValueError("Invalid serial")
old_address = ipaddress.IPv4Address(old)
network = ipaddress.IPv4Network(subnet + ".0/24")
if old_address.is_multicast or old_address.is_loopback or old_address.is_unspecified:
    raise ValueError("Invalid old IP")
if not network.is_private or old in (host, lidar):
    raise ValueError("Invalid migration subnet")
for value in (host, lidar):
    address = ipaddress.IPv4Address(value)
    if address not in network or address in (network.network_address, network.broadcast_address):
        raise ValueError("Invalid new IP")
if host == lidar:
    raise ValueError("Host and lidar IP collide")
print("|".join(values))
PY_STATE
}

restore_lidar_connection() {
  local iface="$1" selected="$2" previous="$3"
  [[ -n $selected && $selected != "$previous" ]] || return 0
  run_root nmcli connection delete uuid "$selected" || warn "未能移除临时连接 $selected"
  if [[ -n $previous && $previous != -- ]]; then
    run_root nmcli --wait 5 connection up uuid "$previous" ifname "$iface" ||
      warn "已保留原连接 $previous，当前可能没有 DHCP 服务"
  fi
}

# 返回选中和原有的连接 UUID。直连时先在内存中启用静态连接，避免 DHCP 超时
# 清掉临时地址。只有在新地址验证雷达序列号后才通过 connection modify 持久化。
prepare_lidar_connection() {
  local iface="$1" host="$2" profile="livox-$1" uuid method
  local -n selected="$3" previous="$4"
  previous="$(nmcli -g GENERAL.CON-UUID device show "$iface")" || return 1
  if [[ -n $previous && $previous != -- ]]; then
    method="$(nmcli -g ipv4.method connection show uuid "$previous")" || return 1
    if [[ $method == manual ]]; then
      selected="$previous"
      return 0
    fi
  fi
  if ! ip -4 -o addr show dev "$iface" | awk '{print $4}' | grep -Fxq "$host/24"; then
    run_root arping -D -q -c 2 -w 2 -I "$iface" "$host" || {
      err "主机地址 $host 已占用或 ARP 检查失败"; return 1;
    }
  fi
  act "启用雷达专用连接 $profile：$host/24（保留原 DHCP 配置）"
  # nmcli 1.36 不允许设置 connection.uuid。只从 add 的标准输出取新 UUID，
  # 不按可能重复的连接名查询，也不把标准错误里的同名连接警告混入结果。
  local added uuid_re='[[:xdigit:]]{8}(-[[:xdigit:]]{4}){3}-[[:xdigit:]]{12}'
  added="$(run_root nmcli connection add save no type ethernet ifname "$iface" con-name "$profile" \
    connection.autoconnect yes connection.autoconnect-priority 100 \
    ipv4.method manual ipv4.addresses "$host/24" ipv4.never-default yes \
    ipv6.method disabled)" || return 1
  if [[ ! $added =~ $uuid_re ]]; then
    err "无法从 nmcli 的创建结果确认新连接 UUID，停止迁移：$added"
    return 1
  fi
  uuid="${BASH_REMATCH[0]}"
  if [[ $uuid == "$previous" || ${added#*"$uuid"} =~ $uuid_re ]]; then
    err "nmcli 返回的 UUID 与原连接相同或不唯一，停止迁移：$added"
    return 1
  fi
  if ! run_root nmcli connection up uuid "$uuid" ifname "$iface"; then
    restore_lidar_connection "$iface" "$uuid" "$previous"
    return 1
  fi
  selected="$uuid"
}

persist_migrated_network() { # iface, old IP, new host, new lidar, serial, optional prepared UUID
  local iface="$1" old_ip="$2" new_host="$3" new_lidar="$4" serial="$5" conn="${6:-}" cidr prior
  local old_sub="${old_ip%.*}"
  if [[ -z $conn ]]; then
    prepare_lidar_connection "$iface" "$new_host" conn prior || return 1
  fi
  if ! ip -4 -o addr show dev "$iface" | awk '{print $4}' | grep -qx "$new_host/24"; then
    run_root arping -D -q -c 2 -w 2 -I "$iface" "$new_host" || return 1
    run_root ip addr add "$new_host/24" dev "$iface" || return 1
  fi
  verify_migrated_lidar "$new_lidar" "$serial" "$iface" || {
    err "未在新 IP 验证到同一序列号的雷达"; return 1;
  }
  [[ -n $conn && $(nmcli -g GENERAL.CON-UUID device show "$iface") == "$conn" ]] || {
    err "迁移过程中 $iface 的活动连接已变化，停止写入网络配置"; return 1;
  }
  run_root nmcli connection modify uuid "$conn" ipv4.method manual \
    ipv4.addresses "$new_host/24" ipv4.gateway "" ipv4.routes "" \
    ipv4.dns "" ipv4.ignore-auto-dns yes ipv4.never-default yes || return 1
  run_root nmcli device reapply "$iface" || return 1
  if [[ $old_ip != "$new_lidar" ]] && ip -4 route show exact "$old_ip/32" | grep -q "dev $iface"; then
    run_root ip route del "$old_ip/32" dev "$iface" || return 1
  fi
  while read -r cidr; do
    if [[ ${cidr%/*} == "$old_sub".* && $cidr != "$new_host/24" ]]; then
      run_root ip addr del "$cidr" dev "$iface" || return 1
    fi
  done < <(ip -4 -o addr show dev "$iface" | awk '$3 == "inet" {print $4}')
  ip -4 -o addr show dev "$iface" | awk '{print $4}' | grep -qx "$new_host/24" || return 1
  verify_migrated_lidar "$new_lidar" "$serial" "$iface" || return 1
  rm -f -- "$MIGRATION_STATE"
}

resume_lidar_migration() {
  local state iface old_ip serial dev new_sub new_host new_lidar ip found_dev sn found_iface current=""
  state="$(read_migration_state)" || { err "迁移记录无效：$MIGRATION_STATE"; return 1; }
  IFS='|' read -r iface old_ip serial dev new_sub new_host new_lidar <<<"$state"
  act "恢复未完成的迁移：SN $serial，$old_ip → $new_lidar（$iface）"
  if $DRY_RUN; then
    info "[dry-run] 验证雷达当前地址，完成有线配置持久化并清理旧地址"
  else
    ensure_sudo
    is_wired_iface "$iface" || { err "迁移记录中的有线接口不存在：$iface"; return 1; }
    while IFS='|' read -r ip found_dev sn found_iface; do
      if [[ $sn == "$serial" && $found_dev == "$dev" && $found_iface == "$iface" ]]; then
        [[ -z $current ]] || { err "迁移目标身份不唯一"; return 1; }
        current="$ip"
      fi
    done < <(scan_all_radars "$iface")
    if [[ $current == "$new_lidar" ]]; then
      persist_migrated_network "$iface" "$old_ip" "$new_host" "$new_lidar" "$serial" || return 1
    elif [[ $current == "$old_ip" ]]; then
      migration_transaction "$iface" "$old_ip" "$serial" "$dev" "$new_sub" "$new_host" "$new_lidar" || return 1
    else
      err "未发现迁移记录中的雷达，请检查连接后重试（记录已保留）"; return 1
    fi
  fi
  HOST_IFACE="$iface"; HOST_IP="$new_host"; HOST_CIDR="$new_host/24"
  LIDAR_IP="$new_lidar"; LIDAR_SN="$serial"; LIDAR_IFACE="$iface"; SUBNET="$new_sub"
  LIDAR_MODEL="$(model_name "$dev")"
}

migration_transaction() ( # isolate temporary-file cleanup from the installer EXIT trap
  local iface="$1" old_ip="$2" serial="$3" dev="$4" new_sub="$5" new_host="$6" new_lidar="$7"
  local old_sub="${old_ip%.*}"
  local dir old_host="" cidr candidate rc old_added=false route_added=false new_added=false write_started=false complete=false
  local conn="" prior=""
  command -v nmcli >/dev/null && command -v arping >/dev/null || {
    err "自动迁移需要 NetworkManager/nmcli 和 arping"; return 1;
  }
  livox_ok || { err "缺少支持 MID360L 的 Livox-SDK2，不能写入雷达 IP"; return 1; }
  if [[ -n $(ss -H -lun '( sport = :56000 or sport = :56101 or sport = :56201 or sport = :56301 or sport = :56401 or sport = :56501 )') ]]; then
    err "Livox UDP 端口已占用，请先停止雷达驱动或其他 SDK 程序"; return 1
  fi
  dir="$(mktemp -d)" || return 1
  transaction_cleanup() {
    # Before sending a write, remove only temporary state created by this transaction.
    if ! $complete && ! $write_started; then
      err "本次尚未向雷达写入新 IP，原地址为 $old_ip"
      if $route_added; then run_root ip route del "$old_ip/32" dev "$iface" >/dev/null 2>&1 || true; fi
      if $old_added; then run_root ip addr del "$old_host/32" dev "$iface" >/dev/null 2>&1 || true; fi
      if $new_added; then run_root ip addr del "$new_host/24" dev "$iface" >/dev/null 2>&1 || true; fi
      restore_lidar_connection "$iface" "$conn" "$prior"
    elif ! $complete; then
      err "迁移未完成：雷达可能位于 $old_ip 或 $new_lidar（SN $serial）。"
      err "保留 $iface 上的临时地址以便恢复；检查雷达/重启后重新运行脚本。未写入 ROS 配置。"
    fi
    rm -rf -- "$dir"
  }
  trap transaction_cleanup EXIT
  if [[ $old_ip != "$new_lidar" ]]; then
    build_lidar_ip_setter "$dir" || return 1
  fi
  prepare_lidar_connection "$iface" "$new_host" conn prior || return 1
  # 雷达已在目标地址时只修正有线主机，不执行 SDK 写入或重启。
  if [[ $old_ip == "$new_lidar" ]]; then
    if ! ip -4 -o addr show dev "$iface" | awk '{print $4}' | grep -Fxq "$new_host/24"; then
      run_root arping -D -q -c 2 -w 2 -I "$iface" "$new_host" || {
        err "目标主机地址 $new_host 已占用或 ARP 检查失败"; return 1
      }
      run_root ip addr add "$new_host/24" dev "$iface" || return 1
      new_added=true
    fi
    persist_migrated_network "$iface" "$old_ip" "$new_host" "$new_lidar" "$serial" "$conn" || return 1
    complete=true
    return 0
  fi
  while read -r cidr; do
    if [[ ${cidr%/*} == "$old_sub".* && ${cidr%/*} != "$old_ip" ]]; then old_host="${cidr%/*}"; break; fi
  done < <(ip -4 -o addr show dev "$iface" | awk '$3 == "inet" {print $4}')
  if [[ -z $old_host ]]; then
    for candidate in 5 6 250 251 252 253 254; do
      candidate="$old_sub.$candidate"
      [[ $candidate == "$old_ip" || $candidate == "$new_lidar" ]] && continue
      if local_ips | grep -qx "$candidate"; then continue; fi
      rc=0
      run_root arping -D -q -c 2 -w 2 -I "$iface" "$candidate" || rc=$?
      if (( rc == 0 )); then old_host="$candidate"; break; fi
      (( rc == 1 )) || { err "ARP 地址检查失败"; return 1; }
    done
    [[ -n $old_host ]] || { err "旧网段没有可用的临时主机地址"; return 1; }
    run_root ip addr add "$old_host/32" dev "$iface" || return 1
    old_added=true
  fi
  # A host route pins only this lidar to Ethernet without stealing Wi-Fi's /24 route.
  local existing_route saved_state=""
  existing_route="$(ip -4 route show exact "$old_ip/32")" || return 1
  if [[ -n $existing_route ]]; then
    [[ ! -f $MIGRATION_STATE ]] || saved_state="$(read_migration_state)" || return 1
    if [[ $saved_state != "$iface|$old_ip|$serial|$dev|$new_sub|$new_host|$new_lidar" \
          || " $existing_route " != *" dev $iface "* || " $existing_route " != *" src $old_host "* ]]; then
      err "已存在不属于本次迁移的 $old_ip/32 路由，停止迁移"; return 1
    fi
  else
    run_root ip route add "$old_ip/32" dev "$iface" src "$old_host" || return 1
    route_added=true
  fi
  for candidate in "$new_host" "$new_lidar"; do
    if [[ $candidate == "$new_host" ]] && ip -4 -o addr show dev "$iface" | awk '{print $4}' | grep -qx "$new_host/24"; then continue; fi
    run_root arping -D -q -c 2 -w 2 -I "$iface" "$candidate" || {
      err "目标地址 $candidate 已占用或 ARP 检查失败"; return 1;
    }
  done
  if ! ip -4 -o addr show dev "$iface" | awk '{print $4}' | grep -qx "$new_host/24"; then
    run_root ip addr add "$new_host/24" dev "$iface" || return 1
    new_added=true
  fi
  python3 - "$dir/config.json" "$dev" "$old_host" "$old_ip" <<'PY_CFG'
import json, sys
path, dev, host, lidar = sys.argv[1:]
ports = {"cmd_data_port": 56100, "push_msg_port": 56200, "point_data_port": 56300,
         "imu_data_port": 56400, "log_data_port": 56500}
host_ports = {k: v + 1 for k, v in ports.items()}
block = {"9": "MID360", "35": "Mid360s", "41": "Mid360l"}[dev]
# SDK host_net_info.lidar_ip restricts initialization to this device as well as the callback.
host_info = [dict(host_ip=host, lidar_ip=[lidar], **host_ports)]
with open(path, "w") as output:
    json.dump({block: {"lidar_net_info": ports, "host_net_info": host_info},
               "lidar_configs": [{"ip": lidar, "pcl_data_type": 1, "pattern_mode": 0}]}, output)
PY_CFG
  [[ $? == 0 ]] || return 1
  save_migration_state "$iface" "$old_ip" "$serial" "$dev" "$new_sub" "$new_host" "$new_lidar" || return 1
  write_started=true
  "$dir/set_ip" "$dir/config.json" "$old_ip" "$serial" "$new_lidar" "$new_sub.1" || return 1
  persist_migrated_network "$iface" "$old_ip" "$new_host" "$new_lidar" "$serial" "$conn" || return 1
  complete=true
)

migrate_lidar_network() { # 已确认的目标雷达 IP 和有线主机 IP
  local new_lidar="$1" new_host="$2" new_sub="${1%.*}" ip dev sn iface
  local -a matches=()
  act "雷达 $LIDAR_IP → $new_lidar，有线主机 → $new_host/24"
  if $DRY_RUN; then
    info "[dry-run] 校验雷达身份 → SDK 写入/重启 → 验证新地址 → nmcli 持久化有线连接"
  else
    ensure_sudo
    while IFS='|' read -r ip dev sn iface; do
      [[ $ip == "$LIDAR_IP" ]] && matches+=("$ip|$dev|$sn|$iface")
    done < <(scan_all_radars)
    (( ${#matches[@]} == 1 )) || { err "无法唯一确认 $LIDAR_IP 对应的雷达/有线接口，停止自动迁移"; return 1; }
    IFS='|' read -r ip dev sn iface <<<"${matches[0]}"
    if [[ -z $sn || $sn != "$LIDAR_SN" || $iface != "$LIDAR_IFACE" || $dev != "$LIDAR_DEV_TYPE" ]]; then
      err "雷达身份或网卡已变化，取消迁移"
      return 1
    fi
    [[ $dev == 35 || $dev == 9 || $dev == 41 ]] || { err "自动迁移仅支持 MID360/MID360S/MID360L（检测到 $dev）"; return 1; }
    HOST_IFACE="$iface"; LIDAR_IFACE="$iface"; LIDAR_SN="$sn"; LIDAR_MODEL="$(model_name "$dev")"
    if ! migration_transaction "$iface" "$LIDAR_IP" "$sn" "$dev" "$new_sub" "$new_host" "$new_lidar"; then
      ERRORS+=("雷达/有线 IP 自动迁移失败")
      return 1
    fi
  fi
  HOST_IP="$new_host"; HOST_CIDR="$new_host/24"; LIDAR_IP="$new_lidar"; SUBNET="$new_sub"
  info "迁移目标：雷达 $LIDAR_IP，主机 $HOST_IP（${HOST_IFACE:-待发现的有线接口}）"
}

livox_ports_free() { # SDK 发现/控制要用的 UDP 端口必须空闲
  [[ -z "$(ss -H -lun '( sport = :56000 or sport = :56101 or sport = :56201 or sport = :56301 or sport = :56401 or sport = :56501 )')" ]]
}

private_subnet() { # <a.b.c>：跨网段迁移只允许私有 /24（与迁移记录校验一致）
  python3 -c 'import ipaddress, sys; sys.exit(0 if ipaddress.ip_network(sys.argv[1] + ".0/24").is_private else 1)' "$1"
}

refresh_lidar_identity() { # 按当前 LIDAR_IP 重新扫描，补全 SN / 型号 / 有线网卡
  local ip dev sn iface
  local -a matches=() scan_ifaces=()
  [[ -n ${LIDAR_IFACE:-} ]] && scan_ifaces+=("$LIDAR_IFACE")
  ensure_sudo
  while IFS='|' read -r ip dev sn iface; do
    [[ -n $ip ]] || continue
    [[ $ip == "$LIDAR_IP" ]] && matches+=("$ip|$dev|$sn|$iface")
  done < <(scan_all_radars "${scan_ifaces[@]}")
  if (( ${#matches[@]} != 1 )); then
    warn "无法唯一确认 ${LIDAR_IP} 对应的雷达（匹配 ${#matches[@]} 个）"
    return 1
  fi
  IFS='|' read -r ip dev sn iface <<<"${matches[0]}"
  LIDAR_IFACE="$iface"; LIDAR_SN="$sn"; LIDAR_DEV_TYPE="$dev"
  LIDAR_MODEL="$(model_name "$dev")"
  if [[ $dev != 9 && $dev != 35 && $dev != 41 ]]; then
    warn "自动改 IP 仅支持 MID360/MID360S/MID360L（检测到 dev_type=${dev}）"
    return 1
  fi
  ok "已核验雷达：$(lidar_label "$ip|$dev|$sn")，网卡 ${LIDAR_IFACE}"
}

default_migration_host() { # <新网段前缀> <新雷达IP> → 新网段主机地址
  local new_sub="$1" new_lidar="$2" new_host="$1.5"
  if [[ $new_sub == "${LIDAR_DEFAULT_IP%.*}" ]]; then new_host="$LIDAR_DEFAULT_HOST"; fi
  if [[ -n ${HOST_IP_ARG:-} ]] && valid_ipv4 "$HOST_IP_ARG" \
     && [[ ${HOST_IP_ARG%.*} == "$new_sub" && $HOST_IP_ARG != "$new_lidar" ]]; then
    new_host="$HOST_IP_ARG"
  fi
  [[ $new_host == "$new_lidar" ]] && new_host="$new_sub.6"
  [[ $new_host == "$new_lidar" ]] && new_host="$new_sub.7"
  printf '%s' "$new_host"
}

change_lidar_ip_same_subnet() ( # <iface> <old_ip> <serial> <dev> <new_ip>
  # 同网段改写：只动雷达 IP，主机地址/路由保持不变；SDK 重启后按 SN 验证。
  local iface="$1" old_ip="$2" serial="$3" dev="$4" new_ip="$5"
  local dir host="" cidr candidate rc existing_route
  local added_host=false route_added=false write_started=false complete=false
  livox_ok || {
    err "缺少支持 MID360L 的 Livox-SDK2，不能写入雷达 IP"; return 1;
  }
  livox_ports_free || {
    err "Livox UDP 端口已占用，请先停止雷达驱动或其他 SDK 程序"; return 1;
  }
  dir="$(mktemp -d)" || return 1
  same_subnet_cleanup() {
    # 写雷达前失败只清理本轮临时地址；写后失败则保留，便于确认雷达落在哪个 IP。
    if ! $write_started; then
      if $route_added; then run_root ip route del "$old_ip/32" dev "$iface" >/dev/null 2>&1 || true; fi
      if $added_host; then run_root ip addr del "$host/32" dev "$iface" >/dev/null 2>&1 || true; fi
    elif ! $complete; then
      err "写入未完成：雷达可能位于 ${old_ip} 或 ${new_ip}（SN ${serial}）。"
      err "保留 ${iface} 上的临时地址以便恢复；请确认雷达状态后重试。"
    fi
    rm -rf -- "$dir"
  }
  trap same_subnet_cleanup EXIT
  build_lidar_ip_setter "$dir" || return 1
  while read -r cidr; do
    cidr="${cidr%/*}"
    if [[ $cidr == "$SUBNET".* && $cidr != "$old_ip" && $cidr != "$new_ip" ]]; then
      host="$cidr"; break
    fi
  done < <(ip -4 -o addr show dev "$iface" | awk '$3 == "inet" {print $4}')
  if [[ -z $host ]]; then
    for candidate in 5 6 250 251 252 253 254; do
      candidate="$SUBNET.$candidate"
      [[ $candidate == "$old_ip" || $candidate == "$new_ip" ]] && continue
      if local_ips | grep -qx "$candidate"; then continue; fi
      rc=0
      run_root arping -D -q -c 2 -w 2 -I "$iface" "$candidate" || rc=$?
      if (( rc == 0 )); then host="$candidate"; break; fi
      (( rc == 1 )) || { err "ARP 地址检查失败"; return 1; }
    done
    [[ -n $host ]] || { err "同网段没有可用的临时主机地址"; return 1; }
    run_root ip addr add "$host/32" dev "$iface" || return 1
    added_host=true
  fi
  # 主机路由把去往旧雷达 IP 的流量固定在有线口，避免走 Wi-Fi 的同网段路由。
  existing_route="$(ip -4 route show exact "$old_ip/32")" || return 1
  if [[ -z $existing_route ]]; then
    run_root ip route add "$old_ip/32" dev "$iface" src "$host" || return 1
    route_added=true
  fi
  run_root arping -D -q -c 2 -w 2 -I "$iface" "$new_ip" || {
    err "目标地址 ${new_ip} 已占用或 ARP 检查失败"; return 1;
  }
  python3 - "$dir/config.json" "$dev" "$host" "$old_ip" <<'PY_CFG'
import json, sys
path, dev, host, lidar = sys.argv[1:]
ports = {"cmd_data_port": 56100, "push_msg_port": 56200, "point_data_port": 56300,
         "imu_data_port": 56400, "log_data_port": 56500}
host_ports = {k: v + 1 for k, v in ports.items()}
block = {"9": "MID360", "35": "Mid360s", "41": "Mid360l"}[dev]
host_info = [dict(host_ip=host, lidar_ip=[lidar], **host_ports)]
with open(path, "w") as output:
    json.dump({block: {"lidar_net_info": ports, "host_net_info": host_info},
               "lidar_configs": [{"ip": lidar, "pcl_data_type": 1, "pattern_mode": 0}]}, output)
PY_CFG
  write_started=true
  "$dir/set_ip" "$dir/config.json" "$old_ip" "$serial" "$new_ip" "$SUBNET.1" || return 1
  verify_migrated_lidar "$new_ip" "$serial" "$iface" || return 1
  complete=true
  if $route_added; then run_root ip route del "$old_ip/32" dev "$iface" >/dev/null 2>&1 || true; fi
  if $added_host; then run_root ip addr del "$host/32" dev "$iface" >/dev/null 2>&1 || true; fi
  return 0
)

maybe_change_lidar_ip() { # 侦测到雷达 IP 后询问是否经 SDK 改写
  local target target_sub new_host tries=0
  [[ -n ${LIDAR_IP:-} ]] || return 0
  if ! confirm "是否修改雷达 IP（当前 ${LIDAR_IP}）？" N; then
    info "保持雷达 IP：${LIDAR_IP}"
    return 0
  fi
  while (( tries < 3 )); do
    target="$(ask "请输入新的雷达 IP（当前 ${LIDAR_IP}）: " "")"
    if ! valid_ipv4 "$target"; then
      warn "不是合法的 IPv4：${target:-（空）}"
    elif [[ $target =~ (^|\.)0[0-9] ]]; then
      warn "IP 不能包含前导零：$target"
    elif [[ $target == "$LIDAR_IP" ]]; then
      warn "新 IP 与当前 IP 相同：$target"
    elif [[ ${target##*.} == 0 || ${target##*.} == 255 ]]; then
      warn "不能使用网络地址或广播地址：$target"
    elif local_ips | grep -qx "$target"; then
      warn "新 IP 是本机地址：$target"
    else
      target_sub="$(subnet_of "$target")"
      if [[ $target_sub != "$SUBNET" ]] && ! private_subnet "$target_sub"; then
        warn "跨网段目标必须是私有网段：$target"
      else
        break
      fi
    fi
    target=""; tries=$((tries + 1))
  done
  if [[ -z $target ]]; then
    warn "未获得有效的新雷达 IP，保持 ${LIDAR_IP}"
    return 0
  fi
  target_sub="$(subnet_of "$target")"
  if $DRY_RUN; then
    if [[ $target_sub == "$SUBNET" ]]; then
      info "[dry-run] 通过 SDK 将雷达 ${LIDAR_IP} → ${target}（同网段），重启后按 SN 验证"
    else
      new_host="$(default_migration_host "$target_sub" "$target")"
      info "[dry-run] 通过 SDK 将雷达 ${LIDAR_IP} → ${target}；主机 ${new_host}/24；nmcli 持久化"
      HOST_IP="$new_host"; HOST_CIDR="$new_host/24"
    fi
    LIDAR_IP="$target"; SUBNET="$target_sub"
    return 0
  fi
  ensure_sudo
  if ! refresh_lidar_identity; then
    err "无法确认雷达身份，取消修改并停止部署；雷达 IP 保持 ${LIDAR_IP}"
    return 1
  fi
  if [[ $target_sub == "$SUBNET" ]]; then
    act "同网段修改雷达 IP：${LIDAR_IP} → ${target}"
    if ! change_lidar_ip_same_subnet "$LIDAR_IFACE" "$LIDAR_IP" "$LIDAR_SN" "$LIDAR_DEV_TYPE" "$target"; then
      err "雷达 IP 修改失败，停止部署；仍为 ${LIDAR_IP}"
      return 1
    fi
  else
    new_host="$(default_migration_host "$target_sub" "$target")"
    if [[ -n $(wifi_on_subnet "$target_sub" || true) ]]; then
      warn "新网段 ${target_sub}.0/24 与 Wi-Fi 重叠；按指定 IP 继续，但雷达数据可能走错接口"
    fi
    act "跨网段修改雷达 IP：${LIDAR_IP} → ${target}，主机 ${new_host}/24"
    if ! migration_transaction "$LIDAR_IFACE" "$LIDAR_IP" "$LIDAR_SN" "$LIDAR_DEV_TYPE" \
         "$target_sub" "$new_host" "$target"; then
      err "雷达 IP 迁移未完成，停止部署；请查看上方具体原因"
      return 1
    fi
    HOST_IP="$new_host"; HOST_CIDR="$new_host/24"
  fi
  LIDAR_IP="$target"; SUBNET="$target_sub"
  ok "雷达 IP 已修改：${LIDAR_IP}（SN ${LIDAR_SN}）"
}
