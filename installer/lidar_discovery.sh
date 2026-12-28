#!/usr/bin/env bash
# 由 install.sh 加载：网卡与雷达发现、型号识别及驱动选择。

# ----------------------------------------------------------------------------
# 步骤 3：获取雷达和主机 IP
# ----------------------------------------------------------------------------
is_wired_iface() { # 只认有线以太网：有 device、无 wireless、type=1
  local iif="$1" dir="/sys/class/net/$1"
  [[ -n $iif ]] || return 1
  if [[ -d $dir ]]; then
    [[ -e "$dir/wireless" ]] && return 1
    [[ -e "$dir/device" ]] || return 1
    [[ "$(cat "$dir/type" 2>/dev/null || true)" == "1" ]] || return 1
    return 0
  fi
  # 没有 sysfs 时按命名兜底：en*/eth*
  [[ $iif =~ ^(en|eth) ]]
}

wired_ifaces() { # 注意：pipefail 下循环体必须总是返回 0，否则 sort 管道会整体失败
  local i
  if [[ -d /sys/class/net ]]; then
    for i in /sys/class/net/*; do
      i="$(basename "$i")"
      if is_wired_iface "$i"; then printf '%s\n' "$i"; fi
    done | sort
  else
    { ip -o link show 2>/dev/null | awk -F': ' '{print $2}' | grep -E '^(en|eth)' || true; } | sort -u
  fi
}

iface_state() {
  local st
  st="$(cat "/sys/class/net/$1/operstate" 2>/dev/null || true)"
  case "$st" in
    up) printf 'UP' ;;
    down) printf 'DOWN' ;;
    *) [[ -n $st ]] && printf '%s' "$st" || printf '?' ;;
  esac
}

# 本机所有 IPv4（用于剔除“自己”：广播回环/自 ping 都会命中本机地址）
local_ips() { ip -4 -o addr show 2>/dev/null | awk '$3 == "inet" { sub(/\/.*/, "", $4); print $4 }'; }

is_local_ip() { # <ip>：本机任意网卡的地址都算
  local want="$1" got
  for got in "${LOCAL_IPS[@]}"; do [[ $got == "$want" ]] && return 0; done
  return 1
}

find_host_net() { # 只在有线网卡上找 SUBNET.x；无线上的同网段地址记到 WIRELESS_IGNORED
  local ifc cidr
  WIRELESS_IGNORED=()
  HOST_IFACE=""; HOST_CIDR=""; HOST_IP=""
  while read -r ifc cidr; do
    [[ -n $ifc && -n $cidr ]] || continue
    if is_wired_iface "$ifc"; then
      [[ -n $LIDAR_IFACE && $ifc != "$LIDAR_IFACE" ]] && continue
      HOST_IFACE="$ifc"; HOST_CIDR="$cidr"; HOST_IP="${cidr%/*}"
      return 0
    fi
    if [[ -e "/sys/class/net/$ifc/wireless" ]]; then
      WIRELESS_IGNORED+=("$ifc $cidr")
    fi
  done < <(ip -4 -o addr show 2>/dev/null | awk -v s="$SUBNET." '$4 ~ ("^" s "[0-9]+/") {print $2, $4}')
  return 1
}

json_field() { # <file> <host|lidar>
  python3 - "$1" "$2" <<'PY' 2>/dev/null || true
import json, sys
path, what = sys.argv[1], sys.argv[2]
try:
    d = json.load(open(path))
except Exception:
    sys.exit(0)
if what == "lidar":
    for c in d.get("lidar_configs", []) or []:
        if isinstance(c, dict) and c.get("ip"):
            print(c["ip"]); break
else:
    for block in d.values():
        if not isinstance(block, dict):
            continue
        hni = block.get("host_net_info")
        if isinstance(hni, list):
            for item in hni:
                if isinstance(item, dict) and item.get("host_ip"):
                    print(item["host_ip"]); raise SystemExit
        elif isinstance(hni, dict):
            for k in ("cmd_data_ip", "point_data_ip", "imu_data_ip", "push_msg_ip"):
                if hni.get(k):
                    print(hni[k]); raise SystemExit
PY
}

livox_config_files() {
  local d f model
  local -a names=(MID360s_config.json MID360_config.json)
  if model="$(normalize_lidar_model "${LIDAR_MODEL_ARG:-$LIDAR_MODEL}")"; then
    case "$model" in
      MID-360) names=(MID360_config.json) ;;
      MID-360S) names=(MID360s_config.json) ;;
      MID-360L) names=(MID360l_config.json) ;;
    esac
  fi
  for d in "$WS/src/communication/livox_ros_driver2/config" "$WS/install/livox_ros_driver2/share/livox_ros_driver2/config"; do
    [[ -d $d ]] || continue
    for f in "${names[@]}"; do
      [[ -f "$d/$f" ]] && printf '%s\n' "$d/$f"
    done
  done
}

first_config() {
  local d
  for d in "$WS/src/communication/livox_ros_driver2/config" "$WS/install/livox_ros_driver2/share/livox_ros_driver2/config"; do
    [[ -f "$d/MID360s_config.json" ]] && { printf '%s' "$d/MID360s_config.json"; return 0; }
  done
  return 1
}

ping_one() {
  local -a args=(-c1 -W1 -n)
  if [[ -n ${HOST_IFACE:-} && -n ${HOST_IP:-} ]] \
     && ip -4 -o addr show dev "$HOST_IFACE" 2>/dev/null | grep -q " ${HOST_IP}/"; then
    args+=(-I "$HOST_IFACE")
  fi
  ping "${args[@]}" "$1" >/dev/null 2>&1
}

ask_ipv4() { # ask_ipv4 "提示" <默认值> → 结果放 IP_ANSWER；最多问 3 次后取默认
  local prompt="$1" def="$2" tries=0 ans=""
  while (( tries < 3 )); do
    ans="$(ask "$prompt" "$def")"
    if valid_ipv4 "$ans" && on_subnet "$ans"; then
      IP_ANSWER="$ans"; return 0
    fi
    warn "IP 不合法或不在 ${SUBNET}.0/24：$ans"
    tries=$((tries + 1))
  done
  warn "连续 3 次输入无效，改用默认值 ${def}"
  IP_ANSWER="$def"
}

choose_wired_iface() { # 选一块有线网卡，结果放 CHOSEN_IFACE；没有则返回 1
  local -a ifaces=()
  mapfile -t ifaces < <(wired_ifaces)
  CHOSEN_IFACE=""
  if (( ${#ifaces[@]} == 0 )); then
    warn "没有找到有线网卡（要求：有 device、非 wireless、type=1）"
    return 1
  fi
  if (( ${#ifaces[@]} == 1 )); then
    CHOSEN_IFACE="${ifaces[0]}"
    info "唯一有线网卡：${CHOSEN_IFACE}（$(iface_state "$CHOSEN_IFACE")）"
    return 0
  fi
  info "可选有线网卡："
  local i n=1
  for i in "${ifaces[@]}"; do
    printf '    %d) %s（%s）\n' "$n" "$i" "$(iface_state "$i")"
    n=$((n + 1))
  done
  local pick
  pick="$(ask "请选择连接 MID360 的网卡 [1]: " "1")"
  [[ $pick =~ ^[0-9]+$ ]] && (( pick >= 1 && pick <= ${#ifaces[@]} )) || pick=1
  CHOSEN_IFACE="${ifaces[$((pick - 1))]}"
}

apply_host_address() { # <iface> <ip>：确认后把 ip/24 加到网卡（可选 nmcli 持久化）
  local iface="$1" ip="$2"
  HOST_IFACE="$iface"; HOST_CIDR="${ip}/24"; HOST_IP="$ip"
  if ip -4 -o addr show dev "$iface" 2>/dev/null | awk '{print $4}' | grep -qx "${ip}/24"; then
    ok "地址已存在：${iface}  ${ip}/24（不重复添加）"
    return 0
  fi
  if confirm "是否现在把 ${ip}/24 加到网卡 ${iface}？" Y; then
    run_root ip addr add "${ip}/24" dev "$iface" || warn "添加地址失败（可能已存在）"
    if $DRY_RUN; then
      info "dry-run：不会真正添加地址"
    elif ip -4 -o addr show dev "$iface" 2>/dev/null | awk '{print $4}' | grep -qx "${ip}/24"; then
      ok "主机 IP 已生效：${iface}  ${ip}/24"
    else
      warn "地址尚未出现在 ${iface} 上"
    fi
    if command -v nmcli >/dev/null 2>&1; then
      local conn
      conn="$(nmcli -t -f NAME,DEVICE connection show --active 2>/dev/null | awk -F: -v d="$iface" '$2==d {print $1; exit}')"
      if [[ -n $conn ]] && confirm "是否用 nmcli 持久化到连接「${conn}」？" Y; then
        run_root nmcli connection modify "$conn" +ipv4.addresses "${ip}/24" || warn "nmcli 持久化失败"
      elif [[ -z $conn ]]; then
        info "没有 NetworkManager 活跃连接；重启后会丢失，可用 netplan 自行持久化"
      fi
    fi
  else
    warn "已跳过地址配置；写雷达配置前请确保主机 IP 可用"
    SKIPPED+=("主机地址配置（用户跳过）")
  fi
}

# 从 IPv4 推导 /24 网段前缀（a.b.c）
subnet_of() { local ip="$1"; printf '%s' "${ip%.*}"; }

model_name() { # <dev_type>：Livox-SDK2 的 lidar_type
  case "$1" in
    "") ;;
    1) printf 'MID-40' ;;
    2) printf 'Tele-15' ;;
    3) printf 'Horizon' ;;
    6) printf 'MID-70' ;;
    7) printf 'Avia' ;;
    9) printf 'MID-360' ;;
    10) printf 'Industrial HAP' ;;
    15) printf 'HAP' ;;
    16) printf 'PA' ;;
    35) printf 'MID-360S' ;;
    40) printf 'Avia2' ;;
    41) printf 'MID-360L' ;;
    *) printf '未知型号(dev_type=%s)' "$1" ;;
  esac
}

normalize_lidar_model() { # <型号文本> → MID-360 / MID-360S / MID-360L；无法识别返回 1
  local text="${1^^}"
  text="${text//_/-}"
  case "$text" in
    MID360L|MID-360L|MID-360-L|360L|360-L) printf 'MID-360L' ;;
    MID360S|MID-360S|MID-360-S|360S|360-S) printf 'MID-360S' ;;
    MID360|MID-360|360) printf 'MID-360' ;;
    *) return 1 ;;
  esac
}

lidar_driver_launch_name() { # <MID-360|MID-360S|MID-360L> → Livox 驱动 launch 文件名
  case "$1" in
    MID-360S) printf 'msg_MID360s_launch.py' ;;
    MID-360L) printf 'msg_MID360l_launch.py' ;;
    MID-360) printf 'msg_MID360_launch.py' ;;
    *) return 1 ;;
  esac
}

patch_driver_launch_file() { # <file> <目标 launch 文件名>；输出 CHG/SAME/ERR
  python3 - "$1" "$2" <<'PY_DRIVER_LAUNCH'
import pathlib
import re
import shutil
import sys

path = pathlib.Path(sys.argv[1])
target = sys.argv[2]
pattern = re.compile(r"msg_MID360[sl]?_launch\.py")
try:
    text = path.read_text(encoding="utf-8")
except OSError as exc:
    print(f"ERR 读取失败：{exc}")
    sys.exit(3)
found = sorted(set(pattern.findall(text)))
if not found:
    print("ERR 未找到 msg_MID360*_launch.py 引用")
    sys.exit(4)
if found == [target]:
    print(f"SAME {target}")
    raise SystemExit(0)
backup = path.with_name(path.name + ".bak")
try:
    if not backup.exists():
        shutil.copy2(path, backup)
    path.write_text(pattern.sub(target, text), encoding="utf-8")
except OSError as exc:
    print(f"ERR 写入失败：{exc}")
    sys.exit(5)
print(f"CHG {', '.join(found)} → {target}")
PY_DRIVER_LAUNCH
}

select_driver_launch() {
  local model target f out rc
  local -a files=()

  # 命令行走 --lidar-model 时以它为准；否则用探测到的型号。
  if [[ -n $LIDAR_MODEL_ARG ]]; then
    LIDAR_MODEL="$LIDAR_MODEL_ARG"
  fi
  if [[ -z ${LIDAR_MODEL:-} ]]; then
    skip "雷达型号未知，保留现有驱动 launch（可加 --lidar-model 指定）"
    return 0
  fi
  if ! model="$(normalize_lidar_model "$LIDAR_MODEL")"; then
    warn "无法识别的雷达型号：${LIDAR_MODEL}，保留现有驱动 launch"
    SKIPPED+=("驱动 launch 选择（型号无法识别）")
    return 0
  fi
  LIDAR_MODEL="$model"
  target="$(lidar_driver_launch_name "$model")"
  for f in "${LIDAR_DRIVER_LAUNCH_FILES[@]}"; do
    [[ -f $f ]] && files+=("$f")
  done
  if (( ${#files[@]} == 0 )); then
    warn "没有找到驱动 launch 文件（$WS/src/system/bw_fastlio_nav2/launch）"
    SKIPPED+=("驱动 launch 选择（文件缺失）")
    return 0
  fi

  printf '\n'
  printf '  雷达型号    : %s\n' "$model"
  printf '  驱动 launch : %s\n' "$target"
  for f in "${files[@]}"; do printf '  改写文件    : %s\n' "$f"; done

  if $DRY_RUN; then
    act "[dry-run] 按 ${model} 改写 ${#files[@]} 个 launch 文件中的驱动 launch 名称"
    return 0
  fi
  if ! confirm "是否按雷达型号改写驱动 launch 名称？" Y; then
    warn "已跳过驱动 launch 选择（360、360S 和 360L 的驱动 launch 不同）"
    SKIPPED+=("驱动 launch 选择（用户跳过）")
    return 0
  fi
  for f in "${files[@]}"; do
    rc=0
    out="$(patch_driver_launch_file "$f" "$target")" || rc=$?
    if (( rc == 0 )); then
      case "$out" in
        "SAME "*) skip "已经是 ${target}：$f" ;;
        "CHG "*) ok "${out#CHG }：$f" ;;
      esac
    else
      if [[ $out == "ERR "* ]]; then
        warn "${out#ERR }：$f"
      else
        warn "改写失败（退出码 ${rc}）：$f"
      fi
      ERRORS+=("驱动 launch 改写失败：$f")
    fi
  done
}

lidar_label() { # <ip|dev|sn>：展示用；永远返回 0（会用在 $(...) 里）
  local raw="$1" ip rest dev sn m
  ip="${raw%%|*}"
  dev=""; sn=""
  if [[ $raw == *"|"* ]]; then
    rest="${raw#*|}"; dev="${rest%%|*}"
    if [[ $rest == *"|"* ]]; then sn="${rest#*|}"; sn="${sn%%|*}"; fi
  fi
  m="$(model_name "$dev")"
  if [[ -n $m ]]; then
    printf '%s（%s）' "$ip" "$m"
  else
    printf '%s（未识别）' "$ip"
  fi
  if [[ -n $sn ]]; then printf '，SN %s' "$sn"; fi
  return 0
}

lidar_network_tool() {
  # Linux packet sockets bypass IPv4 route/rp_filter restrictions during discovery.
  python3 - "$@" <<'PY_NET'
import binascii
import concurrent.futures
import ipaddress
import itertools
import json
import pathlib
import secrets
import socket
import struct
import subprocess
import sys
import time
import zlib


def choose_subnet(addresses, routes, preferred, iface):
    standard = ipaddress.ip_network(preferred + ".0/24")
    occupied = []
    for interface in addresses:
        for addr in interface.get("addr_info", []):
            if addr.get("family") == "inet":
                net = ipaddress.ip_network(
                    "%s/%s" % (addr["local"], addr["prefixlen"]), strict=False)
                # 雷达专用接口已有的 /24 及其内核直连路由可以复用。
                if interface.get("ifname") == iface and net == standard:
                    continue
                occupied.append(net)
    for route in routes:
        dst = route.get("dst", "default")
        if dst in ("default", "0.0.0.0/0"):
            if route.get("dev") == iface:
                raise ValueError("雷达网卡承担默认路由，请先配置专用有线网口")
            continue
        net = ipaddress.ip_network(dst, strict=False)
        if (route.get("dev") == iface and route.get("protocol") == "kernel"
                and net.subnet_of(standard) and not route.get("gateway")):
            continue
        occupied.append(net)
    candidates = itertools.chain(
        (str(standard),),
        ("192.168.%d.0/24" % n for n in itertools.chain(range(10, 255), range(2, 10), [0, 255])),
        ("172.%d.%d.0/24" % (a, b) for a in range(16, 32) for b in range(256)),
        ("10.%d.%d.0/24" % (a, b) for a in range(256) for b in range(256)))
    for candidate in candidates:
        net = ipaddress.ip_network(candidate)
        if not any(net.overlaps(other) for other in occupied):
            return str(net.network_address).rsplit(".", 1)[0]
    raise ValueError("No unused private /24 subnet; check VPN and interface routes")


def search_packet(seq):
    header = struct.pack("<BBHIHBB6s", 0xAA, 0, 24, seq, 0, 0, 0, b"\0" * 6)
    return header + struct.pack("<HI", binascii.crc_hqx(header, 0xFFFF), 0)


def decode_reply(data, seq):
    if len(data) < 48 or data[:2] != b"\xaa\x00":
        return None
    size, received_seq, cmd, kind, sender = struct.unpack_from("<HIHBB", data, 2)
    if size != len(data) or (received_seq, cmd, kind, sender) != (seq, 0, 1, 1):
        return None
    crc16, crc32 = struct.unpack_from("<HI", data, 18)
    if crc16 != binascii.crc_hqx(data[:18], 0xFFFF) or crc32 != zlib.crc32(data[24:]):
        return None
    if data[24] != 0:
        return None
    address = ipaddress.ip_address(data[42:46])
    if address.is_unspecified or address.is_multicast or address.is_loopback:
        return None
    sn = data[26:42].split(b"\0", 1)[0]
    if not sn or not all(33 <= c <= 126 and c != 124 for c in sn):
        return None
    return str(address), data[25], sn.decode("ascii")


def checksum(data):
    total = sum(struct.unpack("!%dH" % (len(data) // 2), data))
    while total >> 16:
        total = (total & 0xFFFF) + (total >> 16)
    return (~total) & 0xFFFF


def udp_payload(frame, port):
    if len(frame) < 42 or frame[12:14] != b"\x08\x00":
        return None
    ip = frame[14:]
    ihl = (ip[0] & 15) * 4
    if ip[0] >> 4 != 4 or ihl < 20 or ip[9] != 17 or len(ip) < ihl + 8:
        return None
    if struct.unpack_from("!H", ip, 6)[0] & 0x3FFF:
        return None  # Discovery packets must not be fragmented.
    total = struct.unpack_from("!H", ip, 2)[0]
    src, dst, size = struct.unpack_from("!HHH", ip, ihl)
    if dst != port or size < 8 or ihl + size > total or total > len(ip):
        return None
    return ip[ihl + 8:ihl + size]


def discover_interface(iface, timeout, port):
    mac = bytes.fromhex(pathlib.Path("/sys/class/net", iface, "address").read_text().strip().replace(":", ""))
    addresses = json.loads(subprocess.check_output(["ip", "-j", "-4", "addr", "show", "dev", iface]))
    source = next((a["local"] for i in addresses for a in i.get("addr_info", [])
                   if a.get("family") == "inet"), "0.0.0.0")
    seq = secrets.randbelow(65536)
    packet = search_packet(seq)
    udp = struct.pack("!HHHH", port, port, len(packet) + 8, 0) + packet
    header = struct.pack("!BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), seq, 0,
                         64, 17, 0, socket.inet_aton(source), b"\xff" * 4)
    header = header[:10] + struct.pack("!H", checksum(header)) + header[12:]
    frame = b"\xff" * 6 + mac + b"\x08\x00" + header + udp
    found = {}
    # A raw socket can receive replies from any subnet, including interfaces without IPv4.
    with socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(0x0800)) as sock:
        sock.bind((iface, 0))
        sock.settimeout(0.15)
        deadline, next_send = time.monotonic() + timeout, 0
        while time.monotonic() < deadline:
            if time.monotonic() >= next_send:
                sock.send(frame)
                next_send = time.monotonic() + 0.5
            try:
                received, addr = sock.recvfrom(65535)
            except socket.timeout:
                continue
            if addr[2] == socket.PACKET_OUTGOING:
                continue
            payload = udp_payload(received, port)
            identity = decode_reply(payload, seq) if payload else None
            if identity:
                found[identity] = (*identity, iface)
    return list(found.values())


def discover_all(ifaces, timeout, port):
    found = []
    if not ifaces:
        return found
    with concurrent.futures.ThreadPoolExecutor(max_workers=min(len(ifaces), 32)) as pool:
        futures = {pool.submit(discover_interface, i, timeout, port): i for i in ifaces}
        for future in concurrent.futures.as_completed(futures):
            try:
                found.extend(future.result())
            except OSError as exc:
                print("Discovery %s: %s" % (futures[future], exc), file=sys.stderr)
    return sorted(set(found))


if __name__ == "__main__":
    try:
        if sys.argv[1] == "plan":
            print(choose_subnet(json.loads(sys.argv[2]), json.loads(sys.argv[3]),
                                sys.argv[4], sys.argv[5]))
        elif sys.argv[1] == "discover":
            for row in discover_all(sys.argv[4:], float(sys.argv[2]), int(sys.argv[3])):
                print("|".join(map(str, row)))
        else:
            raise ValueError("Unknown network operation")
    except (OSError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        sys.exit(1)
PY_NET
}

scan_all_radars() {
  local -a ifaces=()
  if (( $# )); then ifaces=("$@"); else mapfile -t ifaces < <(wired_ifaces); fi
  (( ${#ifaces[@]} )) || return 0
  if $DRY_RUN; then
    info "[dry-run] 并行发现有线接口：${ifaces[*]}（任意 IPv4 网段）" >&2
    return 0
  fi
  # Functions cannot be passed to sudo; execute only the embedded read-only discovery helper.
  if [[ $EUID -eq 0 ]]; then
    lidar_network_tool discover "${LIDAR_UDP_TIMEOUT:-3}" "$LIDAR_UDP_PORT" "${ifaces[@]}"
  else
    sudo bash -c "$(declare -f lidar_network_tool); lidar_network_tool \"\$@\"" bash \
      discover "${LIDAR_UDP_TIMEOUT:-3}" "$LIDAR_UDP_PORT" "${ifaces[@]}"
  fi
}
