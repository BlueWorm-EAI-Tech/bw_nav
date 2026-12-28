#!/usr/bin/env bash
# 由 install.sh 加载：雷达与主机地址选择、Livox 配置写入。

ask_radar_ip() { # 手动输入雷达 IP；成功设置 LIDAR_IP / SUBNET
  if $ASSUME_YES || [[ ! -t 0 ]]; then return 1; fi
  local ans tries=0
  while (( tries < 3 )); do
    ans="$(ask "请输入雷达 IP: " "")"
    if valid_ipv4 "$ans"; then
      LIDAR_IP="$ans"; SUBNET="$(subnet_of "$ans")"
      return 0
    fi
    warn "不是合法的 IPv4：${ans:-（空）}"
    tries=$((tries + 1))
  done
  return 1
}

choose_host_ip_mode() { # 未发现主机 IP 时选自动/手动；结果放 HOST_IP_MODE
  HOST_IP_MODE=auto
  printf '\n'
  printf '  未发现主机 IP，选择配置方式：\n'
  printf '    1) 自动分配（在 %s.0/24 选一个雷达之外的空闲地址）\n' "$SUBNET"
  printf '    2) 手动输入\n'
  local pick
  pick="$(ask "请选择 [1]: " "1")"
  [[ $pick =~ ^[0-9]+$ ]] || pick=1
  if [[ $pick == 2 ]]; then
    HOST_IP_MODE=manual
  fi
  return 0
}

auto_host_address() { # <iface>：在 SUBNET 内选一个空闲且非雷达地址，结果放 IP_ANSWER
  local iface="$1" local_list candidate octet rc
  local -a candidates=()
  local -A seen=()

  if [[ -z ${SUBNET:-} || -z ${LIDAR_IP:-} ]]; then
    return 1
  fi

  # 雷达 IP 永远排除；常用主机地址优先，再按 2..254 顺序补足。
  local last="${LIDAR_IP##*.}"
  for octet in 5 6 7 49 100 250 251 252 253 254; do
    [[ $octet == "$last" || -n ${seen[$octet]:-} ]] && continue
    seen[$octet]=1; candidates+=("$octet")
  done
  for octet in $(seq 2 254); do
    [[ $octet == "$last" || -n ${seen[$octet]:-} ]] && continue
    candidates+=("$octet")
  done

  local check_arp=true
  if $DRY_RUN; then
    check_arp=false
  elif [[ $(iface_state "$iface") != UP ]]; then
    check_arp=false
    info "网卡 $iface 未启用，自动地址只避开本机地址，未做 ARP 冲突检查"
  elif ! command -v arping >/dev/null 2>&1; then
    warn "缺少 arping（iputils-arping），无法自动检查地址占用"
    return 1
  fi

  local_list=" $(local_ips | tr '\n' ' ') "
  for octet in "${candidates[@]}"; do
    candidate="${SUBNET}.${octet}"
    [[ $local_list == *" $candidate "* ]] && continue
    if $check_arp; then
      rc=0
      run_root arping -D -q -c 2 -w 2 -I "$iface" "$candidate" >/dev/null 2>&1 || rc=$?
      (( rc == 0 )) || {
        (( rc == 1 )) && continue
        warn "ARP 地址检查失败（${candidate}，退出码 ${rc}）"
        return 1
      }
    fi
    IP_ANSWER="$candidate"
    return 0
  done
  return 1
}

ask_host_address() { # 问本机在 SUBNET 的地址；结果放 IP_ANSWER；返回 1 表示跳过
  local def="${HOST_IP_ARG:-}" ans="" tries=0
  while (( tries < 3 )); do
    ans="$(ask "请输入本机 IP${def:+ [默认 ${def}]}: " "$def")"
    if [[ -z $ans ]]; then IP_ANSWER=""; return 1; fi
    if valid_ipv4 "$ans" && on_subnet "$ans"; then IP_ANSWER="$ans"; return 0; fi
    warn "IP 不合法或不在 ${SUBNET}.0/24：$ans"
    tries=$((tries + 1)); def=""
  done
  IP_ANSWER=""
  return 1
}

offer_standard_network() {
  local subnet host target
  # 命令行显式指定、未确认设备身份及无人值守模式都不触发默认写入。
  [[ -z $HOST_IP_ARG && -z $LIDAR_IP_ARG && -n $LIDAR_SN && -n $LIDAR_IFACE ]] || return 0
  if $ASSUME_YES; then return 0; fi
  if ! subnet="$(select_migration_subnet)"; then
    warn "无法确认标准网段可用，跳过默认迁移"
    return 0
  fi
  target="$subnet.${LIDAR_DEFAULT_IP##*.}"
  host="$subnet.${LIDAR_DEFAULT_HOST##*.}"
  if [[ $target != "$LIDAR_DEFAULT_IP" ]]; then
    warn "标准网段 ${LIDAR_DEFAULT_IP%.*}.0/24 与现有地址或路由冲突，备选网段 $subnet.0/24"
  fi
  if [[ $LIDAR_IP == "$target" ]] &&
     ip -4 -o addr show dev "$LIDAR_IFACE" | awk '{print $4}' | grep -Fxq "$host/24"; then
    HOST_IFACE="$LIDAR_IFACE"
    HOST_IP="$host"
    HOST_CIDR="$host/24"
    ok "雷达 $target 和主机 $HOST_CIDR 已符合配置，跳过迁移"
    return 0
  fi
  if [[ $host == "$LIDAR_IP" ]] || local_ips | grep -Fxq "$target"; then
    warn "目标地址与雷达或本机现有地址冲突，请手动选择地址"
    return 0
  fi
  info "专用网口 $LIDAR_IFACE：雷达 $LIDAR_IP → $target，有线主机 → $host/24"
  if confirm "是否应用以上雷达和主机地址？" Y; then
    migrate_lidar_network "$target" "$host" || return 1
  fi
  return 0
}

get_ips() {
  step 3 9 "获取雷达和主机 IP"

  if [[ -f $MIGRATION_STATE ]]; then
    resume_lidar_migration
    return $?
  fi

  # ---- 雷达 IP：先扫描，扫到给候选；扫不到再手动输入 ----
  if [[ -n ${LIDAR_IP_ARG:-} ]]; then
    if ! valid_ipv4 "$LIDAR_IP_ARG"; then
      err "--lidar-ip 不合法：${LIDAR_IP_ARG}"
      ERRORS+=("--lidar-ip 非法")
      return 0
    fi
    LIDAR_IP="$LIDAR_IP_ARG"
    SUBNET="$(subnet_of "$LIDAR_IP")"
    info "雷达 IP（参数）：$LIDAR_IP"
  else
    act "在全部有线接口并行发现雷达（不限制 IP 网段）..."
    local ip
    local -a cand=()
    $DRY_RUN || ensure_sudo
    while IFS= read -r ip; do [[ -n $ip ]] && cand+=("$ip"); done < <(scan_all_radars)
    if (( ${#cand[@]} > 0 )); then
      local c dev
      local pick="${cand[0]}"
      if (( ${#cand[@]} == 1 )); then
        ok "扫描到雷达：$(lidar_label "$pick")"
      else
        info "扫描到 ${#cand[@]} 个设备："
        for c in "${cand[@]}"; do printf '    - %s\n' "$(lidar_label "$c")"; done
        if $ASSUME_YES || [[ ! -t 0 ]]; then
          err "发现多个雷达；请用 --lidar-ip 指定目标，避免自动修改错误设备"
          return 1
        fi
        pick="$(ask "请选择雷达 IP [${cand[0]%%|*}]: " "${cand[0]%%|*}")"
        local picked=""
        for c in "${cand[@]}"; do
          if [[ ${c%%|*} == "$pick" ]]; then picked="$c"; break; fi
        done
        [[ -n $picked ]] || { err "输入的 IP 不在候选列表中，停止部署"; return 1; }
        pick="$picked"
        ok "选择：$(lidar_label "$pick")"
      fi
      LIDAR_IP="${pick%%|*}"
      IFS='|' read -r LIDAR_IP dev LIDAR_SN LIDAR_IFACE <<<"$pick"
      LIDAR_MODEL="$(model_name "$dev")"
      LIDAR_DEV_TYPE="$dev"
      SUBNET="$(subnet_of "$LIDAR_IP")"
    else
      warn "未扫描到雷达"
      if ! ask_radar_ip; then
        SKIPPED+=("雷达 IP（未提供）")
        return 0
      fi
      info "雷达 IP（手动）：$LIDAR_IP"
    fi
  fi

  # 只有实际交互才默认建议迁移。无终端时 ask 会直接取默认值。
  if [[ -t 0 ]] || $DRY_RUN; then
    offer_standard_network || return 1
    [[ -z $HOST_IP ]] || return 0
  fi

  # 用户拒绝默认方案时仍可手动指定目标。
  if ! maybe_change_lidar_ip; then
    return 1
  fi

  # 未采用标准地址时只提示冲突，不再次自动迁移。
  local wifi_hits=""
  if [[ -n $SUBNET ]]; then
    wifi_hits="$(wifi_on_subnet "$SUBNET" || true)"
  fi
  if [[ -n $wifi_hits ]]; then
    printf '\n'
    warn "雷达网段 ${SUBNET}.0/24 与无线网段相同："
    local wifi_ifc wifi_cidr
    while read -r wifi_ifc wifi_cidr; do
      [[ -n $wifi_ifc ]] && printf '    - %s  %s\n' "$wifi_ifc" "$wifi_cidr"
    done <<<"$wifi_hits"
    info "同一网段同时出现在有线和无线网卡上会造成路由冲突，雷达数据可能走错接口。"
    SKIPPED+=("保留当前雷达网段，与 Wi-Fi 网段冲突")
  fi

  # ---- 主机 IP：已有就用；没有就问 ----
  if find_host_net; then
    ok "主机 IP：${HOST_IP}（${HOST_IFACE} ${HOST_CIDR}）"
    return 0
  fi
  if ! choose_wired_iface; then
    warn "没有可用有线网卡，跳过主机 IP"
    SKIPPED+=("主机 IP（没有有线网卡）")
    return 0
  fi

  # 未发现主机 IP：给出数字选项，1 自动分配 / 2 手动输入。
  if [[ -z ${HOST_IP_ARG:-} ]]; then
    choose_host_ip_mode
  else
    HOST_IP_MODE=manual
  fi
  if [[ $HOST_IP_MODE == auto ]]; then
    if auto_host_address "$CHOSEN_IFACE"; then
      ok "自动选择主机 IP：${IP_ANSWER}（雷达 ${LIDAR_IP}）"
      apply_host_address "$CHOSEN_IFACE" "$IP_ANSWER"
      return 0
    fi
    warn "自动选择主机 IP 失败，改为手动输入"
  fi

  if ! ask_host_address; then
    warn "未提供主机 IP，跳过地址配置"
    SKIPPED+=("主机 IP（未提供）")
    return 0
  fi
  apply_host_address "$CHOSEN_IFACE" "$IP_ANSWER"
}

# ----------------------------------------------------------------------------
# 步骤 4：写入 IP 到 Livox 配置
# ----------------------------------------------------------------------------
patch_livox_json() { # <file> <host_ip 可空> <lidar_ip>
  python3 - "$1" "$2" "$3" <<'PY'
import json, sys

path, host_ip, lidar_ip = sys.argv[1], sys.argv[2], sys.argv[3]
try:
    with open(path) as fh:
        data = json.load(fh)
except Exception as exc:                                  # noqa: BLE001
    print(f"ERR 读取失败：{exc}")
    sys.exit(3)

changes = []

def note(where, old, new):
    if old != new:
        changes.append(f"{where}: {old} → {new}")

for block_name, block in data.items():
    if not host_ip or not isinstance(block, dict):
        continue
    hni = block.get("host_net_info")
    if isinstance(hni, list):
        for item in hni:
            if isinstance(item, dict) and item.get("host_ip") is not None:
                note(f"{block_name}.host_net_info.host_ip", item["host_ip"], host_ip)
                item["host_ip"] = host_ip
    elif isinstance(hni, dict):
        for key in ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip"):
            if key in hni:
                note(f"{block_name}.host_net_info.{key}", hni[key], host_ip)
                hni[key] = host_ip

for idx, cfg in enumerate(data.get("lidar_configs", []) or []):
    if isinstance(cfg, dict) and cfg.get("ip"):
        note(f"lidar_configs[{idx}].ip", cfg["ip"], lidar_ip)
        cfg["ip"] = lidar_ip

if changes:
    with open(path, "w") as fh:
        json.dump(data, fh, indent=2, ensure_ascii=False)
        fh.write("\n")
    for c in changes:
        print(f"CHG {c}")
else:
    print("CHG none")
PY
}

apply_config_file() { # <file>
  local f="$1" out rc=0
  if $DRY_RUN; then
    act "[dry-run] 修改 $f（host=${HOST_IP:-不变} lidar=${LIDAR_IP}）"
    return 0
  fi
  if [[ ! -f "${f}.bak" ]]; then
    if [[ -w $f ]]; then cp -a "$f" "${f}.bak"; else run_root cp -a "$f" "${f}.bak"; fi
    info "已备份：${f}.bak"
  fi
  if [[ -w $f ]]; then
    out="$(patch_livox_json "$f" "${HOST_IP:-}" "$LIDAR_IP")" || rc=$?
  else
    local tmp
    tmp="$(mktemp)"
    cp "$f" "$tmp" 2>/dev/null || run_root cp "$f" "$tmp"
    out="$(patch_livox_json "$tmp" "${HOST_IP:-}" "$LIDAR_IP")" || rc=$?
    if (( rc == 0 )); then
      run_root_shell "cat '$tmp' > '$f'"
    fi
    rm -f "$tmp"
  fi
  if (( rc != 0 )); then
    err "写入失败：$f"
    ERRORS+=("Livox 配置写入失败：$f")
    return 0
  fi
  local changed=false
  while IFS= read -r line; do
    [[ -n $line ]] || continue
    case "$line" in
      "CHG none") skip "已经是目标值：$(basename "$f")" ;;
      "CHG "*) ok "${line#CHG }"; changed=true ;;
      "ERR "*) warn "${line#ERR }" ;;
    esac
  done <<<"$out"
  $changed && CONFIG_CHANGED+=("$f")
  return 0
}

write_ip_config() {
  step 4 9 "写入雷达配置（IP + 驱动 launch）"
  local -a files=()
  mapfile -t files < <(livox_config_files)
  if (( ${#files[@]} == 0 )); then
    warn "工作空间里没有找到 Livox 配置（src/communication/livox_ros_driver2/config/）"
    SKIPPED+=("Livox 配置（没有配置文件）")
    return 0
  fi
  if [[ -z ${LIDAR_IP:-} ]]; then
    warn "没有雷达 IP（第 3 步未确定），跳过配置写入"
    SKIPPED+=("Livox 配置写入（没有雷达 IP）")
    return 0
  fi

  act "预览要改动的字段"
  local f
  for f in "${files[@]}"; do
    printf '  %s\n' "$f"
    printf '      host_ip : %s → %s\n' "$(json_field "$f" host)" "${HOST_IP:-（保持不变）}"
    printf '      lidar ip: %s → %s\n' "$(json_field "$f" lidar)" "$LIDAR_IP"
  done

  if ! confirm "是否把以上 IP 写入配置文件？" Y; then
    warn "已跳过配置写入（雷达与主机 IP 不一致时驱动连不上）"
    SKIPPED+=("Livox 配置写入（用户跳过）")
    return 0
  fi

  for f in "${files[@]}"; do
    apply_config_file "$f"
  done
}
