#!/usr/bin/env bash
# 离线检查真实的连接准备和回滚函数，不调用系统网络命令或 sudo。
set -Eeuo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."
source installer/lidar_migration.sh

old=11111111-1111-4111-8111-111111111111
fresh=22222222-2222-4222-8222-222222222222
calls="$(mktemp)"
trap 'rm -f -- "$calls"' EXIT

act() { :; }
err() { echo "$*" >&2; }
warn() { echo "$*" >&2; }
ip() { :; }
run_root() {
  case "$1" in
    arping) return 0 ;;
    nmcli) shift; nmcli "$@" ;;
    *) return 1 ;;
  esac
}

nmcli() {
  case "$*" in
    "-g GENERAL.CON-UUID device show eth0") echo "$active" ;;
    "-g ipv4.method connection show uuid $old")
      if [[ $scenario == manual ]]; then echo manual; else echo auto; fi ;;
    "connection add save no type ethernet ifname eth0 con-name livox-eth0 "*)
      echo add >> "$calls"
      if [[ " $* " == *" connection.uuid "* ]]; then
        echo '错误：modify connection.uuid 失败：无法更改该属性。' >&2
        return 1
      fi
      case "$scenario" in
        rejected) return 1 ;;
        missing) echo "未返回 UUID" ;;
        ambiguous) echo "$old $fresh" ;;
        reused) echo "Connection 'livox-eth0' ($old) successfully added." ;;
        duplicate)
          echo "同名连接 livox-eth0 ($old) 已存在" >&2
          echo "已成功添加连接 “livox-eth0”（$fresh）。" ;;
        *) echo "Connection 'livox-eth0' ($fresh) successfully added." ;;
      esac ;;
    "connection up uuid $fresh ifname eth0")
      echo up >> "$calls"
      [[ $scenario != activation_failure ]] ;;
    "connection delete uuid $fresh") echo delete >> "$calls" ;;
    "--wait 5 connection up uuid $old ifname eth0") echo restore >> "$calls" ;;
    *) echo "unexpected: $*" >> "$calls"; return 1 ;;
  esac
}

check() {
  local scenario="$1" expected_rc="$2" expected_id="$3" expected_calls="$4"
  local active="${5-$old}" conn="" prior="" rc=0
  : > "$calls"
  prepare_lidar_connection eth0 192.168.10.5 conn prior || rc=$?
  if [[ $rc != "$expected_rc" || $conn != "$expected_id" || $prior != "$active" ||
        $(paste -sd, "$calls") != "$expected_calls" ]]; then
    echo "FAIL $scenario: rc=$rc conn=$conn prior=$prior" >&2
    cat "$calls" >&2
    exit 1
  fi
  echo "PASS $scenario"
}

check success 0 "$fresh" add,up
check disconnected 0 "$fresh" add,up ""
check duplicate 0 "$fresh" add,up
check rejected 1 "" add
check missing 1 "" add
check ambiguous 1 "" add ""
check reused 1 "" add
check activation_failure 1 "" add,up,delete,restore
check activation_failure 1 "" add,up,delete "--"
check manual 0 "$old" ""
