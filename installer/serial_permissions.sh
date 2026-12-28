#!/usr/bin/env bash
# 仅由完整安装的串口配置步骤调用。不要用 newgrp 替换当前安装会话。

setup_dialout() {
  local target uid groups session caller_uid expected_uid
  target="$(id -un)" || return 1
  caller_uid="$(id -u)" || return 1
  expected_uid="$caller_uid"
  if [[ $caller_uid == 0 ]]; then
    target="${SUDO_USER:-}"
    expected_uid="${SUDO_UID:-}"
    if [[ -z $target || -z ${SUDO_UID:-} || $SUDO_UID == 0 ]]; then
      DIALOUT_RESULT="直接以 root 运行，跳过 dialout"
      warn "$DIALOUT_RESULT"
      return 0
    fi
  fi
  uid="$(id -u -- "$target" 2>/dev/null)" || uid=""
  if [[ -z $uid || $uid == 0 || $uid != "$expected_uid" ]]; then
    DIALOUT_RESULT="无法确认非 root 安装用户，跳过 dialout"
    warn "$DIALOUT_RESULT"
    return 0
  fi
  if ! getent group dialout >/dev/null || ! groups="$(id -nG -- "$target")"; then
    DIALOUT_RESULT="无法查询 $target 或 dialout 组"
  elif [[ " $groups " == *" dialout "* ]]; then
    DIALOUT_RESULT="$target 已在 dialout 组"
    session="$(id -nG)"
    if [[ $caller_uid == 0 ]]; then
      DIALOUT_RESULT+="（若原会话未生效，请重新登录）"
    elif [[ " $session " != *" dialout "* ]]; then
      DIALOUT_RESULT+="（当前会话未生效，请重新登录）"
    fi
    ok "$DIALOUT_RESULT"
    return 0
  elif $DRY_RUN; then
    DIALOUT_RESULT="[dry-run] sudo usermod -aG dialout $target"
    act "$DIALOUT_RESULT"
    return 0
  else
    act "将 $target 加入 dialout 组，允许访问该组管理的串口"
    if run_root usermod -aG dialout -- "$target" &&
       groups="$(id -nG -- "$target")" && [[ " $groups " == *" dialout "* ]]; then
      DIALOUT_RESULT="$target 已加入 dialout 组，请重新登录后使用串口"
      ok "$DIALOUT_RESULT"
      return 0
    fi
    DIALOUT_RESULT="$target 加入 dialout 组失败或未通过复查"
  fi
  err "$DIALOUT_RESULT"
  ERRORS+=("$DIALOUT_RESULT")
}
