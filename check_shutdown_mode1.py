#!/usr/bin/env python3
"""只读观察 SDK -> none 前后的 V3 电源反馈；不调用 ROS，不接触串口。"""
import argparse
from pathlib import Path
import re
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sn', default='BW_H5CH88T2')
    args = parser.parse_args()
    tag = '[' + args.sn + '.mantis_comm_node]'
    stamp = re.compile(r'\[(\d{9,}\.\d+)\]')
    power = re.compile(r'V3 feedback flags: system=0x([a-fA-F0-9]+)')
    switch = re.compile(r"V3 权威控制源:\s*'([^']*)'\s*->\s*'([^']*)'")
    matches = []
    for path in (Path.home() / '.ros/log').glob('component_container_mt_*.log'):
        if time.time() - path.stat().st_mtime > 15:
            continue
        with path.open('rb') as f:
            f.seek(max(0, path.stat().st_size - 65536))
            if tag.encode() in f.read():
                matches.append(path)
    if len(matches) != 1:
        raise SystemExit(f'无法判定：{args.sn} 活跃日志数为 {len(matches)}，需要唯一的 V3 日志。')
    path = matches[0]
    print('只读监测：', path, flush=True)
    print('只读等待 SDK 上电基线；日志约每 5 秒刷新。仅在静止且机构有支撑时测试。', flush=True)
    baseline = samples = 0
    changed = last = None
    started = received = time.monotonic()
    with path.open(encoding='utf-8', errors='replace') as f:
        owner = None
        for line in f:
            if tag in line and (event := switch.search(line)):
                owner = event[2]
        print('最近记录的控制源：', owner or '未知', flush=True)
        start_wall = time.time()
        while time.monotonic() - started < 120:
            line = f.readline()
            if not line:
                if time.monotonic() - received > 15:
                    raise SystemExit('无法判定：15 秒未读到新 V3 记录，请检查日志是否切换。')
                time.sleep(0.05)
                continue
            if tag not in line:
                continue
            event, frame, ts = switch.search(line), power.search(line), stamp.search(line)
            if not ts or not (event or frame):
                continue
            now = float(ts[1])
            if event:
                owner = event[2]
            if now < start_wall:
                continue
            if abs(time.time() - now) > 15 or (last is not None and not 0 <= now-last <= 3):
                raise SystemExit('无法判定：日志时间异常或反馈不连续。')
            if event:
                print(line.strip(), flush=True)
                if changed is None and event.groups() != ('sdk', 'none'):
                    baseline = 0
                    continue
                if changed is not None or event.groups() != ('sdk', 'none') or baseline < 2:
                    raise SystemExit('无法判定：基线不足或控制源变化不符合 sdk → none。')
                changed = now
                continue
            last = now
            received = time.monotonic()
            on = int(frame[1], 16) & 1
            print(f'{now:.3f} system=0x{frame[1]} power={on}', flush=True)
            if changed is None:
                baseline = baseline + 1 if on and owner == 'sdk' else 0
                if baseline == 2:
                    print('上电基线已建立。请现场确认处于 SDK，再由你手动释放到 none。', flush=True)
            else:
                samples += 1
                if not on:
                    raise SystemExit('模式 1 未保持使能：切到 none 后观测到 power=0。')
                if now - changed >= 10 and samples >= 5:
                    print('切到 none 后至少 10 秒的所有采样均为 power=1；不排除采样间短暂掉电。')
                    return
    raise SystemExit('无法判定：120 秒内未获得完整测试序列。')


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit('已停止观察，未发送任何指令。')
