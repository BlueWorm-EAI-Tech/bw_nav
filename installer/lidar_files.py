"""安装步骤 4：比较、备份并校验 Livox 配置和驱动引用。"""
import argparse
import ast
import ipaddress
import json
import os
from pathlib import Path
import re
import stat
import sys
import tempfile
import time


MODELS = {"MID-360": "MID360", "MID-360S": "MID360s", "MID-360L": "MID360l"}
LAUNCH = re.compile(r"msg_MID360[sl]?_launch\.py")
HOST_KEYS = ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip")


def update_json(original, model, host_ip, lidar_ip):
    data = json.loads(original)
    if not isinstance(data, dict):
        raise ValueError("配置根节点应为对象")
    configs = data.get("lidar_configs")
    if not isinstance(configs, list) or len(configs) != 1 or not isinstance(configs[0], dict):
        raise ValueError("无法唯一确定 lidar_configs 中的目标雷达，保留原配置")
    fields = [(configs[0], "ip", lidar_ip)]
    if host_ip:
        blocks = [block for name, block in data.items()
                  if name.lower() == model.lower() and isinstance(block, dict)]
        if len(blocks) != 1:
            raise ValueError(f"无法确定 {model} 配置块")
        network = blocks[0].get("host_net_info")
        if isinstance(network, list) and len(network) == 1 and isinstance(network[0], dict):
            fields.append((network[0], "host_ip", host_ip))
        elif isinstance(network, dict):
            fields.extend((network, key, host_ip) for key in HOST_KEYS)
        else:
            raise ValueError("无法唯一确定 host_net_info 中的目标主机")

    changed = False
    for obj, key, value in fields:
        if key not in obj:
            raise ValueError(f"缺少地址字段 {key}")
        if obj[key] != value:
            obj[key] = value
            changed = True
    if not changed:
        return original
    return (json.dumps(data, indent=2, ensure_ascii=False) + "\n").encode("utf-8")


def driver_references(source):
    for node in ast.walk(ast.parse(source)):
        if isinstance(node, ast.Constant) and isinstance(node.value, str):
            name = node.value.rsplit("/", 1)[-1]
            if LAUNCH.fullmatch(name):
                yield node, name


def update_launch(original, model):
    # AST 的列号按 UTF-8 字节计算，只替换实际字符串常量，保留注释和排版。
    lines = original.splitlines(keepends=True)
    target = f"msg_{model}_launch.py"
    refs = list(driver_references(original))
    if not refs:
        raise ValueError("未找到 MID-360 系列驱动 launch 引用")
    # 同一行从右向左替换，避免文件名长度变化影响后续列号。
    for node, name in sorted(refs, key=lambda r: (r[0].lineno, r[0].col_offset), reverse=True):
        if name == target:
            continue
        if node.lineno != node.end_lineno:
            raise ValueError("无法安全修改跨行驱动引用")
        line = lines[node.lineno - 1]
        literal = line[node.col_offset:node.end_col_offset]
        if name.encode() not in literal:
            raise ValueError("无法安全修改拼接的驱动引用")
        lines[node.lineno - 1] = (line[:node.col_offset] + literal.replace(name.encode(), target.encode())
                                  + line[node.end_col_offset:])
    result = b"".join(lines)
    if [name for _, name in driver_references(result)] != [target] * len(refs):
        raise ValueError("驱动引用校验失败")
    return result


def backup_file(path, original):
    # 保留以往备份，尤其不能通过已有的 .bak 软链接写回源文件。
    backup = path.with_name(path.name + ".bak")
    if backup.exists() or backup.is_symlink():
        backup = path.with_name(f"{path.name}.bak-{time.time_ns()}")
    with backup.open("xb") as stream:
        stream.write(original)
    backup.chmod(stat.S_IMODE(path.stat().st_mode))
    if backup.read_bytes() != original:
        raise OSError(f"备份校验失败：{backup}")
    return backup


def replace_file(path, contents):
    previous = path.stat()
    fd, name = tempfile.mkstemp(dir=path.parent, prefix=".livox-")
    tmp = Path(name)
    try:
        with os.fdopen(fd, "wb") as stream:
            stream.write(contents)
        if hasattr(os, "chown") and (tmp.stat().st_uid, tmp.stat().st_gid) != (previous.st_uid, previous.st_gid):
            os.chown(tmp, previous.st_uid, previous.st_gid)
        tmp.chmod(stat.S_IMODE(previous.st_mode))
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)


def sync(root, model, host_ip, lidar_ip, launches, dry_run):
    root = root.resolve()
    targets = {}
    if lidar_ip:
        ipaddress.IPv4Address(lidar_ip)
        if host_ip:
            ipaddress.IPv4Address(host_ip)
            if host_ip == lidar_ip:
                raise ValueError("主机和雷达不能使用同一个 IP")
        for base in ("src/communication/livox_ros_driver2", "install/livox_ros_driver2/share/livox_ros_driver2"):
            path = root / base / "config" / f"{model}_config.json"
            if path.is_file():
                # colcon --symlink-install 下两条路径可能指向同一份源码。
                targets[path.resolve()] = "JSON"
        if not targets:
            raise ValueError(f"找不到 {model}_config.json")
    for path in launches:
        targets[path.resolve(strict=True)] = "LAUNCH"

    # 先验证全部输入，避免某个文件格式错误时只改了一部分。
    changes = {}
    for path, kind in targets.items():
        if not path.is_relative_to(root):
            raise ValueError(f"配置路径超出工作空间：{path}")
        original = path.read_bytes()
        try:
            if kind == "JSON":
                updated = update_json(original, model, host_ip, lidar_ip)
            else:
                updated = update_launch(original, model)
        except (ValueError, SyntaxError) as exc:
            raise ValueError(f"{path}：{exc}") from exc
        if updated != original:
            changes[path] = (original, updated)

    if not changes:
        print("SAME\t配置与驱动引用已一致，跳过写入")
        return
    if dry_run:
        for path in changes:
            print(f"PLAN\t{path}")
        return

    written = []
    try:
        for path, (original, updated) in changes.items():
            if path.read_bytes() != original:
                raise OSError(f"文件已被其他进程修改：{path}")
            backup = backup_file(path, original)
            print(f"BACKUP\t{backup}")
            replace_file(path, updated)
            written.append(path)
            if path.read_bytes() != updated:
                raise OSError(f"回读校验失败：{path}")
    except OSError:
        for path in reversed(written):
            try:
                replace_file(path, changes[path][0])
                if path.read_bytes() != changes[path][0]:
                    raise OSError("回滚校验失败")
                print(f"已恢复：{path}", file=sys.stderr)
            except OSError as exc:
                print(f"恢复失败，请检查备份：{path}：{exc}", file=sys.stderr)
        raise
    for path in written:
        print(f"{targets[path]}\t{path}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--dry-run", action="store_true")
    parser.add_argument("root", type=Path)
    parser.add_argument("model", choices=MODELS)
    parser.add_argument("host_ip")
    parser.add_argument("lidar_ip")
    parser.add_argument("launches", nargs="+", type=Path)
    args = parser.parse_args()
    try:
        sync(args.root, MODELS[args.model], args.host_ip, args.lidar_ip, args.launches, args.dry_run)
    except (OSError, ValueError, SyntaxError, RuntimeError) as exc:
        sys.exit(f"雷达配置同步失败：{exc}")


if __name__ == "__main__":
    main()
