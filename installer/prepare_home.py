"""首次部署导航工作空间。用机器人运行用户复制到其主目录，保留原工作空间。"""
import fcntl
import json
import os
from pathlib import Path
import shutil
import subprocess


SOURCE = Path(__file__).resolve().parents[1]
TARGET = Path.home() / 'bw_nav'


def rebase_manifest(source: Path, target: Path) -> None:
    manifest = target / 'maps/map_sources_bwnav.json'
    if manifest.is_symlink():
        raise SystemExit('地图清单为软链接，请检查实际来源')
    if not manifest.is_file():
        return
    data = json.loads(manifest.read_text(encoding='utf-8'))
    for role, value in data.items():
        if isinstance(value, str) and Path(value).is_relative_to(source / 'maps'):
            data[role] = str(target / Path(value).relative_to(source))
    manifest.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n', encoding='utf-8')


def copy_workspace(source: Path, target: Path) -> None:
    # 排除旧的绝对构建路径、运行中的套接字及本机缓存。保留离线依赖 .nav-deps。
    excludes = ('/.git', '/build', '/install', '/log', '/.nav-backups', '/.cache',
                '__pycache__', '*.bak', '*.bak-*', '/maps/.mapping*.lock', '/maps/.mapping.sock')
    subprocess.run(['rsync', '-rltp', '--chmod=Du+rwx',
                    *(f'--exclude={item}' for item in excludes),
                    f'{source}/', f'{target}/'], check=True)
    target.chmod(0o755)
    (target / 'maps').mkdir(exist_ok=True, mode=0o750)
    (target / 'log').mkdir(mode=0o750)
    rebase_manifest(source, target)


def main() -> None:
    if os.geteuid() == 0:
        raise SystemExit('请使用机器人运行用户执行，不要使用 sudo')
    if TARGET.exists() or TARGET.is_symlink():
        raise SystemExit(f'目标 {TARGET} 已存在，拒绝覆盖。请在该目录内更新和编译')
    if not shutil.which('rsync'):
        raise SystemExit('请先安装 rsync')
    maps = SOURCE / 'maps'
    if maps.is_symlink() or (maps / 'map_sources_bwnav.json').is_symlink():
        raise SystemExit('maps 或地图清单为软链接，请先确认地图实际存储目录')
    if maps.exists():
        lock = (maps / '.mapping.lock').open('a')
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit('正在建图，请结束后再迁移') from None
    # 并发执行时只有创建成功的进程可以继续复制。
    TARGET.mkdir(mode=0o755)
    copy_workspace(SOURCE, TARGET)
    print(f'已复制到 {TARGET}。请进入新目录执行 ./install.sh 或 ./install.sh --build-only')


if __name__ == '__main__':
    main()
