"""Controlled map promotion. DDS supplies identifiers only, never paths or commands."""
from hashlib import sha256
import json
import os
from pathlib import Path
import re
import subprocess
import time
from uuid import UUID

from publish_map_snapshot import atomic_json, digest, publish


NATIVE = dict(navigation='mid360_pgo_csf.pgm', navigation_yaml='mid360_pgo_csf.yaml',
              relocalization='mid360_pgo_bbs.pgm', relocalization_yaml='mid360_pgo_bbs.yaml',
              cloud='map_consistent.pcd', display='mid360_pgo_csf_annotated.png')
ZONES = 'mid360_pgo_csf.planning_zones.yaml'


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def restart():
    subprocess.run(['/usr/bin/systemctl', '--user', 'restart', 'bw-patrol-navigation.service'],
                   check=True, timeout=45)


def verify(root, request):
    folder = root / 'downloads' / 'releases' / str(UUID(request['version_uid']))
    if folder.resolve() != folder or (folder/'native').is_symlink():
        raise ValueError('地图路径不合法')
    bundle = read(folder/'bundle.json')
    if any(bundle[k] != request[k] for k in ('version_uid', 'map_uid', 'version')):
        raise ValueError('地图版本不一致')
    if not request['sha256'] == bundle['archive_sha256'] == digest(folder/'map.zip'):
        raise ValueError('下发包校验失败')
    source = dict(NATIVE)
    if ZONES in bundle['files'] or (folder/'native'/ZONES).exists():
        source['planning_zones'] = ZONES
    for role, name in source.items():
        path = folder/'native'/name
        if path.is_symlink() or not path.is_file() or digest(path) != bundle['files'][name]['sha256']:
            raise ValueError('地图文件已被修改: ' + name)
        source[role] = path
    snapshot = publish(source, root/'snapshots')
    return dict(snapshot_id=snapshot['snapshot_id'], version_uid=bundle['version_uid'],
                map_uid=bundle['map_uid'], version=bundle['version'], sha256=request['sha256'])


class MapSwitch:
    def __init__(self, root, start=restart):
        self.root = Path(root).expanduser().resolve()
        self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.start = start
        self.journal = self.root/'switch.json'
        self.active = self.root/'navigation.json'

    def manifest(self, record):
        key = record['snapshot_id']
        if not re.fullmatch('[0-9a-f]{64}', key):
            raise ValueError('快照标识不合法')
        folder = self.root/'snapshots'/'releases'/key
        data = read(folder/'source-manifest.json')
        content = {k: data[k] for k in ('files','geometry','occupancy_digest')}
        if sha256(json.dumps(content, sort_keys=True, separators=(',', ':')).encode()).hexdigest() != key:
            raise ValueError('快照清单损坏')
        for item in data['files'].values():
            path = folder/item['path']
            if path.resolve().parent != folder or digest(path) != item['sha256']:
                raise ValueError('快照文件损坏')
        return data

    def select(self, record):
        self.manifest(record)
        target = self.root/'snapshots'/'releases'/record['snapshot_id']
        tmp = self.root/'.navigation-next'
        tmp.unlink(missing_ok=True)
        tmp.symlink_to(target, target_is_directory=True)
        os.replace(tmp, self.root/'navigation')
        if os.name == 'posix':
            descriptor = os.open(self.root, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)
        self.start()

    def commit(self, record):
        pointer = dict(protocol=1, snapshot_id=record['snapshot_id'])
        for name in ('current.json','active.json'):
            atomic_json(self.root/'snapshots'/name, pointer)
        atomic_json(self.active, record)
        self.journal.unlink(missing_ok=True)

    def recover(self, ready):
        previous = read(self.journal)
        self.select(previous)
        if not ready(previous):
            raise RuntimeError('旧地图恢复未确认，保持闭锁')
        self.commit(previous)
        return previous

    def install(self, request, ready, permitted):
        if self.journal.exists() or not permitted():
            raise ValueError('切换条件不满足')
        previous = read(self.active)
        self.manifest(previous)
        atomic_json(self.journal, previous)
        switched = False
        try:
            candidate = verify(self.root, request)
            if not permitted() or time.time() >= request['expires_unix']:
                raise ValueError('切图已取消或过期')
            switched = True
            self.select(candidate)
            if not ready(candidate) or not permitted() or time.time() >= request['expires_unix']:
                raise ValueError('切图后栅格、定位或控制权未确认')
            self.commit(candidate)
            return candidate
        except Exception:
            if switched:
                self.recover(lambda record: ready(record, rollback=True))
            else:
                self.commit(previous)
            raise


if __name__ == '__main__':
    # Local commissioning only. Run with the navigation service and relay stopped.
    import argparse
    parser = argparse.ArgumentParser()
    parser.add_argument('root')
    parser.add_argument('version_uid', type=UUID)
    parser.add_argument('archive_sha256')
    args = parser.parse_args()
    switch = MapSwitch(args.root, start=lambda: None)
    if switch.active.exists() or switch.journal.exists():
        parser.error('仅可在首次离线初始化使用')
    bundle = read(switch.root/'downloads'/'releases'/str(args.version_uid)/'bundle.json')
    initial = verify(switch.root, dict(bundle, version_uid=str(args.version_uid), sha256=args.archive_sha256))
    switch.select(initial)
    switch.commit(initial)
