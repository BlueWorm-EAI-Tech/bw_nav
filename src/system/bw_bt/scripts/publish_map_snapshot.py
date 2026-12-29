#!/usr/bin/env python3
"""发布完整且不可变的宿主地图快照；--activate 指定导航实际加载的快照。"""
import argparse
from hashlib import sha256
import json
import math
import os
from pathlib import Path
import shutil
import tempfile

from PIL import Image
import yaml

FILES = {'display':'display.png', 'navigation':'navigation.pgm', 'navigation_yaml':'navigation.yaml',
         'relocalization':'relocalization.pgm', 'relocalization_yaml':'relocalization.yaml', 'cloud':'localization.pcd'}


def digest(path):
    value = sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024*1024), b''): value.update(block)
    return value.hexdigest()


def atomic_json(path, value):
    descriptor, temporary = tempfile.mkstemp(prefix='.publish-', dir=path.parent)
    try:
        with os.fdopen(descriptor, 'w', encoding='utf-8') as stream:
            os.chmod(temporary, 0o644)
            json.dump(value, stream, ensure_ascii=False); stream.flush(); os.fsync(stream.fileno())
        os.replace(temporary, path)
        if os.name == 'posix':
            folder = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(folder)
            finally:
                os.close(folder)
    finally:
        if os.path.exists(temporary): os.unlink(temporary)


def map_geometry(root, role):
    data = yaml.safe_load((root/FILES[role+'_yaml']).read_text())
    r, origin = data['resolution'], data['origin']
    if (type(r) not in (int,float) or not math.isfinite(r) or r <= 0
            or len(origin) != 3 or not all(math.isfinite(v) for v in origin) or abs(origin[2]) > 1e-8
            or data.get('negate') not in (0,1) or data.get('mode','trinary') != 'trinary'
            or not 0 <= data['free_thresh'] < data['occupied_thresh'] <= 1):
        raise ValueError('地图YAML参数无效')
    with Image.open(root/FILES[role]) as picture:
        if picture.format != 'PPM' or picture.mode != 'L' or picture.width*picture.height > 16_000_000:
            raise ValueError('快照发布要求8位PGM导航地图')
        width, height = picture.size
        pixels = picture.tobytes()
    cells = pixels.translate(bytes(100 if (gray/255 if data['negate'] else (255-gray)/255) > data['occupied_thresh']
                                  else 0 if (gray/255 if data['negate'] else (255-gray)/255) < data['free_thresh']
                                  else 255 for gray in range(256)))
    fingerprint = sha256(b''.join(cells[row*width:(row+1)*width] for row in range(height-1,-1,-1))).hexdigest()
    return dict(width=width,height=height,resolution=float(r),origin=list(map(float,origin))), fingerprint


def publish(source, root, activate=False):
    if not isinstance(source, dict) or not set(FILES)-{'display'} <= set(source) <= set(FILES)|{'planning_zones'}:
        raise ValueError('来源JSON必须包含完整地图文件角色')
    root = Path(root).expanduser().resolve(); releases = root/'releases'
    releases.mkdir(parents=True, exist_ok=True)
    paths = {role:Path(value).expanduser().resolve(strict=True) for role,value in source.items()}
    signatures = {role:(p.stat().st_size,p.stat().st_mtime_ns,p.stat().st_ctime_ns) for role,p in paths.items()}
    with tempfile.TemporaryDirectory(prefix='.snapshot-', dir=releases) as temporary:
        folder = Path(temporary)
        for role, name in FILES.items():
            if role == 'display' and role not in paths: continue
            path = paths[role]
            if not path.is_file(): raise ValueError('地图角色不是文件：'+role)
            if role.endswith('_yaml'):
                value = yaml.safe_load(path.read_text()); value['image'] = FILES[role.removesuffix('_yaml')]
                (folder/name).write_text(yaml.safe_dump(value), encoding='utf-8')
            else: shutil.copyfile(path,folder/name)
        geometry, occupancy = map_geometry(folder,'navigation'); map_geometry(folder,'relocalization')
        if 'display' not in paths:
            with Image.open(folder/'navigation.pgm') as image: image.save(folder/'display.png')
        with Image.open(folder/'display.png') as image:
            if image.format != 'PNG' or image.size != (geometry['width'],geometry['height']):
                raise ValueError('展示PNG必须与导航地图同尺寸')
        with (folder/'localization.pcd').open('rb') as stream:
            header = stream.read(16384)
            if b'FIELDS' not in header or b'DATA ' not in header: raise ValueError('定位PCD格式无效')
        names = dict(FILES)
        zones = paths.get('planning_zones')
        if zones is None:
            if paths['navigation_yaml'].with_suffix('.planning_zones.yaml').exists():
                raise ValueError('请在来源JSON显式配置planning_zones以纳入禁行区快照')
        else:
            names['planning_zones'] = 'navigation.planning_zones.yaml'
            shutil.copyfile(zones,folder/names['planning_zones'])
        for role,p in paths.items():
            if signatures[role] != (p.stat().st_size,p.stat().st_mtime_ns,p.stat().st_ctime_ns):
                raise ValueError('地图来源在发布期间发生变化，请完成建图保存后重试')
        value = dict(files={role:dict(path=name,size=(folder/name).stat().st_size,sha256=digest(folder/name))
                                 for role,name in names.items()},geometry=geometry,occupancy_digest=occupancy)
        identity = sha256(json.dumps(value,sort_keys=True,separators=(',',':')).encode()).hexdigest()
        value.update(protocol=1,snapshot_id=identity)
        atomic_json(folder/'source-manifest.json',value)
        destination = releases/identity
        if destination.exists():
            if destination.is_symlink() or json.loads((destination/'source-manifest.json').read_text()) != value:
                raise ValueError('已有快照目录内容冲突')
            for role,name in names.items():
                if digest(destination/name) != value['files'][role]['sha256']: raise ValueError('已有快照已损坏')
        else:
            folder.chmod(0o755)
            os.rename(folder,destination)
        atomic_json(root/'current.json',dict(protocol=1,snapshot_id=identity))
        if activate: atomic_json(root/'active.json',dict(protocol=1,snapshot_id=identity))
        return value


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',required=True,help='文件角色路径JSON；display可省略并从导航PGM生成')
    parser.add_argument('--root',required=True)
    parser.add_argument('--activate',action='store_true',help='确认实际加载该快照；bw_bt仍核对真实/map')
    args=parser.parse_args()
    value=publish(json.loads(Path(args.source).read_text()),args.root,args.activate)
    print(value['snapshot_id'])


if __name__ == '__main__': main()
