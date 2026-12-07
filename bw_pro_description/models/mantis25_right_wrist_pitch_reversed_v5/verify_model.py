#!/usr/bin/env python3
"""Offline full-tree FK and packaged binary-STL validation; no ROS or hardware."""
from pathlib import Path
import argparse, hashlib, json, struct, xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
ROOT = Path(__file__).resolve().parent
PKG = ROOT / 'mantis25_light_description'
JOINT = 'R_Wrist_Pitch_Joint'
REVISION = 'mantis25_right_wrist_pitch_reversed_v5'

def fk(root, q):
    joints = list(root.findall('joint'))
    children = {j.find('child').get('link') for j in joints}
    roots = {x.get('name') for x in root.findall('link')} - children
    assert len(roots) == 1
    world = {roots.pop(): np.eye(4)}
    while joints:
        advanced = False
        for j in joints[:]:
            parent = j.find('parent').get('link')
            if parent not in world:
                continue
            t = np.eye(4)
            o = j.find('origin')
            if o is not None:
                t[:3,3] = np.fromstring(o.get('xyz','0 0 0'), sep=' ')
                t[:3,:3] = Rotation.from_euler('xyz', np.fromstring(o.get('rpy','0 0 0'),sep=' ')).as_matrix()
            a = j.find('axis')
            axis = np.fromstring(a.get('xyz','1 0 0') if a is not None else '1 0 0',sep=' ')
            value = q.get(j.get('name'),0)
            motion = np.eye(4)
            if j.get('type') in ('revolute','continuous'):
                motion[:3,:3] = Rotation.from_rotvec(axis/np.linalg.norm(axis)*value).as_matrix()
            elif j.get('type') == 'prismatic':
                motion[:3,3] = axis*value
            world[j.find('child').get('link')] = world[parent] @ t @ motion
            joints.remove(j)
            advanced = True
        assert advanced, 'Disconnected or cyclic model'
    return world

def verify():
    old_bytes = (ROOT/'baseline_v4.urdf').read_bytes()
    new_bytes = (PKG/'urdf/Mantis2.5_light_collision.urdf').read_bytes()
    before = b'-0.0464845023913 -0.0451196193935 0.99789949944'
    after = b'0.0464845023913 0.0451196193935 -0.99789949944'
    assert old_bytes.count(before) == 1 and old_bytes.replace(before,after) == new_bytes
    old, new = ET.fromstring(old_bytes), ET.fromstring(new_bytes)
    rng = np.random.default_rng(20261202)
    samples = [{}]
    for angle in [-.562,-.3,-.05,.05,.3,.562]:
        samples.append({JOINT:angle})
    for _ in range(100):
        q = {}
        for j in old.findall('joint'):
            if j.get('type') == 'fixed': continue
            limit = j.find('limit')
            lo, hi = (-1,1) if limit is None else (float(limit.get('lower',-1)),float(limit.get('upper',1)))
            q[j.get('name')] = float(rng.uniform(lo,hi))
        samples.append(q)
    maximum = 0
    comparisons = 0
    for q in samples:
        mapped = dict(q); mapped[JOINT] = -q.get(JOINT,0)
        a,b = fk(old,q),fk(new,mapped)
        assert a.keys() == b.keys()
        for name in a:
            maximum = max(maximum,float(np.max(np.abs(a[name]-b[name])))); comparisons += 1
    assert maximum < 1e-12
    refs = sorted({m.get('filename') for m in new.findall('.//mesh')})
    mesh_hashes = {}
    for uri in refs:
        assert uri.startswith('package://mantis25_light_description/')
        rel = uri.split('mantis25_light_description/',1)[1]
        data = (PKG/rel).read_bytes()
        assert not data.startswith(b'version https://git-lfs')
        count = struct.unpack('<I',data[80:84])[0]
        assert count > 0 and len(data) == 84+50*count, rel
        mesh_hashes[rel] = hashlib.sha256(data).hexdigest()
    return dict(pass_validation=True, model_revision=REVISION, samples=len(samples), link_transform_comparisons=comparisons,max_matrix_error=maximum,tolerance=1e-12,meshes=len(refs),mesh_sha256=mesh_hashes,baseline_sha256=hashlib.sha256(old_bytes).hexdigest(),urdf_sha256=hashlib.sha256(new_bytes).hexdigest(),scope='XML exact one axis replacement; full-tree coordinate equivalence; all referenced STL integrity. No runtime/hardware acceptance.')

if __name__ == '__main__':
    parser=argparse.ArgumentParser(); parser.add_argument('--report',type=Path); args=parser.parse_args()
    report=verify()
    if args.report: args.report.write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k!='mesh_sha256'},indent=2))
