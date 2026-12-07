#!/usr/bin/env python3
"""Restore pinned original visuals from this description repository's Release."""
from pathlib import Path
import hashlib, json, subprocess, tarfile, tempfile
ROOT=Path(__file__).resolve().parent

def main():
    manifest=json.loads((ROOT/'VISUAL_ASSETS.json').read_text())
    target=ROOT/'mantis25_light_description/meshes/visual'
    target.mkdir(parents=True,exist_ok=True)
    if all((target/f['name']).is_file() and hashlib.sha256((target/f['name']).read_bytes()).hexdigest()==f['sha256'] for f in manifest['files']):
        print('Original visual assets already verified'); return
    with tempfile.TemporaryDirectory(prefix='mantis25-v5-',dir=ROOT) as work:
        subprocess.run(['gh','release','download',manifest['release'],'--repo',manifest['repository'],'--pattern',manifest['asset'],'--dir',work],check=True)
        archive=Path(work)/manifest['asset']
        assert archive.stat().st_size==manifest['archive_size']
        assert hashlib.sha256(archive.read_bytes()).hexdigest()==manifest['archive_sha256']
        with tarfile.open(archive) as tar:
            members={m.name:m for m in tar.getmembers()}
            for f in manifest['files']:
                member=members[f['archive_path']]
                assert member.isfile()
                stream=tar.extractfile(member); assert stream is not None
                data=stream.read()
                assert len(data)==f['size'] and hashlib.sha256(data).hexdigest()==f['sha256']
                destination=target/f['name']
                assert destination.parent==target
                if destination.exists():
                    assert hashlib.sha256(destination.read_bytes()).hexdigest()==f['sha256'], 'Refusing to overwrite divergent mesh'
                else:
                    with destination.open('xb') as out: out.write(data)
    print('Restored and verified all original visual assets')

if __name__=='__main__': main()
