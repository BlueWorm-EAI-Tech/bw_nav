"""宿主机本地建图服务。一个 Unix 连接控制一次固定的 mapping.sh，不开放网络端口。"""
import asyncio
import base64
import fcntl
import json
import os
from pathlib import Path
import signal

ROOT = Path(__file__).resolve().parent
MAPS = ROOT / 'maps'
MAX_IMAGE = 6 * 1024 * 1024
# 代理每 5 秒独立轮询，本机进程失联才回收建图，不等待云端 HTTP。
LOCAL_HEARTBEAT_TIMEOUT = 90


async def send(writer, phase, **fields):
    data = json.dumps(dict(phase=phase, **fields), ensure_ascii=False)
    writer.write(data.encode() + b'\n')
    await asyncio.wait_for(writer.drain(), 15)


async def command(reader, timeout=30):
    data = await asyncio.wait_for(reader.readline(), timeout)
    if not data:
        raise ConnectionError('代理断开')
    return data.rstrip(b'\n')


def preview(path):
    file = Path(path).resolve(strict=True)
    if (file.parent.parent.parent != (MAPS / 'runs').resolve()
            or file.parent.name != 'pgm_v2' or file.name != 'map_preview.png'
            or not 0 < file.stat().st_size <= MAX_IMAGE):
        raise ValueError('预览路径或大小异常')
    return base64.b64encode(file.read_bytes()).decode('ascii')


async def monitor(process, state):
    async for raw in process.stdout:
        line = raw.decode(errors='replace').strip()
        print(line, flush=True)
        if line == 'BW_MAP scanning':
            state['phase'] = 'scanning'
        elif line.startswith('BW_MAP preview '):
            state['png'] = preview(line.removeprefix('BW_MAP preview '))
            state['phase'] = 'preview'
        elif line.startswith('建图失败：'):
            state['error'] = line[:300]
    code = await process.wait()
    if code or state['phase'] != 'saving':
        raise ValueError(state.get('error', '建图进程异常退出，请查看宿主机日志'))
    state['phase'] = 'saved'


async def shutdown(process):
    # launch 使用独立进程组，由 mapping.sh 的 EXIT trap 关闭。前台重建与脚本同组。
    if process.returncode is None:
        try:
            os.killpg(process.pid, signal.SIGTERM)
            await asyncio.wait_for(process.wait(), 70)
        except asyncio.TimeoutError:
            os.killpg(process.pid, signal.SIGKILL)
            await process.wait()
        except ProcessLookupError:
            pass


class Host:
    busy = False

    async def run(self, reader, writer):
        process = await asyncio.create_subprocess_exec(
            'bash', 'mapping.sh', '--web', cwd=ROOT, start_new_session=True,
            stdin=asyncio.subprocess.PIPE, stdout=asyncio.subprocess.PIPE,
            stderr=asyncio.subprocess.STDOUT, limit=1024 * 1024)
        state = {'phase': 'starting'}
        watcher = asyncio.create_task(monitor(process, state))
        try:
            while True:
                if watcher.done():
                    await watcher
                phase = state['phase']
                png = state.pop('png', None)
                await send(writer, phase, **({'png': png} if png else {}))
                if phase == 'saved':
                    return
                action = await command(reader, LOCAL_HEARTBEAT_TIMEOUT)
                if action == b'cancel' and phase != 'saving':
                    await shutdown(process)
                    await send(writer, 'cancelled')
                    return
                if action == b'finish' and phase == 'scanning':
                    state['phase'] = 'processing'
                    process.stdin.write(b'\n')
                elif action == b'confirm' and phase == 'preview':
                    state['phase'] = 'saving'
                    process.stdin.write(b'confirm\n')
                elif action != b'poll':
                    raise ValueError('建图操作与阶段不匹配')
        finally:
            await shutdown(process)
            await asyncio.gather(watcher, return_exceptions=True)

    async def handle(self, reader, writer):
        try:
            if await command(reader) != b'start' or self.busy:
                raise ValueError('本机建图服务忙或启动指令无效')
            self.busy = True
            try:
                await asyncio.wait_for(self.run(reader, writer), 3600)
            finally:
                self.busy = False
        except (ConnectionError, asyncio.TimeoutError):
            pass
        except Exception as exc:
            await send(writer, 'failed', error=str(exc)[:300])
        finally:
            writer.close()


async def main():
    os.umask(0o077)
    MAPS.mkdir(exist_ok=True)
    path = MAPS / '.mapping.sock'
    with (MAPS / '.mapping-service.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if path.is_socket():
            path.unlink()
        server = await asyncio.start_unix_server(Host().handle, path=str(path), limit=128)
        async with server:
            await server.serve_forever()


if __name__ == '__main__':
    asyncio.run(main())
