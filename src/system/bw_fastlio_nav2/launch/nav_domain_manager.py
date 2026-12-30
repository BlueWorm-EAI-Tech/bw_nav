"""Navigation domain leases; no ROS graph or hardware operations on import."""
from contextlib import ExitStack
import fcntl
import os
from pathlib import Path
import secrets


def domain(value):
    n = int(value)
    if not 0 <= n <= 232:
        raise ValueError('ROS domain must be 0..232')
    return n


def local_domains(sn, middleware=None):
    used, owners = set(), set()
    for p in Path('/proc').glob('[0-9]*'):
        try:
            args = (p/'cmdline').read_bytes().decode(errors='replace').split('\0')
            if not args[0]:
                continue
            env = dict(x.split('=', 1) for x in (p/'environ').read_bytes().decode(
                errors='replace').split('\0') if '=' in x)
            n = domain(env.get('ROS_DOMAIN_ID') or 0)
            if 'ROS_DOMAIN_ID' in env or 'ROS_DISTRO' in env:
                used.add(n)
            if (Path(args[0]).name in ('component_container_mt','component_container','mantis_comm_node')
                    and '__ns:=/' + sn in args and ('__node:=system_container' in args
                    or Path(args[0]).name == 'mantis_comm_node')):
                owners.add(n)
                if middleware is not None:
                    middleware.add(env.get('RMW_IMPLEMENTATION') or 'rmw_fastrtps_cpp')
        except (OSError, ValueError):
            continue
    return used, owners


def occupied_ports():
    # DDS well-known ports on this host only. No probing remote domains.
    for table in ('udp', 'udp6'):
        path = Path('/proc/net') / table
        if path.exists():
            for row in path.read_text().splitlines()[1:]:
                port = int(row.split()[1].split(':')[1], 16)
                if 7400 <= port < 32900:
                    yield (port - 7400) // 250


def middleware_for(sn):
    impl = set()
    local_domains(sn, impl)
    if len(impl) > 1:
        raise RuntimeError(f'Ambiguous RMW for {sn}: {impl}')
    rmw = next(iter(impl), 'rmw_cyclonedds_cpp')
    if rmw not in ('rmw_cyclonedds_cpp','rmw_fastrtps_cpp'):
        raise RuntimeError(f'Unsupported external RMW: {rmw}')
    return rmw


def discover(sn, value):
    if value != 'auto':
        return domain(value)
    owners = local_domains(sn)[1]
    if len(owners) > 1:
        raise RuntimeError(f'Ambiguous local providers for {sn}: {owners}')
    return next(iter(owners), None)


def lock_session(root=None):
    root = root or Path.home()/'.ros/bw_nav'
    root.mkdir(parents=True, exist_ok=True)
    lock = (root/'navigation.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        lock.close()
        raise RuntimeError('Another navigation or mapping session is active') from exc
    return lock


def reserve(sn, wanted, remote, root=None, rmw='rmw_cyclonedds_cpp', excluded=()):
    from bw_utils.dds_scope import shell_scope
    root = root or Path.home()/'.ros/bw_nav'
    root.mkdir(parents=True, exist_ok=True)
    if not sn or not sn.replace('_', 'a').isalnum() or sn[0].isdigit():
        raise ValueError('Invalid robot namespace')
    if not rmw or not rmw.replace('_', 'a').isalnum():
        raise ValueError('Invalid RMW name')
    # Protect the single per-user nav_env.sh and exclude mapping across DDS domains.
    used = {0, remote}
    if wanted == 'auto':
        active, owners = local_domains(sn)
        used.update(occupied_ports())
        used.update(active | owners)
    choices = list(range(1, 102)) if wanted == 'auto' else [domain(wanted)]
    secrets.SystemRandom().shuffle(choices)
    for n in choices:
        if n == remote or n in excluded or (wanted == 'auto' and n in used):
            continue
        with ExitStack() as resources:
            resources.enter_context(lock_session(root))
            lock = resources.enter_context((root/f'domain-{n}.lock').open('a'))
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                continue
            env = root/'nav_env.sh'
            tmp = root/f'.env-{os.getpid()}'
            try:
                tmp.write_text(f'# {sn} launch pid={os.getpid()}\n'
                               f'[ -d /proc/{os.getpid()} ] || return 0\n'
                               f'export ROS_DOMAIN_ID={n}\n'
                               f'export RMW_IMPLEMENTATION={rmw}\n' + shell_scope())
                tmp.replace(env)
            finally:
                tmp.unlink(missing_ok=True)
            resources.callback(env.unlink, missing_ok=True)
            return n, resources.pop_all().close
    raise RuntimeError('Navigation domain unavailable or collides with robot domain')
