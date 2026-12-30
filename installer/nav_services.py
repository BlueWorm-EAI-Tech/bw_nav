"""管理机器人用户的常驻巡检宿主，实际导航仍由宿主按需启动。"""
import argparse
from hashlib import sha256
import os
from pathlib import Path
import subprocess
import sys
from uuid import uuid4


ROOT = Path(__file__).resolve().parents[1]
BT = Path('install/bw_bt/share/bw_bt')
HOST = 'bw-patrol-host.service'
NAV = 'bw-patrol-navigation.service'
UNITS = (HOST, NAV)
# f1382c1 和 47336e6 的原始导航模板。现场修改过一个字节也需要手动合并。
LEGACY_NAV = {
    'a468e7a426acddd26726a21d99bd03a2232c59af0fbb79990552b4669e5a2b3c',
    'b7733c4caa4009c08f43fcac3966fca857600af153530940c413b47b620477cd',
}
HOST_ACTIONS = {'host-start': 'start', 'host-stop': 'stop', 'host-restart': 'restart'}
NAV_ACTIONS = ('nav-start', 'nav-stop', 'nav-restart', 'nav-health')
MENU = {
    '1': ('nav-check', '检查安装'),
    '2': ('autostart-status', '服务状态'),
    '3': ('nav-nodes', '双域节点'),
    '4': ('nav-logs', '服务日志'),
    '5': ('host-start', '启动宿主'),
    '6': ('host-stop', '停止宿主'),
    '7': ('host-restart', '重启宿主'),
    '10': ('autostart-enable', '添加自启'),
    '11': ('autostart-disable', '移除自启'),
    '12': ('nav-migrate', '迁移旧版导航服务（备份原件）'),
    '20': ('nav-start', '启动导航（当前地图）'),
    '21': ('nav-stop', '停止导航'),
    '22': ('nav-restart', '重启导航（当前地图）'),
    '23': ('nav-health', '导航健康检查'),
}


def run(*args, capture=False, env=None):
    result = subprocess.run(args, check=True, text=True, env=env,
                            stdout=subprocess.PIPE if capture else None)
    return result.stdout.strip() if capture else None


def systemctl(*args, capture=False):
    return run('systemctl', '--user', *args, capture=capture)


def linger():
    return run('loginctl', 'show-user', str(os.getuid()), '-p', 'Linger', '--value', capture=True)


def settings(root):
    try:
        import yaml
    except ImportError:
        raise ValueError('请先安装 python3-yaml') from None
    path = root / BT / 'config/bw_bt_v2.yaml'
    try:
        config = yaml.safe_load(path.read_text(encoding='utf-8'))
        control, navigation = config['server_domain_id'], config['nav_domain_id']
    except (yaml.YAMLError, KeyError, TypeError) as error:
        raise ValueError(f'请检查 {path} 中的域配置，{error}') from error
    if any(type(n) is not int or not 0 <= n <= 232 for n in (control, navigation)) or control == navigation:
        raise ValueError('bw_bt_v2.yaml 的控制域与导航域须为不同的 0～232 整数')
    print(f'控制域 {control}，导航域 {navigation}，设备 {config.get("robot_sn") or "自动识别"}', flush=True)
    if not isinstance(config.get('map_root'), str) or not config['map_root'].strip():
        raise ValueError(f'请在 {path} 配置 map_root')
    journal = Path(config['map_root']).expanduser() / 'switch.json'
    if journal.exists():
        print(f'注意：存在未完成的切图事务 {journal}。宿主启动时可能恢复原导航，请先核查现场安全。')
    return config


def check_install(root):
    lib = root / 'install/bw_bt/lib/bw_bt'
    required = [
        *(root / BT / 'config' / name for name in UNITS),
        root / 'install/setup.bash', root / BT / 'launch/patrol_v2.launch.py',
        root / BT / 'config/bw_bt_v2.yaml', lib / 'patrol_host.py', lib / 'patrol_maps.py',
        lib / 'navigation_health.py', lib / 'route_engine.py', lib / 'publish_map_snapshot.py',
        root / 'install/bw_fastlio_nav2/share/bw_fastlio_nav2/launch/mid360_nav2_localization.launch.py',
    ]
    for path in required:
        if not path.is_file():
            raise ValueError(f'缺少 {path}，请在 ~/bw_nav 执行 ./install.sh --build-only')
    if not os.access(lib / 'patrol_host.py', os.X_OK):
        raise ValueError(f'{lib / "patrol_host.py"} 缺少执行权限')
    for name in UNITS:
        source = root / 'src/system/bw_bt/config' / name
        if source.is_file() and source.read_bytes() != (root / BT / 'config' / name).read_bytes():
            raise ValueError(f'{name} 安装模板已过期，请执行 ./install.sh --build-only')
    config = settings(root)
    try:
        run('/bin/bash', '-ec', 'source "$1" && python3 -c "from bw_utils.dds_scope import check_rmw; check_rmw()"',
            'bw-nav', str(root / 'install/setup.bash'))
    except subprocess.CalledProcessError as error:
        raise ValueError('请检查 DDS 配置及 bw_utils 安装，更新后执行 ./install.sh --build-only') from error
    return config


def check_unit(root, unit):
    """允许代理生成的链接或原样复制的文件，拒绝覆盖现场自定义服务。"""
    source = root / BT / 'config' / unit.name
    if unit.is_symlink():
        if unit.resolve() != source.resolve():
            raise ValueError(f'{unit} 指向其他服务，请先核对链接')
    elif unit.exists() and (not unit.is_file() or unit.read_bytes() != source.read_bytes()):
        if unit.name == NAV and unit.is_file() and sha256(unit.read_bytes()).hexdigest() in LEGACY_NAV:
            raise ValueError(f'{unit} 是已知旧版，请先选择 12 备份并迁移，未覆盖原文件')
        raise ValueError(f'{unit} 与 {source} 不一致，请先合并配置，未覆盖原文件')


def boot_link(units):
    link = units / 'default.target.wants' / HOST
    if link.is_symlink():
        if link.resolve() != (units / HOST).resolve():
            raise ValueError(f'{link} 指向其他服务，请先核对')
    elif link.exists():
        raise ValueError(f'{link} 不是服务链接，未修改')
    return link


def service_states():
    # 列出已注册服务，首次安装时两个名字都可能不存在。
    listing = systemctl('list-unit-files', '--type=service', '--no-legend', '--no-pager', capture=True)
    return {cols[0]: cols[1] for line in listing.splitlines()
            if len(cols := line.split()) >= 2 and cols[0] in UNITS}


def check_services(root, units, *, migrating=False):
    config = check_install(root)
    states = service_states()
    for name in UNITS:
        unit = units / name
        if not (migrating and name == NAV):
            check_unit(root, unit)
        if name in states and not unit.exists():
            raise ValueError(f'{name} 已在其他位置注册，请先核查 systemctl --user cat {name}')
        if states.get(name, '').startswith('masked'):
            raise ValueError(f'{name} 已屏蔽，请先核对配置')
    if states.get(NAV) in ('enabled', 'enabled-runtime'):
        raise ValueError(f'{NAV} 已被单独设为自启，请先核查，避免开机占用雷达')
    boot_link(units)
    run('systemd-analyze', '--user', 'verify', *(str(root / BT / 'config' / name) for name in UNITS))
    return config


def default_services():
    return systemctl('show', 'default.target', '-p', 'Wants', '--value', capture=True).split()


def reload_and_check(enabled):
    systemctl('daemon-reload')
    wants = default_services()
    if enabled is not None and (HOST in wants) != enabled:
        raise ValueError(f'请检查 default.target 对 {HOST} 的依赖')
    if enabled is not False:
        if NAV in wants:
            raise ValueError(f'default.target 直接依赖 {NAV}，请核对自启设置')
        for name in UNITS:
            state = systemctl('show', name, '-p', 'LoadState', '--value', capture=True)
            if state != 'loaded':
                raise ValueError(f'{name} 加载失败，LoadState={state}')
    elif service_states().get(HOST) in ('enabled', 'enabled-runtime'):
        raise ValueError(f'{HOST} 还有其他自启配置，请核查 systemctl --user is-enabled {HOST}')


def ensure_linger():
    if linger() != 'yes':
        # 用户管理器须在无人登录时启动。只有此操作需要系统权限。
        run('sudo', 'loginctl', 'enable-linger', str(os.getuid()))
        if linger() != 'yes':
            raise ValueError('未能确认 Linger=yes，请检查 loginctl')


def reload_after_rollback():
    try:
        systemctl('daemon-reload')
    except (OSError, subprocess.CalledProcessError) as error:
        print(f'回滚后请手动执行 systemctl --user daemon-reload，{error}', file=sys.stderr)


def register(root, units, *, autostart=False):
    created = []
    try:
        links = {units / name: root / BT / 'config' / name for name in UNITS}
        if autostart:
            links[boot_link(units)] = units / HOST
        for link, source in links.items():
            if link.is_symlink() or link.exists():
                continue
            link.parent.mkdir(mode=0o755, parents=True, exist_ok=True)
            link.symlink_to(source)
            created.append((link, source))
        reload_and_check(True if autostart else None)
        if autostart:
            ensure_linger()
    except (OSError, ValueError, subprocess.CalledProcessError, KeyboardInterrupt):
        for link, source in reversed(created):
            if link.is_symlink() and link.readlink() == source:
                link.unlink()
        reload_after_rollback()
        raise


def enable(root, units):
    check_services(root, units)
    register(root, units, autostart=True)
    print('已启用导航管理服务开机自启。下次开机生效，当前运行状态不变。')
    print('实际导航按需启动。可用 make autostart-status 检查服务。')


def disable(root, units):
    # 只移除 default.target 的依赖，保留任务代理按需启动所需的服务链接。
    link = boot_link(units)
    original = None
    if link.is_symlink():
        check_unit(root, units / HOST)
        original = link.readlink()
        link.unlink()
    try:
        reload_and_check(False)
    except (OSError, ValueError, subprocess.CalledProcessError, KeyboardInterrupt):
        if original is not None and not link.is_symlink() and not link.exists():
            link.symlink_to(original)
            reload_after_rollback()
        raise
    print('已移除导航管理服务开机自启。保留服务注册、用户 Linger 设置和当前运行状态。')


def state(name):
    return systemctl('show', name, '-p', 'ActiveState', '--value', capture=True)


def require_idle(config):
    if (Path(config['map_root']).expanduser() / 'switch.json').exists():
        raise ValueError('存在未完成的切图事务，请先按恢复流程处理')
    if state(NAV) not in ('inactive', 'failed'):
        raise ValueError('实际导航尚未停止，请先结束巡检并选择 21 停止导航')


def migrate(root, units):
    unit = units / NAV
    if unit.is_symlink() or not unit.is_file():
        raise ValueError('仅支持迁移旧版普通文件，请用选项 1 检查服务')
    config = check_services(root, units, migrating=True)
    require_idle(config)
    if state(HOST) not in ('inactive', 'failed'):
        raise ValueError('请先停止巡检宿主再迁移')
    if sha256(unit.read_bytes()).hexdigest() not in LEGACY_NAV:
        raise ValueError('文件不属于已知旧版，未覆盖原文件，请核对并手动合并配置')
    backup = unit.with_name(f'{NAV}.bak-{uuid4().hex}')
    source = root / BT / 'config' / NAV
    unit.rename(backup)
    try:
        if backup.is_symlink() or sha256(backup.read_bytes()).hexdigest() not in LEGACY_NAV:
            raise ValueError('服务文件已变更，请重新检查')
        unit.symlink_to(source)
        systemctl('daemon-reload')
        if systemctl('show', NAV, '-p', 'LoadState', '--value', capture=True) != 'loaded':
            raise ValueError('迁移后导航服务加载失败')
    except (OSError, ValueError, subprocess.CalledProcessError, KeyboardInterrupt):
        if unit.is_symlink() and unit.readlink() == source:
            unit.unlink()
        if not unit.exists() and not unit.is_symlink():
            backup.rename(unit)
        else:
            print(f'服务文件已变更，旧文件保存在 {backup}', file=sys.stderr)
        reload_after_rollback()
        raise
    print(f'已迁移导航模板，原文件保存在 {backup}。自启设置和运行状态不变。')


def manage_host(root, units, operation):
    if operation == 'stop':
        # 旧导航副本会阻止注册，仍须允许先停下正常的宿主再迁移。
        host = units / HOST
        if not host.is_file():
            raise ValueError('尚未注册巡检宿主')
        check_unit(root, host)
        require_idle(settings(root))
    else:
        config = check_services(root, units)
        if operation == 'restart' or state(HOST) != 'active':
            require_idle(config)
        register(root, units)
    systemctl(operation, HOST)
    current = state(HOST)
    if current != ('inactive' if operation == 'stop' else 'active'):
        raise ValueError(f'巡检宿主状态异常：{current}，请查看服务日志')
    print(f'巡检宿主状态：{current}。开机自启设置不变。')


def manage_navigation(root, units, action):
    if action == 'nav-health':
        config = settings(root)
    else:
        config = check_services(root, units)
    if state(HOST) != 'active':
        raise ValueError('巡检宿主未运行，请先选择 5 启动宿主')
    if action != 'nav-health' and any(not (units / name).is_file() for name in UNITS):
        raise ValueError('用户服务注册不完整，请先选择 5 注册并启动宿主')
    if action == 'nav-health' and state(NAV) != 'active':
        raise ValueError('导航服务未运行，请检查当前地图和服务日志')
    journal = Path(config['map_root']).expanduser() / 'switch.json'
    if journal.exists():
        raise ValueError('切图尚未完成，请等待宿主恢复')
    env = dict(os.environ, ROS_DOMAIN_ID=str(config['server_domain_id']))
    env.setdefault('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
    run('/bin/bash', '-ec', 'source "$1" && exec python3 -m bw_utils.dds_scope --control python3 "$2" "$3" "$4"',
        'bw-nav', str(root / 'install/setup.bash'), str(root / 'installer/nav_client.py'),
        str(root / BT / 'config/bw_bt_v2.yaml'), action, env=env)


def show_nodes(root):
    config = settings(root)
    control, navigation = config['server_domain_id'], config['nav_domain_id']
    for domain in (control, navigation):
        local = domain == navigation
        label = '导航域（仅本机）' if local else '控制域'
        print(f'--- {label} ROS_DOMAIN_ID={domain} ---', flush=True)
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain))
        env.setdefault('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
        mode = '' if local else '--control '
        run('/bin/bash', '-ec', f'source "$1" && exec python3 -m bw_utils.dds_scope {mode}ros2 node list --no-daemon --spin-time 2',
            'bw-nav', str(root / 'install/setup.bash'), env=env)


def dispatch(action):
    if sys.platform != 'linux' or not Path('/run/systemd/system').is_dir():
        raise ValueError('请在运行 systemd 的 Ubuntu 机器人宿主机上执行')
    if os.geteuid() == 0:
        raise ValueError('请使用运行机器人的普通用户执行，不要使用 sudo make')
    home = Path.home()
    units = home / '.config/systemd/user'
    if action == 'nav-logs':
        run('journalctl', '--user', '-b', '--no-pager', '-n', '100',
            *(arg for name in UNITS for arg in ('-u', name)))
    elif action == 'autostart-status':
        print(f'Linger={linger()}（无人登录时启动用户服务需要 yes）', flush=True)
        wants = default_services()
        print('导航管理自启', '已配置' if HOST in wants else '未配置', flush=True)
        if NAV in wants:
            print('警告：实际导航也被设为自启，请核查雷达占用。', flush=True)
        systemctl('show', *UNITS, '--no-pager', '-p',
                  'Id,LoadState,UnitFileState,ActiveState,SubState,FragmentPath,NRestarts')
    elif action == 'nav-nodes':
        show_nodes(ROOT)
    else:
        if ROOT != (home / 'bw_nav').resolve():
            raise ValueError('标准服务使用 ~/bw_nav，请在该工作空间执行')
        if Path(os.environ.get('XDG_CONFIG_HOME') or home / '.config').resolve() != (home / '.config').resolve():
            raise ValueError('用户服务目录与任务代理的 ~/.config/systemd/user 不一致，请先核对 XDG_CONFIG_HOME')
        systemctl('show', '-p', 'Version', '--value', capture=True)
        if action == 'autostart-enable':
            enable(ROOT, units)
        elif action == 'autostart-disable':
            disable(ROOT, units)
        elif action == 'nav-migrate':
            migrate(ROOT, units)
        elif action in HOST_ACTIONS:
            manage_host(ROOT, units, HOST_ACTIONS[action])
        elif action in NAV_ACTIONS:
            manage_navigation(ROOT, units, action)
        else:
            check_services(ROOT, units)
            print('导航安装及服务模板检查通过。')


def main():
    parser = argparse.ArgumentParser(description='BW 导航管理')
    parser.add_argument('action', choices=['menu', *(key for key, _ in MENU.values())])
    action = parser.parse_args().action
    if action == 'menu':
        print('========== BW 导航管理 ==========')
        for key, (_, label) in MENU.items():
            print(f'{key:>2}) {label}')
        print(' 0) 退出')
        choice = input('请选择：').strip()
        if choice in ('', '0'):
            return
        if choice not in MENU:
            raise ValueError('无效菜单项')
        action = MENU[choice][0]
    dispatch(action)


if __name__ == '__main__':
    try:
        main()
    except (OSError, ValueError, KeyError, ImportError, subprocess.CalledProcessError) as error:
        sys.exit(f'导航服务配置失败：{error}')
