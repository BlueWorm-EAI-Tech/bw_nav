"""ROS 2 Humble 本机导航环境。控制域沿用启动前的通信范围。"""
from contextlib import contextmanager
import os
import shlex
import sys


# 本机回环由 Humble 的 RMW 选择。不要再从网卡、远端发现服务器或用户 XML 添加传输接口。
# Cyclone 在无组播的回环接口上需要为 Nav2、雷达和诊断工具预留足够的参与者索引。
LOCAL = {
    'ROS_LOCALHOST_ONLY': '1',
    'CYCLONEDDS_URI': ('<CycloneDDS><Domain><Discovery><ParticipantIndex>auto</ParticipantIndex>'
                       '<MaxAutoParticipantIndex>100</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>'),
    'SKIP_DEFAULT_XML': '1',
    # Fast DDS 异常退出后残留的共享内存端点可能导致 Nav2 生命周期服务无响应。
    'FASTDDS_BUILTIN_TRANSPORTS': 'UDPv4',
}
UNSET = ('FASTRTPS_DEFAULT_PROFILES_FILE', 'FASTDDS_DEFAULT_PROFILES_FILE',
         'FASTDDS_ENVIRONMENT_FILE', 'ROS_DISCOVERY_SERVER', 'ROS_SUPER_CLIENT')
KEYS = (*LOCAL, *UNSET)
CONTROL = 'BW_CONTROL_'


def check_rmw():
    if os.environ.get('RMW_IMPLEMENTATION') not in (None, '', 'rmw_cyclonedds_cpp', 'rmw_fastrtps_cpp'):
        raise ValueError('本机导航仅支持 Humble 的 Cyclone DDS 和 Fast DDS')


def control_backup():
    """保留启动终端的发现配置。嵌套 launch 不得用导航配置覆盖原值。"""
    if CONTROL + 'ROS_LOCALHOST_ONLY' in os.environ:
        return {}
    saved = {CONTROL + key: os.environ[key] for key in KEYS if key in os.environ}
    saved.setdefault(CONTROL + 'ROS_LOCALHOST_ONLY', '0')
    return saved


def apply_control():
    if CONTROL + 'ROS_LOCALHOST_ONLY' in os.environ:
        for key in KEYS:
            value = os.environ.get(CONTROL + key)
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


def apply_local():
    check_rmw()
    for key in UNSET:
        os.environ.pop(key, None)
    os.environ.update(LOCAL)


@contextmanager
def local_context():
    """只在初始化导航 context 和首个节点时生效，随后完整恢复控制域的环境。"""
    before = {key: os.environ.get(key) for key in KEYS}
    try:
        apply_local()
        yield
    finally:
        for key, value in before.items():
            if value is None:
                os.environ.pop(key, None)
            else:
                os.environ[key] = value


def launch_scope(*, bridge=False):
    from launch.actions import SetEnvironmentVariable, UnsetEnvironmentVariable
    check_rmw()
    saved = control_backup() if bridge else {}
    actions = [SetEnvironmentVariable(key, value) for key, value in saved.items()]
    actions.extend(UnsetEnvironmentVariable(key) for key in UNSET)
    actions.extend(SetEnvironmentVariable(key, value) for key, value in LOCAL.items())
    return actions


def shell_scope():
    # 只在 source 时备份当前终端的设置，不把现场 XML 或发现服务器地址写入磁盘。
    lines = ['if [ -z "${BW_CONTROL_ROS_LOCALHOST_ONLY+x}" ]; then']
    for key in KEYS:
        if key != 'ROS_LOCALHOST_ONLY':
            lines.append(f'  if [ -n "${{{key}+x}}" ]; then export {CONTROL}{key}="${key}"; fi')
    lines.extend(['  export BW_CONTROL_ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"',
                  'fi', 'unset ' + ' '.join(UNSET)])
    lines.extend(f'export {key}={shlex.quote(value)}' for key, value in LOCAL.items())
    return '\n'.join(lines) + '\n'


if __name__ == '__main__':
    args = sys.argv[1:]
    if args[:1] == ['--control']:
        apply_control()
        args = args[1:]
    else:
        os.environ.update(control_backup())
        apply_local()
    if not args:
        sys.exit('用法：python3 -m bw_utils.dds_scope [--control] ros2 ...')
    os.execvp(args[0], args)
