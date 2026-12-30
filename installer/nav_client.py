"""在控制域调用导航管理服务的地图事务。菜单只能操作本机已选地图。"""
import json
from pathlib import Path
import re
import sys
import time
from uuid import UUID, uuid4

import yaml


ACTIONS = {'nav-start': 'map.activate', 'nav-stop': 'map.stop', 'nav-restart': 'map.restart'}
IDENTITY = ('command_uid', 'identity_uid', 'queue_id', 'action', 'version_uid', 'map_uid',
            'version', 'sha256', 'menu_boot_id', 'menu_snapshot_id')


def request_for(action, root, status):
    if status['busy']:
        raise ValueError('存在巡检、切图或未恢复任务，请先处理')
    path = root / 'navigation.json'
    if not path.is_file() or not status['snapshot_id']:
        raise ValueError('尚未选择地图，请先通过 Skynet 下发地图')
    record = json.loads(path.read_text(encoding='utf-8'))
    if (root / 'switch.json').exists() or record['snapshot_id'] != status['snapshot_id']:
        raise ValueError('当前地图与管理服务不一致，请先核查切图状态')
    if not all(re.fullmatch('[0-9a-f]{64}', record[k]) for k in ('snapshot_id', 'sha256')):
        raise ValueError('地图快照或归档摘要无效')
    for key in ('map_uid', 'version_uid'):
        UUID(record[key])
    return dict(protocol=1, action=ACTIONS[action], command_uid=str(uuid4()),
                identity_uid=str(uuid4()), queue_id='local-menu', menu_boot_id=status['boot_id'],
                menu_snapshot_id=record['snapshot_id'], expires_unix=time.time() + 240,
                **{k: record[k] for k in ('map_uid', 'version_uid', 'version', 'sha256')})


class Interlock:
    """与任务代理一样，冷启动必须有连续的整机待机反馈，不能由菜单假定停稳。"""
    def __init__(self):
        self.mode = None
        self.last = self.since = None
        self.healthy = False
        self.preview = False
        self.last_vr = time.monotonic()

    def system(self, msg):
        now = time.monotonic()
        self.healthy = (msg.system_state in (1, 2, 5) and not msg.missing_devices
                        and not msg.missing_nodes)
        idle = (self.healthy and msg.system_state == 1 and msg.control_source == 0
                and len(msg.motion_states) > 0 and not any(msg.motion_states))
        if not idle:
            self.since = None
        elif self.since is None or now - self.last > .5:
            self.since = now
        self.last = now

    def input_mode(self, msg):
        self.mode = msg.data

    def vr(self, msg):
        self.last_vr = time.monotonic()

    def activity(self, msg):
        self.preview = json.loads(msg.data).get('busy') is not False

    def allowed(self, now):
        return (self.healthy and self.last is not None and now - self.last < 1
                and self.mode in ('none', 'navigation') and not self.preview and now - self.last_vr > 3)

    def standby(self, now):
        return (self.allowed(now) and self.mode == 'none' and self.since is not None
                and now - self.last < .5 and self.last - self.since >= .5)


def check_reply(request, result):
    if any(request[k] != result.get(k) for k in IDENTITY):
        raise ValueError('管理服务回执身份或地图版本不一致')
    if result['state'] == 'failed':
        raise ValueError(result.get('error') or '导航操作失败')
    if result['state'] == 'working':
        return False
    expected = 'stopped' if request['action'] == 'map.stop' else 'active'
    if result['state'] != expected or result.get('snapshot_id') != request['menu_snapshot_id']:
        raise ValueError('未确认当前地图的导航状态')
    return True


class Client:
    def __init__(self, node, action):
        from std_msgs.msg import String
        self.node = node
        self.status = self.request = self.result = None
        self.guard = Interlock()
        node.create_subscription(String, 'maps/navigation/status', self.on_status, 1)
        if action == 'nav-health':
            return
        from bw_interface.msg import SystemStatus, VR
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        self.publisher = node.create_publisher(String, 'maps/navigation/command', 10)
        node.create_subscription(String, 'maps/navigation/result', self.on_result, 10)
        node.create_subscription(SystemStatus, 'system/status', self.guard.system, 10)
        node.create_subscription(VR, 'Teleop/VR', self.guard.vr, qos_profile_sensor_data)
        node.create_subscription(String, 'sys/action_preview_activity', self.guard.activity, 10)
        node.create_subscription(String, 'sys/input_mode_state', self.guard.input_mode,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def on_status(self, msg):
        status = json.loads(msg.data)
        if abs(time.time() - status['sent_at']) < 1:
            self.status = status

    def on_result(self, msg):
        result = json.loads(msg.data)
        if self.request and result.get('command_uid') == self.request['command_uid']:
            self.result = result

    def publish(self, **fields):
        from std_msgs.msg import String
        self.publisher.publish(String(data=json.dumps(dict(self.request, **fields))))

    def run(self, action, root, spin):
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            spin()
            if not self.status or abs(time.time() - self.status['sent_at']) >= 1:
                continue
            if self.node.count_publishers('maps/navigation/status') != 1:
                raise ValueError('未找到唯一导航管理服务，请检查设备 SN')
            if action == 'nav-health':
                if self.status['issue']:
                    raise ValueError(self.status['issue'])
                guard = '已就绪' if self.status['motion_ready'] else '未就绪'
                print(f'导航定位与规划正常，运动防护{guard}')
                return
            if self.publisher.get_subscription_count() == 1 and self.guard.allowed(time.monotonic()):
                self.request = request_for(action, root, self.status)
                return self.transact(spin)
        if not self.status:
            raise ValueError('未收到管理服务状态，请检查设备 SN、控制域及服务版本，更新后需重启服务')
        raise ValueError('无法确认管理服务是否唯一或整机控制权是否可用，请检查系统状态、输入模式和遥操作')

    def transact(self, spin):
        deadline = time.monotonic() + 240
        next_send = 0.
        progress = None
        confirmed = False
        try:
            while time.monotonic() < deadline:
                now = time.monotonic()
                if self.result:
                    confirmed = check_reply(self.request, self.result)
                    if confirmed:
                        print('导航已停止' if self.request['action'] == 'map.stop' else '当前地图导航已就绪')
                        return
                    if self.result.get('message') != progress:
                        progress = self.result.get('message')
                        print(progress, flush=True)
                    self.result = None
                if not self.guard.allowed(now):
                    raise ValueError('整机状态过期或控制权变化，已取消导航操作')
                if (self.status['boot_id'] != self.request['menu_boot_id']
                        or abs(time.time() - self.status['sent_at']) > 3
                        or self.publisher.get_subscription_count() != 1):
                    raise ValueError('管理服务已变更或断开，未确认操作结果')
                if now >= next_send:
                    self.publish(standby=self.guard.standby(now))
                    next_send = now + 1
                spin()
            raise ValueError('等待导航回执超时，请检查服务状态和日志')
        finally:
            if not confirmed:
                self.publish(cancel=True)


def main(path, action):
    import rclpy
    from bw_utils.sn_utils import get_robot_sn
    config = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    sn = str(config['robot_sn']) if config.get('robot_sn') not in (None, '') else get_robot_sn()
    if not re.fullmatch('[A-Za-z_][A-Za-z0-9_]*', sn):
        raise ValueError('无效的机器人 SN')
    rclpy.init(args=[], domain_id=config['server_domain_id'])
    try:
        node = rclpy.create_node('bw_nav_menu', namespace='/' + sn)
        try:
            client = Client(node, action)
            client.run(action, Path(config['map_root']).expanduser(), lambda: rclpy.spin_once(node, timeout_sec=.1))
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    try:
        main(*sys.argv[1:])
    except (OSError, ImportError, ValueError, TypeError, KeyError, AttributeError, RuntimeError) as error:
        sys.exit(f'导航操作失败：{error}')
