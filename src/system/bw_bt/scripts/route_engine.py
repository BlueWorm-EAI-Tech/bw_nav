"""Deterministic route state. All durations use monotonic time; UTC gates the schedule."""
from datetime import datetime
import math
from uuid import UUID


TERMINAL = {'completed', 'failed', 'canceled', 'standby'}


def check_request(packet, active_version, clear):
    for key in ('command_uid', 'identity_uid', 'run_uid'):
        UUID(packet[key])
    if type(packet['protocol']) is not int or packet['protocol'] != 2:
        raise ValueError('仅接受巡检协议 2')
    if not packet['queue_id'] or type(packet['generation']) != int or packet['generation'] < 1:
        raise ValueError('无效控制轮次')
    if packet['action'] == 'stop':
        return
    UUID(packet['route_uid'])
    if type(packet['plan_revision']) is not int or packet['plan_revision'] < 1:
        raise ValueError('无效计划版本')
    route = packet['route']
    if packet['action'] != 'start' or str(UUID(route['version_uid'])) != active_version:
        raise ValueError('地图未启用或版本不符')
    if route['mode'] not in ('loop', 'once') or not .1 <= route['speed'] <= .6 or not 1 <= len(route['points']) <= 100:
        raise ValueError('路线模式、速度或点数不合法')
    for index, point in enumerate(route['points'], 1):
        if (not all(type(point[k]) in (float, int) and math.isfinite(point[k]) for k in ('x','y','yaw'))
                or abs(point['yaw']) > math.pi + 1e-6 or type(point['dwell']) != int
                or not 0 <= point['dwell'] <= 3600 or not clear(point)):
            raise ValueError(f'路线点 {index} 非法、占用或位于禁行区')


class RouteEngine:
    def __init__(self, packet, now, utc, standby=None):
        self.packet = packet
        self.route = packet['route']
        start, end = [datetime.fromisoformat(packet[k].replace('Z', '+00:00')) for k in ('starts_at', 'ends_at')]
        if not start.tzinfo or not end.tzinfo or not start.timestamp() <= utc < end.timestamp():
            raise ValueError('启动窗口无效')
        self.deadline = now + end.timestamp() - utc
        self.ends = end.timestamp()
        self.last = self.progress = now
        self.renewed = now
        self.revision = self.index = self.retries = 0
        self.lap = 1
        self.stage = 'paused'
        self.desired = 'pause'
        self.error = ''
        self.remaining = None
        self.standby = standby
        self.returning = False
        self.finish = None
        self.sent = False
        self.retry_at = now

    @property
    def target(self):
        return self.standby if self.returning else self.route['points'][self.index]

    @property
    def moving(self):
        return self.sent and self.stage in ('moving', 'blocked', 'returning') and not self.finish

    def control(self, cmd, now):
        if (self.finish or cmd['control_revision'] < self.revision or
                any(cmd[k] != self.packet[k] for k in ('queue_id','run_uid','generation'))):
            return
        desire = cmd['desired']
        if desire not in ('pause','run','cancel','standby'):
            return
        if self.revision == cmd['control_revision'] and self.desired != desire:
            return
        self.revision = cmd['control_revision']
        self.renewed = now
        if desire == 'cancel':
            self.stop('canceled')
        elif desire == 'standby' and not self.standby:
            self.stop('failed', '未配置有效待机点')
        elif desire != self.desired:
            self.desired = desire
            if desire in ('pause', 'standby'):
                self.stage = 'pausing'

    def stop(self, reason, error=''):
        if not self.finish:
            self.finish, self.error = reason, error
            self.stage = 'stopping'

    def tick(self, now, utc, *, healthy, still, moving, busy, result=None):
        dt, self.last = max(0., now - self.last), now
        if self.stage in TERMINAL:
            return
        if now >= self.deadline or utc >= self.ends:
            self.stop('canceled', '时间窗口结束')
        if now - self.renewed > 5 or not healthy:
            self.stop('failed', '控制租约过期或导航传感器无效')
        if self.finish or self.stage == 'pausing':
            if busy:
                return 'cancel'
            self.sent = False
            if still:
                self.stage = self.finish or 'paused'
            return
        if self.desired == 'pause':
            return
        if self.stage == 'paused':
            self.progress = now
            if self.desired == 'standby':
                self.returning = True
                self.remaining = None
            self.stage = 'dwelling' if self.remaining is not None else 'moving'
            dt = 0
        if result and self.sent:
            self.sent = False
            if result == 'success':
                if self.returning:
                    self.stop('standby')
                    return
                self.remaining = self.target['dwell']
                self.stage, dt = 'dwelling', 0
            else:
                self.retries += 1
                if self.retries > 2:
                    self.stop('failed', '目标连续失败，已停止')
                    return
                self.retry_at = now + 3
                self.stage = 'blocked'
        if self.remaining is not None:
            if not still:
                return
            self.remaining = max(0., self.remaining - dt)
            if self.remaining:
                return
            self.remaining = None
            self.retries = 0
            if self.index + 1 == len(self.route['points']):
                if self.route['mode'] == 'once':
                    self.stop('completed')
                    return
                self.lap += 1
                self.index = 0
            else:
                self.index += 1
            self.progress = now
        if moving:
            self.progress = now
        if now - self.progress >= 60:
            self.stop('failed', '持续受阻超过60秒')
            return 'cancel' if busy else None
        if now < self.retry_at:
            return
        self.stage = 'blocked' if now - self.progress >= 8 else 'returning' if self.returning else 'moving'
        if not busy and not self.sent:
            self.sent = True
            return 'send'
