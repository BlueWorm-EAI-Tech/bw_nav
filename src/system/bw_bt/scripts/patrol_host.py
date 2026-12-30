#!/usr/bin/env python3
"""Versioned patrol host. Run one owner per Nav2 stack."""
from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from datetime import datetime, timezone
from hashlib import sha256
import json
import math
import re
import subprocess
import sys
import time
from pathlib import Path
from uuid import UUID, uuid4

import rclpy
from rclpy.action import ActionClient
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from diagnostic_msgs.msg import DiagnosticArray
from nav2_msgs.action import NavigateToPose, ComputePathToPose
from nav_msgs.msg import OccupancyGrid, Odometry, Path as NavPath
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
import yaml

from patrol_maps import MapSwitch, navigation_off, read
from navigation_health import activation_issue, localization_issue, patrol_ready, zones_applied
from publish_map_snapshot import atomic_json
from route_engine import RouteEngine, TERMINAL, check_request


def send(pub, **data):
    pub.publish(String(data=json.dumps(data, allow_nan=False)))


def cell(grid, point):
    info = grid.info
    x = math.floor((point['x'] - info.origin.position.x) / info.resolution)
    y = math.floor((point['y'] - info.origin.position.y) / info.resolution)
    return (0 <= x < info.width and 0 <= y < info.height
            and grid.data[y * info.width + x] == 0)


class Host:
    def __init__(self, nav, server, config):
        self.nav = nav
        self.config = config
        self.boot = str(uuid4())
        self.seq = 0
        self.route = self.goal = self.result = self.map_job = None
        self.pending = self.canceling = False
        self.pool = ThreadPoolExecutor(max_workers=1)
        self.maps = MapSwitch(config['map_root'])
        # The systemd service, map switcher and route executor share exactly one owner.
        import fcntl
        self.owner = (self.maps.root/'navigation.lock').open('a')
        fcntl.flock(self.owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
        previous = self.maps.journal if self.maps.journal.exists() else self.maps.active
        self.active = read(previous) if previous.exists() else None
        self.paused = bool(self.active and self.active.get('was_stopped'))
        if self.paused:
            self.active = self.active['record']
        if self.active and self.active.get('first_install'):
            self.active = None
        self.manifest = self.expected(self.active) if self.active else None
        self.loaded, self.loaded_time = None, 0.
        self.installing, self.last_reply = None, None
        self.progress = ''
        self.waiting_command = None
        self.costmap, self.cost_time = None, 0.
        self.record = self.maps.root/'last-route.json'
        self.last = read(self.record) if self.record.exists() else {}
        self.interrupted = self.last.get('action') == 'start'
        self.guard = self.pose = self.grid = self.mask = None
        self.guard_time = self.map_time = self.align = self.odom = self.still_since = 0.
        self.speed = self.turn = self.path_time = 0.
        self.path = []
        self.planner = ActionClient(nav, ComputePathToPose, '/compute_path_to_pose')
        self.planning = self.plan_ready = False
        self.action = ActionClient(nav, NavigateToPose, config['navigate_action'])
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, nav)
        self.limit = nav.create_publisher(String, '/patrol/limit', 1)
        self.reply = server.create_publisher(String, 'patrol/v2/result', 10)
        self.status = server.create_publisher(String, 'patrol/v2/status', 1)
        self.position = server.create_publisher(String, 'navigation/state', 1)
        self.map_result = server.create_publisher(String, 'maps/navigation/result', 10)
        self.menu_status = server.create_publisher(String, 'maps/navigation/status', 1)
        server.create_timer(.2, self.report_navigation)
        server.create_subscription(String, 'patrol/v2/command', self.command, 10)
        server.create_subscription(String, 'maps/navigation/command', self.activate, 10)
        nav.create_subscription(String, '/planning_zones/snapshot', self.on_loaded, 1)
        nav.create_subscription(String, '/patrol/guard', self.on_guard, 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        nav.create_subscription(OccupancyGrid, config['map_topic'], self.on_grid, latched)
        nav.create_subscription(OccupancyGrid, '/planning_zones/mask', self.on_mask, latched)
        nav.create_subscription(OccupancyGrid, '/global_costmap/costmap', self.on_costmap, latched)
        nav.create_subscription(DiagnosticArray, config['diagnostics_topic'], self.on_diag, 1)
        nav.create_subscription(Odometry, '/nav2_odom', self.on_odom, qos_profile_sensor_data)
        nav.create_subscription(NavPath, '/plan', self.on_path, 1)
        if self.maps.journal.exists():
            self.installing = None
            self.map_job = self.pool.submit(self.maps.recover, self.ready)
        self.map_seen = 0.
        self.canceled = False
        self.last_status = 0.
        self.last_stage = None
        self.overspeed_since = None

    def fresh(self, msg, limit=.6):
        stamp = msg.header.stamp
        return -.1 <= time.time() - stamp.sec - stamp.nanosec * 1e-9 < limit

    def on_loaded(self, msg):
        self.loaded, self.loaded_time = msg.data, time.monotonic()

    def on_guard(self, msg):
        self.guard, self.guard_time = msg.data, time.monotonic()

    def on_grid(self, msg):
        self.grid = msg
        self.digest = sha256(bytes(msg.data)).hexdigest()
        self.map_time = time.monotonic()

    def expected(self, record):
        from bw_planning_zones.geometry import MapSpec
        from bw_planning_zones.store import Store
        manifest = self.maps.manifest(record)
        folder = self.maps.root/'snapshots'/'releases'/record['snapshot_id']
        if (folder/'navigation.planning_zones.yaml').exists() != ('planning_zones' in manifest['files']):
            raise ValueError('禁区文件不属于当前版本')
        mask = Store(MapSpec.load(folder/'navigation.yaml')).snapshot.mask
        return dict(manifest, mask_digest=sha256(mask).hexdigest())

    def on_mask(self, msg):
        self.mask_digest = sha256(bytes(msg.data)).hexdigest()
        self.mask = msg
        self.costmap = None

    def on_costmap(self, msg):
        self.costmap = None
        if self.mask and self.fresh(msg, 2.) and zones_applied(bytes(self.mask.data), bytes(msg.data)):
            self.cost_time = time.monotonic()
            self.costmap = msg

    def on_diag(self, msg):
        for item in msg.status:
            if item.name != 'lidar_localization_ros2/alignment':
                continue
            self.align = 0.
            fields = {p.key: p.value for p in item.values}
            try:
                if (item.level == item.OK and fields['has_converged'] == 'true' and self.fresh(msg, 1.)
                        and fields['failure_category'] == 'healthy' and fields['reinitialization_requested'] == 'false'
                        and math.isfinite(float(fields['fitness_score'])) and 0 <= float(fields['accepted_gap_sec']) <= 1):
                    self.align = time.monotonic()
            except (KeyError, ValueError):
                pass

    def on_odom(self, msg):
        twist = msg.twist.twist
        speed = math.hypot(twist.linear.x, twist.linear.y)
        turn = abs(twist.angular.z)
        if not self.fresh(msg) or not (speed < 20 and turn < 20):
            self.odom = self.still_since = 0.
            return
        now = time.monotonic()
        if speed >= .02 or turn >= .03 or now - self.odom > .5:
            self.still_since = 0.
        elif not self.still_since:
            self.still_since = now
        self.speed, self.turn, self.odom = speed, turn, now

    def on_path(self, msg):
        if msg.header.frame_id == 'map' and self.fresh(msg, 2) and self.route and self.route.moving:
            points = msg.poses[::max(1, math.ceil(len(msg.poses)/100))]
            self.path = [[p.pose.position.x, p.pose.position.y] for p in points]
            self.path_time = time.monotonic()

    def stopped(self):
        now = time.monotonic()
        return bool(self.still_since and now - self.still_since >= .5 and now - self.odom < .5
                    and not self.goal and not self.pending)

    def healthy(self, manifest):
        return patrol_ready(self, manifest)

    def clear(self, point):
        return cell(self.grid, point) and cell(self.mask, point)

    def permitted(self):
        return not self.canceled and time.monotonic() - self.map_seen < 4 and self.speed < .02 and self.turn < .03

    def ready(self, record, rollback=False):
        # 重新定位时地图内容可能没变。必须收到新进程的定位和实时规划反馈。
        self.loaded_time = self.guard_time = self.align = self.odom = self.still_since = 0.
        self.loaded = self.guard = self.costmap = None
        manifest = self.expected(record)
        deadline = time.monotonic() + 75
        while time.monotonic() < deadline:
            if not rollback and self.installing and not self.permitted():
                return False
            issue = activation_issue(self, manifest, time.monotonic())
            if not issue and self.stopped():
                return True
            self.progress = '正在恢复旧地图' if rollback else issue or '等待导航规划服务和停稳确认'
            time.sleep(.2)
        raise RuntimeError(self.progress + '超时')

    def operate_map(self, req):
        if req['action'] == 'map.stop':
            if not self.permitted():
                raise ValueError('导航停止请求已取消')
            self.maps.stop()
            if not navigation_off():
                raise RuntimeError('未确认导航服务已停止')
            return self.active
        return self.maps.install(req, self.ready, self.permitted, was_stopped=self.paused)

    def reply_progress(self):
        send(self.map_result, **dict(self.installing, state='working', message=self.progress))

    def can_start_cold(self, req):
        # 冷启动没有导航里程计，要求代理持续观测整机静止，并排除已有导航。
        if req.get('standby') is not True or not navigation_off():
            return False
        if any(self.nav.count_publishers(topic) for topic in ('/nav2_odom', '/map', '/livox/lidar')):
            return False
        return not self.route and not self.goal and not self.pending

    def report_navigation(self):
        """管理菜单单独报告静止定位与运动防护，避免把巡检心跳当作导航健康。"""
        if not self.menu_status.get_subscription_count():
            return
        if self.map_job or self.maps.journal.exists():
            issue = '正在切换或恢复地图'
        elif not self.active:
            issue = '请先通过 Skynet 下发地图'
        elif self.paused:
            issue = '导航已停止'
        else:
            issue = activation_issue(self, self.manifest, time.monotonic())
        send(self.menu_status, boot_id=self.boot, sent_at=time.time(), issue=issue,
             busy=bool(self.map_job or self.route or self.interrupted or self.maps.journal.exists()),
             motion_ready=not issue and self.healthy(self.manifest),
             snapshot_id=self.active['snapshot_id'] if self.active else None)

    def activate(self, msg):
        try:
            req = json.loads(msg.data)
            UUID(req['command_uid'])
            UUID(req['identity_uid'])
            if req['protocol'] != 1 or req['action'] not in ('map.activate', 'map.stop', 'map.restart') or not 0 < req['expires_unix'] - time.time() <= 241:
                return
            keys = ('command_uid','identity_uid','queue_id','map_uid','version_uid','version','sha256','action')
            if self.last_reply and all(self.last_reply[k] == req[k] for k in keys):
                send(self.map_result, **self.last_reply)
                return
            if self.map_job:
                if self.installing and all(self.installing[k] == req[k] for k in keys):
                    self.map_seen = time.monotonic()
                    self.canceled |= bool(req.get('cancel'))
                    self.reply_progress()
                elif 'menu_boot_id' in req:
                    send(self.map_result, **dict(req, state='failed', error='已有地图操作正在进行'))
                return
            if req.get('cancel'):
                return
            if self.route or self.interrupted or self.maps.journal.exists():
                send(self.map_result, **dict(req, state='failed', error='存在巡检或地图尚未恢复'))
                return
            same = self.active and all(self.active[k] == req[k] for k in ('version_uid','sha256','map_uid','version'))
            if 'menu_boot_id' in req and (self.boot != req['menu_boot_id'] or not same
                                          or self.active['snapshot_id'] != req.get('menu_snapshot_id')):
                send(self.map_result, **dict(req, state='failed', error='管理服务或当前地图已变更，请重新检查'))
                return
            warm = bool(self.active and self.stopped())
            if not warm and not self.can_start_cold(req):
                # 首次订阅时可能尚未积累半秒里程计。只短暂等候，不能等到用户结束其他操作。
                if not self.waiting_command or self.waiting_command[0] != req['command_uid']:
                    self.waiting_command = (req['command_uid'], time.monotonic())
                if time.monotonic() - self.waiting_command[1] < 4:
                    send(self.map_result, **dict(req, state='working', message='等待连续停稳确认'))
                else:
                    send(self.map_result, **dict(req, state='failed', error='未确认停稳，请检查底盘、里程计和导航服务'))
                return
            if req['action'] == 'map.stop' and not same:
                send(self.map_result, **dict(req, state='failed', error='请选择机器人实际启用的地图版本后再停止导航'))
                return
            if (req['action'] == 'map.activate' and same and not self.paused and self.stopped()
                    and not activation_issue(self, self.manifest, time.monotonic())):
                send(self.map_result, **dict(req, state='active', snapshot_id=self.active['snapshot_id']))
                return
            # 主机重启后可能有已选地图，但用户服务尚未启动。回滚应恢复此前的停止状态。
            if not warm and self.active:
                self.paused = True
            self.installing, self.map_seen, self.canceled = req, time.monotonic(), False
            self.progress = '正在停止导航' if req['action'] == 'map.stop' else '正在校验地图包并启动导航'
            self.reply_progress()
            self.map_job = self.pool.submit(self.operate_map, req)
        except (OSError, subprocess.SubprocessError):
            send(self.map_result, **dict(req, state='failed', error='无法读取导航服务状态，请检查用户服务'))
        except (TypeError, KeyError, AttributeError, ValueError):
            return

    def poll_install(self):
        if not self.map_job or not self.map_job.done():
            return
        try:
            self.active = self.map_job.result()
            self.manifest = self.expected(self.active) if self.active else None
            stopped = self.installing and self.installing['action'] == 'map.stop'
            if self.installing:
                self.paused = bool(stopped)
            result = dict(state='stopped' if stopped else 'active', snapshot_id=self.active['snapshot_id'] if self.active else '')
        except Exception as exc:
            self.nav.get_logger().error(str(exc))
            result = dict(state='failed', error=str(exc)[:300])
        if self.installing:
            self.last_reply = dict(self.installing, **result)
            send(self.map_result, **self.last_reply)
        self.map_job = self.installing = None

    def command(self, msg):
        try:
            req = json.loads(msg.data)
            now = time.monotonic()
            if type(req.get('protocol')) is not int or req['protocol'] != 2:
                return
            if req['action'] == 'interlock':
                if self.route and req['boot_id'] == self.boot and req['run_uid'] == self.route.packet['run_uid']:
                    self.route.stop('failed','控制权被接管或设备健康检查失败')
                return
            if req['action'] == 'lease':
                if self.route and req['boot_id'] == self.boot and -.5 <= time.time()-req['sent_at'] <= 2:
                    self.route.control(req, now)
                return
            reply = {k:req[k] for k in ('command_uid','queue_id','identity_uid','generation','run_uid','action')}
            reply['patrol_control'] = 2
            try:
                if not self.active:
                    raise ValueError('尚未启用导航地图')
                check_request(req, self.active['version_uid'], self.clear)
                if self.last and self.last['queue_id'] != req['queue_id']:
                    raise ValueError('队列已更换，请本机确认后重新绑定')
                old = self.last.get('generation', 0)
                same = req['generation'] == old
                if same and any(req[k] != self.last[k] for k in ('identity_uid','run_uid')):
                    raise ValueError('轮次身份冲突')
                if req['generation'] < old:
                    state = 'superseded'
                elif req['action'] == 'stop':
                    if self.route:
                        if not same:
                            raise ValueError('存在其他巡检轮次')
                        self.route.stop('canceled')
                    if self.stopped() and (not self.route or self.route.stage in TERMINAL):
                        self.route = None
                        self.interrupted = False
                        self.last = reply.copy()
                        atomic_json(self.record, self.last)
                        state = 'stopped'
                    else:
                        state = 'pending'
                elif same:
                    state = 'running' if self.route and not self.route.finish else 'superseded'
                elif self.interrupted or self.route or self.map_job or self.paused or self.maps.journal.exists() or not self.stopped() or not self.healthy(self.manifest):
                    raise ValueError('未停稳、地图或导航防护未就绪')
                else:
                    standby = self.config.get('standby')
                    if standby:
                        standby = dict(zip(('x','y','yaw'),standby))
                        if not self.clear(standby):
                            standby = None
                    engine = RouteEngine(req, now, time.time(), standby)
                    atomic_json(self.record, reply)
                    self.route, self.last = engine, reply.copy()
                    state = 'running'
                send(self.reply, **reply, state=state)
            except (ValueError, KeyError, AttributeError, TypeError, OSError, ArithmeticError) as exc:
                send(self.reply, **reply, state='failed', error=str(exc)[:300])
        except (KeyError, AttributeError, ValueError, TypeError):
            return

    def dispatch(self, target, *, plan=False):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.nav.get_clock().now().to_msg()
        pose = goal.pose.pose
        pose.position.x, pose.position.y = float(target['x']), float(target['y'])
        pose.orientation.z = math.sin(target['yaw']/2)
        pose.orientation.w = math.cos(target['yaw']/2)
        self.pending, self.requested = True, time.monotonic()
        self.planning = plan
        if plan:
            self.path = []
            request = ComputePathToPose.Goal()
            request.goal = goal.pose
            request.use_start = False
            self.planner.send_goal_async(request).add_done_callback(self.accepted)
        else:
            self.action.send_goal_async(goal).add_done_callback(self.accepted)

    def accepted(self, future):
        self.pending = False
        self.goal = future.result()
        if self.goal.accepted:
            self.goal.get_result_async().add_done_callback(self.done)
        else:
            self.goal, self.result = None, 'failure'

    def done(self, future):
        self.goal, self.canceling = None, False
        self.result = 'failure'
        if self.planning:
            self.planning = False
            if future.result().status == 4 and self.route and self.route.moving:
                path = future.result().result.path
                if (path.header.frame_id == 'map' and path.poses and all(
                        self.clear(dict(x=p.pose.position.x, y=p.pose.position.y)) for p in path.poses)):
                    self.result = None
                    self.plan_ready = True
            return
        if future.result().status == 5 and self.route and self.route.moving:
            self.route.stop('failed', '导航目标被外部取消，请重新下发任务')
            return
        if future.result().status == 4 and self.route and self.pose:
            point = self.route.target
            x,y,yaw = self.pose
            if (math.hypot(x-point['x'],y-point['y']) <= self.config['standby_xy_tolerance']
                    and abs(math.remainder(yaw-point['yaw'],2*math.pi)) <= self.config['standby_yaw_tolerance']):
                self.result = 'success'

    def sample(self):
        try:
            tf = self.tf.lookup_transform('map', self.config['robot_base_frame'], Time())
            p, q = tf.transform.translation, tf.transform.rotation
            pose = (p.x,p.y,math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z)))
            if self.fresh(tf) and all(math.isfinite(n) for n in pose):
                return pose
        except Exception:
            return None

    def tick(self):
        now = time.monotonic()
        self.pose = self.sample()
        self.poll_install()
        if not self.active:
            return
        usable = not self.paused and not self.map_job and not self.maps.journal.exists()
        located = usable and not localization_issue(self, self.manifest, now)
        healthy = usable and self.healthy(self.manifest)
        reason = '导航已停止' if self.paused else '正在切换导航地图'
        if usable:
            reason = '' if healthy else activation_issue(self, self.manifest, now)
        r = self.route
        limit = 0.
        if r:
            if r.moving and self.speed > r.route['speed'] + .08:
                self.overspeed_since = self.overspeed_since or now
                if now - self.overspeed_since > .5:
                    r.stop('failed','实测速度超过路线限速')
            else:
                self.overspeed_since = None
            if self.pending and now-self.requested > 5:
                r.stop('failed', 'Nav2 目标确认超时')
            if self.planning and self.goal and now - self.requested > 15:
                r.stop('failed', '规划超时')
            action = r.tick(now, time.time(), healthy=healthy, still=self.stopped(),
                            moving=self.speed >= .02 or self.turn >= .03,
                            busy=bool(self.goal or self.pending), result=self.result)
            self.result = None
            if self.last_stage != (r.stage, r.index, r.lap):
                self.last_stage = (r.stage, r.index, r.lap)
                self.nav.get_logger().info(
                    f"run={r.packet['run_uid']} map={self.active['version_uid']} stage={r.stage} "
                    f"point={r.index+1} lap={r.lap} speed={self.speed:.3f} limit={r.route['speed']} {r.error}")
            if self.plan_ready:
                self.plan_ready = False
                if r.moving and healthy:
                    self.dispatch(r.target)
            elif action == 'send':
                self.dispatch(r.target, plan=True)
            elif action == 'cancel' and self.goal and not self.canceling:
                self.goal.cancel_goal_async()
                self.canceling = True
            if r.moving and self.goal and not self.planning and healthy:
                limit = float(r.route['speed'])
        send(self.limit, speed=limit, snapshot_id=self.active['snapshot_id'], sent_at=time.time())
        if now - self.last_status < .2:
            return
        self.last_status = now
        x,y,yaw = self.pose if located else (None,None,None)
        send(self.position, x=x, y=y, orientation=[0.,0.,math.sin(yaw/2),math.cos(yaw/2)] if located else None,
             status='error' if not located else 'navigating' if r and r.moving else 'standby')
        self.seq += 1
        if not r:
            if self.interrupted and self.stopped():
                send(self.status, protocol=2, phase='stopped', stage='failed', boot_id=self.boot,
                     sequence=self.seq, observed_at=datetime.now(timezone.utc).isoformat(), stale=False,
                     error='管理服务重启，已中止原轮次', version_uid=self.active['version_uid'],
                     queue_id=self.last['queue_id'], run_uid=self.last['run_uid'], generation=self.last['generation'])
                return
            send(self.status, protocol=2, phase='stopped', boot_id=self.boot, sequence=self.seq,
                 observed_at=datetime.now(timezone.utc).isoformat(), stale=not healthy or not self.stopped(),
                 error=reason or ('定位正常，运动防护未就绪' if located and not healthy else ''),
                 version_uid=self.active['version_uid'])
            return
        send(self.status, protocol=2, phase='stopped' if r.stage in TERMINAL else 'stopping' if r.finish else 'running',
             boot_id=self.boot, sequence=self.seq, observed_at=datetime.now(timezone.utc).isoformat(),
             stale=False, error=r.error, queue_id=r.packet['queue_id'], run_uid=r.packet['run_uid'],
             generation=r.packet['generation'], stage=r.stage, version_uid=r.route['version_uid'],
             point=r.index+1, lap=r.lap, remaining=r.remaining or 0, speed=self.speed,
             path=self.path if r.moving and now-self.path_time < 2 else [], control_revision=r.revision)


def create_nodes(cfg, sn):
    from bw_utils.dds_scope import apply_control, local_context
    if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', sn):
        raise ValueError('无效的机器人 SN，禁止使用空命名空间或多级路径')
    if cfg['nav_domain_id'] == cfg['server_domain_id']:
        raise ValueError('导航域和控制域必须分开')
    apply_control()
    nodes = []
    for key, name in [('nav_domain_id','bw_patrol_host'), ('server_domain_id','bw_patrol_bridge')]:
        context = Context()
        with local_context() if key == 'nav_domain_id' else nullcontext():
            rclpy.init(args=[], context=context, domain_id=cfg[key])
            node = rclpy.create_node(name, namespace='/'+sn, context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        nodes.append((node, executor))
    return nodes


def main():
    cfg = yaml.safe_load(Path(sys.argv[1]).read_text())
    nodes = create_nodes(cfg, sys.argv[2])
    host = Host(nodes[0][0], nodes[1][0], cfg)
    last = 0.
    try:
        while all(node.context.ok() for node,_ in nodes):
            for _, executor in nodes:
                executor.spin_once(timeout_sec=.002)
            if time.monotonic()-last >= .05:
                host.tick()
                last = time.monotonic()
    finally:
        host.canceled = True
        for node, executor in nodes:
            executor.shutdown()
            node.destroy_node()
            node.context.try_shutdown()


if __name__ == '__main__':
    main()
