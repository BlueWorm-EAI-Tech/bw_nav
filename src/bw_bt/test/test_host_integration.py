"""Linux ROS2 双域联测：真实 bw_bt、假 Nav2、真实 JSON topic 与定位消息。"""
from contextlib import ExitStack
from datetime import datetime, timedelta, timezone
from hashlib import sha256
import json
from pathlib import Path
import random
import subprocess
import time
from uuid import uuid4
import pytest
import yaml

pytest.importorskip('rclpy')
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionServer, CancelResponse
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.task import Future
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def cleanup_process(p):
    if p.poll() is None:
        p.terminate()
        try:p.wait(5)
        except subprocess.TimeoutExpired:p.kill();p.wait(5)


class Harness:
    def __init__(self, stack, root):
        nav_domain,agent_domain=random.sample(range(20,100),2)
        self.sn='TEST_'+uuid4().hex[:12];prefix='/'+self.sn
        self.nodes=[];self.executors=[]
        for domain in (nav_domain,agent_domain):
            ctx=Context();ctx.init(args=[],domain_id=domain);stack.callback(ctx.try_shutdown)
            n=Node('test_'+uuid4().hex[:12],context=ctx);stack.callback(n.destroy_node)
            e=SingleThreadedExecutor(context=ctx);e.add_node(n);stack.callback(e.shutdown)
            self.nodes.append(n);self.executors.append(e)
        nav,agent=self.nodes
        self.results=[];self.states=[];self.goals=[];self.canceled=[];self.lease=None
        self.map_id='a'*64;folder=root/'maps/releases'/self.map_id;folder.mkdir(parents=True)
        (folder/'source-manifest.json').write_text(json.dumps(dict(snapshot_id=self.map_id,
            geometry=dict(width=10,height=10,resolution=1.,origin=[0.,0.,0.]),occupancy_digest=sha256(bytes(100)).hexdigest())))
        (root/'maps/active.json').write_text(json.dumps(dict(snapshot_id=self.map_id)))
        self.cmd=agent.create_publisher(String,prefix+'/patrol/navigation/command',10)
        self.lease_pub=agent.create_publisher(String,prefix+'/patrol/navigation/lease',10)
        agent.create_subscription(String,prefix+'/patrol/navigation/result',lambda m:self.results.append(json.loads(m.data)),10)
        agent.create_subscription(String,prefix+'/navigation/state',lambda m:self.states.append(json.loads(m.data)),10)
        self.tf=nav.create_publisher(TFMessage,'/tf',10)
        self.diag=nav.create_publisher(DiagnosticArray,'/alignment_status',10)
        self.odom=nav.create_publisher(Odometry,'/nav2_odom',10)
        self.map=nav.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.live=True;self.moving=False;self.sequence=0;self.boot=str(uuid4())
        action='/'+self.sn+'/navigate_to_pose'
        def accept(h):self.goals.append((h,Future()));h.execute()
        async def execute(h):
            await next(f for handle,f in self.goals if handle==h)
            return NavigateToPose.Result()
        def cancel(h):self.canceled.append(h);return CancelResponse.ACCEPT
        server=ActionServer(nav,NavigateToPose,action,execute,handle_accepted_callback=accept,cancel_callback=cancel)
        stack.callback(server.destroy)
        nav.create_timer(.05,self.sensors);agent.create_timer(.1,self.send_lease)
        config=dict(nav_domain_id=nav_domain,server_domain_id=agent_domain,robot_sn=self.sn,
                    state_file=str(root/'state/patrol.json'),map_snapshot_root=str(root/'maps'),route_snapshot_id=self.map_id,
                    navigate_action=action,mission_actions=[action],execution_actions=[],robot_base_frame='base_footprint',
                    map_topic='/map',diagnostics_topic='/alignment_status',odom_topic='/nav2_odom',
                    patrol_a=[1.,1.,0.],patrol_b=[2.,2.,0.],tick_hz=20.,status_hz=10.,action_timeout_sec=1.,retry_sec=.1,
                    pose_max_age_sec=.5,use_sim_time=False)
        file=root/'config.yaml';file.write_text(yaml.safe_dump(config))
        binary=Path(get_package_prefix('bw_bt'))/'lib/bw_bt/bw_bt_node'
        log=stack.enter_context((root/'node.log').open('wb'))
        self.proc=subprocess.Popen([str(binary),str(file)],stdout=log,stderr=log);stack.callback(cleanup_process,self.proc)

    def sensors(self):
        if not self.live:return
        t=TransformStamped();t.header.stamp=self.nodes[0].get_clock().now().to_msg()
        t.header.frame_id='map';t.child_frame_id='base_footprint';t.transform.rotation.w=1.
        self.tf.publish(TFMessage(transforms=[t]))
        d=DiagnosticStatus();d.name='lidar_localization_ros2/alignment';d.level=0
        d.values=[KeyValue(key=k,value=v) for k,v in dict(fitness_score='.1',has_converged='true',failure_category='healthy',accepted_gap_sec='0').items()]
        self.diag.publish(DiagnosticArray(header=t.header,status=[d]))
        o=Odometry();o.header=t.header;o.twist.twist.linear.x=.2 if self.moving else 0.;self.odom.publish(o)
        m=OccupancyGrid();m.header=t.header;m.info.width=m.info.height=10;m.info.resolution=1.;m.info.origin.orientation.w=1.;m.data=[0]*100;self.map.publish(m)

    def send_lease(self):
        if self.lease:
            self.sequence+=1
            value={k:self.lease[k] for k in ('queue_id','run_uid','generation','identity_uid')}
            value.update(protocol=1,agent_boot_id=self.boot,sequence=self.sequence,observed_at=time.time(),ttl_seconds=.5,control_allowed=True)
            self.lease_pub.publish(String(data=json.dumps(value)))

    def spin(self, seconds=.2):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            assert self.proc.poll() is None
            for e in self.executors:e.spin_once(timeout_sec=.005)

    def until(self, predicate, seconds=8):
        end=time.monotonic()+seconds
        while not predicate():
            assert time.monotonic()<end,'Timed out; inspect node.log'
            self.spin(.05)

    def command(self, action='start'):
        now=datetime.now(timezone.utc)
        if not hasattr(self,'request'):
            self.request=dict(protocol=1,command_uid=str(uuid4()),queue_id='queue',run_uid=str(uuid4()),identity_uid=str(uuid4()),
                generation=1,action='start',starts_at=(now-timedelta(seconds=1)).isoformat(),ends_at=(now+timedelta(seconds=60)).isoformat())
        value=dict(self.request,action=action)
        if action=='stop':value['command_uid']=str(uuid4())
        self.cmd.publish(String(data=json.dumps(value)));return value

    def terminal(self):
        for h,f in self.goals:
            if h.is_active and h.is_cancel_requested:h.canceled();f.set_result(None)


def test_start_duplicate_stop_waits_stationary_and_lease_timeout(tmp_path):
    with ExitStack() as stack:
        h=Harness(stack,tmp_path)
        h.until(lambda:h.cmd.get_subscription_count()>0 and h.states and h.states[-1]['map'] is not None and h.states[-1]['localization_valid'])
        start=h.command();h.lease=start
        h.until(lambda:any(r['state']=='running' for r in h.results));assert len(h.goals)==1
        h.command();h.spin(.3);assert len(h.goals)==1
        h.moving=True;stop=h.command('stop');h.lease=None
        h.until(lambda:bool(h.canceled));h.spin(.2)
        assert not any(r['state']=='stopped' for r in h.results)
        h.terminal();h.spin(.3);assert not any(r['state']=='stopped' for r in h.results)
        h.moving=False;h.until(lambda:any(r['command_uid']==stop['command_uid'] and r['state']=='stopped' for r in h.results))
        h.command();h.spin(.3);assert len(h.goals)==1
        h.request=dict(start,command_uid=str(uuid4()),run_uid=str(uuid4()),generation=2)
        h.command();h.lease=h.request;h.until(lambda:len(h.goals)==2)
        h.lease=None;h.until(lambda:len(h.canceled)>=2)
        h.terminal();h.until(lambda:h.states[-1]['navigation']['phase']=='stopped')
        assert any('租约' in r.get('error','') for r in h.results)
        assert h.states[-1]['x']==0. and h.states[-1]['map']['snapshot_id']==h.map_id


def test_stale_localization_cancels_active_goal(tmp_path):
    with ExitStack() as stack:
        h=Harness(stack,tmp_path)
        h.until(lambda:h.cmd.get_subscription_count()>0 and h.states and h.states[-1]['map'] is not None and h.states[-1]['localization_valid'])
        h.lease=h.command();h.until(lambda:bool(h.goals))
        h.live=False;h.until(lambda:bool(h.canceled));h.spin(.6)
        assert h.states[-1]['pose_valid'] is False
