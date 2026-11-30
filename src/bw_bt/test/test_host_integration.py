"""Linux ROS2 双域联测：真实 bw_bt、假 Nav2、真实 JSON topic 与定位消息。"""
from contextlib import ExitStack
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
from nav_msgs.msg import OccupancyGrid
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
        self.states=[];self.goals=[];self.canceled=[]
        self.cmd=agent.create_publisher(String,prefix+'/patrol/navigation/command',10)
        agent.create_subscription(String,prefix+'/navigation/state',lambda m:self.states.append(json.loads(m.data)),10)
        self.prefix=prefix
        self.tf=nav.create_publisher(TFMessage,'/tf',10)
        self.diag=nav.create_publisher(DiagnosticArray,'/alignment_status',10)
        self.map=nav.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.live=True;self.healthy=True;self.position=(0.,0.);self.cells=[0]*100
        action='/'+self.sn+'/navigate_to_pose'
        def accept(h):self.goals.append((h,Future()));h.execute()
        async def execute(h):
            await next(f for handle,f in self.goals if handle==h)
            return NavigateToPose.Result()
        def cancel(h):self.canceled.append(h);return CancelResponse.ACCEPT
        server=ActionServer(nav,NavigateToPose,action,execute,handle_accepted_callback=accept,cancel_callback=cancel)
        stack.callback(server.destroy)
        nav.create_timer(.05,self.sensors)
        config=dict(nav_domain_id=nav_domain,server_domain_id=agent_domain,robot_sn=self.sn,
                    navigate_action=action,mission_actions=[action],execution_actions=[],robot_base_frame='base_footprint',
                    map_topic='/map',diagnostics_topic='/alignment_status',
                    patrol_a=[1.,1.,0.],patrol_b=[2.,2.,0.],standby=[3.,4.,0.],tick_hz=20.,status_hz=10.,action_timeout_sec=1.,retry_sec=.1,
                    pose_max_age_sec=.5,use_sim_time=False)
        file=root/'config.yaml';file.write_text(yaml.safe_dump(config))
        binary=Path(get_package_prefix('bw_bt'))/'lib/bw_bt/bw_bt_node'
        log=stack.enter_context((root/'node.log').open('wb'))
        self.proc=subprocess.Popen([str(binary),str(file)],stdout=log,stderr=log);stack.callback(cleanup_process,self.proc)

    def sensors(self):
        if not self.live:return
        t=TransformStamped();t.header.stamp=self.nodes[0].get_clock().now().to_msg()
        t.header.frame_id='map';t.child_frame_id='base_footprint';t.transform.rotation.w=1.
        t.transform.translation.x,t.transform.translation.y=self.position
        self.tf.publish(TFMessage(transforms=[t]))
        d=DiagnosticStatus();d.name='lidar_localization_ros2/alignment';d.level=DiagnosticStatus.OK if self.healthy else DiagnosticStatus.ERROR
        d.values=[KeyValue(key=k,value=v) for k,v in dict(fitness_score='.1',has_converged='true',failure_category='healthy',accepted_gap_sec='0').items()]
        self.diag.publish(DiagnosticArray(header=t.header,status=[d]))
        m=OccupancyGrid();m.header=t.header;m.info.width=m.info.height=10;m.info.resolution=1.;m.info.origin.orientation.w=1.;m.data=self.cells;self.map.publish(m)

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
        self.cmd.publish(String(data=json.dumps({'action':action})))

    def terminal(self):
        for handle, result in self.goals:
            if handle.is_active and handle.is_cancel_requested:
                handle.canceled(); result.set_result(None)

    def succeed(self, index):
        handle, result = self.goals[index]
        handle.succeed(); result.set_result(None)

    def target(self, index):
        pose=self.goals[index][0].request.pose
        assert pose.header.frame_id=='map'
        return pose.pose.position.x,pose.pose.position.y

    def ready(self):
        self.until(lambda:self.cmd.get_subscription_count()>0 and self.states and self.states[-1]['x'] is not None)

    @property
    def status(self):
        return self.states[-1]['status'] if self.states else None


def test_slim_topics_start_patrol_stop_and_resume(tmp_path):
    with ExitStack() as stack:
        h=Harness(stack,tmp_path)
        h.ready()
        assert h.status=='error' and not h.goals
        assert h.states[-1]==dict(x=0.,y=0.,orientation=[0.,0.,0.,1.],status='error')
        assert {name for name,_ in h.nodes[1].get_topic_names_and_types() if name.startswith(h.prefix+'/')} == {
            h.prefix+'/patrol/navigation/command',h.prefix+'/navigation/state'}
        h.cmd.publish(String(data='{"action":"start","protocol":1}'))
        h.spin(.25);assert not h.goals
        h.command();h.until(lambda:h.status=='navigating')
        assert len(h.goals)==1 and h.target(0)==(1.,1.)
        h.command();h.spin(.2);assert len(h.goals)==1
        h.succeed(0);h.until(lambda:len(h.goals)==2)
        assert h.target(1)==(2.,2.)
        h.succeed(1);h.until(lambda:len(h.goals)==3)
        assert h.target(2)==(1.,1.)
        h.command('stop');h.until(lambda:len(h.canceled)>=1)
        h.until(lambda:h.status=='to_standby');assert len(h.goals)==3
        h.terminal();h.until(lambda:len(h.goals)==4)
        assert h.target(3)==(3.,4.)
        h.command('stop');h.spin(.2);assert len(h.goals)==4
        h.command();h.until(lambda:h.goals[3][0].is_cancel_requested)
        assert len(h.goals)==4
        h.terminal();h.until(lambda:len(h.goals)==5 and h.status=='navigating')
        assert h.target(4)==(1.,1.)
        h.command('stop');h.until(lambda:h.goals[4][0].is_cancel_requested)
        h.terminal();h.until(lambda:len(h.goals)==6)
        assert h.target(5)==(3.,4.)
        h.position=(3.,4.);h.spin(.2);h.succeed(5)
        h.until(lambda:h.status=='standby')
        h.command('stop');h.spin(.25);assert len(h.goals)==6 and h.status=='standby'
        assert all(set(s)=={'x','y','orientation','status'} for s in h.states)


def test_localization_failure_cancels_goal_and_nulls_pose(tmp_path):
    with ExitStack() as stack:
        h=Harness(stack,tmp_path)
        h.ready();h.command();h.until(lambda:h.status=='navigating')
        h.healthy=False;h.until(lambda:h.goals[0][0].is_cancel_requested)
        h.terminal()
        h.until(lambda:h.states[-1]==dict(x=None,y=None,orientation=None,status='error'))
        h.healthy=True;h.until(lambda:h.states[-1]['x'] is not None)
        h.spin(.25);assert len(h.goals)==1 and h.status=='error'


def test_occupied_patrol_target_does_not_move(tmp_path):
    with ExitStack() as stack:
        h=Harness(stack,tmp_path)
        h.cells[11]=100
        h.ready();h.command();h.spin(.6)
        assert not h.goals and h.status=='error'
        assert h.states[-1]['x']==0.
