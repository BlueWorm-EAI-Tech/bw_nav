#!/usr/bin/env python3
"""One-shot backend selection; keep navigation alive if the chassis is unavailable."""
import json
import math
import os
from pathlib import Path
import signal
import stat
import subprocess
import sys
import time


def serial_idle(port):
    try:
        device = os.stat(port)
        if not stat.S_ISCHR(device.st_mode) or not os.access(port, os.R_OK | os.W_OK):
            return False
        for proc in Path('/proc').glob('[0-9]*'):
            try:
                if proc.stat().st_uid != os.getuid():
                    continue
                descriptors = list((proc/'fd').iterdir())
            except FileNotFoundError:
                continue
            except PermissionError:
                # Privileged fuser below also checks processes hiding their fd table.
                continue
            for fd in descriptors:
                try:
                    if fd.stat().st_rdev == device.st_rdev:
                        return False
                except FileNotFoundError:
                    continue
        # Check other UIDs without prompting. Failure to obtain visibility must
        # not turn an SDK timeout into a second serial transmitter.
        cmd = ['fuser', '-s', os.path.realpath(port)]
        if os.geteuid():
            cmd = ['sudo', '-n', '--'] + cmd
        result = subprocess.run(cmd, capture_output=True, timeout=3)
        if result.stderr:
            print('串口检查失败:', result.stderr.decode(errors='replace').strip(), flush=True)
        return result.returncode == 1 and not result.stderr
    except (OSError, subprocess.TimeoutExpired):
        return False


class Frames:
    def __init__(self):
        self.stamp = self.count = self.seen = 0

    def observe(self, msg):
        from pro_feedback_joint_states import mapped_feedback
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        if (stamp <= self.stamp or abs(time.time_ns()-stamp) > 1_000_000_000
                or mapped_feedback(msg, -100.) is None):
            return
        now = time.monotonic()
        self.count = self.count + 1 if now-self.seen < 1.5 else 1
        self.seen, self.stamp = now, stamp

    def ready(self):
        return self.count >= 2 and time.monotonic()-self.seen < 1.5


# In a separate session so Ctrl+C goes to the relay first, not to every child.
_CHILD = """import ctypes,os,signal,sys
if ctypes.CDLL(None).prctl(1,signal.SIGTERM,0,0,0) != 0 or os.getppid()!=int(sys.argv[1]):
    sys.exit(1)
os.execv(sys.argv[2],sys.argv[2:])"""


def spawn(cmd):
    return subprocess.Popen([sys.executable,'-c',_CHILD,str(os.getpid()),*cmd],
                            start_new_session=True, stdin=subprocess.DEVNULL)


def stop(proc, timeout=3):
    if proc is None or proc.poll() is not None:
        return
    proc.terminate()
    try:
        proc.wait(timeout)
    except subprocess.TimeoutExpired:
        proc.kill()
        proc.wait()


def node_cmd(pkg, exe, sn, params):
    from ament_index_python.packages import get_package_prefix
    import yaml
    path = Path(get_package_prefix(pkg))/'lib'/pkg/exe
    cmd = [str(path),'--ros-args','-r',f'__ns:=/{sn}']
    for key, value in params.items():
        # Numeric-looking strings such as robot_version must stay strings.
        val = yaml.safe_dump(value, default_flow_style=True).splitlines()[0]
        cmd.extend(['-p', f'{key}:={val}'])
    return cmd


def main(config):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState
    from ament_index_python.packages import get_package_prefix
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'launch'))
    from nav_domain_manager import discover, middleware_for
    cfg = json.loads(config)
    sn, requested, nav = cfg['sn'], cfg['backend'], int(os.environ['ROS_DOMAIN_ID'])
    if requested not in ('sdk', 'serial', 'external', 'none'):
        raise ValueError('Invalid chassis backend')
    motion = cfg['motion'] and requested != 'none'
    timeout, rate = cfg['timeout'], cfg['rate']
    if not math.isfinite(timeout) or timeout <= 0 or not math.isfinite(rate) or rate < 0:
        raise ValueError('Invalid sdk_startup_timeout or feedback_bridge_rate')
    quitting = False
    def shutdown(*_):
        nonlocal quitting
        quitting = True
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, shutdown)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('chassis_backend_manager')
    log = node.get_logger()
    frames = Frames()
    from rclpy.qos import qos_profile_sensor_data
    if requested == 'sdk':
        node.create_subscription(JointState, f'/{sn}/joint_states_fdb_V3', frames.observe,
                                 qos_profile_sensor_data)
    feedback = control = serial = relay = None
    remote = None
    selected = None
    if motion and requested == 'sdk' and 0 < rate <= 2:
        log.warning('SDK 控制需要新鲜反馈，控制模式不对反馈降至 2 Hz 或更低')
        rate = 0.
    def bridge(mode):
        pkg = 'bw_nav_domain_bridge'
        exe = Path(get_package_prefix(pkg))/'lib'/pkg/'nav_domain_bridge'
        return spawn([str(exe),'--nav-domain',str(nav),'--teleop-domain',str(remote),
                      '--sn',sn,'--feedback-rate',str(rate),mode])
    def start_relay(kind):
        params = dict(cfg['relay'], output_topic='input/sdk/cmd_vel' if kind=='sdk' else 'Teleop/cmd_vel',
                      switch_input_mode='sdk' if kind=='sdk' else '')
        return spawn(node_cmd('bw_fastlio_nav2','nav_cmd_relay.py',sn,params))
    try:
        deadline = time.monotonic()+timeout
        next_check = 0.
        while not quitting and selected is None:
            now = time.monotonic()
            if requested in ('sdk', 'none') and now >= next_check:
                next_check = now + 1
                candidate = discover(sn, cfg['teleop'])
                if candidate != remote or (feedback and feedback.poll() is not None):
                    stop(feedback)
                    feedback = None
                    remote = candidate
                    frames.count = 0
                    if remote is not None:
                        if remote == nav:
                            raise RuntimeError('External domain collides with navigation domain')
                        if cfg['teleop'] == 'auto' and middleware_for(sn) != os.environ.get('RMW_IMPLEMENTATION'):
                            raise RuntimeError('External RMW changed; restart navigation before taking control')
                        log.info(f'{sn}: feedback bridge {remote} -> {nav}')
                        feedback = bridge('--feedback-only')
            if requested in ('serial', 'external'):
                selected = requested
            elif not motion:
                # Observe only, including none; never fall back to an active transmitter.
                pass
            elif feedback and feedback.poll() is None and frames.ready():
                selected = 'sdk'
            elif now >= deadline:
                port = cfg['serial']['port_name']
                if cfg['fallback'] and serial_idle(port):
                    log.warning(f'No valid V3 feedback for {timeout}s; exclusive fallback: {port}')
                    selected = 'serial'
                else:
                    log.error('SDK 反馈超时，未启用或无法安全回退串口；禁止运动，继续等待反馈。')
                    deadline = math.inf
            if selected is None:
                rclpy.spin_once(node, timeout_sec=.1)
        if quitting:
            return
        log.info(f'Backend selected: {selected}, motion={motion}')
        if selected == 'serial':
            stop(feedback)
            feedback = None
            # A standalone serial node still supplies joint feedback for the
            # Pro self-filter during disarmed bringup. Only the relay requests power.
            serial = spawn(node_cmd('bw_serial','mantis_comm_node',sn,cfg['serial']))
        elif selected == 'sdk':
            control = bridge('--control-only')
        elif not motion:
            return
        if motion and not quitting:
            relay = start_relay(selected)
        while not quitting:
            for label, child in [('feedback',feedback),('control',control),('serial',serial),('relay',relay)]:
                if child and child.poll() is not None:
                    log.error(f'{label} exited ({child.returncode}); motion inhibited, no automatic restart')
                    return 1
            rclpy.spin_once(node, timeout_sec=.1)
    finally:
        stop(relay, 4)
        stop(control)
        stop(serial)
        stop(feedback)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main(sys.argv[1]))
