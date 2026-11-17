#!/usr/bin/env python3
"""One live release/alignment/insertion check; never uses simulator ground truth."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from std_srvs.srv import SetBool
from sensor_msgs.msg import JointState


class Check(Node):
    def __init__(self):
        super().__init__('group17_repaired_docking_check', parameter_overrides=[
            Parameter('use_sim_time', value=True)])
        self.data = {}
        self.times = {}
        self.lift = None
        self.lift_time = -math.inf
        for topic in ('/docking/status', '/aruco/status', '/aruco/quality',
                      '/localisation/fusion_status'):
            self.create_subscription(String, topic, self.callback(topic), qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.joints, qos_profile_sensor_data)
        self.release = self.create_client(SetBool, '/mdp/follower/set_control')
        self.enable = self.create_client(SetBool, '/docking/set_enabled')

    def callback(self, topic):
        def receive(msg):
            try:
                value = json.loads(msg.data)
            except (ValueError, TypeError):
                value = msg.data
            self.data[topic], self.times[topic] = value, time.monotonic()
        return receive

    def joints(self, msg):
        if 'fork_lift_joint' in msg.name:
            index = msg.name.index('fork_lift_joint')
            if index < len(msg.position):
                self.lift, self.lift_time = msg.position[index], time.monotonic()

    def fresh(self, topic, timeout=0.75):
        return time.monotonic()-self.times.get(topic, -math.inf) <= timeout

    def ready(self):
        dock = self.data.get('/docking/status', {})
        fusion = self.data.get('/localisation/fusion_status', {})
        return (isinstance(dock, dict) and isinstance(fusion, dict)
                and dock.get('repair_version') == 'docking-repair-20261117-r3-25cm'
                and dock.get('state') == 'DISABLED'
                and not dock.get('odometry_fault') and not dock.get('fusion_health_problem')
                and fusion.get('ready') is True and self.fresh('/localisation/fusion_status')
                and self.data.get('/aruco/status') == 'valid' and self.fresh('/aruco/status')
                and self.lift is not None and math.isfinite(self.lift) and abs(self.lift) <= .005
                and time.monotonic()-self.lift_time < .5
                and self.release.service_is_ready() and self.enable.service_is_ready())

    def call(self, client, enabled, timeout=12):
        if not client.service_is_ready():
            raise RuntimeError('Control service is unavailable')
        future = client.call_async(SetBool.Request(data=enabled))
        deadline = time.monotonic()+timeout
        while rclpy.ok() and not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.1)
        if not future.done():
            raise RuntimeError('Control service response timed out')
        response = future.result()
        print(response.message, flush=True)
        if not response.success:
            raise RuntimeError(response.message)

    def report(self, full=False):
        dock = self.data.get('/docking/status', {})
        if full:
            print(json.dumps(self.data, indent=2, allow_nan=False), flush=True)
            return
        control = dock.get('control', {}) if isinstance(dock, dict) else {}
        print(json.dumps({
            'state': dock.get('state') if isinstance(dock, dict) else dock,
            'reason': dock.get('reason') if isinstance(dock, dict) else '',
            'vision': self.data.get('/aruco/status'),
            'line_m': control.get('line_error'),
            'heading_rad': control.get('heading_error'),
            'v_m_s': control.get('command_v'),
            'w_rad_s': control.get('command_w'),
            'turn_first': control.get('turn_first'),
            'fork_tip_gap_m': control.get('fork_tip_gap'),
            'insertion_remaining_m': control.get('insertion_remaining'),
        }, allow_nan=False), flush=True)


def stop_process(process):
    if process.poll() is not None:
        return
    for sig, wait in ((signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)):
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=wait)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--workspace', type=Path, required=True)
    parser.add_argument('--close-on-finish', action='store_true',
                        help='Close launched windows immediately after the check')
    args = parser.parse_args()
    folder = Path.home()/'Desktop'/time.strftime('Group17_Docking_Check_%Y%m%d_%H%M%S')
    folder.mkdir(parents=True, exist_ok=False)
    processes, handles, node = [], [], None
    activation_requested = False
    success = False
    interrupted = False
    print('Starting one live check. After a confirmed stop, windows stay open until Enter. '
          'Ctrl+C stops the check and its launched processes.', flush=True)
    print('Logs: '+str(folder), flush=True)
    rclpy.init()
    try:
        node = Check()
        # Never share velocity ownership with an already running test.
        if node.enable.wait_for_service(timeout_sec=2):
            raise RuntimeError('A docking process is already running. Close previous launch terminals first.')
        commands = [
            ('simulation', ['ros2','launch','group17_forklift','integration.launch.py',
                'closed_room:=true','gui:=true','rviz:=false','vision:=false',
                'navigation:=false','fusion_wall_timeout:=0.75']),
            ('vision', ['ros2','launch','group17_forklift','vision.launch.py',
                'show_debug:=true','require_navigation_release:=true','fusion_wall_timeout:=0.75']),
            ('navigation', ['ros2','launch','mdp_keran','navigation.launch.py','enabled:=false']),
        ]
        for name, command in commands:
            handle = (folder/(name+'.log')).open('w')
            handles.append(handle)
            processes.append(subprocess.Popen(command, cwd=args.workspace,
                stdout=handle, stderr=subprocess.STDOUT, start_new_session=True))
        deadline, next_report = time.monotonic()+75, 0
        while not node.ready():
            if any(p.poll() is not None for p in processes):
                raise RuntimeError('A launch exited; the last log lines are printed below.')
            if time.monotonic() >= deadline:
                raise RuntimeError('Readiness timed out. No docking activation was sent.')
            rclpy.spin_once(node, timeout_sec=.1)
            if time.monotonic() >= next_report:
                node.report(); next_report = time.monotonic()+5
        print('READY: patched controller, live vision, healthy fused odometry and lowered forks.', flush=True)
        node.call(node.release, False)
        activation_requested = True
        node.call(node.enable, True)
        deadline, next_report = time.monotonic()+120, 0
        while True:
            rclpy.spin_once(node, timeout_sec=.1)
            state = node.data.get('/docking/status', {}).get('state')
            if time.monotonic() >= next_report:
                node.report(); next_report = time.monotonic()+2
            if state == 'FAILED':
                raise RuntimeError('Docking stopped with FAILED; see final data below.')
            if state == 'DONE':
                success = True
                print('DONE: controller reports alignment and bounded insertion complete.', flush=True)
                print('This does not certify pallet pickup or navigation arrival.', flush=True)
                break
            if not node.fresh('/docking/status', 2):
                raise RuntimeError('Docking status stopped arriving')
            if time.monotonic() >= deadline:
                raise RuntimeError('Observer timeout; disabling docking now')
        node.report(full=True)
    except KeyboardInterrupt:
        interrupted = True
        print('\nInterrupted; stopping docking.', flush=True)
    except Exception as exc:
        print('CHECK STOPPED: '+str(exc), flush=True)
        if node is not None:
            node.report(full=True)
    finally:
        disable_confirmed = False
        if node is not None and rclpy.ok() and activation_requested:
            try:
                node.call(node.enable, False, timeout=4)
                disable_confirmed = True
            except Exception as exc:
                print('Disable response unavailable: '+str(exc), flush=True)
        if node is not None:
            (folder/'final_data.json').write_text(json.dumps(node.data, indent=2)+'\n')
        # Preserve the stopped scene for inspection, never a live enabled run.
        # If disabling failed or a launch died, clean up immediately instead.
        if (disable_confirmed and not interrupted and not args.close_on_finish
                and sys.stdin.isatty() and processes
                and all(p.poll() is None for p in processes)):
            print('DOCKING DISABLED. Gazebo and camera windows remain open for inspection. '
                  'No automatic retry will run.', flush=True)
            print('Saved final data: '+str(folder/'final_data.json'), flush=True)
            try:
                input('Press Enter to close this check and its windows, or Ctrl+C to exit: ')
            except (KeyboardInterrupt, EOFError):
                pass
        print('Closing the process groups started by this check.', flush=True)
        # The check owns only the process groups it started.
        for process in reversed(processes):
            stop_process(process)
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for handle in handles:
            handle.close()
        if not success:
            for name in ('simulation', 'vision', 'navigation'):
                path = folder/(name+'.log')
                if path.exists():
                    print('\nLAST LOG LINES: '+name, flush=True)
                    print('\n'.join(path.read_text(errors='replace').splitlines()[-12:]), flush=True)
        print('Saved logs and final data: '+str(folder), flush=True)
    return 0 if success else 1


if __name__ == '__main__':
    raise SystemExit(main())
