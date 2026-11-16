#!/usr/bin/env python3
"""Start the local forklift/SLAM stack with motion disabled and inspect inputs."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener


def main():
    out = Path(__file__).resolve().parents[1]/'evidence/local_integration'
    out.mkdir(parents=True,exist_ok=True)
    counts = dict(scan=0,odom=0,filtered=0,map=0,commands=0)
    state = dict(nonzero_commands=0)
    rclpy.init()
    node = rclpy.create_node('live_input_check')
    buffer = Buffer()
    listener = TransformListener(buffer,node)
    durable = QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def count(key):
        def callback(msg):
            counts[key] += 1
        return callback
    def on_map(msg):
        counts['map'] += 1
        state['map_frame'] = msg.header.frame_id
        state['map_shape'] = [msg.info.width,msg.info.height]
        state['resolution'] = msg.info.resolution
    def on_status(msg):
        state['planner_status'] = msg.data
    def on_command(msg):
        counts['commands'] += 1
        if abs(msg.twist.linear.x)>1e-9 or abs(msg.twist.angular.z)>1e-9:
            state['nonzero_commands'] += 1
    node.create_subscription(LaserScan,'/scan',count('scan'),qos_profile_sensor_data)
    node.create_subscription(Odometry,'/drive_controller/odom',count('odom'),qos_profile_sensor_data)
    node.create_subscription(Odometry,'/odometry/filtered',count('filtered'),qos_profile_sensor_data)
    node.create_subscription(OccupancyGrid,'/map',on_map,durable)
    node.create_subscription(String,'/mdp/status',on_status,durable)
    node.create_subscription(TwistStamped,'/drive_controller/cmd_vel',on_command,10)
    log = (out/'live_inputs.log').open('w')
    process = subprocess.Popen(['ros2','launch','mdp_keran','local_integration.launch.py',
                                'gui:=false','enabled:=false'],stdout=log,stderr=subprocess.STDOUT,
                               start_new_session=True)
    begin = time.monotonic()
    try:
        while time.monotonic()-begin < 65 and process.poll() is None:
            rclpy.spin_once(node,timeout_sec=.1)
            state['tf_map_base'] = buffer.can_transform('map','base_footprint',rclpy.time.Time())
            if (time.monotonic()-begin>30 and all(counts[k]>0 for k in ('scan','odom','filtered','map'))
                    and state['tf_map_base'] and state.get('planner_status')=='waiting_for_goal'):
                break
        passed = (all(counts[k]>0 for k in ('scan','odom','filtered','map')) and state.get('tf_map_base',False)
                  and state.get('planner_status')=='waiting_for_goal' and counts['commands']==0 and state['nonzero_commands']==0)
        report = dict(passed=passed,counts=counts,state=state,seconds=time.monotonic()-begin,
                      limitation='Stationary input/TF integration only; no navigation or loaded validation')
        (out/'live_inputs.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2),flush=True)
        if not passed:
            raise SystemExit(1)
    finally:
        if process.poll() is None:
            os.killpg(process.pid,signal.SIGINT)
            try:
                process.wait(timeout=12)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid,signal.SIGKILL)
                process.wait()
        log.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
