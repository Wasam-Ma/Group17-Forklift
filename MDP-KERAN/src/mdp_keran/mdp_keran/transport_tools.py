"""Read-only map capture and explicit, run-bound operator confirmation tools."""
import argparse
import json
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from .ros_utils import yaw
from .scene_goal_delivery import captured_grid,source_map_digest


def durable():
    return QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def capture_main(args=None):
    parser=argparse.ArgumentParser(description='Capture /map without moving or changing it')
    parser.add_argument('--output',type=Path,required=True)
    options,ros_args=parser.parse_known_args(args)
    rclpy.init(args=ros_args);node=Node('mdp_capture_transport_map')
    records=[]
    def receive(msg):
        record=dict(frame_id=msg.header.frame_id,stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                    width=msg.info.width,height=msg.info.height,resolution=msg.info.resolution,
                    origin=[msg.info.origin.position.x,msg.info.origin.position.y,yaw(msg.info.origin.orientation)],data=list(msg.data))
        captured_grid(record);records.append(record)
    node.create_subscription(OccupancyGrid,'/map',receive,durable())
    try:
        deadline=time.monotonic()+15.
        while not records and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
        if not records:raise RuntimeError('No positive-stamped map capture received')
        options.output.parent.mkdir(parents=True,exist_ok=True)
        options.output.write_text(json.dumps(records[0],indent=2)+'\n')
        print(json.dumps(dict(output=str(options.output),source_map_sha256=source_map_digest(captured_grid(records[0])),
                             authorizes_motion=False)))
    finally:node.destroy_node();rclpy.shutdown()


def confirm_main(args=None):
    parser=argparse.ArgumentParser(description='Confirm actual cargo for one inspected transport run and plan')
    parser.add_argument('--run-id',required=True);parser.add_argument('--plan-id',required=True)
    parser.add_argument('--actual-load-confirmed',action='store_true',required=True)
    parser.add_argument('--wall-time',action='store_true',help='Only for non-simulation tests')
    options,ros_args=parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node=Node('mdp_confirm_transport',parameter_overrides=[Parameter('use_sim_time',value=not options.wall_time)])
    status=[]
    node.create_subscription(String,'/task/transport_status',lambda m:status.append(json.loads(m.data)),durable())
    pub=node.create_publisher(String,'/mdp/transport/confirmation',10)
    try:
        deadline=time.monotonic()+10.
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            if status and pub.get_subscription_count() and node.get_clock().now().nanoseconds>0:break
        if not status or not pub.get_subscription_count():raise RuntimeError('Transport adapter is unavailable')
        value=status[-1]
        if (value.get('run_id')!=options.run_id or value.get('request_run_id')!=options.run_id
                or value.get('plan_id')!=options.plan_id or value.get('state')!='WAITING_CONFIRMATION'):
            raise RuntimeError('Inspect the current adapter status; request/run/plan is not ready for this confirmation')
        pub.publish(String(data=json.dumps(dict(run_id=options.run_id,plan_id=options.plan_id,
            actual_load_confirmed=True,stamp_ns=node.get_clock().now().nanoseconds))))
        deadline=time.monotonic()+3.
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
            if status[-1].get('state')!='WAITING_CONFIRMATION':break
        print(json.dumps(status[-1],indent=2))
        if status[-1].get('state') in ('WAITING_CONFIRMATION','FAILED'):
            raise RuntimeError('Confirmation did not start navigation; see the reported prerequisites')
    finally:node.destroy_node();rclpy.shutdown()
