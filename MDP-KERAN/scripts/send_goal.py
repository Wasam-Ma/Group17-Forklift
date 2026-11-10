#!/usr/bin/env python3
"""Publish one explicit, agreed map-frame goal; never choose coordinates silently."""
import argparse
import math
import time
import rclpy
from geometry_msgs.msg import PoseStamped


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--x',type=float,required=True)
    parser.add_argument('--y',type=float,required=True)
    parser.add_argument('--yaw',type=float,required=True,help='Radians in the map frame')
    parser.add_argument('--frame',default='map')
    args,ros_args=parser.parse_known_args()
    if not all(math.isfinite(v) for v in (args.x,args.y,args.yaw)):
        parser.error('Goal coordinates must be finite')
    rclpy.init(args=ros_args);node=rclpy.create_node('send_mdp_goal')
    pub=node.create_publisher(PoseStamped,'/goal_pose',10)
    try:
        deadline=time.monotonic()+10
        while pub.get_subscription_count()==0 and time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.1)
        if not pub.get_subscription_count():
            raise SystemExit('No goal subscriber found; check planner and ROS_DOMAIN_ID')
        msg=PoseStamped();msg.header.frame_id=args.frame
        msg.header.stamp=node.get_clock().now().to_msg()
        msg.pose.position.x=args.x;msg.pose.position.y=args.y
        msg.pose.orientation.z=math.sin(args.yaw/2);msg.pose.orientation.w=math.cos(args.yaw/2)
        pub.publish(msg)
        deadline=time.monotonic()+.5
        while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
        print(f'Published goal in {args.frame}: x={args.x}, y={args.y}, yaw={args.yaw} rad')
        print('This confirms publication only; inspect /mdp/status for planning validity.')
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
