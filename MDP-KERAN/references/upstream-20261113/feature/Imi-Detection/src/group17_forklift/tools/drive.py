#!/usr/bin/env python3
"""Publish a short, timestamped drive command and then stop."""
import argparse
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from geometry_msgs.msg import TwistStamped


def main():
    ap=argparse.ArgumentParser();ap.add_argument('--linear',type=float,default=.1);ap.add_argument('--angular',type=float,default=0.0);ap.add_argument('--seconds',type=float,default=3.0)
    args=ap.parse_args()
    if not all(math.isfinite(x) for x in (args.linear,args.angular,args.seconds)) or abs(args.linear)>.4 or abs(args.angular)>.7 or not 0<args.seconds<=30:ap.error('Use finite values: |linear|<=0.4, |angular|<=0.7 and 0<seconds<=30.')
    rclpy.init();node=Node('forklift_drive_command',parameter_overrides=[Parameter('use_sim_time',Parameter.Type.BOOL,True)])
    pub=node.create_publisher(TwistStamped,'/drive_controller/cmd_vel',10)
    deadline=time.monotonic()+15
    while rclpy.ok() and time.monotonic()<deadline:
        rclpy.spin_once(node,timeout_sec=.05)
        if pub.get_subscription_count()>0 and node.get_clock().now().nanoseconds>0:break
    else:
        missing=[]
        if pub.get_subscription_count()==0:missing.append('no subscriber on /drive_controller/cmd_vel')
        if node.get_clock().now().nanoseconds<=0:missing.append('no nonzero simulation time received on /clock')
        node.destroy_node();rclpy.shutdown();raise SystemExit('Drive is not ready: '+'; '.join(missing))
    def send(v,w):
        msg=TwistStamped()
        msg.header.stamp=node.get_clock().now().to_msg()
        msg.header.frame_id='base_footprint'
        # Vector3's ROS Python-to-C conversion requires Python float objects.
        msg.twist.linear.x=float(v)
        msg.twist.angular.z=float(w)
        pub.publish(msg)
    try:
        end=time.monotonic()+args.seconds
        while rclpy.ok() and time.monotonic()<end:
            send(args.linear,args.angular);rclpy.spin_once(node,timeout_sec=.05)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():
            for _ in range(5):send(0.0,0.0);rclpy.spin_once(node,timeout_sec=.05)
            node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
