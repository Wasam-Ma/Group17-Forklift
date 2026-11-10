#!/usr/bin/env python3
"""Exercise real ROS callbacks for empty path, stale pose, and missing TF stops."""
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav_msgs.msg import Path,Odometry
from geometry_msgs.msg import PoseStamped,TwistStamped
from mdp_keran.follower_node import FollowerNode


def main():
    rclpy.init();follower=FollowerNode();driver=Node('safety_test_driver')
    executor=SingleThreadedExecutor();executor.add_node(follower);executor.add_node(driver)
    durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    paths=driver.create_publisher(Path,'/mdp/path',durable)
    poses=driver.create_publisher(Odometry,'/drive_controller/odom',10)
    commands=[]
    driver.create_subscription(TwistStamped,'/drive_controller/cmd_vel',lambda m:commands.append((m.twist.linear.x,m.twist.angular.z)),10)
    odom=Odometry();odom.header.frame_id='odom';odom.pose.pose.orientation.w=1.0
    path=Path();path.header.frame_id='odom';p=PoseStamped();p.pose.position.x=1.0;p.pose.orientation.w=1.0;p.pose.orientation.w=1.0;path.poses=[p]
    def run(seconds,publish_pose=True):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            paths.publish(path)
            if publish_pose:poses.publish(odom)
            executor.spin_once(timeout_sec=0.03)
    try:
        run(1.0);assert any(v>0 for v,w in commands),'No forward command observed'
        run(1.1,False);assert commands and commands[-1]==(0.0,0.0),'Stale pose did not stop'
        print('PASS stale-pose watchdog',flush=True)
        path.poses=[];run(0.3);assert commands[-1]==(0.0,0.0)
        print('PASS empty-path stop',flush=True)
        path.poses=[p];path.header.frame_id='missing_map_frame';run(0.5)
        assert commands[-1]==(0.0,0.0)
        print('PASS missing-TF stop',flush=True)
    finally:
        executor.shutdown();follower.destroy_node();driver.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
