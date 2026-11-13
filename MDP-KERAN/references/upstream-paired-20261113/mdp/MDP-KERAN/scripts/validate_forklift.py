#!/usr/bin/env python3
"""Short live Gazebo tracking check using a labelled artificial local map.

Run only on the original unladen forklift world near its starting position.
No synthetic odometry is published. This is not a SLAM or pickup experiment.
"""
import os
import signal
import subprocess
import time
import json
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid,Odometry,Path as RosPath
from geometry_msgs.msg import PoseStamped,TwistStamped
from std_msgs.msg import String
from sensor_msgs.msg import Image


def main():
    out=Path(__file__).resolve().parents[1]/'evidence'
    rclpy.init();node=Node('live_forklift_validator')
    trace=[];paths=[];state={};camera=[];commands=[]
    durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(Odometry,'/drive_controller/odom',lambda m:trace.append((m.pose.pose.position.x,m.pose.pose.position.y)),qos_profile_sensor_data)
    node.create_subscription(String,'/mdp/follower_status',lambda m:state.update(follower=m.data),10)
    node.create_subscription(TwistStamped,'/drive_controller/cmd_vel',lambda m:commands.append((time.monotonic(),m.twist.linear.x,m.twist.angular.z)),10)
    node.create_subscription(String,'/mdp/status',lambda m:state.update(planner=m.data),durable)
    node.create_subscription(RosPath,'/mdp/path',lambda m:paths.append([(p.pose.position.x,p.pose.position.y) for p in m.poses]),durable)
    node.create_subscription(Image,'/camera2/image_raw',lambda m:camera.append(m) if len(camera)<1 else None,qos_profile_sensor_data)
    map_pub=node.create_publisher(OccupancyGrid,'/map',durable)
    goal_pub=node.create_publisher(PoseStamped,'/goal_pose',10)
    def wait(predicate,seconds):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=0.05)
            if predicate():return True
        return False
    processes=[];logs=[]
    try:
        assert wait(lambda:len(trace)>0,15),'No live forklift odometry'
        assert abs(trace[-1][0])<0.12 and abs(trace[-1][1])<0.12,'Reset forklift near original start before this test'
        for exe in ('planner','follower'):
            log=(out/('live_'+exe+'.log')).open('w');logs.append(log)
            params=['--ros-args','-p','use_sim_time:=true']
            if exe=='follower':params+=['-p','waypoint_tolerance:=0.03','-p','max_speed:=0.08']
            processes.append(subprocess.Popen(['ros2','run','mdp_keran',exe]+params,stdout=log,stderr=subprocess.STDOUT,start_new_session=True))
        assert wait(lambda:goal_pub.get_subscription_count()>0,15),'Planner not ready'
        grid=OccupancyGrid();grid.header.frame_id='odom';grid.header.stamp=node.get_clock().now().to_msg()
        grid.info.width=40;grid.info.height=40;grid.info.resolution=0.1
        grid.info.origin.position.x=-2.05;grid.info.origin.position.y=-2.05;grid.info.origin.orientation.w=1.0
        grid.data=[100 if 1.25<=(-2.0+0.1*x)<=1.85 and abs(-2.0+0.1*y)<=0.4 else 0 for y in range(40) for x in range(40)]
        map_pub.publish(grid)
        goal=PoseStamped();goal.header.frame_id='odom';goal.pose.position.x=-0.2;goal.pose.orientation.w=1.0
        goal_pub.publish(goal)
        assert wait(lambda:state.get('follower')=='docking_ready',100),state
        # Allow transport delivery of the final stop, then verify complete silence.
        wait(lambda:False,.3)
        released_count=len(commands)
        wait(lambda:False,2.)
        assert len(commands)==released_count,'Follower still publishing after docking_ready'
        result=dict(passed=True,post_release_follower_publications=0,planner=state.get('planner'),final_odom=trace[-1],goal=[-0.2,0.0,0.0],trajectory=trace,
                    path=next((p for p in reversed(paths) if p),[]),map='artificial local map with pallet proxy, frame=odom',
                    limitation='Short unladen tracking only; no SLAM, obstacle-detour or pickup validation in Gazebo')
        assert abs(trace[-1][0]+0.2)<0.05 and abs(trace[-1][1])<0.05
        (out/'gazebo_tracking.json').write_text(json.dumps(result,indent=2))
        print('PASS live Gazebo MDP + follower: final odometry',trace[-1],flush=True)
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,ax=plt.subplots(figsize=(7,4))
        ax.plot(*zip(*trace),label='Actual forklift odometry')
        ax.plot(*zip(*result['path']),'o--',label='MDP waypoints')
        ax.scatter([-0.2],[0],marker='*',s=120,label='Goal')
        ax.set(xlabel='odom x (m)',ylabel='odom y (m)',title='Gazebo forklift: short unladen closed-loop tracking')
        ax.axis('equal');ax.legend();ax.grid(alpha=0.3);fig.tight_layout()
        fig.savefig(out/'gazebo_tracking.png',dpi=180)
        if camera and camera[0].encoding=='rgb8':
            import numpy as np
            msg=camera[0]
            rgb=np.frombuffer(msg.data,dtype=np.uint8).reshape(msg.height,msg.step)[:,:msg.width*3].reshape(msg.height,msg.width,3)
            plt.imsave(out/'forklift_camera2.png',rgb)
    finally:
        for process in processes:
            os.killpg(process.pid,signal.SIGINT)
            try:process.wait(timeout=8)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL)
        for log in logs:log.close()
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
