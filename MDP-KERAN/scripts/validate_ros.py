#!/usr/bin/env python3
"""Real ROS nodes with a synthetic plant; records paths, motion and failure stop."""
import os
import sys
import time
import json
import signal
import subprocess
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav_msgs.msg import Path as RosPath,Odometry,OccupancyGrid
from geometry_msgs.msg import TwistStamped,PoseStamped
from std_msgs.msg import String
from mdp_keran.fixture_node import make_map

out=Path(__file__).resolve().parents[1]/'evidence'
out.mkdir(exist_ok=True)


class Observer(Node):
    def __init__(self):
        super().__init__('handoff_observer')
        self.path=[];self.trace=[];self.status='';self.follower='';self.commands=[]
        durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(RosPath,'/mdp/path',self.path_cb,durable)
        self.create_subscription(String,'/mdp/status',lambda m:setattr(self,'status',m.data),durable)
        self.create_subscription(String,'/mdp/follower_status',lambda m:setattr(self,'follower',m.data),10)
        self.create_subscription(Odometry,'/drive_controller/odom',lambda m:self.trace.append((m.pose.pose.position.x,m.pose.pose.position.y)),10)
        self.create_subscription(TwistStamped,'/drive_controller/cmd_vel',lambda m:self.commands.append((time.monotonic(),m.twist.linear.x,m.twist.angular.z)),10)
        self.map_pub=self.create_publisher(OccupancyGrid,'/map',durable)
        self.goal_pub=self.create_publisher(PoseStamped,'/goal_pose',10)

    def path_cb(self,msg):
        self.path=[(p.pose.position.x,p.pose.position.y) for p in msg.poses]


def spin_until(node,predicate,seconds):
    end=time.monotonic()+seconds
    while time.monotonic()<end:
        rclpy.spin_once(node,timeout_sec=0.05)
        if predicate():return True
    return False


def run_case(scenario):
    log=(out/(scenario+'_ros.log')).open('w')
    process=subprocess.Popen(['ros2','launch','mdp_keran','demo.launch.py','scenario:='+scenario],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    node=Observer()
    try:
        expected='blocked_route' if scenario=='unreachable' else 'success'
        assert spin_until(node,lambda:node.status==expected,30), (scenario,node.status)
        planned=list(node.path)
        if scenario=='unreachable':
            assert not planned
            mark=time.monotonic()
            # Latched status can arrive before the volatile command endpoint matches.
            assert spin_until(node,lambda:any(t>mark for t,_,_ in node.commands),5.0), 'No stop command received'
            spin_until(node,lambda:False,1.0)
            assert all(v==0 and w==0 for t,v,w in node.commands if t>mark)
        else:
            assert planned
            assert spin_until(node,lambda:node.follower=='docking_ready',75), (scenario,node.follower,node.trace[-1:])
            assert abs(node.trace[-1][0]-2.125)<0.12 and abs(node.trace[-1][1]-0.125)<0.12
        result=dict(scenario=scenario,status=node.status,path=planned,trajectory=node.trace,
                    reached=node.follower=='docking_ready',commands=len(node.commands),passed=True)
        print(json.dumps({k:v for k,v in result.items() if k not in ('path','trajectory')}),flush=True)
        return result
    finally:
        process.send_signal(signal.SIGINT)
        try:process.wait(timeout=12)
        except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close();node.destroy_node()


def main():
    rclpy.init()
    results=[]
    try:
        for scenario in ('open','detour','unreachable'):results.append(run_case(scenario))
    finally:rclpy.shutdown()
    (out/'ros_results.json').write_text(json.dumps(results,indent=2))
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    fig,axes=plt.subplots(1,3,figsize=(15,4.5))
    for ax,result in zip(axes,results):
        grid=make_map(result['scenario'])
        ax.imshow(np.asarray(grid.data).reshape(20,24),origin='lower',extent=(-2,4,-2,3),cmap='Greys',vmin=0,vmax=100)
        if result['path']:ax.plot(*zip(*result['path']),'o--',label='MDP path',markersize=3)
        if result['trajectory']:ax.plot(*zip(*result['trajectory']),label='ROS kinematic execution')
        ax.scatter([0.125,2.125],[0.125,0.125],c=['green','red'],s=60)
        ax.set(title=result['scenario']+' / '+result['status'],xlabel='x (m)',ylabel='y (m)')
        ax.legend(fontsize=8)
    fig.suptitle('Actual ROS planner + follower; synthetic maps and kinematic plant (not Gazebo)')
    fig.tight_layout();fig.savefig(out/'ros_validation.png',dpi=180)
    print('PASS: all three ROS scenarios',flush=True)


if __name__=='__main__':main()
