#!/usr/bin/env python3
"""Isolated synthetic ROS request -> planner -> follower -> release check.

This creates no Gazebo process or real vehicle. All movement is a numerical test
plant in a dedicated ROS domain. It does not validate loaded vehicle physics.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/mdp_keran'))
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid,Odometry
from sensor_msgs.msg import JointState
from geometry_msgs.msg import TwistStamped
from mdp_keran.planner_node import PlannerNode
from mdp_keran.follower_node import FollowerNode
from mdp_keran.transport_node import TransportNode
from mdp_keran.transport import make_plan
from mdp_keran.scene_goal_delivery import captured_grid,source_map_digest,packaged_json


def parameters(**values):return [Parameter(k,value=v) for k,v in values.items()]


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'evidence/large_room_transport_20261118')
    options=parser.parse_args();options.output.mkdir(parents=True,exist_ok=True)
    import os
    if os.environ.get('ROS_DOMAIN_ID')!='202':raise RuntimeError('Use isolated ROS_DOMAIN_ID=202 only')
    rclpy.init();h=Node('synthetic_transport_plant');now=h.get_clock().now().nanoseconds
    record=dict(frame_id='map',stamp_ns=now,width=80,height=80,resolution=.125,
                origin=[-5.,-5.,0.],data=[0]*6400)
    pairs=[dict(session_id='SYNTHETIC_ONLY',world=p,map=p,world_stamp_ns=now-delta,map_stamp_ns=now-delta)
           for p,delta in [((1.7,3.,0.),400_000_000),((2.,3.,0.),100_000_000)]]
    inputs=dict(map_capture=record,registration=dict(session_id='SYNTHETIC_ONLY',
        source_map_sha256=source_map_digest(captured_grid(record)),frame_pairs=pairs),
        session_id='SYNTHETIC_ONLY',run_id='SYNTHETIC_ONLY',carried_in_base=[.673913,0.,0.],
        carried_pose_source='measured_current_session',scene=packaged_json('large_room_transport.json'))
    plan=make_plan(inputs);path=options.output/'synthetic_plan_inputs.json';path.write_text(json.dumps(inputs,indent=2)+'\n')
    planner=PlannerNode(parameters(algorithm='astar',footprint_profile='loaded',robot_radius=1.16,
                                   map_topic='/mdp/transport/map',replan_period=.2))
    follower=FollowerNode(parameters(footprint_profile='loaded',enabled=False,require_task_state=True,goal_capture_ratio=.2,
                                     control_lease_topic='/mdp/transport/lease'))
    adapter=TransportNode(parameters(plan_file=str(path)))
    durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pubs={name:h.create_publisher(kind,topic,durable if name=='map' else 10) for name,kind,topic in [
        ('map',OccupancyGrid,'/map'),('odom',Odometry,'/drive_controller/odom'),('joint',JointState,'/joint_states'),
        ('state',String,'/task/state'),('docking',String,'/docking/status'),('request',String,'/task/transport_request'),
        ('confirm',String,'/mdp/transport/confirmation')]}
    pose=[2.,3.,.15];velocity=[0.,0.];commands=[];statuses=[];states=[]
    def command(msg):
        velocity[:]=[msg.twist.linear.x,msg.twist.angular.z];commands.append((time.monotonic(),*velocity))
    h.create_subscription(TwistStamped,'/drive_controller/cmd_vel',command,10)
    h.create_subscription(String,'/task/transport_status',lambda m:statuses.append(json.loads(m.data)),durable)
    h.create_subscription(String,'/mdp/follower_status',lambda m:states.append(m.data),durable)
    request=dict(run_id='SYNTHETIC_ONLY',ready=True,state='TRANSPORT_REQUESTED',inserted=True,lifted=True,
        lift_target_m=.1,required_footprint_profile='loaded',destination='B',pallet_retention_verified=False)
    previous=[time.monotonic()];confirmed=[False]
    def feed():
        wall=time.monotonic();dt=min(.1,wall-previous[0]);previous[0]=wall
        pose[0]+=velocity[0]*math.cos(pose[2])*dt;pose[1]+=velocity[0]*math.sin(pose[2])*dt;pose[2]+=velocity[1]*dt
        stamp=h.get_clock().now().to_msg()
        odom=Odometry();odom.header.stamp=stamp;odom.header.frame_id='map'
        odom.pose.pose.position.x,odom.pose.pose.position.y=pose[:2]
        odom.pose.pose.orientation.z,odom.pose.pose.orientation.w=math.sin(pose[2]/2),math.cos(pose[2]/2)
        odom.twist.twist.linear.x,odom.twist.twist.angular.z=velocity
        joint=JointState();joint.header.stamp=stamp;joint.name=['fork_lift_joint'];joint.position=[.1]
        msg=OccupancyGrid();msg.header=odom.header;msg.info.width=80;msg.info.height=80;msg.info.resolution=.125
        msg.info.origin.position.x=msg.info.origin.position.y=-5.;msg.info.origin.orientation.w=1.;msg.data=record['data']
        pubs['map'].publish(msg);pubs['odom'].publish(odom);pubs['joint'].publish(joint)
        pubs['state'].publish(String(data='TRANSPORT_REQUESTED'))
        pubs['docking'].publish(String(data=json.dumps(dict(state='DISABLED'))))
        pubs['request'].publish(String(data=json.dumps(request)))
        # Explicit confirmation is synthetic test input, never a real-load claim.
        if not confirmed[0] and time.monotonic()-start>2. and statuses and statuses[-1]['state']=='WAITING_CONFIRMATION':
            pubs['confirm'].publish(String(data=json.dumps(dict(run_id='SYNTHETIC_ONLY',plan_id=plan['plan_id'],
                actual_load_confirmed=True,stamp_ns=h.get_clock().now().nanoseconds))))
            confirmed[0]=True
    h.create_timer(.05,feed)
    executor=SingleThreadedExecutor()
    for node in (h,planner,follower,adapter):executor.add_node(node)
    start=time.monotonic();arrived=None;arrival_count=None
    try:
        while time.monotonic()-start<35.:
            executor.spin_once(timeout_sec=.02)
            if statuses and statuses[-1]['state']=='FAILED':raise AssertionError(statuses[-1])
            if statuses and statuses[-1]['state']=='ARRIVED_RELEASED':
                if arrived is None:arrived=time.monotonic();arrival_count=len(commands)
                if time.monotonic()-arrived>1.5:break
        assert arrived is not None,(statuses[-1] if statuses else 'no status')
        goal=plan['vehicle_goal_map'];xy=math.dist(pose[:2],goal[:2])
        heading=abs(math.atan2(math.sin(pose[2]-goal[2]),math.cos(pose[2]-goal[2])))
        assert xy<=.05 and heading<=.1 and not follower.owns_control
        assert velocity==[0.,0.] and len(commands)==arrival_count
        assert 'tracking' in states and 'arrival_stopping' in states and 'docking_ready' in states
        result=dict(scope='isolated synthetic ROS interface transaction; no Gazebo or vehicle',
            ros_domain_id=202,planner_algorithm='astar',actual_transport_topic_consumed=True,
            actual_ros_control_services_used=True,loaded_profile=True,
            position_error_m=xy,heading_error_rad=heading,stationary_and_released=True,
            post_release_velocity_publications=len(commands)-arrival_count,
            final_adapter_status=statuses[-1],loaded_physics_accepted=False)
        (options.output/'synthetic_ros_result.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps(result,indent=2))
    finally:
        adapter.close();follower.stop_for_shutdown()
        for node in (adapter,follower,planner,h):executor.remove_node(node);node.destroy_node()
        executor.shutdown();rclpy.shutdown()


if __name__=='__main__':main()
