#!/usr/bin/env python3
"""Replay a selected path through the real follower with recorded publishers.

No ROS executor, vehicle, plant node, cmd_vel publication or Gazebo is started.
Virtual kinematics and recorded commands are not physical braking evidence.
"""
import json
import math
from pathlib import Path
import sys
from unittest.mock import patch
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/mdp_keran'))
from mdp_keran.follower_node import FollowerNode


class Recorder:
    def __init__(self,kind,events):self.messages=[];self.kind=kind;self.events=events
    def publish(self,message):
        self.messages.append(message)
        self.events.append((self.kind,message))


def main():
    out=ROOT/'evidence/self_defined_navigation_20261114'
    selection=json.loads((out/'candidate_selection.json').read_text())
    chosen=next(row for row in selection['results'] if row['profile']=='unloaded' and row['algorithm']=='mdp')
    row=next(row for row in chosen['report']['candidates'] if row['selected'])
    goal=chosen['report']['selected_pose']
    snapshot=json.loads((ROOT/'maps/Group17_PairedMap_20261113_023902/snapshot.json').read_text())
    x,y,heading=snapshot['map_base_xy_yaw'];clock=[100.];events=[];trace=[]
    rclpy.init();node=FollowerNode()
    node.pub=Recorder('command',events);node.status_pub=Recorder('status',events)
    path=RosPath();path.header.frame_id='map'
    for px,py in row['path_map'][1:]:
        point=PoseStamped();point.pose.position.x=px;point.pose.position.y=py
        point.pose.orientation.w=1.;path.poses.append(point)
    path.poses[-1].pose.orientation.z=math.sin(goal[2]/2)
    path.poses[-1].pose.orientation.w=math.cos(goal[2]/2)
    v=w=0.;dt=.05
    try:
        with patch('mdp_keran.follower_node.time.monotonic',side_effect=lambda:clock[0]):
            for step in range(2000):
                heading+=w*dt;x+=v*math.cos(heading)*dt;y+=v*math.sin(heading)*dt
                clock[0]+=dt
                node.path_cb(path)
                msg=Odometry();msg.header.frame_id='map';msg.header.stamp=node.get_clock().now().to_msg()
                msg.pose.pose.position.x=x;msg.pose.pose.position.y=y
                msg.pose.pose.orientation.z=math.sin(heading/2);msg.pose.pose.orientation.w=math.cos(heading/2)
                msg.twist.twist.linear.x=v;msg.twist.twist.angular.z=w
                node.odom_cb(msg);node.tick()
                command=node.pub.messages[-1];v=command.twist.linear.x;w=command.twist.angular.z
                trace.append(dict(t=clock[0]-100,x=x,y=y,yaw=heading,status=node.last_status,v=v,w=w))
                if not node.owns_control:break
            assert node.last_status=='docking_ready' and not node.owns_control
            error=math.dist((x,y),goal[:2]);angle=abs(math.atan2(math.sin(heading-goal[2]),math.cos(heading-goal[2])))
            assert error<=node.p('goal_position_tolerance') and angle<=node.p('goal_yaw_tolerance')
            assert v==0 and w==0
            final_command=max(i for i,(kind,_) in enumerate(events) if kind=='command')
            release=next(i for i,(kind,m) in enumerate(events) if kind=='status' and m.data=='docking_ready')
            assert final_command<release
            count=len(node.pub.messages)
            for _ in range(20):
                clock[0]+=.05;node.path_cb(path);node.tick();node.send(.1,.1)
            node.stop_for_shutdown()
            assert len(node.pub.messages)==count
        result=dict(scope='recorded follower with virtual kinematics; no ROS motion messages',
                    selected_goal_map=goal,selected_tip_gap_m=chosen['report']['selected_tip_gap_m'],
                    final_position_error_m=error,final_yaw_error_rad=angle,
                    final_stop_before_release=True,post_release_velocity_publications=0,
                    arrival_hold_seconds=node.p('arrival_hold_seconds'),passed=True,
                    world_map_alignment_verified=False,autonomous_motion_approved=False,trace=trace)
        (out/'follower_contract.json').write_text(json.dumps(result,indent=2)+'\n')
        print(json.dumps({key:value for key,value in result.items() if key!='trace'},indent=2))
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
