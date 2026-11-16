#!/usr/bin/env python3
"""ROS route and ownership test with a synthetic plant and an explicit test goal.

This is not a test of the team's as-yet-unconfirmed pre-docking coordinates.
"""
import json
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.parameter import Parameter
from geometry_msgs.msg import PoseStamped, TwistStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import StaticTransformBroadcaster
from mdp_keran.follower_node import FollowerNode
from mdp_keran.planner_node import PlannerNode


class CommandRecorder:
    def __init__(self,publisher):
        self.publisher=publisher
        self.records=[]
    def publish(self,msg):
        self.records.append((time.monotonic(),msg.twist.linear.x,msg.twist.angular.z))
        self.publisher.publish(msg)


class Plant(Node):
    def __init__(self):
        super().__init__('handoff_test_plant')
        durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub=self.create_publisher(OccupancyGrid,'/map',durable)
        self.goal_pub=self.create_publisher(PoseStamped,'/goal_pose',10)
        self.odom_pub=self.create_publisher(Odometry,'/drive_controller/odom',10)
        self.dock_pub=self.create_publisher(TwistStamped,'/drive_controller/cmd_vel',10)
        self.create_subscription(TwistStamped,'/drive_controller/cmd_vel',self.on_cmd,10)
        self.create_subscription(String,'/mdp/follower_status',self.on_status,durable)
        self.control=self.create_client(SetBool,'/mdp/follower/set_control')
        self.tf=StaticTransformBroadcaster(self)
        transform=TransformStamped();transform.header.frame_id='map';transform.child_frame_id='odom'
        transform.transform.translation.x=1.0;transform.transform.translation.y=-.5
        transform.transform.rotation.w=1.0
        self.tf.sendTransform(transform)
        self.x,self.y,self.heading=.125,.125,0.0
        self.v=self.w=0.0;self.command_time=0.0;self.previous=time.monotonic()
        self.begin=self.previous;self.goal_sent=False;self.change_map=False
        self.status='';self.events=[];self.trace=[];self.docking=False;self.dock_messages=0
        self.create_timer(.05,self.tick)
        self.create_timer(.5,self.publish_map)

    def on_cmd(self,msg):
        self.v,self.w=msg.twist.linear.x,msg.twist.angular.z
        self.command_time=time.monotonic()

    def on_status(self,msg):
        self.status=msg.data
        if not self.events or self.events[-1][1]!=msg.data:
            self.events.append((time.monotonic()-self.begin,msg.data))

    def publish_map(self):
        msg=OccupancyGrid();msg.header.frame_id='map'
        msg.info.width=120;msg.info.height=120;msg.info.resolution=.05
        msg.info.origin.position.x=-1.;msg.info.origin.position.y=-2.5
        msg.info.origin.orientation.w=1.
        msg.data=[0]*(120*120)
        if self.change_map:msg.data[0]=100
        self.map_pub.publish(msg)

    def publish_goal(self,x=3.125,y=-.375,heading=math.pi/2):
        goal=PoseStamped();goal.header.frame_id='map'
        goal.pose.position.x=float(x);goal.pose.position.y=float(y)
        goal.pose.orientation.z=math.sin(heading/2);goal.pose.orientation.w=math.cos(heading/2)
        self.goal_pub.publish(goal)

    def tick(self):
        now=time.monotonic();dt=min(.1,now-self.previous);self.previous=now
        if now-self.command_time<.5:
            self.heading+=self.w*dt
            self.x+=self.v*math.cos(self.heading)*dt
            self.y+=self.v*math.sin(self.heading)*dt
        odom=Odometry();odom.header.frame_id='odom';odom.child_frame_id='base_footprint'
        odom.header.stamp=self.get_clock().now().to_msg()
        odom.twist.twist.linear.x=self.v if now-self.command_time<.5 else 0.
        odom.twist.twist.angular.z=self.w if now-self.command_time<.5 else 0.
        odom.pose.pose.position.x=self.x;odom.pose.pose.position.y=self.y
        odom.pose.pose.orientation.z=math.sin(self.heading/2)
        odom.pose.pose.orientation.w=math.cos(self.heading/2)
        self.odom_pub.publish(odom)
        self.trace.append((now-self.begin,self.x+1.,self.y-.5,self.heading))
        if not self.goal_sent and now-self.begin>1. and self.goal_pub.get_subscription_count():
            self.publish_goal();self.goal_sent=True
        if self.docking:
            # A stub, not a visual docking controller. This tests topic ownership.
            cmd=TwistStamped();cmd.header.frame_id='base_footprint'
            cmd.header.stamp=self.get_clock().now().to_msg();cmd.twist.linear.x=.04
            self.dock_pub.publish(cmd);self.dock_messages+=1


def main():
    out=Path(__file__).resolve().parents[1]/'evidence/docking_handoff'
    out.mkdir(parents=True,exist_ok=True)
    rclpy.init();planner=PlannerNode();follower=FollowerNode();plant=Plant()
    follower.set_parameters([Parameter('max_speed',value=.35),Parameter('max_angular',value=.7)])
    recorder=CommandRecorder(follower.pub);follower.pub=recorder
    executor=SingleThreadedExecutor()
    for node in (planner,follower,plant):executor.add_node(node)
    def spin_until(predicate,seconds):
        deadline=time.monotonic()+seconds
        while time.monotonic()<deadline:
            executor.spin_once(timeout_sec=.02)
            if predicate():return True
        return False
    try:
        assert spin_until(lambda:plant.status=='docking_ready',90),'Route did not reach docking_ready'
        position_error=math.hypot(plant.x+1-3.125,plant.y-.5+.375)
        yaw_error=abs(math.atan2(math.sin(math.pi/2-plant.heading),math.cos(math.pi/2-plant.heading)))
        assert position_error<=.08 and yaw_error<=.10
        assert any(event[1]=='aligning_goal' for event in plant.events)
        assert recorder.records[-1][1:]==(0.,0.)
        release_count=len(recorder.records);release_time=time.monotonic()-plant.begin
        plant.docking=True;plant.change_map=True
        plant.publish_map();plant.publish_goal(x=2.8,y=-.2,heading=0.)
        spin_until(lambda:False,3.)
        assert len(recorder.records)==release_count,'Follower published during docking'
        assert plant.dock_messages>20
        follower.stop_for_shutdown()
        spin_until(lambda:False,.5)
        assert len(recorder.records)==release_count,'Shutdown interfered with docking'
        print('PASS route: test map-frame goal (3.125, -0.375, pi/2); position/yaw within tolerance',flush=True)
        print('PASS automatic handoff: final zero, docking_ready, zero further follower publications',flush=True)
        print('PASS docking stub: new map/goal and follower shutdown do not reclaim control',flush=True)
        plant.docking=False
        stop=TwistStamped();plant.dock_pub.publish(stop)
        assert spin_until(lambda:plant.control.service_is_ready(),5.)
        future=plant.control.call_async(SetBool.Request(data=True))
        assert spin_until(future.done,5.) and future.result().success
        assert spin_until(lambda:any(abs(v)>0 or abs(w)>0 for _,v,w in recorder.records[release_count:]),15.)
        future=plant.control.call_async(SetBool.Request(data=False))
        assert spin_until(future.done,5.) and future.result().success
        assert follower.last_status=='control_released'
        second_release_count=len(recorder.records)
        plant.docking=True
        spin_until(lambda:False,2.)
        assert len(recorder.records)==second_release_count
        print('PASS SetBool service: explicit reacquire, then release while moving; no further publications',flush=True)
        report=dict(passed=True,synthetic=True,test_goal_map=[3.125,-.375,math.pi/2],
                    agreed_team_goal_tested=False,position_error_m=position_error,yaw_error_rad=yaw_error,
                    follower_publications_during_docking=0,docking_stub_publications=plant.dock_messages,
                    release_time_s=release_time,events=plant.events,trajectory=plant.trace,
                    limitation='Synthetic map/plant; team pre-docking coordinates and actual forklift run pending')
        (out/'result.json').write_text(json.dumps(report,indent=2))
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig,axes=plt.subplots(1,2,figsize=(11,4))
        nav=[p for p in plant.trace if p[0]<=release_time]
        docking=[p for p in plant.trace if release_time<p[0]<release_time+3.5]
        axes[0].plot([p[1] for p in nav],[p[2] for p in nav],label='Navigation plant')
        axes[0].plot([p[1] for p in docking],[p[2] for p in docking],'--',label='Docking stub movement')
        axes[0].scatter([3.125],[-.375],marker='*',s=100,label='Test pre-docking goal')
        axes[0].set(xlabel='map x (m)',ylabel='map y (m)',title='ROS route + final yaw alignment')
        axes[0].axis('equal');axes[0].legend()
        axes[1].bar(['Follower','Docking stub'],[0,plant.dock_messages],color=['#477caa','#64a765'])
        axes[1].set(ylabel='Publication count',title='During docking (zero commands counted too)')
        axes[1].text(0,1,'0',ha='center')
        axes[1].text(1,plant.dock_messages,str(plant.dock_messages),ha='center',va='bottom')
        fig.tight_layout();fig.savefig(out/'handoff.png',dpi=160)
    finally:
        plant.docking=False;plant.dock_pub.publish(TwistStamped())
        follower.stop_for_shutdown();executor.shutdown()
        for node in (planner,follower,plant):node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':main()
