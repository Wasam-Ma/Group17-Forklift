#!/usr/bin/env python3
"""Fail-closed visual pickup verification; never infers pickup from visibility."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.time import Time
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from tf2_ros import Buffer, TransformListener
from vision_core import pickup_evidence, transform_pose


class PickupVerifier(Node):
    def __init__(self):
        super().__init__('pickup_verifier')
        self.state='IDLE';self.baseline=None;self.base=None;self.fork=None
        self.joint=None;self.joint_time=-math.inf;self.motion=None;self.motion_time=-math.inf
        self.positive_frames=0;self.last_sample=None
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.pub=self.create_publisher(Bool,'/task/pickup_ok',10)
        self.status_pub=self.create_publisher(String,'/pickup/status',10)
        self.create_subscription(String,'/task/state',self.on_state,10)
        self.create_subscription(JointState,'/joint_states',self.on_joints,qos_profile_sensor_data)
        self.create_subscription(Odometry,'/drive_controller/odom',self.on_motion,qos_profile_sensor_data)
        self.create_subscription(PoseStamped,'/aruco/marker_pose_base',self.on_base,10)
        self.create_subscription(PoseStamped,'/aruco/marker_pose_fork',self.on_fork,10)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05,self.tick,clock=self.steady)

    def on_state(self,msg):
        if msg.data not in ('LIFT','VERIFY_PICKUP'):
            self.baseline=None;self.positive_frames=0;self.last_sample=None
        elif msg.data=='LIFT' and self.state!='LIFT':
            self.baseline=None;self.positive_frames=0;self.last_sample=None
        self.state=msg.data

    def on_joints(self,msg):
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        ros_now=self.get_clock().now().nanoseconds/1e9
        if stamp<=0 or not -0.05<=ros_now-stamp<=0.4:return
        if 'fork_lift_joint' in msg.name:
            i=msg.name.index('fork_lift_joint')
            if i<len(msg.position) and math.isfinite(msg.position[i]):
                self.joint=float(msg.position[i]);self.joint_time=time.monotonic()

    def on_motion(self,msg):
        if msg.header.frame_id!='odom' or msg.child_frame_id!='base_footprint':return
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        ros_now=self.get_clock().now().nanoseconds/1e9
        if stamp<=0 or not -0.05<=ros_now-stamp<=0.4:return
        self.motion=(float(msg.twist.twist.linear.x),float(msg.twist.twist.angular.z))
        self.motion_time=time.monotonic()

    def on_base(self,msg):
        if msg.header.frame_id=='base_footprint':self.base=(msg,time.monotonic())

    def on_fork(self,msg):
        if msg.header.frame_id=='fork_carriage_link':self.fork=(msg,time.monotonic())

    def sample(self):
        if self.base is None or self.fork is None:raise ValueError('waiting_for_visible_marker_and_transforms')
        base,bt=self.base;fork,ft=self.fork;now=time.monotonic()
        bs=(base.header.stamp.sec,base.header.stamp.nanosec)
        fs=(fork.header.stamp.sec,fork.header.stamp.nanosec)
        stamp=bs[0]+bs[1]/1e9;ros_now=self.get_clock().now().nanoseconds/1e9
        if bs!=fs or stamp<=0 or max(now-bt,now-ft)>0.4 or not -0.05<=ros_now-stamp<=0.4:
            raise ValueError('marker_evidence_stale_or_unsynchronised')
        tf=self.buffer.lookup_transform('odom','base_footprint',Time.from_msg(base.header.stamp))
        t,q=tf.transform.translation,tf.transform.rotation
        p=base.pose.position;f=fork.pose.position
        world,_=transform_pose([t.x,t.y,t.z],[q.x,q.y,q.z,q.w],[p.x,p.y,p.z],[[1,0,0],[0,1,0],[0,0,1]])
        return (world[2],(f.x,f.y,f.z)),bs

    def tick(self):
        ok=False;status='inactive';now=time.monotonic()
        if self.state in ('LIFT','VERIFY_PICKUP'):
            try:
                if self.joint is None or now-self.joint_time>0.4 or self.motion is None or now-self.motion_time>0.4:
                    raise ValueError('joint_or_motion_feedback_stale')
                stationary=all(math.isfinite(v) for v in self.motion) and abs(self.motion[0])<0.01 and abs(self.motion[1])<0.02
                if not stationary:raise ValueError('vehicle_must_be_stationary')
                sample,stamp=self.sample()
                if self.baseline is None:
                    if self.state!='LIFT' or self.joint>0.02:raise ValueError('prelift_visible_baseline_unavailable')
                    self.baseline=(sample,self.joint)
                    status='baseline_recorded'
                elif self.state=='VERIFY_PICKUP':
                    valid=pickup_evidence(self.baseline[0],sample,self.joint-self.baseline[1],stationary)
                    if self.last_sample is None or stamp>self.last_sample:
                        self.positive_frames=self.positive_frames+1 if valid else 0
                        self.last_sample=stamp
                    ok=valid and self.positive_frames>=3
                    status='pickup_verified' if ok else 'waiting_for_three_lifted_marker_samples'
                else:status='waiting_for_verify_pickup_stage'
            except Exception as exc:
                self.positive_frames=0;status=str(exc)[:180]
        self.pub.publish(Bool(data=bool(ok)))
        self.status_pub.publish(String(data=status))


def main(args=None):
    rclpy.init(args=args);node=None
    try:node=PickupVerifier();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
