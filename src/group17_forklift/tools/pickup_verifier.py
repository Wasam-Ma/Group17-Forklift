#!/usr/bin/env python3
"""Fail-closed visual pickup verification; never infers pickup from visibility."""
import json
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


def valid_covariance(values, required_indices):
    return (len(values) == 36 and all(math.isfinite(v) for v in values)
            and all(values[i] >= 0.0 for i in (0, 7, 14, 21, 28, 35))
            and all(values[i] > 0.0 for i in required_indices))


class PickupVerifier(Node):
    def __init__(self):
        super().__init__('pickup_verifier')
        self.declare_parameter('odom_topic','/localisation/odometry/filtered')
        self.declare_parameter('odom_frame','docking_odom')
        self.declare_parameter('require_fusion_health',True)
        self.declare_parameter('fusion_wall_timeout',0.35)
        timeout=self.get_parameter('fusion_wall_timeout').value
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('fusion_wall_timeout must be finite and positive')
        self.state='IDLE';self.baseline=None;self.base=None;self.fork=None
        self.joint=None;self.joint_time=-math.inf;self.motion=None;self.motion_time=-math.inf
        self.motion_stamp_ns=0
        self.fusion_ready,self.fusion_time,self.fusion_stamp_ns=False,-math.inf,0
        self.fusion_reason='waiting_for_fusion_status'
        self.positive_frames=0;self.last_sample=None
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.pub=self.create_publisher(Bool,'/task/pickup_ok',10)
        self.status_pub=self.create_publisher(String,'/pickup/status',10)
        self.create_subscription(String,'/task/state',self.on_state,10)
        self.create_subscription(JointState,'/joint_states',self.on_joints,qos_profile_sensor_data)
        self.create_subscription(Odometry,self.get_parameter('odom_topic').value,self.on_motion,qos_profile_sensor_data)
        self.create_subscription(String,'/localisation/fusion_status',self.on_fusion,10)
        self.create_subscription(PoseStamped,'/aruco/marker_pose_base',self.on_base,10)
        self.create_subscription(PoseStamped,'/aruco/marker_pose_fork',self.on_fork,10)
        self.steady=Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05,self.tick,clock=self.steady)

    def p(self,name):return self.get_parameter(name).value

    def reject_fusion(self,reason):
        self.fusion_ready,self.fusion_time,self.fusion_reason=False,-math.inf,reason
        self.baseline=None;self.positive_frames=0;self.last_sample=None

    def on_fusion(self,msg):
        if not self.p('require_fusion_health'):return
        try:
            data=json.loads(msg.data)
            if (not isinstance(data,dict) or type(data.get('stamp_ns')) is not int
                    or type(data.get('ready')) is not bool
                    or data.get('state') not in ('READY','FAULT','WARMING','WAITING')
                    or data['ready'] != (data['state']=='READY')
                    or data.get('frame_id')!=self.p('odom_frame')):
                raise ValueError('invalid_fusion_status_contract')
            stamp=data['stamp_ns'];ros_now=self.get_clock().now().nanoseconds
            if stamp<=0 or not -0.05<=(ros_now-stamp)/1e9<=0.5:
                raise ValueError('fusion_status_stamp_stale_or_invalid')
            if stamp<=self.fusion_stamp_ns:return
            self.fusion_stamp_ns,self.fusion_time=stamp,time.monotonic()
            self.fusion_ready=data['ready'];self.fusion_reason=str(data.get('reason',''))[:160]
            if not self.fusion_ready:self.reject_fusion(self.fusion_reason or data['state'])
        except (ValueError,TypeError) as exc:
            self.reject_fusion(str(exc))

    def fusion_problem(self,now):
        if not self.p('require_fusion_health'):return None
        if not self.fusion_ready:return self.fusion_reason or 'fusion_not_ready'
        if now-self.fusion_time>self.get_parameter('fusion_wall_timeout').value:return 'fusion_status_heartbeat_stale'
        age=(self.get_clock().now().nanoseconds-self.fusion_stamp_ns)/1e9
        if self.fusion_stamp_ns<=0 or not -0.05<=age<=0.5:return 'fusion_status_stamp_stale'
        return None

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
        if msg.header.frame_id!=self.get_parameter('odom_frame').value or msg.child_frame_id!='base_footprint':
            self.motion=None;return
        stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        stamp=stamp_ns/1e9
        ros_now=self.get_clock().now().nanoseconds/1e9
        if stamp_ns<=0 or not -0.05<=ros_now-stamp<=0.4:
            self.motion=None;return
        if stamp_ns<=self.motion_stamp_ns:return
        if (not valid_covariance(msg.pose.covariance,(0,7,35))
                or not valid_covariance(msg.twist.covariance,(0,35))):
            self.motion=None;return
        values=(float(msg.twist.twist.linear.x),float(msg.twist.twist.angular.z))
        if not all(math.isfinite(v) for v in values):
            self.motion=None;return
        self.motion=values
        self.motion_time=time.monotonic()
        self.motion_stamp_ns=stamp_ns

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
        # Private docking_odom feedback is used only for the body-twist
        # stationary check. Marker height still uses the established raw TF.
        tf=self.buffer.lookup_transform('odom','base_footprint',Time.from_msg(base.header.stamp))
        t,q=tf.transform.translation,tf.transform.rotation
        p=base.pose.position;f=fork.pose.position
        world,_=transform_pose([t.x,t.y,t.z],[q.x,q.y,q.z,q.w],[p.x,p.y,p.z],[[1,0,0],[0,1,0],[0,0,1]])
        return (world[2],(f.x,f.y,f.z)),bs

    def tick(self):
        ok=False;status='inactive';now=time.monotonic()
        if self.state in ('LIFT','VERIFY_PICKUP'):
            try:
                problem=self.fusion_problem(now)
                if problem:
                    self.baseline=None
                    raise ValueError('fusion_health_unavailable: '+problem)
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
