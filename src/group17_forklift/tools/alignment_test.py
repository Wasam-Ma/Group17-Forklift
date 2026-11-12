#!/usr/bin/env python3
"""Explicitly enabled visual alignment followed by odometry-bounded insertion."""
import json
import math
import time
import uuid
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from vision_core import DockConfig, Docking, quaternion_yaw


class Alignment(Node):
    def __init__(self):
        super().__init__('visual_docking')
        defaults = dict(vars(DockConfig()))
        defaults['require_navigation_release'] = True
        for key,value in defaults.items():self.declare_parameter(key,value)
        self.core = Docking(DockConfig(**{k:self.p(k) for k in vars(DockConfig())}))
        self.odom,self.odom_time,self.odom_stamp = None,-math.inf,0.0
        self.lift,self.lift_time = None,-math.inf
        self.observation,self.vision_time,self.visible = None,-math.inf,False
        self.run_id = ''
        self.arming = False
        self.release_ready_at = None
        self.arm_epoch = 0
        self.last_clock,self.clock_seen = 0,time.monotonic()
        self.stop_sent = False
        self.owns_control = False
        self.pub = self.create_publisher(TwistStamped,'/drive_controller/cmd_vel',10)
        self.status_pub = self.create_publisher(String,'/docking/status',10)
        self.done_pub = self.create_publisher(Bool,'/task/docking_done',10)
        self.insert_pub = self.create_publisher(Bool,'/task/insertion_ok',10)
        self.create_subscription(Odometry,'/drive_controller/odom',self.on_odom,qos_profile_sensor_data)
        self.create_subscription(JointState,'/joint_states',self.on_joints,qos_profile_sensor_data)
        self.create_subscription(PoseStamped,'/aruco/entry_pose',self.on_pose,10)
        self.create_subscription(Bool,'/aruco/visible',self.on_visible,10)
        self.client = self.create_client(SetBool,'/mdp/follower/set_control')
        self.create_service(SetBool,'/docking/set_enabled',self.enable)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05,self.tick,clock=self.steady)

    def p(self,k):return self.get_parameter(k).value

    def on_odom(self,msg):
        if msg.header.frame_id!='odom' or msg.child_frame_id!='base_footprint':return
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        ros_now = self.get_clock().now().nanoseconds/1e9
        if stamp<=0 or not -0.05<=ros_now-stamp<=self.p('input_timeout'):return
        p,q = msg.pose.pose.position,msg.pose.pose.orientation
        try:yaw = quaternion_yaw((q.x,q.y,q.z,q.w))
        except ValueError:return
        values = (float(p.x),float(p.y),yaw)
        if all(math.isfinite(x) for x in values):
            self.odom,self.odom_time = values,time.monotonic()
            self.odom_stamp = stamp

    def on_joints(self,msg):
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        ros_now = self.get_clock().now().nanoseconds/1e9
        if stamp<=0 or not -0.05<=ros_now-stamp<=self.p('input_timeout'):return
        if 'fork_lift_joint' in msg.name:
            index = msg.name.index('fork_lift_joint')
            if index < len(msg.position) and math.isfinite(msg.position[index]):
                self.lift,self.lift_time = float(msg.position[index]),time.monotonic()

    def on_visible(self,msg):
        self.visible = bool(msg.data)

    def on_pose(self,msg):
        if msg.header.frame_id!='base_footprint':return
        q,p = msg.pose.orientation,msg.pose.position
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        now = self.get_clock().now().nanoseconds/1e9
        if stamp <= 0 or not -0.05 <= now-stamp <= self.p('input_timeout'):return
        try:yaw = quaternion_yaw((q.x,q.y,q.z,q.w))
        except ValueError:return
        obs = (float(p.x),float(p.y),yaw,stamp)
        if all(math.isfinite(x) for x in obs):
            self.observation,self.vision_time = obs,time.monotonic()

    def send(self,v,w):
        msg = TwistStamped();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id='base_footprint'
        msg.twist.linear.x,msg.twist.angular.z = float(v),float(w)
        self.pub.publish(msg)

    def begin(self):
        self.arming = False
        now = time.monotonic()
        if self.odom is None or now-self.odom_time>0.5 or self.lift is None or now-self.lift_time>0.5 or abs(self.lift)>0.005:
            self.core.fail('start_requires_fresh_odometry_and_lowered_forks')
            return
        self.run_id = uuid.uuid4().hex
        self.owns_control = True
        self.core.start(now,self.odom)
        # Require an observation received after activation, not retained poses.
        self.observation,self.vision_time,self.visible = None,now,False
        self.last_clock,self.clock_seen = self.get_clock().now().nanoseconds,now
        self.stop_sent = False

    def enable(self,request,response):
        if not request.data:
            self.arm_epoch += 1;self.arming=False
            self.release_ready_at=None
            if self.owns_control:self.send(0.0,0.0)
            self.owns_control=False
            self.core.disable();self.run_id=''
            response.success,response.message = True,'Docking disabled; velocity released'
            return response
        if self.arming or self.core.state!='DISABLED':
            response.success,response.message = False,'Docking active/failed; explicitly disable before restarting'
            return response
        if self.pub.get_subscription_count()==0 or self.get_clock().now().nanoseconds<=0:
            response.success,response.message = False,'Start the controller and simulation clock first'
            return response
        if self.p('require_navigation_release'):
            if not self.client.service_is_ready():
                response.success,response.message = False,'Navigation release service unavailable; isolated tests must explicitly set require_navigation_release:=false'
                return response
            self.arming=True;self.release_ready_at=None;self.arm_epoch+=1;epoch=self.arm_epoch
            req=SetBool.Request();req.data=False
            future=self.client.call_async(req)
            def released(f):
                if not self.arming or epoch!=self.arm_epoch:return
                try:
                    if f.result().success:self.release_ready_at=time.monotonic()+0.25
                    else:self.arming=False;self.core.fail('navigation_release_rejected')
                except Exception:self.arming=False;self.core.fail('navigation_release_failed')
            future.add_done_callback(released)
            self.release_started=time.monotonic()
            response.success,response.message = True,'Activation requested; waiting for navigation release. Observe /docking/status'
        else:
            self.begin()
            response.success=self.core.state=='ALIGN'
            response.message='Isolated docking activation: '+self.core.state
        return response

    def tick(self):
        now=time.monotonic();clock=self.get_clock().now().nanoseconds
        if clock>self.last_clock:self.last_clock,self.clock_seen=clock,now
        if self.arming and now-self.release_started>3.0:
            self.arm_epoch+=1;self.arming=False;self.core.fail('navigation_release_timeout')
        if self.arming and self.release_ready_at is not None and now>=self.release_ready_at:
            self.begin()
        active=self.core.state in ('ALIGN','INSERT')
        if active and (clock<=0 or now-self.clock_seen>0.7):self.core.fail('simulation_clock_stale')
        if active and (self.lift is None or now-self.lift_time>0.5 or abs(self.lift)>0.005):self.core.fail('fork_height_changed_during_docking')
        # Visibility heartbeat must agree with a fresh pose. A frozen True alone
        # can never keep motion alive.
        odom_age=max(now-self.odom_time,self.get_clock().now().nanoseconds/1e9-self.odom_stamp)
        command=self.core.step(now,self.odom or (0.0,0.0,0.0),odom_age,self.observation,self.visible,now-self.vision_time)
        if command is not None and self.owns_control:
            if self.core.state!='DONE' or not self.stop_sent:self.send(*command)
            if self.core.state=='DONE':self.stop_sent=True;self.owns_control=False
        self.done_pub.publish(Bool(data=bool(self.core.aligned)))
        self.insert_pub.publish(Bool(data=bool(self.core.inserted)))
        state='RELEASING_NAVIGATION' if self.arming else self.core.state
        self.status_pub.publish(String(data=json.dumps({'run_id':self.run_id,'state':state,'reason':self.core.reason,'aligned':self.core.aligned,'inserted':self.core.inserted})))


def main(args=None):
    rclpy.init(args=args);node=None
    try:node=Alignment();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:
            if rclpy.ok() and node.owns_control:node.send(0.0,0.0)
            node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
