#!/usr/bin/env python3
"""Explicitly enabled visual alignment followed by odometry-bounded insertion."""
import json
import math
import time
import uuid
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool
from vision_core import DockConfig, Docking, quaternion_yaw, DockObservationFilter, interpolate_odometry


def valid_covariance(values, required_indices):
    """Reject absent/invalid uncertainty; this is not an accuracy certificate."""
    return (len(values) == 36 and all(math.isfinite(v) for v in values)
            and all(values[i] >= 0.0 for i in (0, 7, 14, 21, 28, 35))
            and all(values[i] > 0.0 for i in required_indices))


class Alignment(Node):
    def __init__(self):
        super().__init__('visual_docking')
        defaults = dict(vars(DockConfig()))
        defaults['require_navigation_release'] = True
        defaults['odom_topic'] = '/localisation/odometry/filtered'
        defaults['odom_frame'] = 'docking_odom'
        defaults['require_fusion_health'] = True
        defaults['fusion_wall_timeout'] = 0.35
        for key,value in defaults.items():self.declare_parameter(key,value)
        if not math.isfinite(self.p('fusion_wall_timeout')) or self.p('fusion_wall_timeout') <= 0:
            raise ValueError('fusion_wall_timeout must be finite and positive')
        self.core = Docking(DockConfig(**{k:self.p(k) for k in vars(DockConfig())}))
        self.odom,self.odom_time,self.odom_stamp = None,-math.inf,0.0
        self.odom_stamp_ns = 0
        self.odom_fault = 'waiting_for_fused_odometry'
        self.fusion_ready,self.fusion_time,self.fusion_stamp_ns = False,-math.inf,0
        self.fusion_reason = 'waiting_for_fusion_status'
        self.lift,self.lift_time = None,-math.inf
        self.observation,self.vision_time,self.visible = None,-math.inf,False
        self.odom_history = deque(maxlen=500)
        self.pending_poses = deque(maxlen=8)
        self.observation_filter = DockObservationFilter()
        self.raw_observation = None
        self.last_pose_stamp = -math.inf
        self.yaw_rate = 0.0
        self.last_command = (0.0,0.0)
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
        # The guarded local filter has its own origin; insertion uses relative
        # displacement/yaw, so no shared SLAM TF ownership is changed.
        self.create_subscription(Odometry,self.p('odom_topic'),self.on_odom,qos_profile_sensor_data)
        self.create_subscription(String,'/localisation/fusion_status',self.on_fusion,10)
        self.create_subscription(JointState,'/joint_states',self.on_joints,qos_profile_sensor_data)
        self.create_subscription(PoseStamped,'/aruco/entry_pose',self.on_pose,10)
        self.create_subscription(Bool,'/aruco/visible',self.on_visible,10)
        self.client = self.create_client(SetBool,'/mdp/follower/set_control')
        self.create_service(SetBool,'/docking/set_enabled',self.enable)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05,self.tick,clock=self.steady)

    def p(self,k):return self.get_parameter(k).value

    def reject_odom(self, reason):
        self.odom,self.odom_time = None,-math.inf
        self.odom_fault = reason

    def reject_fusion(self, reason):
        self.fusion_ready,self.fusion_time,self.fusion_reason = False,-math.inf,reason
        if self.core.state in ('ALIGN','INSERT'):
            self.core.fail('fusion_health_unavailable: '+reason)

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
            self.fusion_stamp_ns,self.fusion_time = stamp,time.monotonic()
            self.fusion_ready=data['ready'];self.fusion_reason=str(data.get('reason',''))[:160]
            if not self.fusion_ready:self.reject_fusion(self.fusion_reason or data['state'])
        except (ValueError,TypeError) as exc:
            self.reject_fusion(str(exc))

    def fusion_problem(self,now):
        if not self.p('require_fusion_health'):return None
        if not self.fusion_ready:return self.fusion_reason or 'fusion_not_ready'
        if now-self.fusion_time>self.p('fusion_wall_timeout'):return 'fusion_status_heartbeat_stale'
        age=(self.get_clock().now().nanoseconds-self.fusion_stamp_ns)/1e9
        if self.fusion_stamp_ns<=0 or not -0.05<=age<=0.5:return 'fusion_status_stamp_stale'
        return None

    def on_odom(self,msg):
        if msg.header.frame_id!=self.p('odom_frame') or msg.child_frame_id!='base_footprint':
            return self.reject_odom('odometry_frame_mismatch')
        stamp_ns = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        stamp = stamp_ns/1e9
        ros_now = self.get_clock().now().nanoseconds/1e9
        if stamp_ns<=0 or not -0.05<=ros_now-stamp<=self.p('input_timeout'):
            return self.reject_odom('odometry_stamp_stale_or_invalid')
        if stamp_ns <= self.odom_stamp_ns:
            # Replaying a packet must not refresh the wall-time watchdog.
            return
        if (not valid_covariance(msg.pose.covariance,(0,7,35))
                or not valid_covariance(msg.twist.covariance,(0,35))):
            return self.reject_odom('odometry_covariance_invalid')
        linear,angular=msg.twist.twist.linear,msg.twist.twist.angular
        if not all(math.isfinite(v) for v in (linear.x,linear.y,linear.z,angular.x,angular.y,angular.z)):
            return self.reject_odom('odometry_twist_invalid')
        p,q = msg.pose.pose.position,msg.pose.pose.orientation
        try:yaw = quaternion_yaw((q.x,q.y,q.z,q.w))
        except ValueError:return self.reject_odom('odometry_orientation_invalid')
        values = (float(p.x),float(p.y),yaw)
        if all(math.isfinite(x) for x in values):
            self.odom,self.odom_time = values,time.monotonic()
            self.odom_stamp = stamp
            self.odom_stamp_ns = stamp_ns
            self.odom_fault = ''
            self.yaw_rate = float(angular.z)
            self.odom_history.append((stamp, values))
        else:self.reject_odom('odometry_pose_invalid')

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
        if all(math.isfinite(x) for x in obs) and stamp > self.last_pose_stamp:
            self.last_pose_stamp = stamp
            self.raw_observation = obs
            self.pending_poses.append((obs,time.monotonic()))

    def update_observation(self, now, ros_now):
        while self.pending_poses:
            obs, received = self.pending_poses[0]
            if now-received > self.p('input_timeout') or ros_now-obs[3] > self.p('input_timeout'):
                self.pending_poses.popleft();continue
            image_odom = interpolate_odometry(self.odom_history,obs[3])
            if image_odom is None:
                # A future image can wait for its bracketing odometry sample.
                if self.odom_history and obs[3] < self.odom_history[0][0]:
                    self.pending_poses.popleft();continue
                break
            self.pending_poses.popleft()
            if self.observation_filter.update(obs,image_odom):
                self.vision_time = received
        if self.odom is not None:
            self.observation = self.observation_filter.in_base(self.odom)

    def send(self,v,w):
        msg = TwistStamped();msg.header.stamp=self.get_clock().now().to_msg();msg.header.frame_id='base_footprint'
        msg.twist.linear.x,msg.twist.angular.z = float(v),float(w)
        self.pub.publish(msg)
        self.last_command = (float(v),float(w))

    def begin(self):
        self.arming = False
        now = time.monotonic()
        problem=self.fusion_problem(now)
        if problem:
            self.core.fail('fusion_health_unavailable: '+problem)
            return
        if self.odom is None or now-self.odom_time>0.5 or self.lift is None or now-self.lift_time>0.5 or abs(self.lift)>0.005:
            self.core.fail('start_requires_fresh_odometry_and_lowered_forks')
            return
        self.run_id = uuid.uuid4().hex
        self.owns_control = True
        self.core.start(now,self.odom)
        # Require an observation received after activation, not retained poses.
        self.observation,self.vision_time,self.visible = None,now,False
        self.observation_filter = DockObservationFilter()
        self.pending_poses.clear()
        self.last_pose_stamp = -math.inf
        self.raw_observation = None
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
        problem=self.fusion_problem(time.monotonic())
        if problem:
            response.success,response.message = False,'Fusion not ready: '+problem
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
        if active:
            problem=self.fusion_problem(now)
            if problem:self.core.fail('fusion_health_unavailable: '+problem)
            elif clock<=0 or now-self.clock_seen>0.7:self.core.fail('simulation_clock_stale')
            elif self.lift is None or now-self.lift_time>0.5 or abs(self.lift)>0.005:self.core.fail('fork_height_changed_during_docking')
        # Visibility heartbeat must agree with a fresh pose. A frozen True alone
        # can never keep motion alive.
        odom_age=max(now-self.odom_time,self.get_clock().now().nanoseconds/1e9-self.odom_stamp)
        self.update_observation(now,clock/1e9)
        command=self.core.step(now,self.odom or (0.0,0.0,0.0),odom_age,self.observation,self.visible,now-self.vision_time,self.yaw_rate)
        if command is not None and self.owns_control:
            if self.core.state!='DONE' or not self.stop_sent:self.send(*command)
            if self.core.state=='DONE':self.stop_sent=True;self.owns_control=False
        self.done_pub.publish(Bool(data=bool(self.core.aligned)))
        self.insert_pub.publish(Bool(data=bool(self.core.inserted)))
        state='RELEASING_NAVIGATION' if self.arming else self.core.state
        self.status_pub.publish(String(data=json.dumps({'run_id':self.run_id,'state':state,'reason':self.core.reason,'aligned':self.core.aligned,'inserted':self.core.inserted,
            'odometry_topic':self.p('odom_topic'),'odometry_frame':self.p('odom_frame'),'odometry_fault':self.odom_fault,
            'fusion_health_problem':self.fusion_problem(now),
            'control':dict(self.core.telemetry,command_v=self.last_command[0],command_w=self.last_command[1]),
            'raw_entry_pose':self.raw_observation,'filtered_entry_pose':self.observation,
            'vision_wall_age':min(999.,now-self.vision_time),
            'handover_gap_target':self.core.c.handover_gap,
            'repair_version':'docking-repair-20261117-r3-25cm'})))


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
