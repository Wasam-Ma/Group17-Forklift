"""Track waypoints and relinquish the velocity topic before docking takes over."""
import time
import math
import json
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener
from .tracking import command, ArrivalGate
from .ros_utils import in_frame, odom_pose, yaw
from .navigation_contract import NAVIGATION_STATES, LOADED_STATES, startup_only_parameters


class FollowerNode(Node):
    def __init__(self, parameter_overrides=None):
        super().__init__('mdp_follower', parameter_overrides=parameter_overrides)
        for name,value in dict(path_topic='/mdp/path', odom_topic='/drive_controller/odom',
                cmd_topic='/drive_controller/cmd_vel', base_frame='base_footprint',
                max_speed=0.12,max_angular=0.5,waypoint_tolerance=0.08,
                goal_position_tolerance=0.05,goal_capture_ratio=.5,goal_yaw_tolerance=0.10,turn_threshold=0.35,
                pose_timeout=0.7,path_timeout=2.0,enabled=True,
                footprint_profile='unloaded', require_task_state=False,
                control_lease_topic='', control_lease_timeout=.75,
                arrival_hold_seconds=.5, stop_linear_tolerance=.02,
                stop_angular_tolerance=.03).items():
            self.declare_parameter(name,value)
        self.p=lambda name:self.get_parameter(name).value
        if not 0<self.p('max_speed')<=0.4 or not 0<self.p('max_angular')<=0.7:
            raise ValueError('Speed limits exceed forklift interface')
        if not 0<self.p('goal_yaw_tolerance')<=math.pi:
            raise ValueError('goal_yaw_tolerance must be in (0, pi]')
        if not 0<self.p('goal_position_tolerance')<=.10:
            raise ValueError('goal_position_tolerance must be in (0, 0.10] m')
        if not 0<self.p('goal_capture_ratio')<=1:
            raise ValueError('goal_capture_ratio must be in (0, 1]')
        if self.p('footprint_profile') not in ('unloaded','loaded'):
            raise ValueError('Unknown footprint_profile')
        self.add_on_set_parameters_callback(startup_only_parameters(
            ('footprint_profile','require_task_state','control_lease_topic','control_lease_timeout')))
        if not math.isfinite(self.p('control_lease_timeout')) or self.p('control_lease_timeout')<=0:
            raise ValueError('control_lease_timeout must be finite and positive')
        self.lease_time=-math.inf;self.lease_stamp_ns=0;self.lease_enabled=False
        if self.p('control_lease_topic'):
            self.create_subscription(String,self.p('control_lease_topic'),self.lease_cb,10)
        durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path,self.p('path_topic'),self.path_cb,durable)
        self.create_subscription(Odometry,self.p('odom_topic'),self.odom_cb,qos_profile_sensor_data)
        self.pub=self.create_publisher(TwistStamped,self.p('cmd_topic'),10)
        self.status_pub=self.create_publisher(String,'/mdp/follower_status',durable)
        self.create_service(SetBool,'/mdp/follower/set_control',self.set_control)
        self.create_subscription(String,'/task/state',self.task_state_cb,10)
        self.task_state=None
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.path=self.pose=None
        self.goal_captured=False
        self.goal_signature=None
        self.arrival_gate=ArrivalGate(self.p('arrival_hold_seconds'),
                                     self.p('stop_linear_tolerance'), self.p('stop_angular_tolerance'))
        self.acquisition_gate=ArrivalGate(self.p('arrival_hold_seconds'),
                                     self.p('stop_linear_tolerance'), self.p('stop_angular_tolerance'))
        self.acquisition_stationary=False
        self.motion_sequence=0
        self.motion_stamp_ns=-1
        self.motion_time=0.0
        self.motion=(math.inf,math.inf)
        self.path_time=self.pose_time=0.0
        self.signature=None;self.index=0;self.last_status=None
        self.owns_control=bool(self.p('enabled'))
        self.publish_status('waiting_for_path' if self.owns_control else 'disabled')
        # Watchdogs remain active when simulated time stops advancing.
        self.create_timer(0.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def publish_status(self,status,force=False):
        changed=status!=self.last_status
        if changed or force:
            self.status_pub.publish(String(data=status))
        if changed:
            self.last_status=status
            self.get_logger().info(status)

    def release_control(self,status='control_released'):
        # The final stop precedes the release acknowledgement. Never write again
        # until the task manager explicitly acquires control for another route.
        if self.owns_control:
            self.send()
        self.owns_control=False
        self.arrival_gate.reset()
        self.acquisition_gate.reset();self.acquisition_stationary=False
        self.publish_status(status)

    def task_state_cb(self,msg):
        previous=self.task_state
        self.task_state=msg.data
        if msg.data not in NAVIGATION_STATES:
            if self.owns_control:
                self.release_control('task_aborted' if msg.data=='TIMEOUT' else 'control_released')
        elif msg.data in LOADED_STATES and self.p('footprint_profile')!='loaded':
            self.release_control('loaded_profile_required')
        elif previous in NAVIGATION_STATES and previous!=msg.data:
            # A new leg cannot inherit the old leg's path or motion ownership.
            self.release_control('navigation_leg_changed')

    def set_control(self,request,response):
        if not request.data:
            self.release_control('control_released')
            response.success=True
            response.message='Follower released; no more velocity publications until explicit acquisition'
        else:
            if self.task_state is None and self.p('require_task_state'):
                response.success=False
                response.message='Current task state required after startup/relaunch'
                return response
            if self.task_state is not None and self.task_state not in NAVIGATION_STATES:
                response.success=False
                response.message='Cannot acquire navigation control while task state is '+self.task_state
                return response
            if self.task_state in LOADED_STATES and self.p('footprint_profile')!='loaded':
                response.success=False
                response.message='TRANSPORT requires a stopped/released relaunch with footprint_profile:=loaded'
                return response
            if not self.lease_valid():
                response.success=False;response.message='Fresh transport control lease required'
                return response
            if not self.owns_control:
                if self.p('require_task_state') or self.task_state in LOADED_STATES:
                    if (self.pose is None or time.monotonic()-self.motion_time>self.p('pose_timeout')
                            or not self.acquisition_stationary):
                        response.success=False
                        response.message='Fresh stationary odometry hold required before acquiring a new leg'
                        return response
                self.set_parameters([Parameter('enabled',value=True)])
                self.path=None;self.path_time=0.0;self.signature=None;self.index=0
                self.goal_captured=False;self.goal_signature=None
                self.arrival_gate.reset()
                self.owns_control=True
                self.publish_status('waiting_for_path')
            response.success=True
            response.message='Follower owns control; docking must already be stopped; waiting for fresh path'
        return response

    def lease_cb(self,msg):
        try:
            value=json.loads(msg.data);stamp=value['stamp_ns']
            age=(self.get_clock().now().nanoseconds-stamp)/1e9
            valid=(isinstance(stamp,int) and not isinstance(stamp,bool) and stamp>self.lease_stamp_ns
                   and 0<=age<=self.p('control_lease_timeout')
                   and value.get('enabled') is True)
        except (ValueError,KeyError,TypeError):
            valid=False
        self.lease_enabled=valid
        self.lease_time=time.monotonic()
        if valid:self.lease_stamp_ns=stamp
        if not valid and self.owns_control:self.release_control('control_lease_expired')

    def lease_valid(self):
        return (not self.p('control_lease_topic') or
                (self.lease_enabled and time.monotonic()-self.lease_time<=self.p('control_lease_timeout')))

    def path_cb(self,msg):
        points=[(p.pose.position.x,p.pose.position.y) for p in msg.poses]
        final_yaw=None
        if points:
            q=msg.poses[-1].pose.orientation
            norm=sum(v*v for v in (q.x,q.y,q.z,q.w))
            if not math.isfinite(norm) or abs(norm-1.0)>0.01:
                self.path=None;self.arrival_gate.reset();return
            final_yaw=yaw(q)
        signature=(msg.header.frame_id,tuple(points),final_yaw)
        if points:
            goal_signature=(msg.header.frame_id,points[-1],final_yaw)
            if goal_signature!=self.goal_signature:
                self.goal_captured=False
                self.goal_signature=goal_signature
        if any(not math.isfinite(v) for point in points for v in point):
            self.path=None;self.arrival_gate.reset();return
        if signature!=self.signature:
            self.index=0;self.signature=signature;self.arrival_gate.reset()
        self.path=msg;self.path_time=time.monotonic()
        # Receiving a path, map update or new goal never acquires control.

    def odom_cb(self,msg):
        now=time.monotonic()
        if now-self.motion_time>self.p('pose_timeout'):
            self.acquisition_gate.reset();self.acquisition_stationary=False
        stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        age=(self.get_clock().now().nanoseconds-stamp)/1e9
        twist=msg.twist.twist
        values=(twist.linear.x,twist.linear.y,twist.angular.z)
        self.motion_sequence+=1
        self.motion_time=now
        if (stamp <= self.motion_stamp_ns or stamp <= 0 or not -.05 <= age <= self.p('pose_timeout')
                or not all(math.isfinite(v) for v in values)):
            self.pose=None
            self.motion=(math.inf,math.inf)
            self.arrival_gate.reset()
            self.acquisition_gate.reset();self.acquisition_stationary=False
            return
        self.motion_stamp_ns=stamp
        self.motion=(math.hypot(values[0],values[1]),abs(values[2]))
        self.pose=odom_pose(msg);self.pose_time=now
        self.acquisition_gate.begin(self.motion_sequence-1)
        self.acquisition_stationary=self.acquisition_gate.observe(
            self.motion_sequence,now,*self.motion)

    def send(self,v=0.0,w=0.0,status='stopped'):
        if not self.owns_control:
            return
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id=self.p('base_frame')
        msg.twist.linear.x=float(v);msg.twist.angular.z=float(w)
        self.pub.publish(msg)
        self.publish_status(status,force=status=='arrival_stopping')

    def tick(self):
        if not self.owns_control:
            return
        if not self.lease_valid():
            self.release_control('control_lease_expired');return
        if self.task_state is None and self.p('require_task_state'):
            self.release_control('waiting_for_task_state');return
        now=time.monotonic()
        if not self.p('enabled'):
            self.release_control('disabled');return
        if self.path is None or not self.path.poses:
            self.arrival_gate.reset();self.send(status='no_path');return
        if now-self.path_time>self.p('path_timeout') or self.pose is None or now-self.pose_time>self.p('pose_timeout'):
            self.arrival_gate.reset();self.send(status='stale_input');return
        try:
            pose=in_frame(self.buffer,self.pose,self.path.header.frame_id).pose
        except Exception:
            self.arrival_gate.reset();self.send(status='missing_tf');return
        x,y=pose.position.x,pose.position.y
        heading=yaw(pose.orientation)
        if not all(math.isfinite(v) for v in (x,y,heading)):
            self.arrival_gate.reset();self.send(status='invalid_pose');return
        # First capture the position inside an inner radius. Keep the outer
        # acceptance limit during final yaw alignment so caster drift cannot
        # repeatedly alternate between approaching and turning at its boundary.
        final=self.path.poses[-1].pose.position
        if math.hypot(final.x-x,final.y-y)>self.p('goal_position_tolerance'):
            self.goal_captured=False
        if not self.goal_captured:
            if self.index>=len(self.path.poses):
                self.index=len(self.path.poses)-1
            while self.index<len(self.path.poses):
                target=self.path.poses[self.index].pose.position
                tolerance=(self.p('goal_position_tolerance')*self.p('goal_capture_ratio')
                           if self.index==len(self.path.poses)-1 else self.p('waypoint_tolerance'))
                v,w,reached=command(x,y,heading,(target.x,target.y),
                    self.p('max_speed'),self.p('max_angular'),tolerance,self.p('turn_threshold'))
                if not reached:
                    self.arrival_gate.reset()
                    self.send(v,w,'tracking');return
                self.index+=1
            self.goal_captured=True
        target_yaw=yaw(self.path.poses[-1].pose.orientation)
        error=math.atan2(math.sin(target_yaw-heading),math.cos(target_yaw-heading))
        if abs(error)>self.p('goal_yaw_tolerance'):
            self.arrival_gate.reset()
            limit=self.p('max_angular')
            self.send(0.0,max(-limit,min(limit,1.8*error)),'aligning_goal');return
        self.arrival_gate.begin(self.motion_sequence)
        self.send(status='arrival_stopping')
        if self.arrival_gate.observe(self.motion_sequence,self.motion_time,*self.motion):
            self.release_control('docking_ready')

    def stop_for_shutdown(self):
        if self.owns_control:
            self.release_control('shutdown')


def main(args=None):
    rclpy.init(args=args);node=FollowerNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): node.stop_for_shutdown()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
