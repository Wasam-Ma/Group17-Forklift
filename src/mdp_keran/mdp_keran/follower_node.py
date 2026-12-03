"""Track waypoints and relinquish the velocity topic before docking takes over."""
import time
import math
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
from .tracking import (command, ArrivalGate, PLACEMENT_LATERAL_LIMIT,
                       B_APPROACH_TOPIC)
from .ros_utils import in_frame, odom_pose, yaw


class FollowerNode(Node):
    def __init__(self, parameter_overrides=None):
        super().__init__('mdp_follower', parameter_overrides=parameter_overrides)
        for name,value in dict(path_topic='/mdp/path', odom_topic='/drive_controller/odom',
                cmd_topic='/drive_controller/cmd_vel', base_frame='base_footprint',
                max_speed=0.12,cruise_speed_multiplier=1.0,survey_path_topic='',reverse_path_topic='',placement_path_topic='',survey_max_speed=0.4,max_angular=0.5,waypoint_tolerance=0.08,
                goal_position_tolerance=0.05,goal_capture_ratio=.5,goal_yaw_tolerance=0.10,turn_threshold=0.35,
                pose_timeout=0.7,path_timeout=2.0,enabled=True, allow_pickup_search=False,
                arrival_hold_seconds=.5, stop_linear_tolerance=.02,
                stop_angular_tolerance=.03).items():
            self.declare_parameter(name,value)
        self.p=lambda name:self.get_parameter(name).value
        if (not 0 < self.p('max_speed') <= 3.0 or not 0 < self.p('survey_max_speed') <= 3.0
                or not 1.0 <= self.p('cruise_speed_multiplier') <= 3.0
                or not 0 < self.p('max_angular') <= .7):
            raise ValueError('Speed limits exceed forklift interface')
        if not 0<self.p('goal_yaw_tolerance')<=math.pi:
            raise ValueError('goal_yaw_tolerance must be in (0, pi]')
        if not 0<self.p('goal_position_tolerance')<=.10:
            raise ValueError('goal_position_tolerance must be in (0, 0.10] m')
        if not 0<self.p('goal_capture_ratio')<=1:
            raise ValueError('goal_capture_ratio must be in (0, 1]')
        durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path,self.p('path_topic'),self.path_cb,durable)
        survey_topic = self.p('survey_path_topic')
        self.goal_alignment_sample = None
        self.odom_turn = None
        if survey_topic:
            self.create_subscription(Path, survey_topic, self.survey_path_cb, durable)
        reverse_topic = self.p('reverse_path_topic')
        if reverse_topic:
            self.create_subscription(Path, reverse_topic, self.reverse_path_cb, durable)
            self.create_subscription(Path, B_APPROACH_TOPIC, self.b_approach_path_cb, durable)
        placement_topic = self.p('placement_path_topic')
        if placement_topic:
            self.create_subscription(Path, placement_topic, self.placement_path_cb, durable)
        self.following_survey = self.reversing = self.placing = False
        self.b_approach = False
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
        self.publish_status(status)

    def task_permits_control(self):
        return self.task_state in (None, 'NAVIGATE') or (
            self.p('allow_pickup_search') and self.task_state in ('TRANSPORT_REQUESTED', 'LOWERED_WAITING_WITHDRAWAL'))

    def task_state_cb(self,msg):
        self.task_state=msg.data
        if not self.task_permits_control():
            if self.owns_control:
                self.release_control('task_aborted' if msg.data=='TIMEOUT' else 'control_released')

    def set_control(self,request,response):
        if not request.data:
            self.release_control('control_released')
            response.success=True
            response.message='Follower released; no more velocity publications until explicit acquisition'
        else:
            if not self.task_permits_control():
                response.success=False
                response.message='Cannot acquire navigation control while task state is '+self.task_state
                return response
            if not self.owns_control:
                self.set_parameters([Parameter('enabled',value=True)])
                self.path=None;self.path_time=0.0;self.signature=None;self.index=0
                self.reversing = self.following_survey = self.placing = False
                self.b_approach = False
                self.goal_captured=False;self.goal_signature=None
                self.goal_alignment_sample = None
                self.odom_turn = None
                self.arrival_gate.reset()
                self.owns_control=True
                self.publish_status('waiting_for_path')
            response.success=True
            response.message='Follower owns control; docking must already be stopped; waiting for fresh path'
        return response

    def survey_path_cb(self, msg):
        self.path_cb(msg, survey=True)

    def reverse_path_cb(self, msg):
        self.path_cb(msg, reverse=True)

    def placement_path_cb(self, msg):
        self.path_cb(msg, placement=True)

    def b_approach_path_cb(self, msg):
        self.path_cb(msg, b_approach=True)

    def path_cb(self, msg, survey=False, reverse=False, placement=False, b_approach=False):
        mode = (survey, reverse, placement, b_approach)
        if not msg.poses:
            if (self.following_survey, self.reversing, self.placing, self.b_approach) == mode:
                self.path = msg
                self.path_time = time.monotonic()
                self.arrival_gate.reset()
            return
        self.following_survey, self.reversing, self.placing, self.b_approach = mode
        points=[(p.pose.position.x,p.pose.position.y) for p in msg.poses]
        final_yaw=None
        if points:
            q=msg.poses[-1].pose.orientation
            norm=sum(v*v for v in (q.x,q.y,q.z,q.w))
            if not math.isfinite(norm) or abs(norm-1.0)>0.01:
                self.path=None;self.arrival_gate.reset();return
            final_yaw=yaw(q)
        signature=(mode,msg.header.frame_id,tuple(points),final_yaw)
        if points:
            goal_signature=(mode,msg.header.frame_id,points[-1],final_yaw)
            if goal_signature!=self.goal_signature:
                self.goal_captured=False
                self.goal_alignment_sample = None
                self.odom_turn = None
                self.goal_signature=goal_signature
        if any(not math.isfinite(v) for point in points for v in point):
            self.path=None;self.arrival_gate.reset();return
        if signature!=self.signature:
            self.index=0;self.signature=signature;self.arrival_gate.reset()
        self.path=msg;self.path_time=time.monotonic()
        # Receiving a path, map update or new goal never acquires control.

    def odom_cb(self,msg):
        now=time.monotonic()
        stamp=msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        age=(self.get_clock().now().nanoseconds-stamp)/1e9
        if stamp <= self.motion_stamp_ns or stamp <= 0 or not -.05 <= age <= self.p('pose_timeout'):
            return
        twist=msg.twist.twist
        values=(twist.linear.x,twist.linear.y,twist.angular.z)
        if not all(math.isfinite(v) for v in values):
            self.pose=None
            self.motion=(math.inf,math.inf)
            self.arrival_gate.reset()
            return
        self.motion_sequence += 1
        self.motion_time = now
        self.motion_stamp_ns=stamp
        self.motion=(math.hypot(values[0],values[1]),abs(values[2]))
        self.pose=odom_pose(msg);self.pose_time=now

    def send(self,v=0.0,w=0.0,status='stopped'):
        if not self.owns_control:
            return
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id=self.p('base_frame')
        msg.twist.linear.x=float(v);msg.twist.angular.z=float(w)
        self.pub.publish(msg)
        self.publish_status(status,force=status=='arrival_stopping')

    def alignment_motion_sample(self, x, y):
        p = self.pose.pose.position
        return (x, y), (p.x, p.y)

    def finish_goal_turn(self, error, tolerance):
        if abs(error) > tolerance:
            self.arrival_gate.reset()
            limit = self.p('max_angular')
            if self.task_state == 'TRANSPORT_REQUESTED' and not self.following_survey:
                limit = min(limit, .20)
            self.send(0., max(-limit, min(limit, 1.8*error)), 'aligning_goal')
            return
        self.arrival_gate.begin(self.motion_sequence)
        self.send(status='arrival_stopping')
        if self.arrival_gate.observe(self.motion_sequence, self.motion_time, *self.motion):
            self.release_control('docking_ready')

    def turn_in_odometry(self):
        frame, start_x, start_y, target_yaw, drift_tolerance = self.odom_turn
        pose = self.pose.pose
        x, y, heading = pose.position.x, pose.position.y, yaw(pose.orientation)
        if (frame != self.pose.header.frame_id or not all(map(math.isfinite, (x, y, heading)))
                or math.hypot(x-start_x, y-start_y) > drift_tolerance):
            self.release_control('search_turn_position_drift' if self.following_survey
                                 else 'delivery_turn_odometry_drift')
            return
        error = math.atan2(math.sin(target_yaw-heading), math.cos(target_yaw-heading))
        tolerance = self.p('goal_yaw_tolerance')
        self.finish_goal_turn(error, tolerance if self.following_survey else min(tolerance, .04))

    def tick(self):
        if not self.owns_control:
            return
        now=time.monotonic()
        if not self.p('enabled'):
            self.release_control('disabled');return
        if self.reversing and self.task_state != 'LOWERED_WAITING_WITHDRAWAL':
            self.release_control('reverse_requires_lowered_forks')
            return
        if self.path is None or not self.path.poses:
            self.arrival_gate.reset();self.send(status='no_path');return
        pose_timeout = self.p('pose_timeout')
        pose_age = (self.get_clock().now().nanoseconds - self.motion_stamp_ns) / 1e9
        if (now-self.path_time > self.p('path_timeout') or self.pose is None
                or now-self.pose_time > pose_timeout or not -.05 <= pose_age <= pose_timeout):
            self.arrival_gate.reset();self.send(status='stale_input');return
        if self.b_approach and self.goal_captured:
            self.finish_goal_turn(0., 0.)
            return
        if self.odom_turn is not None:
            self.turn_in_odometry()
            return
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
        turn_only = (self.p('allow_pickup_search') and self.task_state == 'TRANSPORT_REQUESTED'
                     and not self.p('reverse_path_topic') and not self.following_survey
                     and len(self.path.poses) == 1)
        goal_tolerance = .10 if self.following_survey else self.p('goal_position_tolerance')
        if self.placing:
            goal_tolerance = min(goal_tolerance, .008)
        position_error = math.hypot(final.x-x, final.y-y)
        if turn_only and position_error > .08:
            self.release_control('search_turn_position_drift')
            return
        if turn_only:
            self.goal_captured = True
        elif position_error > goal_tolerance:
            if self.goal_captured and self.goal_alignment_sample is not None:
                before = self.goal_alignment_sample
                after = self.alignment_motion_sample(x, y)
                delta = [f'{math.dist(a, b):.3f}m' if a is not None and b is not None else 'unavailable'
                         for a, b in zip(before, after)]
                self.get_logger().warning(
                    f'Goal position lost while {self.last_status}: error={position_error:.3f}m '
                    f'tolerance={goal_tolerance:.3f}m, map displacement={delta[0]}, '
                    f'odometry displacement={delta[1]}')
            self.goal_alignment_sample = None
            self.odom_turn = None
            self.goal_captured = False
        speed_limit = self.p('survey_max_speed' if self.following_survey else 'max_speed')
        delivery_travel = (self.p('reverse_path_topic')
                           and not (self.following_survey or self.reversing or self.placing))
        returning_home = delivery_travel and self.task_state == 'LOWERED_WAITING_WITHDRAWAL'
        approaching_dropoff = delivery_travel and self.task_state == 'TRANSPORT_REQUESTED'
        if not self.reversing and not self.placing and not turn_only:
            speed_limit *= self.p('cruise_speed_multiplier')
        if approaching_dropoff or returning_home:
            multiplier = 3. if returning_home else 2.
            speed_limit *= multiplier * min(1., position_error / .50)
        elif not self.following_survey and not self.reversing and position_error <= .50:
            if self.task_state == 'TRANSPORT_REQUESTED':
                speed_limit = min(speed_limit, .08, .4 * position_error)
            else:
                speed_limit = min(speed_limit, .20)
        if self.placing:
            target_yaw = yaw(self.path.poses[-1].pose.orientation)
            c, s = math.cos(target_yaw), math.sin(target_yaw)
            dx, dy = final.x-x, final.y-y
            remaining = c*dx+s*dy
            lateral = -s*dx+c*dy
            error = math.atan2(math.sin(target_yaw-heading), math.cos(target_yaw-heading))
            if abs(lateral) > PLACEMENT_LATERAL_LIMIT or remaining < -goal_tolerance:
                self.release_control('placement_line_lost')
                return
            self.goal_captured = remaining <= goal_tolerance
            if not self.goal_captured:
                self.arrival_gate.reset()
                angular = max(-.20, min(.20, 1.8*error))
                linear = min(speed_limit, .8*remaining) if abs(error) <= .04 else 0.
                self.send(linear, angular, 'tracking')
                return
        if not self.goal_captured:
            if self.index>=len(self.path.poses):
                self.index=len(self.path.poses)-1
            while self.index<len(self.path.poses):
                target=self.path.poses[self.index].pose.position
                tolerance=(goal_tolerance*self.p('goal_capture_ratio')
                           if self.index==len(self.path.poses)-1 else self.p('waypoint_tolerance'))
                travel_heading = heading + math.pi if self.reversing else heading
                v,w,reached=command(x,y,travel_heading,(target.x,target.y),
                    min(speed_limit, .40) if self.reversing else speed_limit, self.p('max_angular'),
                    tolerance, self.p('turn_threshold'),
                    braking_acceleration=.3 if speed_limit > .4 and not self.reversing else None)
                if not reached:
                    self.arrival_gate.reset()
                    self.send(-v if self.reversing else v,w,'tracking');return
                self.index+=1
            self.goal_captured=True
            self.goal_alignment_sample = self.alignment_motion_sample(x, y)
        if self.b_approach:
            self.finish_goal_turn(0., 0.)
            return
        target_yaw=yaw(self.path.poses[-1].pose.orientation)
        error=math.atan2(math.sin(target_yaw-heading),math.cos(target_yaw-heading))
        yaw_tolerance = self.p('goal_yaw_tolerance')
        if self.p('reverse_path_topic') and not self.following_survey and self.task_state == 'TRANSPORT_REQUESTED':
            yaw_tolerance = min(yaw_tolerance, .04)
        if approaching_dropoff or returning_home or self.following_survey:
            self.arrival_gate.begin(self.motion_sequence)
            self.send(status='arrival_stopping')
            if not self.arrival_gate.observe(self.motion_sequence, self.motion_time, *self.motion):
                return
            tolerance = yaw_tolerance if self.following_survey else min(yaw_tolerance, .04)
            if abs(error) <= tolerance:
                self.release_control('docking_ready')
                return
            self.arrival_gate.reset()
            odom = self.pose.pose
            self.odom_turn = (self.pose.header.frame_id, odom.position.x, odom.position.y,
                              yaw(odom.orientation)+error,
                              .10 if returning_home else self.p('goal_position_tolerance'))
            self.get_logger().info('Goal position captured in map; finishing turn in odom')
            self.turn_in_odometry()
            return
        self.finish_goal_turn(error, yaw_tolerance)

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
