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
from .tracking import command
from .ros_utils import in_frame, odom_pose, yaw


class FollowerNode(Node):
    def __init__(self):
        super().__init__('mdp_follower')
        for name,value in dict(path_topic='/mdp/path', odom_topic='/drive_controller/odom',
                cmd_topic='/drive_controller/cmd_vel', base_frame='base_footprint',
                max_speed=0.12,max_angular=0.5,waypoint_tolerance=0.08,
                goal_yaw_tolerance=0.10,turn_threshold=0.35,
                pose_timeout=0.7,path_timeout=2.0,enabled=True).items():
            self.declare_parameter(name,value)
        self.p=lambda name:self.get_parameter(name).value
        if not 0<self.p('max_speed')<=0.4 or not 0<self.p('max_angular')<=0.7:
            raise ValueError('Speed limits exceed forklift interface')
        if not 0<self.p('goal_yaw_tolerance')<=math.pi:
            raise ValueError('goal_yaw_tolerance must be in (0, pi]')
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
        self.path_time=self.pose_time=0.0
        self.signature=None;self.index=0;self.last_status=None
        self.owns_control=bool(self.p('enabled'))
        self.publish_status('waiting_for_path' if self.owns_control else 'disabled')
        # Watchdogs remain active when simulated time stops advancing.
        self.create_timer(0.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def publish_status(self,status):
        if status!=self.last_status:
            self.status_pub.publish(String(data=status));self.last_status=status
            self.get_logger().info(status)

    def release_control(self,status='control_released'):
        # The final stop precedes the release acknowledgement. Never write again
        # until the task manager explicitly acquires control for another route.
        if self.owns_control:
            self.send()
        self.owns_control=False
        self.publish_status(status)

    def task_state_cb(self,msg):
        self.task_state=msg.data
        if msg.data != 'NAVIGATE':
            if self.owns_control:
                self.release_control('task_aborted' if msg.data=='TIMEOUT' else 'control_released')

    def set_control(self,request,response):
        if not request.data:
            self.release_control('control_released')
            response.success=True
            response.message='Follower released; no more velocity publications until explicit acquisition'
        else:
            if self.task_state not in (None,'NAVIGATE'):
                response.success=False
                response.message='Cannot acquire navigation control while task state is '+self.task_state
                return response
            if not self.owns_control:
                self.set_parameters([Parameter('enabled',value=True)])
                self.path=None;self.path_time=0.0;self.signature=None;self.index=0
                self.owns_control=True
                self.publish_status('waiting_for_path')
            response.success=True
            response.message='Follower owns control; docking must already be stopped; waiting for fresh path'
        return response

    def path_cb(self,msg):
        points=[(p.pose.position.x,p.pose.position.y) for p in msg.poses]
        final_yaw=None
        if points:
            q=msg.poses[-1].pose.orientation
            norm=sum(v*v for v in (q.x,q.y,q.z,q.w))
            if not math.isfinite(norm) or abs(norm-1.0)>0.01:
                self.path=None;return
            final_yaw=yaw(q)
        signature=(msg.header.frame_id,tuple(points),final_yaw)
        if any(not math.isfinite(v) for point in points for v in point):
            self.path=None;return
        if signature!=self.signature:
            self.index=0;self.signature=signature
        self.path=msg;self.path_time=time.monotonic()
        # Receiving a path, map update or new goal never acquires control.

    def odom_cb(self,msg):
        self.pose=odom_pose(msg);self.pose_time=time.monotonic()

    def send(self,v=0.0,w=0.0,status='stopped'):
        if not self.owns_control:
            return
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id=self.p('base_frame')
        msg.twist.linear.x=float(v);msg.twist.angular.z=float(w)
        self.pub.publish(msg)
        self.publish_status(status)

    def tick(self):
        if not self.owns_control:
            return
        now=time.monotonic()
        if not self.p('enabled'):
            self.release_control('disabled');return
        if self.path is None or not self.path.poses:
            self.send(status='no_path');return
        if now-self.path_time>self.p('path_timeout') or self.pose is None or now-self.pose_time>self.p('pose_timeout'):
            self.send(status='stale_input');return
        try:
            pose=in_frame(self.buffer,self.pose,self.path.header.frame_id).pose
        except Exception:
            self.send(status='missing_tf');return
        x,y=pose.position.x,pose.position.y
        heading=yaw(pose.orientation)
        if not all(math.isfinite(v) for v in (x,y,heading)):
            self.send(status='invalid_pose');return
        # Re-check final position during orientation alignment in case of drift.
        if self.index>=len(self.path.poses):
            self.index=len(self.path.poses)-1
        while self.index<len(self.path.poses):
            target=self.path.poses[self.index].pose.position
            v,w,reached=command(x,y,heading,(target.x,target.y),
                self.p('max_speed'),self.p('max_angular'),self.p('waypoint_tolerance'),self.p('turn_threshold'))
            if not reached:
                self.send(v,w,'tracking');return
            self.index+=1
        target_yaw=yaw(self.path.poses[-1].pose.orientation)
        error=math.atan2(math.sin(target_yaw-heading),math.cos(target_yaw-heading))
        if abs(error)>self.p('goal_yaw_tolerance'):
            limit=self.p('max_angular')
            self.send(0.0,max(-limit,min(limit,1.8*error)),'aligning_goal');return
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
