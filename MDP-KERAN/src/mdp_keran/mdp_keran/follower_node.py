"""Track ordered waypoints; stop on stale inputs, empty paths or missing TF."""
import time
import math
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import Path, Odometry
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from .tracking import command
from .ros_utils import in_frame, odom_pose, yaw


class FollowerNode(Node):
    def __init__(self):
        super().__init__('mdp_follower')
        for name,value in dict(path_topic='/mdp/path', odom_topic='/drive_controller/odom',
                cmd_topic='/drive_controller/cmd_vel', base_frame='base_footprint',
                max_speed=0.12,max_angular=0.5,waypoint_tolerance=0.08,
                turn_threshold=0.35,pose_timeout=0.7,path_timeout=2.0,enabled=True).items():
            self.declare_parameter(name,value)
        self.p=lambda name:self.get_parameter(name).value
        if not 0<self.p('max_speed')<=0.4 or not 0<self.p('max_angular')<=0.7:
            raise ValueError('Speed limits exceed forklift interface')
        durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Path,self.p('path_topic'),self.path_cb,durable)
        self.create_subscription(Odometry,self.p('odom_topic'),self.odom_cb,qos_profile_sensor_data)
        self.pub=self.create_publisher(TwistStamped,self.p('cmd_topic'),10)
        self.status_pub=self.create_publisher(String,'/mdp/follower_status',10)
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.path=self.pose=None
        self.path_time=self.pose_time=0.0
        self.signature=None;self.index=0;self.last_status=None
        # A steady-time watchdog also fires when simulated time stops advancing.
        self.create_timer(0.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def path_cb(self,msg):
        points=[(p.pose.position.x,p.pose.position.y) for p in msg.poses]
        signature=(msg.header.frame_id,tuple(points))
        if any(not math.isfinite(v) for point in points for v in point):
            self.path=None;return
        if signature!=self.signature:
            self.index=0;self.signature=signature
        self.path=msg;self.path_time=time.monotonic()

    def odom_cb(self,msg):
        self.pose=odom_pose(msg);self.pose_time=time.monotonic()

    def send(self,v=0.0,w=0.0,status='stopped'):
        msg=TwistStamped();msg.header.stamp=self.get_clock().now().to_msg()
        msg.header.frame_id=self.p('base_frame')
        msg.twist.linear.x=float(v);msg.twist.angular.z=float(w)
        self.pub.publish(msg)
        if status!=self.last_status:
            self.status_pub.publish(String(data=status));self.last_status=status
            self.get_logger().info(status)

    def tick(self):
        now=time.monotonic()
        if not self.p('enabled'):
            self.send(status='disabled');return
        if self.path is None or not self.path.poses:
            self.send(status='no_path');return
        if now-self.path_time>self.p('path_timeout') or self.pose is None or now-self.pose_time>self.p('pose_timeout'):
            self.send(status='stale_input');return
        try:
            pose=in_frame(self.buffer,self.pose,self.path.header.frame_id).pose
        except Exception:
            self.send(status='missing_tf');return
        x,y=pose.position.x,pose.position.y
        if not all(math.isfinite(v) for v in (x,y,yaw(pose.orientation))):
            self.send(status='invalid_pose');return
        while self.index<len(self.path.poses):
            target=self.path.poses[self.index].pose.position
            v,w,reached=command(x,y,yaw(pose.orientation),(target.x,target.y),
                self.p('max_speed'),self.p('max_angular'),self.p('waypoint_tolerance'),self.p('turn_threshold'))
            if not reached:
                self.send(v,w,'tracking');return
            self.index+=1
        self.send(status='goal_reached')


def main(args=None):
    rclpy.init(args=args);node=FollowerNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        if rclpy.ok(): node.send(status='shutdown')
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
