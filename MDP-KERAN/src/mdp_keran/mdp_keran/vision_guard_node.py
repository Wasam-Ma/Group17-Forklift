"""Check freshness of the upstream visibility flag and marker TF; never verify pickup."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.time import Time
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from std_msgs.msg import Bool,String
from geometry_msgs.msg import PoseStamped
from tf2_ros import Buffer,TransformListener


class VisionGuardNode(Node):
    def __init__(self):
        super().__init__('mdp_vision_guard')
        for name,value in dict(target_frame='fork_carriage_link',marker_frame='aruco_marker_17',
                               visibility_timeout=.5,transform_timeout=.5).items():
            self.declare_parameter(name,value)
        self.p=lambda name:self.get_parameter(name).value
        if self.p('visibility_timeout')<=0 or self.p('transform_timeout')<=0:
            raise ValueError('Vision timeouts must be positive')
        durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.valid_pub=self.create_publisher(Bool,'/mdp/aruco_valid',durable)
        self.status_pub=self.create_publisher(String,'/mdp/aruco_status',durable)
        self.pose_pub=self.create_publisher(PoseStamped,'/mdp/pallet_marker_pose',10)
        self.create_subscription(Bool,'/aruco/visible',self.visible_cb,10)
        self.buffer=Buffer();self.listener=TransformListener(self.buffer,self)
        self.visible=False;self.received=None;self.last_status=None
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def visible_cb(self,msg):
        self.visible=bool(msg.data);self.received=time.monotonic()

    def report(self,valid,status):
        self.valid_pub.publish(Bool(data=valid))
        if status!=self.last_status:
            self.status_pub.publish(String(data=status));self.last_status=status
            self.get_logger().info(status)

    def tick(self):
        if self.received is None:
            self.report(False,'waiting_for_detector');return
        if time.monotonic()-self.received>self.p('visibility_timeout'):
            self.report(False,'visibility_timeout');return
        if not self.visible:
            self.report(False,'marker_not_visible');return
        try:
            transform=self.buffer.lookup_transform(self.p('target_frame'),self.p('marker_frame'),Time())
        except Exception:
            self.report(False,'missing_marker_tf');return
        stamp=transform.header.stamp.sec*1_000_000_000+transform.header.stamp.nanosec
        age=(self.get_clock().now().nanoseconds-stamp)/1e9
        if stamp==0 or age>self.p('transform_timeout') or age<-.1:
            self.report(False,'stale_marker_tf');return
        t=transform.transform.translation;q=transform.transform.rotation
        if not all(math.isfinite(v) for v in (t.x,t.y,t.z,q.x,q.y,q.z,q.w)) or abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)>.01:
            self.report(False,'invalid_marker_tf');return
        pose=PoseStamped();pose.header=transform.header
        pose.pose.position.x=t.x;pose.pose.position.y=t.y;pose.pose.position.z=t.z
        pose.pose.orientation=q
        self.pose_pub.publish(pose)
        self.report(True,'fresh_marker_transform')


def main(args=None):
    rclpy.init(args=args);node=VisionGuardNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
