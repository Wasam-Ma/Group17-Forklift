"""Synthetic ROS map/goal source and optional kinematic odometry test plant."""
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid,Odometry
from geometry_msgs.msg import PoseStamped,TwistStamped


def make_map(scenario, frame='odom'):
    msg=OccupancyGrid();msg.header.frame_id=frame
    msg.info.resolution=0.25;msg.info.width=24;msg.info.height=20
    msg.info.origin.position.x=-2.0;msg.info.origin.position.y=-2.0
    msg.info.origin.orientation.w=1.0
    rows=[[0]*24 for _ in range(20)]
    if scenario=='detour':
        for y in range(5,12): rows[y][13]=100
    elif scenario=='unreachable':
        for y in range(20): rows[y][13]=100
    elif scenario!='open':
        raise ValueError('scenario must be open, detour or unreachable')
    msg.data=[v for row in rows for v in row]
    return msg


class FixtureNode(Node):
    def __init__(self):
        super().__init__('mdp_fixture')
        self.declare_parameter('scenario','open');self.declare_parameter('mock_robot',True)
        durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub=self.create_publisher(OccupancyGrid,'/map',durable)
        self.goal_pub=self.create_publisher(PoseStamped,'/goal_pose',10)
        self.odom_pub=self.create_publisher(Odometry,'/drive_controller/odom',10) if self.get_parameter('mock_robot').value else None
        self.create_subscription(TwistStamped,'/drive_controller/cmd_vel',self.cmd_cb,10)
        self.x,self.y,self.heading=0.125,0.125,0.0
        self.v=self.w=0.0;self.command_time=0.0;self.previous=time.monotonic()
        self.goal_sent=False
        self.create_timer(0.05,self.tick);self.create_timer(1.0,self.publish_map)
        self.publish_map()

    def cmd_cb(self,msg):
        self.v,self.w=msg.twist.linear.x,msg.twist.angular.z
        self.command_time=time.monotonic()

    def publish_map(self):
        msg=make_map(self.get_parameter('scenario').value)
        msg.header.stamp=self.get_clock().now().to_msg();self.map_pub.publish(msg)

    def tick(self):
        now=time.monotonic();dt=min(0.1,now-self.previous);self.previous=now
        if self.odom_pub is not None:
            if now-self.command_time<0.5:
                self.heading+=self.w*dt
                self.x+=self.v*math.cos(self.heading)*dt;self.y+=self.v*math.sin(self.heading)*dt
            msg=Odometry();msg.header.frame_id='odom';msg.child_frame_id='base_footprint'
            msg.header.stamp=self.get_clock().now().to_msg()
            msg.pose.pose.position.x=self.x;msg.pose.pose.position.y=self.y
            msg.pose.pose.orientation.z=math.sin(self.heading/2);msg.pose.pose.orientation.w=math.cos(self.heading/2)
            msg.twist.twist.linear.x=self.v if now-self.command_time<.5 else 0.
            msg.twist.twist.angular.z=self.w if now-self.command_time<.5 else 0.
            self.odom_pub.publish(msg)
        if not self.goal_sent and self.goal_pub.get_subscription_count()>0:
            goal=PoseStamped();goal.header.frame_id='odom';goal.header.stamp=self.get_clock().now().to_msg()
            goal.pose.position.x=2.125;goal.pose.position.y=0.125;goal.pose.orientation.w=1.0
            self.goal_pub.publish(goal);self.goal_sent=True


def main(args=None):
    rclpy.init(args=args);node=FixtureNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
