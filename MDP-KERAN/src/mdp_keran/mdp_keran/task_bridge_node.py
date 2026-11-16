"""Translate a current-route follower handoff into the team's navigation Bool."""
import math
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock,ClockType
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from std_msgs.msg import String,Bool
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from .ros_utils import yaw
from .navigation_contract import NAVIGATION_STATES


class TaskBridgeNode(Node):
    def __init__(self):
        super().__init__('mdp_task_bridge')
        durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.done_pub=self.create_publisher(Bool,'/task/navigation_done',10)
        self.status_pub=self.create_publisher(String,'/mdp/task_bridge_status',durable)
        self.create_subscription(String,'/task/state',self.state_cb,10)
        self.create_subscription(PoseStamped,'/goal_pose',self.goal_cb,10)
        self.create_subscription(Path,'/mdp/path',self.path_cb,durable)
        self.create_subscription(String,'/mdp/follower_status',self.follower_cb,durable)
        self.state=None;self.goal=None;self.route_matches=False
        self.seen_tracking=False;self.complete=False;self.last_status=None
        self.create_timer(.05,self.tick,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def status(self,value):
        if value!=self.last_status:
            self.status_pub.publish(String(data=value));self.last_status=value
            self.get_logger().info(value)

    def state_cb(self,msg):
        if msg.data==self.state:return
        self.state=msg.data;self.goal=None;self.route_matches=False
        self.seen_tracking=False;self.complete=False
        self.done_pub.publish(Bool(data=False))
        if self.state in NAVIGATION_STATES:
            self.status('waiting_for_current_goal')
        else:self.status('inactive: '+self.state)

    def goal_cb(self,msg):
        if self.state not in NAVIGATION_STATES:return
        p=msg.pose.position;q=msg.pose.orientation
        values=(p.x,p.y,q.x,q.y,q.z,q.w)
        if not msg.header.frame_id or not all(math.isfinite(v) for v in values):return
        if abs(sum(v*v for v in (q.x,q.y,q.z,q.w))-1.)>.01:return
        self.goal=(msg.header.frame_id,p.x,p.y,yaw(q))
        self.route_matches=False;self.seen_tracking=False;self.complete=False
        self.done_pub.publish(Bool(data=False))
        self.status('waiting_for_matching_path')

    def path_cb(self,msg):
        if self.state not in NAVIGATION_STATES or self.goal is None:return
        if self.complete:return
        if not msg.poses:
            self.route_matches=False;self.seen_tracking=False;return
        end=msg.poses[-1].pose;frame,x,y,heading=self.goal
        angle=math.atan2(math.sin(yaw(end.orientation)-heading),math.cos(yaw(end.orientation)-heading))
        self.route_matches=(msg.header.frame_id==frame and math.hypot(end.position.x-x,end.position.y-y)<1e-5 and abs(angle)<1e-5)
        if not self.route_matches:self.seen_tracking=False

    def follower_cb(self,msg):
        if self.state not in NAVIGATION_STATES or self.goal is None or not self.route_matches:return
        if msg.data in ('tracking','aligning_goal','arrival_stopping'):
            self.seen_tracking=True
            self.status('following_current_route')
        if msg.data=='docking_ready':
            # Reject retained completion from an earlier navigation leg.
            if not self.seen_tracking:
                self.status('handoff_rejected: no current tracking event');return
            self.complete=True
            self.done_pub.publish(Bool(data=True))
            self.status('navigation_done: follower released')

    def tick(self):
        if self.state in NAVIGATION_STATES and self.complete:
            self.done_pub.publish(Bool(data=True))


def main(args=None):
    rclpy.init(args=args);node=TaskBridgeNode()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()
