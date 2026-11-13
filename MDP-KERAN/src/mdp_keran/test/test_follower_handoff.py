"""Check command ownership, final orientation, and explicit route reacquisition."""
import math
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path, Odometry
from rclpy.parameter import Parameter
from std_srvs.srv import SetBool
from mdp_keran.follower_node import FollowerNode


class Recorder:
    def __init__(self):
        self.messages=[]
    def publish(self,msg):
        self.messages.append(msg)


@pytest.fixture
def follower():
    rclpy.init()
    node=FollowerNode()
    node.pub=Recorder()
    try:
        yield node
    finally:
        node.destroy_node();rclpy.shutdown()


def feed(node,x=0.0,y=0.0,heading=0.0,goal=(0.0,0.0,0.0)):
    path=Path();path.header.frame_id='map'
    point=PoseStamped();point.pose.position.x=float(goal[0]);point.pose.position.y=float(goal[1])
    point.pose.orientation.z=math.sin(goal[2]/2);point.pose.orientation.w=math.cos(goal[2]/2)
    path.poses=[point];node.path_cb(path)
    odom=Odometry();odom.header.frame_id='map'
    odom.pose.pose.position.x=float(x);odom.pose.pose.position.y=float(y)
    odom.pose.pose.orientation.z=math.sin(heading/2);odom.pose.pose.orientation.w=math.cos(heading/2)
    node.odom_cb(odom)


def test_align_then_release_and_remain_silent(follower):
    feed(follower,goal=(0,0,math.pi/2))
    follower.tick()
    assert follower.last_status=='aligning_goal'
    assert follower.pub.messages[-1].twist.linear.x==0
    assert follower.pub.messages[-1].twist.angular.z>0
    feed(follower,heading=math.pi/2,goal=(0,0,math.pi/2))
    follower.tick()
    assert follower.last_status=='docking_ready' and not follower.owns_control
    assert follower.pub.messages[-1].twist.linear.x==0
    assert follower.pub.messages[-1].twist.angular.z==0
    count=len(follower.pub.messages)
    for _ in range(10):
        feed(follower,goal=(2,0,0))
        follower.tick()
    follower.send(0.1,0.1)
    follower.stop_for_shutdown()
    assert len(follower.pub.messages)==count
    assert follower.last_status=='docking_ready'


def test_service_release_and_explicit_reacquire(follower):
    feed(follower,goal=(1,0,0));follower.tick()
    assert follower.pub.messages[-1].twist.linear.x>0
    response=follower.set_control(SetBool.Request(data=False),SetBool.Response())
    assert response.success and follower.last_status=='control_released'
    count=len(follower.pub.messages)
    follower.tick()
    follower.set_control(SetBool.Request(data=False),SetBool.Response())
    follower.stop_for_shutdown()
    assert len(follower.pub.messages)==count
    response=follower.set_control(SetBool.Request(data=True),SetBool.Response())
    assert response.success and follower.owns_control and follower.path is None
    follower.tick()
    assert follower.pub.messages[-1].twist.linear.x==0
    feed(follower,goal=(1,0,0));follower.tick()
    assert follower.pub.messages[-1].twist.linear.x>0


def test_disable_stops_once_then_stays_silent(follower):
    feed(follower,goal=(1,0,0));follower.tick()
    follower.set_parameters([Parameter('enabled',value=False)])
    follower.tick()
    assert not follower.owns_control and follower.last_status=='disabled'
    count=len(follower.pub.messages)
    for _ in range(10): follower.tick()
    follower.stop_for_shutdown()
    assert len(follower.pub.messages)==count


def test_initially_disabled_is_silent():
    rclpy.init(args=['--ros-args','-p','enabled:=false'])
    node=FollowerNode();node.pub=Recorder()
    try:
        feed(node,goal=(1,0,0));node.tick();node.stop_for_shutdown()
        assert not node.pub.messages
    finally:
        node.destroy_node();rclpy.shutdown()


def test_final_position_rechecked_during_alignment(follower):
    feed(follower,goal=(0,0,math.pi/2));follower.tick()
    feed(follower,x=.3,heading=math.pi/2,goal=(0,0,math.pi/2));follower.tick()
    assert follower.last_status=='tracking' and follower.owns_control


def test_yaw_change_is_new_target(follower):
    feed(follower,goal=(1,0,0));signature=follower.signature
    feed(follower,goal=(1,0,math.pi/2))
    assert signature!=follower.signature


def test_invalid_odometry_orientation_stops_tracking(follower):
    feed(follower,goal=(1,0,0));follower.tick()
    assert follower.pub.messages[-1].twist.linear.x>0
    follower.pose.pose.orientation.w=0.
    follower.tick()
    assert follower.last_status=='missing_tf'
    assert follower.pub.messages[-1].twist.linear.x==0.
