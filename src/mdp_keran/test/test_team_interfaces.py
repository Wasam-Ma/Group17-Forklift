"""Route-correlated task signals, task-state ownership, and vision watchdogs."""
import math
import time
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped,TransformStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool,String
from std_srvs.srv import SetBool
from mdp_keran.task_bridge_node import TaskBridgeNode
from mdp_keran.vision_guard_node import VisionGuardNode
from mdp_keran.follower_node import FollowerNode


class Recorder:
    def __init__(self):self.messages=[]
    def publish(self,msg):self.messages.append(msg)


@pytest.fixture
def context():
    rclpy.init()
    yield
    rclpy.shutdown()


def goal(x=1.):
    g=PoseStamped();g.header.frame_id='map';g.pose.position.x=x;g.pose.orientation.w=1.
    return g


def path(x=1.):
    p=Path();p.header.frame_id='map';p.poses=[goal(x)];return p


def test_retained_ready_and_wrong_path_are_rejected(context):
    node=TaskBridgeNode();node.done_pub=Recorder()
    try:
        node.state_cb(String(data='NAVIGATE'))
        node.follower_cb(String(data='docking_ready'))
        node.goal_cb(goal());node.path_cb(path(2.))
        node.follower_cb(String(data='tracking'));node.follower_cb(String(data='docking_ready'))
        assert not any(m.data for m in node.done_pub.messages)
        node.path_cb(path());node.follower_cb(String(data='docking_ready'))
        assert not node.complete
        node.follower_cb(String(data='tracking'));node.follower_cb(String(data='docking_ready'))
        assert node.complete and node.done_pub.messages[-1].data
        node.state_cb(String(data='DOCK'));node.tick()
        assert node.goal is None and not node.complete
    finally:node.destroy_node()


def test_new_goal_invalidates_old_route_completion(context):
    node=TaskBridgeNode();node.done_pub=Recorder()
    try:
        node.state_cb(String(data='NAVIGATE'));node.goal_cb(goal());node.path_cb(path())
        node.follower_cb(String(data='tracking'))
        node.goal_cb(goal(2.));node.follower_cb(String(data='docking_ready'))
        assert not node.complete and not node.done_pub.messages[-1].data
    finally:node.destroy_node()


@pytest.mark.parametrize('state',['IDLE','DOCK','CONFIRM_INSERTION','LIFT','VERIFY_PICKUP','DONE','TIMEOUT','UNKNOWN_PHASE'])
def test_follower_releases_on_task_state_and_rejects_reacquisition(context,state):
    node=FollowerNode();node.pub=Recorder()
    try:
        node.task_state_cb(String(data=state))
        assert not node.owns_control and len(node.pub.messages)==1
        node.tick();node.stop_for_shutdown()
        assert len(node.pub.messages)==1
        response=node.set_control(SetBool.Request(data=True),SetBool.Response())
        assert not response.success and not node.owns_control
        node.task_state_cb(String(data='NAVIGATE'))
        assert node.set_control(SetBool.Request(data=True),SetBool.Response()).success
    finally:node.destroy_node()


def test_cleared_path_requires_new_tracking_before_completion(context):
    node=TaskBridgeNode();node.done_pub=Recorder()
    try:
        node.state_cb(String(data='NAVIGATE'));node.goal_cb(goal());node.path_cb(path())
        node.follower_cb(String(data='tracking'))
        node.path_cb(Path());node.path_cb(path())
        node.follower_cb(String(data='docking_ready'))
        assert not node.complete and not any(m.data for m in node.done_pub.messages)
        node.follower_cb(String(data='tracking'));node.follower_cb(String(data='docking_ready'))
        assert node.complete
    finally:node.destroy_node()


def test_current_route_stop_confirmation_can_complete_a_zero_distance_leg(context):
    node=TaskBridgeNode();node.done_pub=Recorder()
    try:
        node.state_cb(String(data='NAVIGATE'));node.goal_cb(goal());node.path_cb(path())
        node.follower_cb(String(data='docking_ready'))
        assert not node.complete
        node.follower_cb(String(data='arrival_stopping'))
        assert not node.complete
        node.follower_cb(String(data='docking_ready'))
        assert node.complete and node.done_pub.messages[-1].data
    finally:node.destroy_node()


def marker_transform(node,age=0.):
    t=TransformStamped();t.header.frame_id='fork_carriage_link';t.child_frame_id='aruco_marker_17'
    stamp=node.get_clock().now().nanoseconds-int(age*1e9)
    t.header.stamp.sec=stamp//1_000_000_000;t.header.stamp.nanosec=stamp%1_000_000_000
    t.transform.translation.x=.5;t.transform.rotation.w=1.
    node.buffer.set_transform(t,'test')


def test_vision_flag_does_not_outlive_detector(context):
    node=VisionGuardNode();node.valid_pub=Recorder();node.pose_pub=Recorder()
    try:
        marker_transform(node);node.visible_cb(Bool(data=True));node.tick()
        assert node.valid_pub.messages[-1].data and len(node.pose_pub.messages)==1
        node.received=time.monotonic()-1.;node.tick()
        assert not node.valid_pub.messages[-1].data and node.last_status=='visibility_timeout'
        node.visible_cb(Bool(data=False));node.tick()
        assert not node.valid_pub.messages[-1].data and node.last_status=='marker_not_visible'
    finally:node.destroy_node()


def test_visibility_without_fresh_tf_is_not_usable(context):
    node=VisionGuardNode();node.valid_pub=Recorder()
    try:
        node.visible_cb(Bool(data=True));node.tick()
        assert node.last_status=='missing_marker_tf' and not node.valid_pub.messages[-1].data
        marker_transform(node,age=1.);node.tick()
        assert node.last_status=='stale_marker_tf' and not node.valid_pub.messages[-1].data
    finally:node.destroy_node()
