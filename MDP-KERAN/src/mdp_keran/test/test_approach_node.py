"""ROS wrapper checks for map-frame target selection without a vehicle."""
import math
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from mdp_keran.planner_node import PlannerNode
from test_follower_handoff import Recorder


def pose(x,y,heading=0.,frame='map'):
    msg=PoseStamped();msg.header.frame_id=frame
    msg.pose.position.x=float(x);msg.pose.position.y=float(y)
    msg.pose.orientation.z=math.sin(heading/2);msg.pose.orientation.w=math.cos(heading/2)
    return msg


def map_message(blocked=False):
    msg=OccupancyGrid();msg.header.frame_id='map'
    msg.info.width=msg.info.height=80;msg.info.resolution=.1
    msg.info.origin.position.x=msg.info.origin.position.y=-4.
    msg.info.origin.orientation.w=1.
    msg.data=[-1 if blocked else 0]*6400
    return msg


@pytest.fixture
def node():
    # Preserve the native 10 cm grid: this rotated fixture must contain a goal
    # inside the fixed docking travel budget, without relaxing that budget.
    rclpy.init(args=['--ros-args','-p','goal_mode:=approach','-p','algorithm:=astar',
                    '-p','max_cells:=6400'])
    n=PlannerNode();n.path_pub=Recorder();n.selected_goal_pub=Recorder();n.candidate_status_pub=Recorder()
    try:yield n
    finally:n.destroy_node();rclpy.shutdown()


def test_selected_goal_and_path_use_target_final_yaw(node):
    node.map_cb(map_message());node.pose_cb(pose(0,0))
    node.approach_cb(pose(2,0,.7));node.tick()
    assert node.last_status=='success'
    selected=node.selected_goal_pub.messages[-1]
    final=node.path_pub.messages[-1].poses[-1]
    assert selected.header.frame_id=='map'
    assert selected.pose.position.x==final.pose.position.x
    assert final.pose.orientation.z==pytest.approx(math.sin(.7/2))
    assert node.candidate_report['frame_id']=='map'
    assert node.candidate_report['map_revision']==1


def test_unverified_world_target_is_rejected(node):
    node.map_cb(map_message());node.pose_cb(pose(0,0))
    node.approach_cb(pose(2,0,frame='world'));node.tick()
    assert 'current map frame' in node.last_status
    assert not node.selected_goal_pub.messages
    assert not node.path_pub.messages[-1].poses


def test_map_update_clears_previous_selection_when_no_route_remains(node):
    node.map_cb(map_message());node.pose_cb(pose(0,0));node.approach_cb(pose(2,0));node.tick()
    assert node.path_pub.messages[-1].poses
    node.map_cb(map_message(blocked=True));node.pose_cb(pose(0,0));node.tick()
    assert node.last_status=='no_safe_candidate'
    assert node.goal is None and node.result is None
    assert not node.path_pub.messages[-1].poses


def test_pose_expiring_during_solve_prevents_goal_and_path_publication(node,monkeypatch):
    import time
    import mdp_keran.planner_node as module
    real=module.select_approach
    def delayed(*args,**kwargs):
        result=real(*args,**kwargs)
        node.pose_received=time.monotonic()-2.
        return result
    monkeypatch.setattr(module,'select_approach',delayed)
    node.map_cb(map_message());node.pose_cb(pose(0,0));node.approach_cb(pose(2,0));node.tick()
    assert node.last_status=='stale_pose_after_planning'
    assert not node.selected_goal_pub.messages
    assert not node.path_pub.messages[-1].poses


def test_real_tf_numeric_types_can_be_serialized_in_candidate_status(node):
    import json
    from geometry_msgs.msg import TransformStamped
    transform=TransformStamped()
    transform.header.frame_id='map';transform.child_frame_id='odom'
    transform.transform.translation.x=.1;transform.transform.translation.y=.05
    transform.transform.rotation.z=math.sin(.1/2);transform.transform.rotation.w=math.cos(.1/2)
    node.buffer.set_transform_static(transform,'candidate-regression')
    node.map_cb(map_message());node.pose_cb(pose(-.1,0,frame='odom'))
    node.approach_cb(pose(2,0));node.tick()
    assert node.last_status=='success'
    report=json.loads(node.candidate_status_pub.messages[-1].data)
    assert report['selected_pose'] is not None
    assert report['candidates']
