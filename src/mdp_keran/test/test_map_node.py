"""Exercise ROS map callbacks, including recovery after rejected data."""
import math
import pytest
import rclpy
from nav_msgs.msg import OccupancyGrid
from mdp_keran.planner_node import PlannerNode


@pytest.fixture
def planner():
    rclpy.init()
    node = PlannerNode()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def make_map():
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.info.width, msg.info.height = 118,109
    msg.info.resolution = .05
    msg.info.origin.position.x = -2.936
    msg.info.origin.position.y = -2.484
    msg.info.origin.orientation.w = 1.
    msg.data = [0]*(118*109)
    return msg


def test_large_map_callback(planner):
    planner.map_cb(make_map())
    assert planner.grid.width*planner.grid.height <= 2500
    assert planner.engine.config.robot_radius == pytest.approx(1.03+.15/math.sqrt(2))
    assert planner.grid.origin == (-2.936,-2.484)
    assert planner.frame == 'map'


def test_invalid_map_then_identical_valid_map_recovers(planner):
    valid = make_map()
    planner.map_cb(valid)
    bad = make_map()
    bad.data = []
    planner.map_cb(bad)
    assert planner.engine is None and planner.map_error.startswith('invalid_map:')
    planner.tick()
    assert planner.last_status.startswith('invalid_map:')
    planner.map_cb(valid)
    assert planner.engine is not None and planner.map_error is None


def test_stale_live_map_invalidates_path(planner):
    import time
    from geometry_msgs.msg import PoseStamped
    from rclpy.parameter import Parameter
    planner.set_parameters([Parameter('map_timeout', value=15.0)])
    planner.map_cb(make_map())
    planner.pose_cb(PoseStamped())
    planner.map_received = time.monotonic()-16
    planner.tick()
    assert planner.last_status == 'stale_map'
    assert planner.result is None and planner.dirty


def test_path_preserves_exact_goal_position_and_heading(planner):
    from geometry_msgs.msg import PoseStamped
    from test_follower_handoff import Recorder
    planner.path_pub=Recorder()
    planner.map_cb(make_map())
    pose=PoseStamped();pose.header.frame_id='map'
    pose.pose.position.x=.0;pose.pose.position.y=.0;pose.pose.orientation.w=1.
    planner.pose_cb(pose)
    goal=PoseStamped();goal.header.frame_id='map'
    goal.pose.position.x=.43;goal.pose.position.y=.21
    goal.pose.orientation.z=math.sin(.7/2);goal.pose.orientation.w=math.cos(.7/2)
    planner.goal_cb(goal);planner.tick()
    result=planner.path_pub.messages[-1]
    assert result.poses
    assert result.poses[-1].pose.position.x==.43
    assert result.poses[-1].pose.position.y==.21
    assert result.poses[-1].pose.orientation.z==pytest.approx(math.sin(.7/2))


def test_invalid_goal_orientation_clears_existing_route(planner):
    from geometry_msgs.msg import PoseStamped
    from test_follower_handoff import Recorder
    planner.path_pub=Recorder();planner.map_cb(make_map())
    pose=PoseStamped();pose.header.frame_id='map';pose.pose.orientation.w=1.
    planner.pose_cb(pose);planner.goal_cb(pose);planner.tick()
    assert planner.path_pub.messages[-1].poses
    invalid=PoseStamped();invalid.header.frame_id='map';invalid.pose.orientation.w=0.
    planner.goal_cb(invalid);planner.tick()
    assert not planner.path_pub.messages[-1].poses
    assert planner.last_status.startswith('input_or_tf_error:')


def test_zero_map_quaternion_is_invalid(planner):
    msg=make_map();msg.info.origin.orientation.w=0.
    planner.map_cb(msg)
    assert planner.engine is None and planner.map_error.startswith('invalid_map:')
