"""Recorded proposal publishers; no vehicle, executor, or motion commands."""
import json
import math
import time
import pytest
import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from std_msgs.msg import String
from std_srvs.srv import Trigger
from mdp_keran.exploration_node import ExplorationNode
from test_follower_handoff import Recorder


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '-p', 'pose_source:=pose', '-p', 'pose_timeout:=10.0', '-p', 'map_timeout:=30.0'])
    n = ExplorationNode()
    n.proposal_pub, n.goal_pub, n.path_pub = Recorder(), Recorder(), Recorder()
    try:
        yield n
    finally:
        n.destroy_node()
        rclpy.shutdown()


def feed_map(node, previous=None):
    msg = OccupancyGrid()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.info.width = msg.info.height = 80
    msg.info.resolution = .1
    msg.info.origin.orientation.w = 1.
    msg.data = [0 if x < 65 else -1 for y in range(80) for x in range(80)] if previous is None else list(previous.data)
    node.map_cb(msg)
    return msg


def feed_pose(node, point=(2., 4., 0.)):
    msg = PoseStamped()
    msg.header.frame_id = 'map'
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.position.x, msg.pose.position.y = float(point[0]), float(point[1])
    msg.pose.orientation.z, msg.pose.orientation.w = math.sin(point[2]/2), math.cos(point[2]/2)
    node.pose_cb(msg)
    return msg


def offer(node):
    grid = feed_map(node)
    feed_pose(node)
    node.tick()
    node.pending_selection[0].result(timeout=10)
    node.tick()
    assert node.last_payload['valid'], node.last_payload
    return grid, node.session.proposal_id


def event(node, proposal_id, kind, released=False):
    node.event_cb(String(data=json.dumps(dict(proposal_id=proposal_id, event=kind, stopped_and_released=released))))


def test_proposal_has_identity_map_and_safe_final_pose(node):
    grid, proposal_id = offer(node)
    assert proposal_id.startswith(node.boot_id)
    assert node.last_payload['map_key'] and node.last_payload['frame_id'] == 'map'
    assert node.path_pub.messages[-1].poses
    assert not node.last_payload['provider_controls_motion']
    assert node.count_publishers('/drive_controller/cmd_vel') == 0
    assert node.count_publishers('/goal_pose') == 0
    assert node.count_publishers('/mdp/path') == 0


def test_stale_event_is_rejected_without_destroying_current_proposal(node):
    grid, proposal_id = offer(node)
    event(node, 'previous:1', 'started')
    assert node.session.proposal_id == proposal_id and node.session.phase == 'proposed'
    assert node.last_payload['event_error'] and node.last_payload['valid']


def test_map_change_withdraws_old_offer_and_old_start_is_rejected(node):
    grid, proposal_id = offer(node)
    grid.data[0] = 100
    feed_map(node, grid)
    event(node, proposal_id, 'started')
    assert node.session.phase == 'ready' and not node.last_payload['valid']
    assert not node.path_pub.messages[-1].poses


def test_started_step_withdraws_preview_and_far_arrival_is_rejected(node):
    grid, proposal_id = offer(node)
    event(node, proposal_id, 'started')
    assert node.session.phase == 'navigating' and not node.last_payload['valid']
    assert not node.path_pub.messages[-1].poses
    event(node, proposal_id, 'arrived', True)
    assert node.session.phase == 'navigating' and node.last_payload['event_error']


def test_confirmed_arrival_waits_for_new_map_before_next_proposal(node):
    grid, proposal_id = offer(node)
    goal = node.session.proposal['selected_pose']
    cells = node.session.proposal['visible_unknown_cells']
    event(node, proposal_id, 'started')
    feed_pose(node, goal)
    event(node, proposal_id, 'arrived', True)
    assert node.session.phase == 'observing'
    node.tick()
    assert node.session.phase == 'observing'
    for x, y in cells[:3]: grid.data[y*80+x] = 0
    feed_map(node, grid)
    node.tick()
    assert node.session.resolved_cells >= 1 and node.session.proposal_id != proposal_id


def test_delayed_map_captured_before_arrival_cannot_count_as_post_arrival_observation(node):
    grid, proposal_id = offer(node)
    goal = node.session.proposal['selected_pose']
    cells = node.session.proposal['visible_unknown_cells']
    event(node, proposal_id, 'started')
    feed_pose(node, goal)
    grid.header.stamp = node.get_clock().now().to_msg()
    for x, y in cells[:3]: grid.data[y*80+x] = 0
    event(node, proposal_id, 'arrived', True)
    node.map_cb(grid)
    node.tick()
    assert node.session.phase == 'observing' and node.session.resolved_cells == 0
    feed_map(node, grid)
    node.tick()
    assert node.session.resolved_cells >= 1


def test_replayed_pose_cannot_keep_preview_valid(node):
    grid, proposal_id = offer(node)
    old, received = node.pose, node.pose_time
    node.pose_cb(old)
    node.tick()
    assert node.last_payload['valid'] and node.pose is old and node.pose_time == received
    node.pose_time -= node.p('pose_timeout') + .01
    node.pose_cb(old)
    node.tick()
    assert not node.last_payload['valid'] and not node.path_pub.messages[-1].poses


def test_expired_offer_cannot_be_started(node):
    grid, proposal_id = offer(node)
    node.offered_at = time.monotonic()-6
    event(node, proposal_id, 'started')
    assert node.session.phase == 'proposed' and node.last_payload['event_error']
    assert not node.last_payload['valid']


def test_geometry_change_during_step_requests_stop_and_blocks_reset(node):
    grid, proposal_id = offer(node)
    event(node, proposal_id, 'started')
    grid.info.origin.position.x = .01
    feed_map(node, grid)
    # feed_map creates its own metadata; submit the shifted geometry explicitly.
    grid.header.stamp = node.get_clock().now().to_msg()
    node.map_cb(grid)
    node.tick()
    assert node.last_payload['requires_consumer_stop']
    response = node.reset_cb(Trigger.Request(), Trigger.Response())
    assert not response.success
    event(node, proposal_id, 'failed', True)
    assert not node.session.execution_open and node.session.phase == 'paused_map_geometry_changed'
    assert node.reset_cb(Trigger.Request(), Trigger.Response()).success


def test_stale_localization_during_active_step_requests_consumer_stop(node):
    grid, proposal_id = offer(node)
    event(node, proposal_id, 'started')
    node.pose_time = time.monotonic()-11
    node.tick()
    assert node.last_payload['requires_consumer_stop']
    assert node.session.phase == 'paused_stale_input'


def test_docking_task_state_invalidates_exploration_without_claiming_control(node):
    grid, proposal_id = offer(node)
    event(node, proposal_id, 'started')
    node.task_cb(String(data='DOCK'))
    assert node.session.phase == 'paused_task_state'
    assert node.last_payload['requires_consumer_stop'] and not node.last_payload['valid']
    assert not node.path_pub.messages[-1].poses


def test_unchanged_failed_search_is_cached_until_inputs_change(node, monkeypatch):
    import mdp_keran.exploration_node as module
    calls = []
    def no_goal(*args, **kwargs):
        calls.append(True)
        return dict(status='no_informative_reachable_goal')
    monkeypatch.setattr(module, 'select_exploration_goal', no_goal)
    feed_map(node)
    feed_pose(node)
    node.tick()
    node.pending_selection[0].result(timeout=10)
    node.tick()
    node.tick()
    assert len(calls) == 1 and not node.last_payload['valid']


def test_selection_requires_fresh_pose_when_worker_finishes(node):
    feed_map(node)
    feed_pose(node)
    node.tick()
    node.pending_selection[0].result(timeout=10)
    node.pose_time -= 11
    node.tick()
    assert node.last_payload['reason'] == 'stale_pose'
    assert not node.goal_pub.messages and not node.last_payload['valid']

    feed_pose(node)
    node.tick()
    assert node.last_payload['valid']


def test_selection_discards_route_when_map_changes(node):
    grid = feed_map(node)
    feed_pose(node)
    node.tick()
    node.pending_selection[0].result(timeout=10)
    grid.data[0] = 100
    feed_map(node, grid)
    node.tick()
    assert node.last_payload['reason'] == 'inputs_changed_during_selection'
    assert not node.goal_pub.messages
