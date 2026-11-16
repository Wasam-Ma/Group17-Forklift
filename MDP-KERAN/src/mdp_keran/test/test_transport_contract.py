"""Transport ownership, immutable configuration and per-leg completion."""
import pytest
import rclpy
from rclpy.parameter import Parameter
from std_msgs.msg import String
from std_srvs.srv import SetBool
from mdp_keran.follower_node import FollowerNode
from mdp_keran.planner_node import PlannerNode
from mdp_keran.task_bridge_node import TaskBridgeNode
from test_follower_handoff import Recorder,feed
from test_team_interfaces import goal,path
from test_approach_node import map_message


@pytest.fixture
def context():
    rclpy.init();yield;rclpy.shutdown()


def acquire(node):
    return node.set_control(SetBool.Request(data=True),SetBool.Response())


def test_unloaded_follower_cannot_enter_transport(context):
    node=FollowerNode();node.pub=Recorder()
    try:
        node.task_state_cb(String(data='TRANSPORT'))
        assert not node.owns_control and node.last_status=='loaded_profile_required'
        count=len(node.pub.messages)
        assert not acquire(node).success
        feed(node,goal=(1.,0.,0.));node.tick()
        assert len(node.pub.messages)==count
    finally:node.destroy_node()


def test_loaded_transport_requires_explicit_acquisition_and_fresh_path(context,monkeypatch):
    clock=[100.]
    monkeypatch.setattr('mdp_keran.follower_node.time.monotonic',lambda:clock[0])
    node=FollowerNode(parameter_overrides=[Parameter('footprint_profile',value='loaded'),
        Parameter('enabled',value=False),Parameter('require_task_state',value=True)])
    node.pub=Recorder()
    try:
        assert not acquire(node).success
        node.task_state_cb(String(data='TRANSPORT'))
        assert not node.owns_control
        assert not acquire(node).success
        feed(node);assert not acquire(node).success
        clock[0]+=.6;feed(node)
        assert acquire(node).success and node.path is None
        node.tick();assert node.pub.messages[-1].twist.linear.x==0.
        feed(node,goal=(1.,0.,0.));node.tick()
        assert node.pub.messages[-1].twist.linear.x>0.
        node.task_state_cb(String(data='DOCK'))
        assert not node.owns_control and not acquire(node).success
    finally:node.destroy_node()


def test_new_leg_releases_control_and_cannot_reuse_cached_path(context,monkeypatch):
    clock=[100.]
    monkeypatch.setattr('mdp_keran.follower_node.time.monotonic',lambda:clock[0])
    node=FollowerNode(parameter_overrides=[Parameter('footprint_profile',value='loaded')])
    node.pub=Recorder()
    try:
        node.task_state_cb(String(data='NAVIGATE'));feed(node,goal=(1.,0.,0.));node.tick()
        node.task_state_cb(String(data='TRANSPORT'))
        assert not node.owns_control and node.last_status=='navigation_leg_changed'
        feed(node);clock[0]+=.6;feed(node)
        assert acquire(node).success and node.path is None
        node.tick();assert node.pub.messages[-1].twist.linear.x==0.
    finally:node.destroy_node()


def test_enabled_startup_cannot_bypass_required_task_state(context):
    node=FollowerNode(parameter_overrides=[Parameter('require_task_state',value=True)])
    node.pub=Recorder()
    try:
        feed(node,goal=(1.,0.,0.));node.tick()
        assert not node.owns_control and node.last_status=='waiting_for_task_state'
        assert all(m.twist.linear.x==0. for m in node.pub.messages)
    finally:node.destroy_node()


def test_hot_profile_change_is_rejected_instead_of_leaving_cached_planner(context):
    planner=PlannerNode();follower=FollowerNode()
    try:
        cfg=planner.cfg
        response=planner.set_parameters_atomically([Parameter('robot_radius',value=1.20),
                                                   Parameter('footprint_profile',value='loaded')])
        assert not response.successful and 'relaunch' in response.reason
        assert planner.cfg is cfg and planner.p('robot_radius')==1.03
        assert not follower.set_parameters_atomically([Parameter('footprint_profile',value='loaded')]).successful
        assert follower.p('footprint_profile')=='unloaded'
    finally:planner.destroy_node();follower.destroy_node()


def test_bridge_resets_old_success_before_transport(context):
    node=TaskBridgeNode();node.done_pub=Recorder()
    try:
        node.state_cb(String(data='NAVIGATE'));node.goal_cb(goal());node.path_cb(path())
        node.follower_cb(String(data='tracking'));node.follower_cb(String(data='docking_ready'))
        assert node.complete
        node.state_cb(String(data='TRANSPORT'))
        assert not node.complete and node.goal is None and not node.done_pub.messages[-1].data
        node.follower_cb(String(data='docking_ready'));assert not node.complete
        node.goal_cb(goal(2.));node.path_cb(path(2.))
        node.follower_cb(String(data='docking_ready'));assert not node.complete
        node.follower_cb(String(data='tracking'));node.follower_cb(String(data='docking_ready'))
        assert node.complete and node.done_pub.messages[-1].data
        node.state_cb(String(data='TIMEOUT'));node.tick()
        assert not node.done_pub.messages[-1].data
    finally:node.destroy_node()


def test_transport_cannot_use_stale_or_moving_stop_evidence(context,monkeypatch):
    clock=[100.]
    monkeypatch.setattr('mdp_keran.follower_node.time.monotonic',lambda:clock[0])
    node=FollowerNode(parameter_overrides=[Parameter('footprint_profile',value='loaded'),
        Parameter('enabled',value=False)])
    node.pub=Recorder()
    try:
        node.task_state_cb(String(data='TRANSPORT'))
        feed(node);clock[0]+=.6;feed(node)
        assert node.acquisition_stationary
        clock[0]+=1.
        assert not acquire(node).success
        feed(node);assert not node.acquisition_stationary and not acquire(node).success
        clock[0]+=.6;feed(node,linear=.1)
        assert not acquire(node).success
    finally:node.destroy_node()


def test_planning_context_identifies_map_and_active_geometry(context):
    import json
    from mdp_keran.scene_goal_delivery import source_map_digest
    node=PlannerNode();node.context_pub=Recorder()
    try:
        message=map_message();node.map_cb(message);node.tick()
        first=json.loads(node.context_pub.messages[-1].data)
        assert first['source_map_sha256']==source_map_digest(node.source_grid)
        assert first['footprint_profile']=='unloaded' and first['robot_radius_m']==1.03
        assert first['planner_instance_id'] and not first['route_ready']
        message.data[0]=-1;node.map_cb(message);node.tick()
        second=json.loads(node.context_pub.messages[-1].data)
        assert second['source_map_sha256']!=first['source_map_sha256']
        assert second['map_revision']==first['map_revision']+1
    finally:node.destroy_node()
