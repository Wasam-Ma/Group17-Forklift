"""Run binding, placement geometry, conservative maps and adapter transactions."""
from copy import deepcopy
import json
import math

import pytest
import rclpy
from rclpy.parameter import Parameter
from rclpy.task import Future
from std_msgs.msg import String
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import JointState
from geometry_msgs.msg import PoseStamped

from mdp_keran.geometry import compose
from mdp_keran.core import GridMap
from mdp_keran.scene_goal_delivery import captured_grid, source_map_digest, packaged_json
from mdp_keran.transport import (make_plan, ready_request, confirmation_matches,
                                overlay_polygons, obstacle_polygons, parking_preview)
from mdp_keran.transport_node import TransportNode
from test_follower_handoff import Recorder


def inputs():
    record = dict(frame_id='map',stamp_ns=9_500_000_000,width=100,height=100,
                  resolution=.1,origin=[-5.,-5.,0.],data=[0]*10000)
    pairs = [dict(session_id='new-scene',world=p,map=p,
                  world_stamp_ns=t,map_stamp_ns=t)
             for p,t in [((-.3,0.,0.),9_000_000_000),((0.,0.,0.),9_400_000_000)]]
    registration = dict(session_id='new-scene',source_map_sha256=source_map_digest(captured_grid(record)),frame_pairs=pairs)
    return dict(map_capture=record,registration=registration,session_id='new-scene',
                run_id='pickup-17',carried_in_base=[.70,0.,0.],
                carried_pose_source='measured_current_session',scene=packaged_json('large_room_transport.json'))


def request():
    return dict(run_id='pickup-17',ready=True,state='TRANSPORT_REQUESTED',inserted=True,
                lifted=True,lift_target_m=.10,required_footprint_profile='loaded',
                destination='B',goal_pose=None,frame_id=None,pallet_retention_verified=False)


def test_placement_is_vehicle_goal_with_full_carried_rotation_not_B_or_preplacement():
    value=inputs();value['carried_in_base']=[.7,.1,.2]
    plan=make_plan(value)
    assert compose(plan['vehicle_goal_world'],value['carried_in_base'])==pytest.approx((3.,3.,0.))
    assert plan['vehicle_goal_world']!=plan['pallet_destination_world']
    assert plan['vehicle_goal_world']!=plan['preplacement_reference_world']
    assert not plan['authorizes_motion'] and not plan['parking_execution_enabled']
    assert plan['loaded_geometry']['required_robot_radius_m']>=1.16


@pytest.mark.parametrize('field,value',[('ready',False),('run_id','old'),('destination','A'),
    ('inserted',False),('lifted',False),('required_footprint_profile','unloaded'),('lift_target_m',True)])
def test_request_matches_published_schema_and_current_run(field,value):
    msg=request();assert ready_request(msg,'pickup-17')
    msg[field]=value;assert not ready_request(msg,'pickup-17')


def test_unknowns_and_low_obstacle_remain_blocked_without_mutating_map():
    value=inputs();before=deepcopy(value['map_capture'])
    grid=captured_grid(before)
    merged=overlay_polygons(grid,obstacle_polygons(value['scene'],(0.,0.,0.)))
    i,j=merged.world_to_cell(2.,1.);assert merged.rows[j][i]==100 and grid.rows[j][i]==0
    for i in range(100):value['map_capture']['data'][65*100+i]=-1
    value['registration']['source_map_sha256']=source_map_digest(captured_grid(value['map_capture']))
    plan=make_plan(value)
    assert not plan['route']['clear']
    assert all(value['map_capture']['data'][65*100+i]==-1 for i in range(100))
    assert before['data']==[0]*10000


@pytest.mark.parametrize('change',['hash','session','baseline','no_stamp','historical_load'])
def test_invalid_registration_and_historical_load_cannot_create_runtime_plan(change):
    value=inputs()
    if change=='hash':value['map_capture']['data'][0]=-1
    elif change=='session':value['session_id']='other'
    elif change=='baseline':value['registration']['frame_pairs'][0]['world']=[-.09,0.,0.]
    elif change=='no_stamp':value['registration']['frame_pairs'][0].pop('world_stamp_ns')
    elif change=='historical_load':value['carried_pose_source']='historical_reference'
    with pytest.raises((ValueError,KeyError)):make_plan(value)


def test_parking_is_only_a_preview_and_includes_the_placed_pallet():
    value=inputs();grid=captured_grid(value['map_capture'])
    report=parking_preview(grid,(0.,0.,0.),value['scene'],value['carried_in_base'])
    assert report['status']=='conditional_candidate' and report['pose_world']
    assert not report['authorizes_motion']
    assert report['requires_confirmed_placement_lowering_and_complete_withdrawal']


def test_confirmation_is_explicit_fresh_and_bound_to_run_and_plan():
    value=dict(run_id='pickup-17',plan_id='plan-2',actual_load_confirmed=True,stamp_ns=10**10)
    assert confirmation_matches(value,'pickup-17','plan-2',10**10)
    for patch in [dict(run_id='old'),dict(plan_id='old'),dict(actual_load_confirmed=False),dict(stamp_ns=True),dict(stamp_ns=1)]:
        assert not confirmation_matches(dict(value,**patch),'pickup-17','plan-2',10**10)


class Navigation:
    def __init__(self):self.calls=[];self.resolve=True;self.futures=[]
    def service_is_ready(self):return True
    def call_async(self,req):
        self.calls.append(req.data);future=Future();self.futures.append(future)
        if self.resolve:future.set_result(type('Response',(),dict(success=True,message='ok'))())
        return future


@pytest.fixture
def adapter(tmp_path,monkeypatch):
    wall=[100.];stamp=[10_000_000_000]
    monkeypatch.setattr('time.monotonic',lambda:wall[0])
    value=inputs();path=tmp_path/'plan.json';path.write_text(json.dumps(value))
    rclpy.init();node=TransportNode([Parameter('plan_file',value=str(path))])
    node.now_ns=lambda:stamp[0]
    for name in ('goal_pub','status_pub','done_pub','lease_pub','map_pub'):setattr(node,name,Recorder())
    node.nav=Navigation()
    def feed(pose=(0.,0.,0.),linear=0.):
        node.request_cb(String(data=json.dumps(request())))
        node.state_cb(String(data='TRANSPORT_REQUESTED'))
        node.docking_cb(String(data=json.dumps(dict(state='DISABLED'))))
        msg=JointState();msg.header.stamp.sec=stamp[0]//10**9;msg.header.stamp.nanosec=stamp[0]%10**9
        msg.name=['fork_lift_joint'];msg.position=[.10];node.joint_cb(msg)
        odom=Odometry();odom.header=msg.header;odom.header.frame_id='map'
        odom.pose.pose.position.x=float(pose[0]);odom.pose.pose.position.y=float(pose[1])
        odom.pose.pose.orientation.z=math.sin(pose[2]/2);odom.pose.pose.orientation.w=math.cos(pose[2]/2)
        odom.twist.twist.linear.x=linear;node.odom_cb(odom)
    capture=value['map_capture'];m=OccupancyGrid();m.header.frame_id='map'
    m.header.stamp.sec=10;m.info.width=m.info.height=100;m.info.resolution=.1
    m.info.origin.position.x=m.info.origin.position.y=-5.;m.info.origin.orientation.w=1.
    m.data=capture['data'];node.map_cb(m)
    def advance(seconds=.1,**kw):wall[0]+=seconds;stamp[0]+=round(seconds*1e9);feed(**kw)
    def confirm():
        node.confirmation_cb(String(data=json.dumps(dict(run_id='pickup-17',plan_id=node.plan['plan_id'],
            actual_load_confirmed=True,stamp_ns=stamp[0]))))
    feed()
    yield node,advance,confirm,stamp,m
    node.destroy_node();rclpy.shutdown()


def run_to_tracking(node):
    node.tick();node.tick() # release acknowledged, goal published
    assert node.state=='PLANNING' and node.goal_pub.messages
    path=Path();path.header=node.goal_pub.messages[-1].header
    path.header.stamp.sec=node.now_ns()//10**9;path.header.stamp.nanosec=node.now_ns()%10**9
    path.poses=[node.goal_pub.messages[-1]];node.path_cb(path)
    context=dict(route_ready=True,footprint_profile='loaded',goal_mode='explicit',frame_id='map',
                 source_map_sha256=node.plan['collision_map_sha256'],robot_radius_m=1.18)
    node.context_cb(String(data=json.dumps(context)))
    node.tick();node.tick()
    assert node.state=='RUNNING' and node.nav.calls==[False,True]


def test_no_motion_request_before_actual_load_confirmation(adapter):
    node,advance,confirm,stamp,m=adapter
    node.tick();assert not node.nav.calls and not node.goal_pub.messages
    assert not json.loads(node.lease_pub.messages[-1].data)['enabled']
    node.confirmation_cb(String(data=json.dumps(dict(run_id='old',plan_id=node.plan['plan_id'],actual_load_confirmed=True,stamp_ns=stamp[0]))))
    assert node.state=='WAITING_CONFIRMATION' and not node.nav.calls


def test_arrival_needs_final_heading_stationary_hold_current_tracking_and_release_ack(adapter):
    node,advance,confirm,stamp,m=adapter;confirm();run_to_tracking(node)
    node.follower_cb(String(data='docking_ready'));assert not node.ready_seen
    node.follower_cb(String(data='tracking'))
    goal=node.plan['vehicle_goal_map']
    advance(pose=(goal[0],goal[1],.5));node.follower_cb(String(data='docking_ready'));node.tick()
    assert node.state=='RUNNING' and not node.done_pub.messages[-1].data
    advance(pose=goal,linear=.1);node.tick();assert node.state=='RUNNING'
    advance(pose=goal);advance(.6,pose=goal);node.tick()
    assert node.state=='RELEASING_ARRIVAL' and not node.done_pub.messages[-1].data
    node.tick();node.tick()
    assert node.state=='ARRIVED_RELEASED' and node.done_pub.messages[-1].data
    assert node.nav.calls==[False,True,False]
    count=len(node.goal_pub.messages)
    node.request_cb(String(data=json.dumps(dict(request(),ready=False,state='FAILED'))))
    node.state_cb(String(data='FAILED'));node.tick()
    assert node.state=='ARRIVED_RELEASED' and len(node.goal_pub.messages)==count
    assert not json.loads(node.status_pub.messages[-1].data)['placement_completed']
    assert not json.loads(node.status_pub.messages[-1].data)['parking_execution_enabled']


@pytest.mark.parametrize('failure',['stale_request','map_change','lowering','task_abort','cancel_during_acquisition'])
def test_active_faults_revoke_lease_and_cannot_restart_automatically(adapter,failure):
    node,advance,confirm,stamp,m=adapter;confirm();run_to_tracking(node)
    if failure=='stale_request':advance(1.1);node.request_wall-=2.
    elif failure=='map_change':m.data[0]=-1;node.map_cb(m)
    elif failure=='lowering':node.joint_position=0.
    elif failure=='task_abort':node.state_cb(String(data='TIMEOUT'))
    elif failure=='cancel_during_acquisition':
        node.nav.resolve=False;node.go('ACQUIRING');node.call('acquire',True)
        node.fail('operator_cancelled')
        node.nav.futures[-1].set_result(type('Response',(),dict(success=True,message='late'))())
    node.tick();assert node.state=='FAILED'
    assert not json.loads(node.lease_pub.messages[-1].data)['enabled']
    advance();confirm();node.tick();assert node.state=='FAILED'
    assert not node.done_pub.messages[-1].data


def test_blocked_loaded_goal_rejects_confirmation_even_when_request_is_ready(adapter):
    node,advance,confirm,stamp,m=adapter
    rows=[list(row) for row in node.collision_grid.rows]
    for j in range(65,90):
        for i in range(65,90):rows[j][i]=100
    node.collision_grid=GridMap(rows,.1,(-5.,-5.))
    confirm()
    assert node.state=='WAITING_CONFIRMATION' and 'blocked_loaded_route' in node.reason
    assert not node.nav.calls
    node.request_cb(String(data=json.dumps(request())))
    assert 'blocked_loaded_route' in node.reason


def test_incomplete_lift_request_does_not_offer_confirmation(adapter):
    node,advance,confirm,stamp,m=adapter
    node.request_cb(String(data=json.dumps(dict(request(),ready=False,lifted=False,state='LIFTING'))))
    assert node.state=='WAITING_REQUEST'
    confirm();assert node.state=='WAITING_REQUEST' and not node.nav.calls


def test_invalid_planner_radius_never_acquires_and_plan_cannot_be_hot_swapped(adapter):
    node,advance,confirm,stamp,m=adapter
    assert not node.set_parameters_atomically([Parameter('plan_file',value='other.json')]).successful
    confirm();node.tick();node.tick()
    path=Path();path.header=node.goal_pub.messages[-1].header
    path.header.stamp.sec=node.now_ns()//10**9;path.header.stamp.nanosec=node.now_ns()%10**9
    path.poses=[node.goal_pub.messages[-1]];node.path_cb(path)
    node.context_cb(String(data=json.dumps(dict(route_ready=True,footprint_profile='loaded',
        goal_mode='explicit',frame_id='map',source_map_sha256=node.plan['collision_map_sha256'],robot_radius_m='bad'))))
    node.tick();assert node.nav.calls==[False] and node.state=='PLANNING'
