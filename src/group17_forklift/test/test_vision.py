"""Offline regression tests. ROS wrappers are not exercised against a live graph."""
import ast
from concurrent.futures import Future
from collections import deque
import importlib.util
import json
import math
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch

TOOLS=Path(__file__).resolve().parents[1]/'tools'
sys.path.insert(0,str(TOOLS))
from vision_core import DockConfig, Docking, pickup_evidence, quat_matrix, matrix_quat, transform_pose, entry_from_marker, rotate, wrap, quaternion_yaw


class GeometryTests(unittest.TestCase):
    def test_pi_rotation_quaternion_roundtrip(self):
        for q in [(1,0,0,0),(0,1,0,0),(0,0,1,0),(0,0,0,1),(.2,.3,.4,.5)]:
            a=quat_matrix(q);b=quat_matrix(matrix_quat(a))
            for row1,row2 in zip(a,b):
                for x,y in zip(row1,row2):self.assertAlmostEqual(x,y)

    def test_zero_quaternion_rejected(self):
        with self.assertRaises(ValueError):quat_matrix([0,0,0,0])
        with self.assertRaises(ValueError):quaternion_yaw([0,0,0,0])

    def test_real_optical_convention_and_entry_offset(self):
        # Camera optical (right,down,forward) -> base (forward,left,up).
        optical_to_base=[[0,0,1],[-1,0,0],[0,-1,0]]
        facing_marker=[[1,0,0],[0,-1,0],[0,0,-1]]
        p,r=transform_pose([.34,0,.116],matrix_quat(optical_to_base),[0,.046,.788],facing_marker)
        self.assertAlmostEqual(p[0],1.128)
        self.assertAlmostEqual(p[2],.07)
        ex,ey,yaw=entry_from_marker(p,r)
        self.assertAlmostEqual(ex,1.13);self.assertAlmostEqual(ey,0);self.assertAlmostEqual(yaw,0)

    def test_horizontal_marker_rejected(self):
        with self.assertRaises(ValueError):entry_from_marker([1,0,0],[[1,0,0],[0,1,0],[0,0,1]])


class DockingTests(unittest.TestCase):
    def setUp(self):self.d=Docking(DockConfig(handover_gap=.20));self.d.start(0,(0,0,0))

    def observation(self,stamp=1):return (1.10,0.0,0.0,stamp)

    def enter_insertion(self):
        for i in range(7):self.d.step(.05*i,(0,0,0),0,self.observation(i+1),True,0)
        self.assertEqual(self.d.state,'INSERT')

    def test_disabled_sends_no_commands(self):
        self.d.disable();self.assertIsNone(self.d.step(100,(0,0,0),100,None,False,100))

    def test_visibility_without_pose_stops(self):
        self.assertEqual(self.d.step(.1,(0,0,0),0,None,True,0),(0.0,0.0))
        self.assertFalse(self.d.aligned)

    def test_stale_true_with_old_pose_fails(self):
        self.d.step(.6,(0,0,0),0,self.observation(),True,.6)
        self.assertEqual(self.d.state,'FAILED')

    def test_marker_lost_during_alignment_stops_immediately(self):
        self.assertEqual(self.d.step(.1,(0,0,0),0,self.observation(),False,.1),(0,0))

    def test_stale_odometry_stops(self):
        self.d.step(.1,(0,0,0),.6,self.observation(),True,0)
        self.assertEqual(self.d.reason,'stale_odometry')

    def test_repeated_same_image_is_not_five_frames(self):
        for i in range(20):self.d.step(.01*i,(0,0,0),0,self.observation(),True,0)
        self.assertEqual(self.d.state,'ALIGN')

    def test_distinct_stable_frames_enable_bounded_insertion(self):
        self.enter_insertion();self.assertAlmostEqual(self.d.insert_distance,.70)
        self.assertTrue(self.d.aligned);self.assertFalse(self.d.inserted)

    def test_expected_marker_loss_during_insertion_uses_fresh_odom(self):
        self.enter_insertion();v,w=self.d.step(.4,(.1,0,0),0,None,False,10)
        self.assertGreater(v,0);self.assertEqual(self.d.state,'INSERT')

    def test_insertion_stops_at_distance_then_releases(self):
        self.enter_insertion();self.assertEqual(self.d.step(.4,(.699,0,0),0,None,False,10),(0,0))
        self.assertTrue(self.d.inserted);self.assertEqual(self.d.state,'DONE')
        self.assertIsNone(self.d.step(.5,(.699,0,0),0,None,False,10))

    def test_relative_insertion_is_invariant_to_private_odom_origin(self):
        private=Docking(DockConfig(handover_gap=.20));private.start(0,(2.0,-3.0,.4))
        for i in range(7):
            self.d.step(.05*i,(0,0,0),0,self.observation(i+1),True,0)
            private.step(.05*i,(2.0,-3.0,.4),0,self.observation(i+1),True,0)
        self.assertEqual(private.state,'INSERT')
        for distance in (.35,.699):
            original=self.d.step(.4+distance,(distance,0,0),0,None,False,10)
            transformed=private.step(.4+distance,
                (2.0+distance*math.cos(.4),-3.0+distance*math.sin(.4),.4),0,None,False,10)
            for x,y in zip(original,transformed):self.assertAlmostEqual(x,y)
        self.assertEqual(private.state,'DONE');self.assertTrue(private.inserted)

    def test_insertion_lateral_departure_fails(self):
        self.enter_insertion();self.d.step(.4,(.1,.02,0),0,None,False,10)
        self.assertEqual(self.d.reason,'insertion_alignment_error')

    def test_insertion_overshoot_fails(self):
        self.enter_insertion();self.d.step(.4,(.73,0,0),0,None,False,10)
        self.assertEqual(self.d.reason,'insertion_displacement_error')

    def test_insertion_no_progress_fails(self):
        self.enter_insertion();self.d.step(.3,(0,0,0),0,None,False,10)
        self.d.step(5.4,(0,0,0),0,None,False,10)
        self.assertEqual(self.d.reason,'no_insertion_progress')

    def test_capture_range_actually_used(self):
        self.d.step(.1,(0,0,0),0,(1.95,0,0,1),True,0)
        self.d.step(.7,(0,0,0),0,(1.95,0,0,2),True,0)
        self.assertTrue(self.d.reason.startswith('outside_docking_capture_limits'))

    def test_config_rejects_unsafe_depth_and_nonfinite(self):
        for c in [DockConfig(insertion_depth=.54),DockConfig(max_speed=float('nan')),DockConfig(stable_frames=1)]:
            with self.assertRaises(ValueError):Docking(c)

    def test_small_offset_kinematic_cases_with_range_error(self):
        for lateral in [0,.02,-.02,.04,-.04]:
            for initial_yaw in [0,.03,-.03]:
                with self.subTest(lateral=lateral,yaw=initial_yaw):
                    d=Docking();p=[.15,lateral,initial_yaw];d.start(0,p)
                    for i in range(1800):
                        now=.05*i;ex,ey=rotate(-p[2],1.25-p[0],-p[1])
                        command=d.step(now,p,0,(ex+.028,ey,wrap(-p[2]),now+.001),True,0)
                        if d.state in ('DONE','FAILED'):break
                        if command is not None:
                            v,w=command
                            self.assertLessEqual(abs(v),.03);self.assertLessEqual(abs(w),.15)
                            p[0]+=v*math.cos(p[2])*.05;p[1]+=v*math.sin(p[2])*.05;p[2]=wrap(p[2]+w*.05)
                    self.assertEqual(d.state,'DONE',d.reason)
                    self.assertLess(abs(p[1]),.015)
                    self.assertLessEqual(p[0]+.9-1.25,.54)


class PickupTests(unittest.TestCase):
    def test_visibility_without_lift_is_not_pickup(self):
        self.assertFalse(pickup_evidence((.07,(.7,0,0)),(.07,(.7,0,0)),0,True))

    def test_empty_fork_lifts_but_pallet_stays_on_ground(self):
        self.assertFalse(pickup_evidence((.07,(.7,0,0)),(.07,(.7,0,-.1)),.1,True))

    def test_rise_and_relative_fork_stability_required(self):
        self.assertTrue(pickup_evidence((.07,(.7,0,0)),(.17,(.7,0,.001)),.1,True))
        # The measured pallet rises about 81 mm for 100 mm fork travel because
        # the fork first takes up the clearance beneath the pallet deck.
        self.assertTrue(pickup_evidence((.07,(.7,0,0)),(.151,(.7,0,-.019)),.1,True))
        self.assertFalse(pickup_evidence((.07,(.7,0,0)),(.17,(.8,0,0)),.1,True))

    def test_moving_vehicle_or_nonfinite_evidence_rejected(self):
        self.assertFalse(pickup_evidence((.07,(.7,0,0)),(.17,(.7,0,0)),.1,False))
        self.assertFalse(pickup_evidence((.07,(.7,0,0)),(float('nan'),(.7,0,0)),.1,True))


def load_with_ros_stubs(filename):
    """Load wrapper methods without claiming any ROS/DDS runtime coverage."""
    modules={}
    def module(name):
        if name not in modules:modules[name]=types.ModuleType(name)
        return modules[name]
    class Message:
        def __init__(self,**kw):self.__dict__.update(kw)
    for name in ['rclpy','rclpy.node','rclpy.clock','rclpy.time','rclpy.qos',
                 'geometry_msgs','geometry_msgs.msg','nav_msgs','nav_msgs.msg',
                 'sensor_msgs','sensor_msgs.msg','std_msgs','std_msgs.msg','std_srvs','std_srvs.srv','tf2_ros']:
        module(name)
    module('rclpy.node').Node=type('Node',(),{})
    module('rclpy.clock').Clock=object;module('rclpy.clock').ClockType=types.SimpleNamespace(STEADY_TIME=1)
    module('rclpy.time').Time=object;module('rclpy.qos').qos_profile_sensor_data=object()
    module('std_srvs.srv').SetBool=types.SimpleNamespace(Request=Message)
    for name,types_ in [('geometry_msgs.msg',['PoseStamped','TwistStamped']),('nav_msgs.msg',['Odometry']),
                        ('sensor_msgs.msg',['JointState']),('std_msgs.msg',['Bool','String']),
                        ('tf2_ros',['Buffer','TransformListener'])]:
        for t in types_:setattr(module(name),t,Message)
    spec=importlib.util.spec_from_file_location('pickup_wrapper_test',TOOLS/filename)
    result=importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules,modules):spec.loader.exec_module(result)
    return result


class AlignmentWrapperTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.module=load_with_ros_stubs('alignment_test.py')

    def node(self):
        n=object.__new__(self.module.Alignment)
        n.odom_history=deque(maxlen=500);n.pending_poses=deque(maxlen=8)
        from vision_core import DockObservationFilter
        n.observation_filter=DockObservationFilter();n.raw_observation=None
        n.last_pose_stamp=-math.inf;n.yaw_rate=0.;n.last_command=(0.,0.)
        n.core=Docking();n.arming=False;n.arm_epoch=0;n.release_ready_at=None
        n.owns_control=False;n.run_id='';n.pub=Mock();n.send=Mock()
        n.odom=None;n.odom_time=-math.inf;n.odom_stamp=0.0;n.odom_stamp_ns=0;n.odom_fault='waiting'
        n.fusion_ready=True;n.fusion_time=self.module.time.monotonic();n.fusion_stamp_ns=10**9;n.fusion_reason=''
        n.pub.get_subscription_count.return_value=1
        n.get_clock=Mock(return_value=Mock(now=lambda:types.SimpleNamespace(nanoseconds=10**9)))
        n.parameters={'require_navigation_release':True,'require_fusion_health':True,
                      'odom_topic':'/localisation/odometry/filtered','odom_frame':'docking_odom','input_timeout':0.5,'fusion_wall_timeout':0.35}
        n.p=lambda k:n.parameters[k]
        n.client=Mock();n.client.service_is_ready.return_value=True
        n.future=Future();n.client.call_async.return_value=n.future
        return n

    def request(self,enabled):return types.SimpleNamespace(data=enabled)

    def test_no_commands_or_ownership_before_navigation_acknowledgement(self):
        n=self.node();response=n.enable(self.request(True),types.SimpleNamespace())
        self.assertTrue(response.success);self.assertTrue(n.arming)
        self.assertFalse(n.owns_control);n.send.assert_not_called()
        n.future.set_result(types.SimpleNamespace(success=True))
        self.assertIsNotNone(n.release_ready_at)
        self.assertEqual(n.core.state,'DISABLED');n.send.assert_not_called()

    def test_cancellation_ignores_late_navigation_acknowledgement(self):
        n=self.node();n.enable(self.request(True),types.SimpleNamespace())
        n.enable(self.request(False),types.SimpleNamespace())
        n.future.set_result(types.SimpleNamespace(success=True))
        self.assertFalse(n.arming);self.assertIsNone(n.release_ready_at)
        self.assertFalse(n.owns_control);n.send.assert_not_called()

    def test_completed_run_requires_explicit_reset_before_restart(self):
        n=self.node();n.core.state='DONE';n.core.aligned=True;n.core.inserted=True
        response=n.enable(self.request(True),types.SimpleNamespace())
        self.assertFalse(response.success);n.client.call_async.assert_not_called()
        n.enable(self.request(False),types.SimpleNamespace())
        self.assertFalse(n.core.aligned);self.assertFalse(n.core.inserted)


def odometry_message(stamp_ns=10**9, frame='docking_odom', child='base_footprint'):
    """Message-shaped fixture only; not an actual generated ROS message."""
    vector=lambda **kw:types.SimpleNamespace(**kw)
    covariance=[0.0]*36
    for i in (0,7,35):covariance[i]=0.001
    return vector(
        header=vector(frame_id=frame,stamp=vector(sec=stamp_ns//10**9,nanosec=stamp_ns%10**9)),
        child_frame_id=child,
        pose=vector(covariance=covariance.copy(),pose=vector(
            position=vector(x=0.1,y=0.0,z=0.0),orientation=vector(x=0.0,y=0.0,z=0.0,w=1.0))),
        twist=vector(covariance=covariance.copy(),twist=vector(
            linear=vector(x=0.0,y=0.0,z=0.0),angular=vector(x=0.0,y=0.0,z=0.0))))


class FusedOdometryInputTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.alignment=load_with_ros_stubs('alignment_test.py')
        cls.pickup=load_with_ros_stubs('pickup_verifier.py')

    def alignment_node(self):
        n=object.__new__(self.alignment.Alignment)
        n.odom_history=deque(maxlen=500);n.pending_poses=deque(maxlen=8)
        from vision_core import DockObservationFilter
        n.observation_filter=DockObservationFilter();n.raw_observation=None
        n.last_pose_stamp=-math.inf;n.yaw_rate=0.;n.last_command=(0.,0.)
        n.odom=None;n.odom_time=-math.inf;n.odom_stamp=0.0;n.odom_stamp_ns=0;n.odom_fault='waiting'
        n.get_clock=lambda:types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=10**9))
        n.p=lambda k:{'input_timeout':0.5,'odom_frame':'docking_odom'}[k]
        return n

    def pickup_node(self):
        n=object.__new__(self.pickup.PickupVerifier)
        n.motion=None;n.motion_time=-math.inf;n.motion_stamp_ns=0
        n.get_clock=lambda:types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=10**9))
        n.get_parameter=lambda k:types.SimpleNamespace(value='docking_odom')
        return n

    def test_accepts_fresh_finite_fused_pose_and_stationary_twist(self):
        a,p=self.alignment_node(),self.pickup_node();msg=odometry_message()
        with patch('time.monotonic',return_value=10):
            a.on_odom(msg);p.on_motion(msg)
        self.assertEqual(a.odom,(.1,0.0,0.0));self.assertEqual(p.motion,(0.0,0.0))
        self.assertEqual(a.odom_time,10);self.assertEqual(p.motion_time,10)

    def test_duplicate_or_reordered_packets_do_not_refresh_watchdogs(self):
        a,p=self.alignment_node(),self.pickup_node()
        with patch('time.monotonic',return_value=10):
            a.on_odom(odometry_message());p.on_motion(odometry_message())
        with patch('time.monotonic',return_value=20):
            for stamp in (10**9,10**9-1):
                a.on_odom(odometry_message(stamp));p.on_motion(odometry_message(stamp))
        self.assertEqual(a.odom_time,10);self.assertEqual(p.motion_time,10)

    def test_wrong_frames_clear_previous_usable_samples(self):
        for field in ('frame','child'):
            a,p=self.alignment_node(),self.pickup_node();valid=odometry_message()
            with patch('time.monotonic',return_value=10):a.on_odom(valid);p.on_motion(valid)
            bad=odometry_message(**{field:'wrong'})
            a.on_odom(bad);p.on_motion(bad)
            self.assertIsNone(a.odom);self.assertIsNone(p.motion)

    def test_raw_odometry_requires_explicit_frame_selection(self):
        a,p=self.alignment_node(),self.pickup_node();raw=odometry_message(frame='odom')
        a.on_odom(raw);p.on_motion(raw)
        self.assertIsNone(a.odom);self.assertIsNone(p.motion)
        a.p=lambda k:{'input_timeout':0.5,'odom_frame':'odom'}[k]
        p.get_parameter=lambda k:types.SimpleNamespace(value='odom')
        with patch('time.monotonic',return_value=10):a.on_odom(raw);p.on_motion(raw)
        self.assertEqual(a.odom,(.1,0.0,0.0));self.assertEqual(p.motion,(0.0,0.0))

    def test_stale_and_future_packets_rejected(self):
        for stamp in (0,400000000,1100000000):
            a,p=self.alignment_node(),self.pickup_node();msg=odometry_message(stamp)
            a.on_odom(msg);p.on_motion(msg)
            self.assertIsNone(a.odom);self.assertIsNone(p.motion)

    def test_invalid_or_missing_covariance_rejected(self):
        for covariance in ([],[0.0]*36,[float('nan')]*36,[-1.0]*36):
            for field in ('pose','twist'):
                a,p=self.alignment_node(),self.pickup_node();msg=odometry_message()
                getattr(msg,field).covariance=covariance
                a.on_odom(msg);p.on_motion(msg)
                self.assertIsNone(a.odom);self.assertIsNone(p.motion)

    def test_nonfinite_pose_or_zero_quaternion_rejected_by_motion_control(self):
        for invalid in ('position','orientation'):
            a=self.alignment_node();msg=odometry_message()
            if invalid=='position':msg.pose.pose.position.x=float('nan')
            else:msg.pose.pose.orientation.w=0.0
            a.on_odom(msg)
            self.assertIsNone(a.odom)

    def test_nonfinite_twist_cannot_drive_or_prove_stationary_pickup(self):
        for vector in ('linear','angular'):
            for axis in ('x','y','z'):
                a=self.alignment_node();msg=odometry_message()
                setattr(getattr(msg.twist.twist,vector),axis,float('nan'))
                a.on_odom(msg);self.assertIsNone(a.odom)
        p=self.pickup_node();msg=odometry_message();msg.twist.twist.angular.z=float('nan')
        p.on_motion(msg);self.assertIsNone(p.motion)


class PickupWrapperTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.module=load_with_ros_stubs('pickup_verifier.py')

    def node(self):
        n=object.__new__(self.module.PickupVerifier)
        n.state='VERIFY_PICKUP';n.baseline=((.07,(.7,0,0)),0.0)
        n.joint=.1;n.joint_time=10;n.motion=(0.0,0.0);n.motion_time=10
        n.positive_frames=0;n.last_sample=None;n.pub=Mock();n.status_pub=Mock()
        n.fusion_ready=True;n.fusion_time=10;n.fusion_stamp_ns=10**9;n.fusion_reason=''
        n.get_clock=lambda:types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=10**9))
        n.get_parameter=lambda k:types.SimpleNamespace(value={'require_fusion_health':True,'odom_frame':'docking_odom','fusion_wall_timeout':0.35}[k])
        return n

    def test_needs_three_distinct_postlift_frames(self):
        n=self.node()
        with patch.object(self.module.time,'monotonic',return_value=10):
            for stamp in [(1,1),(1,1),(1,2)]:
                n.sample=lambda:((.17,(.7,0,0)),stamp);n.tick()
                self.assertFalse(n.pub.publish.call_args.args[0].data)
            n.sample=lambda:((.17,(.7,0,0)),(1,3));n.tick()
            self.assertTrue(n.pub.publish.call_args.args[0].data)

    def test_lift_stage_never_publishes_pickup_success(self):
        n=self.node();n.state='LIFT';n.positive_frames=10
        n.sample=lambda:((.17,(.7,0,0)),(1,1))
        with patch.object(self.module.time,'monotonic',return_value=10):n.tick()
        self.assertFalse(n.pub.publish.call_args.args[0].data)

    def test_missing_marker_fails_closed_after_prior_success(self):
        n=self.node();n.positive_frames=10;n.sample=Mock(side_effect=ValueError('stale'))
        with patch.object(self.module.time,'monotonic',return_value=10):n.tick()
        self.assertFalse(n.pub.publish.call_args.args[0].data);self.assertEqual(n.positive_frames,0)


def fusion_message(ready=True,stamp_ns=10**9,frame='docking_odom'):
    return types.SimpleNamespace(data=json.dumps({
        'state':'READY' if ready else 'FAULT','ready':ready,'reason':'' if ready else 'imu_lost',
        'frame_id':frame,'stamp_ns':stamp_ns}))


class FusionHealthTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        AlignmentWrapperTests.setUpClass();PickupWrapperTests.setUpClass()
        cls.alignment_module=AlignmentWrapperTests.module
        cls.pickup_module=PickupWrapperTests.module

    def alignment_node(self,active=True):
        factory=AlignmentWrapperTests()
        n=factory.node();n.fusion_time=10
        n.last_clock=10**9;n.clock_seen=10;n.stop_sent=False
        n.odom=(.1,0.0,0.0);n.odom_time=10;n.odom_stamp=1.0
        n.lift=0.0;n.lift_time=10
        n.observation=(1.1,0.0,0.0,1);n.vision_time=10;n.visible=True
        n.done_pub=Mock();n.insert_pub=Mock();n.status_pub=Mock()
        if active:n.core.start(10,n.odom);n.owns_control=True
        return n

    def pickup_node(self):return PickupWrapperTests().node()

    def test_explicit_vm_heartbeat_budget_keeps_ros_stamp_limit(self):
        n=self.alignment_node()
        n.parameters['fusion_wall_timeout']=0.75
        self.assertIsNone(n.fusion_problem(10.36))
        self.assertIn('heartbeat_stale',n.fusion_problem(10.76))
        n.get_clock=lambda:types.SimpleNamespace(now=lambda:types.SimpleNamespace(nanoseconds=1600000000))
        self.assertIn('stamp_stale',n.fusion_problem(10.2))

    def test_activation_without_fusion_health_is_rejected_before_navigation_release(self):
        n=self.alignment_node(active=False);n.fusion_ready=False
        with patch('time.monotonic',return_value=10):
            response=n.enable(types.SimpleNamespace(data=True),types.SimpleNamespace())
        self.assertFalse(response.success);self.assertEqual(n.core.state,'DISABLED')
        n.client.call_async.assert_not_called();n.send.assert_not_called()

    def test_waiting_status_keeps_upstream_diagnostic_without_claiming_ready(self):
        message=types.SimpleNamespace(data='{"state":"WAITING","ready":false,"reason":"waiting_for_imu","frame_id":"docking_odom","stamp_ns":1000000001}')
        for n in (self.alignment_node(active=False),self.pickup_node()):
            with patch('time.monotonic',return_value=10):n.on_fusion(message)
            self.assertFalse(n.fusion_ready)
            self.assertEqual(n.fusion_reason,'waiting_for_imu')

    def test_fusion_fault_stops_even_with_fresh_odometry(self):
        n=self.alignment_node()
        with patch('time.monotonic',return_value=10):
            n.on_fusion(fusion_message(False,10**9+1));n.tick()
        self.assertEqual(n.core.state,'FAILED');self.assertIsNotNone(n.odom)
        n.send.assert_called_once_with(0.0,0.0)

    def test_missing_health_heartbeat_stops_even_with_fresh_odometry(self):
        n=self.alignment_node();n.fusion_time=9.64
        with patch('time.monotonic',return_value=10):n.tick()
        self.assertEqual(n.core.state,'FAILED')
        self.assertIn('heartbeat_stale',n.core.reason);n.send.assert_called_once_with(0.0,0.0)

    def test_replayed_ready_does_not_refresh_either_health_watchdog(self):
        for n in (self.alignment_node(active=False),self.pickup_node()):
            n.fusion_stamp_ns=0;n.fusion_ready=False
            with patch('time.monotonic',return_value=10):n.on_fusion(fusion_message())
            self.assertTrue(n.fusion_ready)
            with patch('time.monotonic',return_value=10.2):n.on_fusion(fusion_message())
            self.assertEqual(n.fusion_time,10)
            self.assertIn('heartbeat_stale',n.fusion_problem(10.36))

    def test_disabled_node_does_not_take_control_or_publish_zero_on_health_fault(self):
        n=self.alignment_node(active=False)
        with patch('time.monotonic',return_value=10):
            n.on_fusion(fusion_message(False,10**9+1));n.tick()
        self.assertEqual(n.core.state,'DISABLED');self.assertFalse(n.owns_control)
        n.send.assert_not_called()

    def test_pickup_cannot_succeed_or_keep_baseline_after_health_fault(self):
        n=self.pickup_node();n.positive_frames=3;n.sample=lambda:((.17,(.7,0,0)),(1,5))
        with patch('time.monotonic',return_value=10):
            n.on_fusion(fusion_message(False,10**9+1));n.tick()
        self.assertFalse(n.pub.publish.call_args.args[0].data)
        self.assertIsNone(n.baseline);self.assertEqual(n.positive_frames,0)

    def test_raw_test_requires_explicit_health_opt_out(self):
        n=self.alignment_node(active=False);n.fusion_ready=False
        n.parameters.update(require_fusion_health=False,require_navigation_release=False,
                            odom_topic='/drive_controller/odom',odom_frame='odom')
        with patch('time.monotonic',return_value=10):
            n.on_odom(odometry_message(frame='odom'))
            response=n.enable(types.SimpleNamespace(data=True),types.SimpleNamespace())
        self.assertTrue(response.success);self.assertEqual(n.core.state,'ALIGN')
        n.send.assert_not_called()

    def test_stale_wrong_frame_or_invalid_health_status_cannot_arm(self):
        messages=[fusion_message(stamp_ns=400000000),fusion_message(frame='odom'),
                  types.SimpleNamespace(data='{"ready": "true"}')]
        for message in messages:
            n=self.alignment_node(active=False);n.fusion_ready=False;n.fusion_stamp_ns=0
            with patch('time.monotonic',return_value=10):n.on_fusion(message)
            self.assertIsNotNone(n.fusion_problem(10));self.assertFalse(n.fusion_ready)


class PackagingTests(unittest.TestCase):
    def test_python_syntax_and_linux_entry_points(self):
        for name in ['aruco_node.py','alignment_test.py','pickup_verifier.py','vision_core.py']:
            data=(TOOLS/name).read_bytes();ast.parse(data.decode())
            self.assertNotIn(b'\r',data)
            if name!='vision_core.py':self.assertEqual(data.splitlines()[0],b'#!/usr/bin/env python3')

    def test_detector_cannot_publish_pickup_ok(self):
        self.assertNotIn('/task/pickup_ok',(TOOLS/'aruco_node.py').read_text())

    def test_executables_and_dependencies_declared(self):
        cmake=(TOOLS.parent/'CMakeLists.txt').read_text()
        for name in ['aruco_node.py','alignment_test.py','pickup_verifier.py','vision_core.py']:self.assertIn(name,cmake)
        package=(TOOLS.parent/'package.xml').read_text()
        for dep in ['cv_bridge','tf2_ros','std_srvs','std_msgs','python3-opencv','python3-numpy']:self.assertIn('<exec_depend>'+dep+'</exec_depend>',package)


if __name__=='__main__':unittest.main()
