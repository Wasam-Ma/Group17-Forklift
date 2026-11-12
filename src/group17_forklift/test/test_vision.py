"""Offline regression tests. ROS wrappers are not exercised against a live graph."""
import ast
from concurrent.futures import Future
import importlib.util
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
    def setUp(self):self.d=Docking();self.d.start(0,(0,0,0))

    def observation(self,stamp=1):return (1.10,0.0,0.0,stamp)

    def enter_insertion(self):
        for i in range(5):self.d.step(.05*i,(0,0,0),0,self.observation(i+1),True,0)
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
        self.assertEqual(self.d.reason,'outside_docking_capture_limits')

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
        n.core=Docking();n.arming=False;n.arm_epoch=0;n.release_ready_at=None
        n.owns_control=False;n.run_id='';n.pub=Mock();n.send=Mock()
        n.pub.get_subscription_count.return_value=1
        n.get_clock=Mock(return_value=Mock(now=lambda:types.SimpleNamespace(nanoseconds=10**9)))
        n.p=lambda k:True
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


class PickupWrapperTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.module=load_with_ros_stubs('pickup_verifier.py')

    def node(self):
        n=object.__new__(self.module.PickupVerifier)
        n.state='VERIFY_PICKUP';n.baseline=((.07,(.7,0,0)),0.0)
        n.joint=.1;n.joint_time=10;n.motion=(0.0,0.0);n.motion_time=10
        n.positive_frames=0;n.last_sample=None;n.pub=Mock();n.status_pub=Mock()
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
