#!/usr/bin/env python3
"""Exercise the pinned real docking wrapper over DDS with synthetic sensor data.

No Gazebo, real EKF, pallet contact, pickup or mission acceptance is claimed.
"""
import importlib.util
import json
from pathlib import Path
import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path as NavPath
from sensor_msgs.msg import JointState
from std_msgs.msg import String, Bool
from std_srvs.srv import SetBool
from mdp_keran.follower_node import FollowerNode
from mdp_keran.docking_abort_node import DockingAbortNode
from validate_docking_handoff import CommandRecorder

ROOT = Path(__file__).resolve().parents[1]
TOOLS = ROOT/'references/upstream-20261113/feature/Imi-Detection/src/group17_forklift/tools'
sys.path.insert(0, str(TOOLS))


class Inputs(Node):
    def __init__(self):
        super().__init__('docking_interface_fixture')
        durable=QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub=self.create_publisher(NavPath, '/mdp/path', durable)
        self.odom_pub=self.create_publisher(Odometry, '/drive_controller/odom', 10)
        self.fused_pub=self.create_publisher(Odometry, '/localisation/odometry/filtered', 10)
        self.health_pub=self.create_publisher(String, '/localisation/fusion_status', 10)
        self.joint_pub=self.create_publisher(JointState, '/joint_states', 10)
        self.entry_pub=self.create_publisher(PoseStamped, '/aruco/entry_pose', 10)
        self.visible_pub=self.create_publisher(Bool, '/aruco/visible', 10)
        self.task_pub=self.create_publisher(String, '/task/state', 10)
        self.create_subscription(TwistStamped, '/drive_controller/cmd_vel', lambda msg:None, 10)
        self.enable=self.create_client(SetBool, '/docking/set_enabled')
        self.acquire=self.create_client(SetBool, '/mdp/follower/set_control')
        self.fault=False
        self.create_timer(.05, self.tick)

    def tick(self):
        stamp=self.get_clock().now().to_msg()
        odom=Odometry();odom.header.frame_id='map';odom.header.stamp=stamp
        odom.child_frame_id='base_footprint';odom.pose.pose.orientation.w=1.
        self.odom_pub.publish(odom)
        odom.header.frame_id='docking_odom'
        for i in (0, 7, 35):
            odom.pose.covariance[i]=.001;odom.twist.covariance[i]=.001
        self.fused_pub.publish(odom)
        self.health_pub.publish(String(data=json.dumps(dict(state='FAULT' if self.fault else 'READY',
            ready=not self.fault, reason='synthetic_imu_loss' if self.fault else '',
            frame_id='docking_odom', stamp_ns=stamp.sec*10**9+stamp.nanosec))))
        joints=JointState();joints.header.stamp=stamp;joints.name=['fork_lift_joint'];joints.position=[0.]
        self.joint_pub.publish(joints)
        entry=PoseStamped();entry.header.frame_id='base_footprint';entry.header.stamp=stamp
        entry.pose.position.x=1.25;entry.pose.orientation.w=1.
        self.entry_pub.publish(entry);self.visible_pub.publish(Bool(data=True))
        path=NavPath();path.header.frame_id='map';path.header.stamp=stamp
        point=PoseStamped();point.pose.position.x=2.;point.pose.orientation.w=1.
        path.poses=[point];self.path_pub.publish(path)


def main():
    spec=importlib.util.spec_from_file_location('pinned_alignment', TOOLS/'alignment_test.py')
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    rclpy.init();follower=FollowerNode();docking=module.Alignment();inputs=Inputs();abort=DockingAbortNode()
    follower.pub=CommandRecorder(follower.pub);docking.pub=CommandRecorder(docking.pub)
    # Preserve publisher introspection used by the upstream activation gate.
    docking.pub.get_subscription_count=docking.pub.publisher.get_subscription_count
    executor=SingleThreadedExecutor()
    for node in (follower, docking, inputs, abort):executor.add_node(node)
    def wait(predicate, seconds=5.):
        end=time.monotonic()+seconds
        while time.monotonic()<end:
            executor.spin_once(timeout_sec=.02)
            if predicate():return True
        return False
    def call(client, value):
        assert wait(client.service_is_ready)
        future=client.call_async(SetBool.Request(data=value))
        assert wait(future.done)
        return future.result()
    try:
        assert wait(lambda:follower.last_status=='tracking' and docking.fusion_ready)
        assert not docking.pub.records
        response=call(inputs.enable, True)
        assert response.success, response.message
        assert wait(lambda:not follower.owns_control and docking.core.state=='ALIGN')
        assert follower.pub.records[-1][1:]==(0., 0.)
        count=len(follower.pub.records)
        assert wait(lambda:any(v != 0 or w != 0 for _, v, w in docking.pub.records))
        wait(lambda:False, .5)
        assert len(follower.pub.records)==count, 'Follower published during real docking control'
        inputs.fault=True
        assert wait(lambda:docking.core.state=='FAILED' and docking.pub.records[-1][1:]==(0., 0.))
        assert docking.pub.records[-1][1:]==(0., 0.)
        assert len(follower.pub.records)==count
        assert not call(inputs.enable, True).success
        assert call(inputs.enable, False).success and not docking.owns_control
        inputs.fault=False
        assert wait(lambda:docking.fusion_ready)
        assert call(inputs.enable, True).success
        assert wait(lambda:docking.core.state=='ALIGN')
        abort_begin=time.monotonic()
        inputs.task_pub.publish(String(data='TIMEOUT'))
        assert wait(lambda:docking.core.state=='DISABLED' and abort.last_status=='docking_stop_acknowledged')
        abort_latency=time.monotonic()-abort_begin
        assert len(follower.pub.records)==count
        assert docking.pub.records[-1][1:]==(0., 0.)
        dock_count=len(docking.pub.records)
        inputs.task_pub.publish(String(data='NAVIGATE'))
        assert wait(lambda:follower.task_state=='NAVIGATE')
        assert call(inputs.acquire, True).success
        assert wait(lambda:follower.last_status=='tracking')
        wait(lambda:False, .3)
        assert len(docking.pub.records)==dock_count, 'Disabled docking published during next navigation leg'
        result=dict(passed=True, date='2026-11-13', synthetic_sensors=True,
            real_docking_wrapper=True, real_dds_service_handshake=True,
            source_commit='3c510baaacbe106144855f1a41c8fac15f15aff7',
            follower_publications_during_docking=0, final_follower_stop_before_release=True,
            fusion_fault_stops_docking=True, failed_run_requires_disable=True,
            task_timeout_disables_real_docking=True, synthetic_timeout_disable_latency_s=abort_latency,
            next_leg_explicit_acquisition=True, disabled_docking_publications_during_next_leg=0,
            actual_ekf_tested=False, gazebo_tested=False, pickup_verified=False,
            limitation='Synthetic timestamped sensor/status fixtures; not physical docking or SLAM acceptance')
        out=ROOT/'evidence/review_20261113/current_docking.json';out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(result, indent=2)+'\n');print(json.dumps(result, indent=2))
    finally:
        docking.enable(SetBool.Request(data=False), SetBool.Response())
        follower.stop_for_shutdown();executor.shutdown()
        for node in (follower, docking, inputs, abort):node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':main()
