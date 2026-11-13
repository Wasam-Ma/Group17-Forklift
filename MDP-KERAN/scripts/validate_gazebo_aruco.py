#!/usr/bin/env python3
"""Stationary real Gazebo camera test; no goals or velocity commands are published."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
import cv2
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy,qos_profile_sensor_data
from cv_bridge import CvBridge
from sensor_msgs.msg import Image
from std_msgs.msg import Bool
from geometry_msgs.msg import PoseStamped
from mdp_keran.vision_guard_node import VisionGuardNode
from validate_team_interfaces import UPSTREAM,OUT,load_class


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    log=(OUT/'gazebo-camera.log').open('w')
    process=subprocess.Popen(['ros2','launch','group17_forklift','sim.launch.py','gui:=false','sensors:=true'],stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
    rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
    original_imshow,original_wait=cv2.imshow,cv2.waitKey
    cv2.imshow=lambda *a:None;cv2.waitKey=lambda *a:0
    detector=load_class(UPSTREAM/'vision/src/group17_forklift/tools/aruco_node.py','ArUcoNode')()
    guard=VisionGuardNode();observer=Node('stationary_camera_observer')
    state=dict(images=0,raw_visible=False,guard_valid=False,marker_pose=None,first_image=None,pickup_signals=0)
    def image_cb(msg):
        state['images']+=1
        if state['first_image'] is None:state['first_image']=msg
    def pose_cb(msg):
        state['marker_pose']={'frame':msg.header.frame_id,'position':[msg.pose.position.x,msg.pose.position.y,msg.pose.position.z]}
    durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    observer.create_subscription(Image,'/camera2/image_raw',image_cb,qos_profile_sensor_data)
    observer.create_subscription(Bool,'/aruco/visible',lambda m:state.update(raw_visible=m.data),10)
    observer.create_subscription(Bool,'/mdp/aruco_valid',lambda m:state.update(guard_valid=m.data),durable)
    observer.create_subscription(PoseStamped,'/mdp/pallet_marker_pose',pose_cb,10)
    observer.create_subscription(Bool,'/task/pickup_ok',lambda m:state.update(pickup_signals=state['pickup_signals']+int(m.data)),10)
    executor=SingleThreadedExecutor()
    for node in (detector,guard,observer):executor.add_node(node)
    begin=time.monotonic()
    try:
        while time.monotonic()-begin<45 and process.poll() is None:
            executor.spin_once(timeout_sec=.02)
            if state['images']>=10 and state['guard_valid'] and state['marker_pose'] is not None:break
        passed=state['guard_valid'] and state['marker_pose'] is not None
        if state['first_image'] is not None:
            frame=CvBridge().imgmsg_to_cv2(state['first_image'],desired_encoding='bgr8')
            cv2.imwrite(str(OUT/'actual_camera2.png'),frame)
        report=dict(passed=bool(passed),camera='Actual stationary Gazebo camera2',images=state['images'],
                    raw_visible=state['raw_visible'],guard_valid=state['guard_valid'],marker_pose=state['marker_pose'],
                    upstream_pickup_signals_without_lift=state['pickup_signals'],
                    velocity_or_goal_publishers_created_by_test=False,
                    seconds=time.monotonic()-begin,
                    limitation='Spawn pose only; no A/B route, docking or lifted-pallet verification')
        (OUT/'gazebo-camera.json').write_text(json.dumps(report,indent=2))
        print(json.dumps(report,indent=2),flush=True)
        if not passed:raise SystemExit(1)
    finally:
        executor.shutdown()
        for node in (detector,guard,observer):node.destroy_node()
        rclpy.shutdown();cv2.imshow=original_imshow;cv2.waitKey=original_wait
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:process.wait(timeout=12)
            except subprocess.TimeoutExpired:os.killpg(process.pid,signal.SIGKILL);process.wait()
        log.close()


if __name__=='__main__':main()
