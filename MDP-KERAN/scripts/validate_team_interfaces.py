#!/usr/bin/env python3
"""Exercise pinned upstream interfaces with labelled synthetic inputs and local compatibility."""
import importlib.util
import json
import math
import sys
from pathlib import Path
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
from cv_bridge import CvBridge
from sensor_msgs.msg import Image,CameraInfo
from geometry_msgs.msg import TransformStamped,PoseStamped
from std_msgs.msg import Bool,String
from tf2_ros import StaticTransformBroadcaster
from mdp_keran.vision_guard_node import VisionGuardNode
from mdp_keran.task_bridge_node import TaskBridgeNode
from mdp_keran.planner_node import PlannerNode
from mdp_keran.follower_node import FollowerNode
from validate_docking_handoff import Plant,CommandRecorder

ROOT=Path(__file__).resolve().parents[1]
UPSTREAM=ROOT/'references/upstream-20261113'
OUT=ROOT/'evidence/review_20261113/team_interfaces'
VISION_TOOLS=UPSTREAM/'feature/Imi-Detection/src/group17_forklift/tools'
sys.path.insert(0,str(VISION_TOOLS))


def load_class(path,name):
    spec=importlib.util.spec_from_file_location('upstream_'+name,path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return getattr(module,name)


def wait(executor,predicate,seconds):
    deadline=time.monotonic()+seconds
    while time.monotonic()<deadline:
        executor.spin_once(timeout_sec=.02)
        if predicate():return True
    return False


class CameraPlant(Node):
    def __init__(self):
        super().__init__('synthetic_camera_input')
        self.phase='marker';self.valid=False;self.visible=False;self.pickup=[];self.trace=[];self.pose=None
        self.begin=time.monotonic();self.bridge=CvBridge()
        self.published_stamps=set()
        self.info_pub=self.create_publisher(CameraInfo,'/camera2/camera_info',10)
        self.image_pub=self.create_publisher(Image,'/camera2/image_raw',10)
        self.create_subscription(Bool,'/aruco/visible',lambda m:setattr(self,'visible',m.data),10)
        self.create_subscription(Bool,'/task/pickup_ok',lambda m:self.pickup.append(m.data),10)
        durable=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool,'/mdp/aruco_valid',lambda m:setattr(self,'valid',m.data),durable)
        self.create_subscription(PoseStamped,'/mdp/pallet_marker_pose',lambda m:setattr(self,'pose',m),10)
        dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.marker=np.full((240,320,3),255,dtype=np.uint8)
        tag=cv2.aruco.drawMarker(dictionary,17,100)
        self.marker[70:170,110:210]=cv2.cvtColor(tag,cv2.COLOR_GRAY2BGR)
        self.static=StaticTransformBroadcaster(self)
        base=TransformStamped();base.header.frame_id='base_footprint';base.child_frame_id='fork_carriage_link'
        base.transform.translation.x=.35;base.transform.translation.z=.066;base.transform.rotation.w=1.
        t=TransformStamped();t.header.frame_id='fork_carriage_link';t.child_frame_id='camera2_optical_frame'
        t.transform.translation.x=-.01;t.transform.translation.z=.05
        t.transform.rotation.x=-.5;t.transform.rotation.y=.5;t.transform.rotation.z=-.5;t.transform.rotation.w=.5
        self.static.sendTransform([base,t])
        self.create_timer(.05,self.tick)

    def tick(self):
        self.trace.append([time.monotonic()-self.begin,self.visible,self.valid,self.phase])
        if self.phase=='silent':return
        info=CameraInfo();info.header.frame_id='camera2_optical_frame'
        info.width=320;info.height=240;info.k=[228.,0.,160.,0.,228.,120.,0.,0.,1.];info.d=[0.]*5
        self.info_pub.publish(info)
        image=self.marker if self.phase=='marker' else np.full((240,320,3),255,dtype=np.uint8)
        msg=self.bridge.cv2_to_imgmsg(image,encoding='bgr8')
        msg.header.frame_id='camera2_optical_frame';msg.header.stamp=self.get_clock().now().to_msg()
        self.published_stamps.add((msg.header.stamp.sec,msg.header.stamp.nanosec))
        self.image_pub.publish(msg)


def vision_test():
    rclpy.init()
    # Disable display only, preserving all upstream detection/PnP/TF logic.
    original_imshow,original_wait=cv2.imshow,cv2.waitKey
    cv2.imshow=lambda *a:None;cv2.waitKey=lambda *a:0
    original_factory=getattr(cv2.aruco,'DetectorParameters',None)
    compatibility_factory=tuple(int(v) for v in cv2.__version__.split('.')[:2])<(4,7)
    # OpenCV 4.6 exposes an unsafe constructor; use its supported factory.
    # The pinned upstream file remains byte-for-byte unchanged.
    if compatibility_factory:cv2.aruco.DetectorParameters=cv2.aruco.DetectorParameters_create
    detector_class=load_class(VISION_TOOLS/'aruco_node.py','ArUcoNode')
    detector=detector_class();guard=VisionGuardNode();plant=CameraPlant()
    executor=SingleThreadedExecutor()
    for n in (detector,guard,plant):executor.add_node(n)
    try:
        assert wait(executor,lambda:plant.valid and plant.pose is not None,8.),'No valid marker transform'
        assert plant.pose.header.frame_id=='fork_carriage_link'
        assert (plant.pose.header.stamp.sec,plant.pose.header.stamp.nanosec) in plant.published_stamps
        wait(executor,lambda:False,.6)
        assert not any(plant.pickup),'Marker detection must not report pickup'
        plant.phase='blank'
        assert wait(executor,lambda:not plant.valid and not plant.visible,3.)
        plant.phase='marker'
        assert wait(executor,lambda:plant.valid and plant.visible,3.)
        plant.phase='silent'
        assert wait(executor,lambda:not plant.valid and not plant.visible,3.)
        assert detector.status=='image_stream_stale'
        executor.remove_node(detector)
        assert wait(executor,lambda:guard.last_status=='visibility_timeout' and not plant.valid,3.)
        report=dict(passed=True,input='Synthetic calibrated image of ArUco ID 17, not Gazebo',
                    detector_source_unchanged=True,display_disabled=True,
                    opencv_version=cv2.__version__,opencv_compatibility_factory_used=compatibility_factory,
                    marker_detected=True,marker_loss_detected=True,detector_silence_invalidated=True,
                    pose_frame=plant.pose.header.frame_id,
                    upstream_issue_first_detection_sets_pickup_ok=False,
                    source_image_timestamp_preserved=True,pickup_verified=False,trace=plant.trace)
        (OUT/'vision.json').write_text(json.dumps(report,indent=2))
        print('PASS exact upstream detector: synthetic ID17 -> fork-frame TF; blank image invalidates marker',flush=True)
        print('PASS local guard: source silence invalidates visibility; pickup_ok is NOT accepted as verified pickup',flush=True)
        return report
    finally:
        executor.shutdown()
        for n in (detector,guard,plant):n.destroy_node()
        rclpy.shutdown();cv2.imshow=original_imshow;cv2.waitKey=original_wait
        if original_factory is not None:cv2.aruco.DetectorParameters=original_factory


def mission_test(force_navigation_timeout=False):
    rclpy.init(args=['--ros-args','-p','mock_inputs:=false','-p','timeout_dock:=2.0'])
    manager_class=load_class(UPSTREAM/'feature/task-manager/src/group17_task_manager/group17_task_manager/task_manager.py','TaskManager')
    manager=manager_class();planner=PlannerNode();follower=FollowerNode();bridge=TaskBridgeNode();plant=Plant()
    if force_navigation_timeout:manager.set_parameters([Parameter('timeout_navigate',value=4.)])
    follower.set_parameters([Parameter('max_speed',value=.35),Parameter('max_angular',value=.7)])
    recorder=CommandRecorder(follower.pub);follower.pub=recorder
    executor=SingleThreadedExecutor()
    for n in (manager,planner,follower,bridge,plant):executor.add_node(n)
    states=[]
    plant.create_subscription(String,'/task/state',lambda m:states.append(m.data),10)
    try:
        assert wait(executor,lambda:manager.state=='TIMEOUT',65.),'Expected timeout was not reached'
        assert any(abs(v)>0 or abs(w)>0 for _,v,w in recorder.records),'Robot never moved'
        if force_navigation_timeout:
            assert 'DOCK' not in states and not bridge.complete
        else:
            assert 'DOCK' in states and 'VERIFY_PICKUP' not in states
            assert 'docking_ready' in [v for _,v in plant.events]
        assert wait(executor,lambda:not follower.owns_control,2.)
        count=len(recorder.records);wait(executor,lambda:False,1.)
        assert len(recorder.records)==count,'Follower competed with timeout stop commands'
        report=dict(passed=True,upstream_manager_source_unchanged=True,mock_inputs=False,
                    scenario='moving_navigation_timeout' if force_navigation_timeout else 'real_navigation_bridge_then_missing_docking_timeout',
                    states=states,final_state=manager.state,post_timeout_follower_publications=0,
                    route_input='Synthetic map/kinematic plant; test goal only',
                    docking_controller_provided=False,pickup_verified=False)
        (OUT/('navigation_timeout.json' if force_navigation_timeout else 'mission_bridge.json')).write_text(json.dumps(report,indent=2))
        print('PASS real upstream task manager:',report['scenario'],'-> TIMEOUT; follower silent',flush=True)
        return report
    finally:
        follower.stop_for_shutdown();executor.shutdown()
        for n in (manager,planner,follower,bridge,plant):n.destroy_node()
        rclpy.shutdown()


def main():
    OUT.mkdir(parents=True,exist_ok=True)
    vision_test();mission_test();mission_test(True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    result=json.loads((OUT/'vision.json').read_text());trace=result['trace']
    fig,ax=plt.subplots(figsize=(9,3.5))
    ax.step([x[0] for x in trace],[int(x[1]) for x in trace],where='post',label='Upstream visibility (last received)')
    ax.step([x[0] for x in trace],[int(x[2]) for x in trace],where='post',label='Local guarded validity')
    ax.set(xlabel='Time (s)',ylabel='Boolean',title='Synthetic camera test: marker / blank / marker / silent')
    ax.legend(fontsize=8);fig.tight_layout();fig.savefig(OUT/'vision_watchdog.png',dpi=160)


if __name__=='__main__':main()
