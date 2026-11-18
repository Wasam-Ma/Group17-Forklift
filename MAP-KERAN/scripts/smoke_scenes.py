#!/usr/bin/env python3
"""Start each real Gazebo fixture and verify stationary ROS/physics readiness.

Read-only observations: this script never creates a velocity or lift publisher,
never teleports a model, and never starts navigation or a task manager.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('ROS_LOG_DIR', str(ROOT/'runtime/smoke-ros-log'))
os.environ.setdefault('ROS_HOME', str(ROOT/'runtime/ros-home'))
os.environ.setdefault('TMPDIR', str(ROOT/'runtime/tmp'))
os.environ.setdefault('MPLCONFIGDIR', str(ROOT/'runtime/matplotlib'))
os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = str(ROOT/'config/dds_udp.xml')
import psutil
import rclpy
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, JointState, LaserScan
from rosgraph_msgs.msg import Clock
from controller_manager_msgs.srv import ListControllers
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def cleanup(proc):
    try:
        owned = psutil.Process(proc.pid).children(recursive=True)
    except psutil.NoSuchProcess:
        owned = []
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(timeout=18)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try: proc.wait(timeout=5)
            except subprocess.TimeoutExpired: proc.kill();proc.wait(timeout=5)
    live=[]
    for child in owned:
        try:
            if child.is_running() and child.status()!=psutil.STATUS_ZOMBIE:
                child.terminate();live.append(child)
        except psutil.NoSuchProcess:
            pass
    _,pending=psutil.wait_procs(live,timeout=4)
    for child in pending:
        try:child.kill()
        except psutil.NoSuchProcess:pass
    _,pending=psutil.wait_procs(pending,timeout=3)
    return [p.pid for p in pending if p.is_running()]


def check(scene, domain, timeout):
    suite=json.loads((ROOT/'acceptance_suite.json').read_text())
    folder=ROOT/'validation'/(scene+'_gazebo')
    folder.mkdir(parents=True,exist_ok=True)
    world_sha=hashlib.sha256((ROOT/'worlds'/(scene+'.sdf')).read_bytes()).hexdigest()
    partition='keran_map_smoke_'+uuid.uuid4().hex
    os.environ['ROS_DOMAIN_ID']=str(domain)
    os.environ['GZ_PARTITION']=partition
    gz=GzNode();poses={};names=set()
    def pose_cb(message):
        for p in message.pose:
            names.add(p.name)
            if p.name in ('forklift','pallet'):
                poses[p.name]={'x':p.position.x,'y':p.position.y,'z':p.position.z,'yaw':yaw(p.orientation),
                               'stamp_sec':message.header.stamp.sec+message.header.stamp.nsec/1e9}
    topics=['/world/forklift_world/pose/info','/world/forklift_world/dynamic_pose/info']
    for topic in topics:gz.subscribe(Pose_V,topic,pose_cb)
    rclpy.init()
    node=rclpy.create_node('keran_map_stationary_smoke')
    counts={k:0 for k in ('odom','scan','joints','clock','camera1','camera2')}
    data={};images={}
    def cb(key,message):
        counts[key]+=1;data[key]=message
        if key.startswith('camera'):images[key]=message
    for key,topic,kind in [('odom','/drive_controller/odom',Odometry),('scan','/scan',LaserScan),
                           ('joints','/joint_states',JointState),('clock','/clock',Clock),
                           ('camera1','/camera1/image_raw',Image),('camera2','/camera2/image_raw',Image)]:
        node.create_subscription(kind,topic,lambda message,k=key:cb(k,message),qos_profile_sensor_data)
    client=node.create_client(ListControllers,'/controller_manager/list_controllers')
    stream=(folder/'launch.log').open('w')
    proc=subprocess.Popen(['bash',str(ROOT/'run_scene.sh'),scene,'--headless','--domain',str(domain),
                           '--partition',partition],stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
    error=None;controllers={};request=None;started=time.monotonic();quiet_since=None;passed=False
    try:
        while time.monotonic()-started<timeout:
            rclpy.spin_once(node,timeout_sec=.1)
            if proc.poll() is not None:
                raise RuntimeError('Launch exited before stationary checks; inspect launch.log')
            if request is None and client.service_is_ready():request=client.call_async(ListControllers.Request())
            if request is not None and request.done():
                result=request.result();controllers={c.name:c.state for c in result.controller};request=None
            ready=(all(counts[k]>=10 for k in ('odom','scan','joints','clock'))
                   and counts['camera1']>=3 and counts['camera2']>=3
                   and all(controllers.get(k)=='active' for k in ('drive_controller','lift_controller','joint_state_broadcaster'))
                   and 'forklift' in poses and 'pallet' in poses)
            if not ready:continue
            if node.count_publishers('/drive_controller/cmd_vel'):
                raise RuntimeError('Unexpected velocity publisher in isolated fixture')
            odom=data['odom'];v=odom.twist.twist
            stationary=abs(v.linear.x)<.005 and abs(v.linear.y)<.005 and abs(v.angular.z)<.01
            quiet_since=quiet_since or time.monotonic() if stationary else None
            if quiet_since and time.monotonic()-quiet_since>=2.:
                passed=True;break
        if not passed:raise RuntimeError('Stationary readiness timed out: '+str(counts)+' controllers='+str(controllers))
        start=suite['robot_start_world'];robot=poses['forklift'];pallet=poses['pallet']
        assert math.hypot(robot['x']-start[0],robot['y']-start[1])<.03,'Robot spawn/settling drift'
        assert abs(math.atan2(math.sin(robot['yaw']-start[2]),math.cos(robot['yaw']-start[2])))<.03,'Robot heading mismatch'
        assert math.hypot(pallet['x']+1.45,pallet['y']+3.)<.02,'Pallet moved horizontally without a command'
        joints=dict(zip(data['joints'].name,data['joints'].position))
        assert abs(joints['fork_lift_joint'])<.01,'Fork lift is not at its initial low position'
        scan=data['scan'];finite=[x for x in scan.ranges if math.isfinite(x) and scan.range_min<x<scan.range_max]
        assert len(finite)>len(scan.ranges)*.8,'Insufficient actual LiDAR returns'
        import cv2
        import numpy as np
        from cv_bridge import CvBridge
        bridge=CvBridge();image_details={}
        for key,message in images.items():
            im=bridge.imgmsg_to_cv2(message,desired_encoding='bgr8')
            assert float(np.std(im))>5.,'Rendered camera image has no scene variation'
            cv2.imwrite(str(folder/(key+'.png')),im)
            image_details[key]={'width':message.width,'height':message.height,'pixel_stddev':float(np.std(im))}
        checked={'robot_pose_world':robot,'pallet_pose_world':pallet,'joint_positions':joints,
                 'scan_beams':len(scan.ranges),'finite_scan_returns':len(finite),
                 'camera_images':image_details,'velocity_publishers':node.count_publishers('/drive_controller/cmd_vel')}
        assert world_sha==hashlib.sha256((ROOT/'worlds'/(scene+'.sdf')).read_bytes()).hexdigest(),'World changed during test'
    except Exception as failure:
        error=str(failure);passed=False;checked={}
    finally:
        alive=cleanup(proc);stream.close()
        for topic in topics:gz.unsubscribe(topic)
        node.destroy_node();rclpy.shutdown()
    result={'scene':scene,'passed':passed and not alive,'error':error,'ros_domain_id':domain,
            'world_sha256':world_sha,
            'gz_partition':partition,'wall_seconds':time.monotonic()-started,
            'topic_counts':counts,'controllers':controllers,'observations':checked,
            'remaining_owned_processes':alive,'actual_gazebo':True,'motion_commands_sent':0,
            'navigation_started':False,'loaded_transport_accepted':False}
    (folder/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(scene+': '+('PASS' if result['passed'] else 'FAIL')+' '+str(error),flush=True)
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scene',choices=['all','01_open','02_static_obstacles','03_cluttered'],default='all')
    parser.add_argument('--domain',type=int,default=219)
    parser.add_argument('--timeout',type=float,default=150.)
    args=parser.parse_args()
    scenes=[s['id'] for s in json.loads((ROOT/'acceptance_suite.json').read_text())['scenes']]
    if args.scene!='all':scenes=[args.scene]
    results=[check(scene,args.domain,args.timeout) for scene in scenes]
    (ROOT/'validation/gazebo_smoke_summary.json').write_text(json.dumps({'all_passed':all(r['passed'] for r in results),'results':results},indent=2)+'\n')
    if not all(r['passed'] for r in results):raise SystemExit(1)


if __name__=='__main__':main()
