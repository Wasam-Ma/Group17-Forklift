#!/usr/bin/env python3
"""Isolated team Gazebo scene validation; stationary by default, never teleports."""
import argparse
from dataclasses import replace
import hashlib
import json
import math
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time
import uuid
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/mdp_keran'))
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped, PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_srvs.srv import SetBool
from tf2_ros import Buffer, TransformListener
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from mdp_keran.core import GridMap, Config
from mdp_keran.astar import create_planner
from mdp_keran.geometry import compose, inverse, transport_targets
from mdp_keran.map_adapter import prepare_grid
from mdp_keran.ros_utils import yaw
from mdp_keran.scene_waypoints import validate_frame_pairs
from mdp_keran.spatial_review import rectangle, polygon_at, scene_sweep, sweep_clearance


def angular_error(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


class SceneRun:
    def __init__(self, output):
        self.output = output
        self.output.mkdir(parents=True, exist_ok=True)
        self.session_id = uuid.uuid4().hex
        os.environ['GZ_PARTITION'] = 'keran_waypoints_'+self.session_id
        self.children, self.logs = [], []
        self.counts = dict(map=0, scan=0, odom=0, world=0, commands=0)
        self.map_msg = self.odom = self.world = self.pallet = None
        self.world_time = self.odom_time = 0.
        self.world_stamp_ns = 0
        self.trace, self.steps, self.pairs = [], [], []
        self.goal_history, self.command_receipts = [], []
        self.navigation_results, self.calibration_history = [], []
        self.source_sha256 = {str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in (ROOT/'src/mdp_keran/mdp_keran').glob('*.py')}
        self.scene = None
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, '/world/forklift_world/dynamic_pose/info', self.world_cb)
        self.gz.subscribe(Pose_V, '/world/forklift_world/pose/info', self.world_cb)
        rclpy.init(args=['--ros-args','-p','use_sim_time:=true'])
        self.node = rclpy.create_node('keran_scene_validator')
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.nodes = [self.node]
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self.node)
        durable = QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid,'/map',self.map_cb,durable)
        self.node.create_subscription(Odometry,'/drive_controller/odom',self.odom_cb,qos_profile_sensor_data)
        self.node.create_subscription(LaserScan,'/scan',lambda msg:self.counts.__setitem__('scan',self.counts['scan']+1),qos_profile_sensor_data)
        self.node.create_subscription(TwistStamped,'/drive_controller/cmd_vel',self.command_cb,10)
        self.node.create_subscription(PoseStamped,'/goal_pose',self.goal_cb,10)
        self.command_pub = self.node.create_publisher(TwistStamped,'/drive_controller/cmd_vel',10)
        self.follower = self.planner = None

    def world_cb(self, msg):
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nsec
        for pose in msg.pose:
            if pose.name in ('forklift','pallet'):
                q = pose.orientation
                angle = math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
                value = (pose.position.x,pose.position.y,angle)
                if pose.name == 'forklift':
                    self.world, self.world_stamp_ns, self.world_time = value, stamp, time.monotonic()
                    self.counts['world'] += 1
                else:
                    self.pallet = value

    def map_cb(self,msg):
        self.map_msg = msg
        self.counts['map'] += 1

    def odom_cb(self,msg):
        self.odom, self.odom_time = msg, time.monotonic()
        self.counts['odom'] += 1

    def command_cb(self,msg):
        self.command_receipts.append(dict(stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
            linear=msg.twist.linear.x,angular=msg.twist.angular.z))

    def goal_cb(self,msg):
        self.goal_history.append(dict(stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
            frame_id=msg.header.frame_id,pose=[msg.pose.position.x,msg.pose.position.y,yaw(msg.pose.orientation)]))

    def spawn(self,name,args):
        stream = (self.output/(name+'.log')).open('w')
        self.logs.append(stream)
        child = subprocess.Popen(args,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True)
        self.children.append(child)

    def spin(self,seconds=.1):
        until = time.monotonic()+seconds
        while time.monotonic()<until:
            self.executor.spin_once(timeout_sec=.03)

    def wait(self,predicate,seconds,description):
        until = time.monotonic()+seconds
        while time.monotonic()<until:
            self.spin()
            if predicate(): return
        raise RuntimeError('Timeout: '+description)

    def start(self):
        self.spawn('sim',['ros2','launch','group17_forklift','sim.launch.py','gui:=false','sensors:=true','closed_room:=true'])
        # The 0.75 s wall allowance is an existing team VM option. ROS-time
        # source freshness limits and the navigation watchdogs are unchanged.
        self.spawn('slam',['ros2','launch','group17_localisation','localisation.launch.py','fusion_wall_timeout:=0.75'])
        self.wait(lambda:self.world is not None and self.pallet is not None and self.counts['map']>=3
                  and self.counts['scan']>10 and self.odom is not None
                  and self.buffer.can_transform('map','base_footprint',rclpy.time.Time()),60,'stationary simulator/map/pose')
        text = (self.output/'sim.log').read_text()
        match = re.search(r'Generated simulation files: (.+)',text)
        if match is None: raise RuntimeError('Cannot pin generated scene file')
        runtime = Path(match.group(1).split('; scene:',1)[0].strip())
        self.scene_file = runtime/'world.sdf'
        self.scene = self.read_scene(self.scene_file)
        self.save_map('initial_map.json')
        self.pair()
        print('Stationary inputs ready; real Gazebo model and fresh SLAM received',flush=True)

    def read_scene(self,path):
        world = ET.parse(path).getroot().find('world')
        scene = {}
        def pose_of(item):
            values = [float(x) for x in item.findtext('pose','0 0 0 0 0 0').split()]
            return (values[0],values[1],values[5])
        for model in world.findall('model'):
            name = model.attrib['name']
            if model.findtext('static') != 'true' or name == 'ground': continue
            for link in model.findall('link'):
                for collision in link.findall('collision'):
                    size = collision.findtext('geometry/box/size')
                    if size is None: raise RuntimeError('Unreviewed static collision shape')
                    sx,sy,_ = map(float,size.split())
                    pose = compose(compose(pose_of(model),pose_of(link)),pose_of(collision))
                    scene[name+'/'+collision.attrib['name']] = polygon_at(rectangle(-sx/2,-sy/2,sx,sy),pose)
        if not all(any(name.startswith(wall+'/') for name in scene) for wall in ('front_wall','side_wall','rear_wall','back_wall','low_box')):
            raise RuntimeError('Generated scene differs from the pinned closed-room fixture')
        # The actual pallet pose is measured, not copied from an offline map.
        scene['pickup_pallet'] = polygon_at(rectangle(-.30,-.40,.60,.80),self.pallet)
        return scene

    def grid(self):
        m = self.map_msg
        return GridMap.from_flat(m.data,m.info.width,m.info.height,resolution=m.info.resolution,
                                origin=(m.info.origin.position.x,m.info.origin.position.y),origin_yaw=yaw(m.info.origin.orientation))

    def mapped_pose(self):
        t = self.buffer.lookup_transform('map','base_footprint',rclpy.time.Time())
        return (t.transform.translation.x,t.transform.translation.y,yaw(t.transform.rotation)), t.header.stamp.sec*10**9+t.header.stamp.nanosec

    def pair(self):
        mapped,stamp = self.mapped_pose()
        sample = dict(session_id=self.session_id,world=self.world,map=mapped,
                      world_stamp_ns=self.world_stamp_ns,map_stamp_ns=stamp)
        self.pairs.append(sample)
        return sample

    def save_map(self,name):
        m = self.map_msg
        (self.output/name).write_text(json.dumps(dict(frame_id=m.header.frame_id,
            stamp_ns=m.header.stamp.sec*10**9+m.header.stamp.nanosec,width=m.info.width,height=m.info.height,
            resolution=m.info.resolution,origin=[m.info.origin.position.x,m.info.origin.position.y,yaw(m.info.origin.orientation)],
            data=list(m.data)),indent=2)+'\n')

    def command(self,linear=0.,angular=0.):
        if self.command_pub is None: raise RuntimeError('Diagnostic ownership has been released')
        msg = TwistStamped()
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x,msg.twist.angular.z = float(linear),float(angular)
        self.command_pub.publish(msg)
        self.counts['commands'] += 1

    def stop(self):
        quiet_since = None
        deadline = time.monotonic()+15
        last_stamp = -1
        while time.monotonic()<deadline:
            self.command()
            self.spin()
            if self.odom is None: continue
            stamp = self.odom.header.stamp.sec*10**9+self.odom.header.stamp.nanosec
            if stamp == last_stamp: continue
            last_stamp = stamp
            v = self.odom.twist.twist
            if (time.monotonic()-self.odom_time<.7 and math.hypot(v.linear.x,v.linear.y)<=.02 and abs(v.angular.z)<=.03):
                quiet_since = quiet_since or time.monotonic()
                if time.monotonic()-quiet_since >= .75: return
            else: quiet_since = None
        raise RuntimeError('Stationary odometry was not confirmed')

    def verified_diagnostic(self,kind,target):
        """Bounded assisted mapping/calibration, separate from MDP acceptance."""
        start = self.world
        finish = (start[0],start[1],target) if kind=='rotate' else target
        clearance = scene_sweep([start,finish],[(0.,0.)],self.scene,1.08)
        if not clearance['clear']: raise RuntimeError('Physical scene envelope rejects diagnostic')
        if len(self.node.get_publishers_info_by_topic('/drive_controller/cmd_vel')) != 1:
            raise RuntimeError('Diagnostic velocity ownership is not exclusive')
        record = dict(kind=kind,start_world=start,target_world=finish,scene_envelope=clearance,
                      mapping_assistance_only=True,used_as_navigation_acceptance=False)
        self.steps.append(record)
        began = time.monotonic()
        while time.monotonic()-began < 90:
            if time.monotonic()-self.world_time > .7 or time.monotonic()-self.odom_time > .7:
                self.command()
                self.spin()
                continue
            if kind == 'rotate':
                error = angular_error(target,self.world[2])
                if math.dist(start[:2],self.world[:2]) > .05: raise RuntimeError('Unexpected drift during mapping rotation')
                if abs(error)<.02: break
                self.command(0.,max(-.15,min(.15,1.2*error)))
            else:
                error = target[0]-self.world[0]
                if abs(self.world[1]-start[1])>.04 or abs(angular_error(self.world[2],start[2]))>.08:
                    raise RuntimeError('Unexpected lateral/yaw drift during calibration stroke')
                if abs(error)<.015: break
                self.command(max(-.05,min(.05,.5*error)),0.)
            self.spin()
            self.trace.append(dict(stage=kind,world=self.world,stamp_ns=self.world_stamp_ns))
        else: raise RuntimeError('Bounded diagnostic timed out')
        self.stop()
        record.update(final_world=self.world,wall_seconds=time.monotonic()-began,stopped=True)
        print('Diagnostic complete: '+kind+' '+str(self.world),flush=True)

    def map_and_calibrate(self):
        initial_yaw = self.world[2]
        self.verified_diagnostic('rotate',initial_yaw+.35)
        self.verified_diagnostic('rotate',initial_yaw)
        self.wait(lambda:self.counts['map']>=5,35,'map update after bounded rotation')
        source = self.grid()
        planning,_ = prepare_grid(source,2500)
        engine = create_planner(planning,'astar',Config(robot_radius=1.08+planning.resolution/math.sqrt(2)))
        mapped,_ = self.mapped_pose()
        # Reverse calibration stays behind the pallet, without unknown traversal.
        provisional = compose(mapped,inverse(self.world))
        target_world = (self.world[0]-.30,self.world[1],self.world[2])
        target_map = compose(provisional,target_world)
        route = engine.plan(planning.world_to_cell(*mapped[:2]),planning.world_to_cell(*target_map[:2]))
        direct = sweep_clearance(source,[mapped,target_map],[(0.,0.)],1.08)
        if route.status != 'success' or not direct['clear']:
            self.save_map('mapping_blocked_map.json')
            raise RuntimeError('Current SLAM rejects the calibration corridor; no reverse command sent')
        self.verified_diagnostic('translate',target_world)
        self.spin(2.)
        self.pair()
        self.calibration = validate_frame_pairs(self.pairs)
        self.calibration_history.append(self.calibration)
        self.save_map('calibrated_map.json')
        print('Two-position local registration passed',flush=True)

    def navigation(self, dropoff_b=False):
        from mdp_keran.planner_node import PlannerNode
        from mdp_keran.follower_node import FollowerNode
        if self.command_pub is not None:
            self.node.destroy_publisher(self.command_pub)
            self.command_pub = None
        for previous in (self.planner,self.follower):
            if previous is not None:
                if previous is self.follower and previous.owns_control:
                    raise RuntimeError('Previous navigation leg has not released control')
                self.executor.remove_node(previous)
                self.nodes.remove(previous)
                previous.destroy_node()
        mode = 'explicit' if dropoff_b else 'approach'
        self.planner = PlannerNode(parameter_overrides=[Parameter('goal_mode',value=mode),Parameter('map_timeout',value=15.0),
                                                       Parameter('robot_radius',value=1.08 if dropoff_b else 1.03)])
        self.follower = FollowerNode(parameter_overrides=[Parameter('enabled',value=False)])
        for node in (self.planner,self.follower):
            self.executor.add_node(node)
            self.nodes.append(node)
        target_pub = self.node.create_publisher(PoseStamped,'/goal_pose' if dropoff_b else '/mdp/approach_target',10)
        self.spin(3.)
        if dropoff_b:
            self.transport_targets = transport_targets((0.,-1.,0.),(.673913,0.,0.),self.calibration['map_from_world'])
            target = self.transport_targets['map_candidates']['preplacement_base']
        else:
            target = compose(self.calibration['map_from_world'],self.pallet)
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x,msg.pose.position.y = target[:2]
        msg.pose.orientation.z,msg.pose.orientation.w = math.sin(target[2]/2),math.cos(target[2]/2)
        target_pub.publish(msg)
        if dropoff_b:
            self.wait(lambda:self.planner.result is not None,15,'real-map B preplacement route')
            if self.planner.result.status != 'success': raise RuntimeError('Point B route rejected by current map')
            goal = target
            chosen = dict(path_map=[self.mapped_pose()[0][:2]]+list(self.planner.result.waypoints)+[target[:2]])
        else:
            self.wait(lambda:self.planner.candidate_report is not None,15,'real-map approach selection')
            report = self.planner.candidate_report
            (self.output/'approach_selection.json').write_text(json.dumps(report,indent=2)+'\n')
            goal = report.get('selected_pose')
            if report['status'] != 'success' or goal is None: raise RuntimeError('No safe approach candidate in live map')
            chosen = next(c for c in report['candidates'] if c['selected'])
        initial_goal = goal
        transform = self.calibration['map_from_world']
        world_path = [compose(inverse(transform),(*point,0.)) for point in chosen['path_map']]
        physical = scene_sweep(world_path,[(0.,0.)],self.scene,1.08)
        if not physical['clear']: raise RuntimeError('Actual generated-scene envelope rejects selected route')
        response = self.follower.set_control(SetBool.Request(data=True),SetBool.Response())
        if not response.success: raise RuntimeError(response.message)
        began = time.monotonic()
        while time.monotonic()-began < 210:
            self.spin()
            self.trace.append(dict(stage='mdp_navigation',world=self.world,map=self.mapped_pose()[0],stamp_ns=self.world_stamp_ns,
                                   follower=self.follower.last_status))
            if not scene_sweep([self.world],[(0.,0.)],self.scene,1.08)['clear']:
                self.follower.release_control('validation_scene_envelope_violation')
                raise RuntimeError('Actual motion left the verified scene envelope')
            if self.follower.last_status == 'docking_ready' and not self.follower.owns_control: break
        else: raise RuntimeError('Actual Gazebo navigation did not reach stopped/released state')
        # Live SLAM can change pooling and select a farther safe candidate.
        # Acceptance belongs to the final path endpoint actually followed.
        final = self.follower.path.poses[-1].pose
        goal = (final.position.x,final.position.y,yaw(final.orientation))
        current_goal = target if dropoff_b else self.planner.candidate_report['selected_pose']
        if math.dist(goal[:2],current_goal[:2]) > 1e-6:
            raise RuntimeError('Completed path and current selected goal disagree')
        self.spin(.2)
        received_at_release = len(self.command_receipts)
        last = self.command_receipts[-1]
        if abs(last['linear'])>1e-10 or abs(last['angular'])>1e-10:
            raise RuntimeError('Last observed command before release is not zero')
        self.spin(1.)
        silent_after_release = len(self.command_receipts)==received_at_release
        mapped,_ = self.mapped_pose()
        world_goal = compose(inverse(transform),goal)
        self.navigation_result = dict(initial_selected_goal_map=initial_goal,selected_goal_map=goal,selected_goal_world=world_goal,
            final_map=mapped,final_world=self.world,position_error_map_m=math.dist(mapped[:2],goal[:2]),
            yaw_error_map_rad=abs(angular_error(mapped[2],goal[2])),
            position_error_world_m=math.dist(self.world[:2],world_goal[:2]),
            yaw_error_world_rad=abs(angular_error(self.world[2],world_goal[2])),
            stopped_and_released=True,controller=self.follower.last_status,scene_envelope=physical,
            selected_tip_gap_m=None if dropoff_b else self.planner.candidate_report['selected_tip_gap_m'],
            final_command_zero=True,post_release_velocity_silent=silent_after_release,
            target_source=('canonical Point B vehicle preplacement from historical carried offset; actual test is unloaded'
                           if dropoff_b else 'same-session Gazebo pallet ground truth; not autonomous pallet discovery'),
            actual_load='unloaded',purpose='B_vehicle_preplacement' if dropoff_b else 'safe_preapproach')
        self.navigation_result['frame_transform_used']=transform
        self.navigation_result['wall_seconds']=time.monotonic()-began
        self.navigation_result['passed'] = (self.navigation_result['position_error_map_m']<=.05 and
            self.navigation_result['yaw_error_map_rad']<=.10 and self.navigation_result['position_error_world_m']<=.05
            and self.navigation_result['yaw_error_world_rad']<=.10 and silent_after_release)
        self.save_map('navigation_final_map.json')
        self.pair()
        self.post_navigation_registration = validate_frame_pairs(self.pairs)
        self.calibration_history.append(self.post_navigation_registration)
        self.navigation_results.append(self.navigation_result)
        self.calibration=self.post_navigation_registration
        print('Navigation leg complete: '+self.navigation_result['purpose']+'; passed='+str(self.navigation_result['passed']),flush=True)

    def close(self):
        if self.follower is not None: self.follower.stop_for_shutdown()
        if self.command_pub is not None:
            self.command()
            self.spin(.2)
        for child in self.children:
            if child.poll() is None: os.killpg(child.pid,signal.SIGINT)
        for child in self.children:
            try: child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGKILL)
                child.wait()
        for stream in self.logs: stream.close()
        for node in reversed(self.nodes): node.destroy_node()
        self.executor.shutdown()
        rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--stage',choices=['stationary','calibrate','navigate','navigate_b','bundle'],default='stationary')
    parser.add_argument('--output',type=Path,default=ROOT/'evidence/gazebo_waypoint_20261114/run')
    args = parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID') != '193':
        raise SystemExit('Use isolated ROS_DOMAIN_ID=193 for this simulator-only harness')
    run = SceneRun(args.output)
    error = None
    try:
        run.start()
        if args.stage != 'stationary': run.map_and_calibrate()
        if args.stage in ('navigate','navigate_b'): run.navigation(dropoff_b=args.stage=='navigate_b')
        if args.stage=='bundle':
            run.navigation()
            if not run.navigation_result['passed']: raise RuntimeError('First navigation leg did not meet acceptance limits')
            run.navigation(dropoff_b=True)
    except Exception as exception:
        error = str(exception)
        print('Validation stopped: '+error,flush=True)
    finally:
        result = dict(stage=args.stage,error=error,session_id=run.session_id,counts=run.counts,
                      steps=run.steps,frame_pairs=run.pairs,calibration=getattr(run,'calibration',None),
                      navigation=getattr(run,'navigation_result',None),trace=run.trace,
                      selected_goal_history=run.goal_history,command_receipts=run.command_receipts,
                      post_navigation_registration=getattr(run,'post_navigation_registration',None),
                      navigation_legs=run.navigation_results,calibration_history=run.calibration_history,source_sha256=run.source_sha256,
                      used_synthetic_map=False,teleported_vehicle=False,
                      scene_sha256=hashlib.sha256(run.scene_file.read_bytes()).hexdigest() if hasattr(run,'scene_file') and run.scene_file.is_file() else None)
        try:
            (args.output/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        finally:
            run.close()
        print(json.dumps({k:v for k,v in result.items() if k not in ('trace','steps','command_receipts')},indent=2),flush=True)
    if error or (args.stage in ('navigate','navigate_b','bundle') and not run.navigation_result['passed']): raise SystemExit(1)


if __name__ == '__main__': main()
