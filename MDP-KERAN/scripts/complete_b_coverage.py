#!/usr/bin/env python3
"""Actual empty-fork Gazebo surveying, then optional autonomous B arrival.

Surveying uses audited simulator geometry and ground truth. Navigation uses the
unchanged Planner/Follower, SLAM/odometry/TF and blocked unknown cells. No cargo,
pickup action, placement, withdrawal or parking mission is simulated by fiat.
"""
import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import time

from validate_world_map_registration import RegistrationRun, ROOT
from validate_gazebo_waypoints import angular_error
from mdp_keran.geometry import compose, inverse, transport_targets
from mdp_keran.scene_goal_delivery import (captured_grid, source_map_digest,
    route_preview, measured_load_radius, default_profiles)
from mdp_keran.scene_waypoints import validate_frame_pairs
from mdp_keran.spatial_review import scene_sweep, sweep_clearance, disk_contacts, polygon_at, rectangle
from mdp_keran.transport import obstacle_polygons, overlay_polygons, parking_preview


PEER_OFFSET=(.751442,-.004045,-.002721)


class CoverageRun(RegistrationRun):
    def __init__(self, output, resume_base=None, resume_evidence=None):
        super().__init__(output,scene_assistance=True)
        self.resume_base=resume_base
        self.resume_evidence=resume_evidence
        self.coverage_history=[]
        self.nav_result=None
        self.collision_pub=None
        self.nav_transform=None
        self.scene_config=json.loads((ROOT/'src/mdp_keran/config/large_room_transport.json').read_text())

    def spawn(self,name,args):
        if name=='slam' and self.resume_base:
            import yaml
            from ament_index_python.packages import get_package_share_directory
            configuration=yaml.safe_load((Path(get_package_share_directory('group17_localisation'))/'config/slam.yaml').read_text())
            prior=json.loads(self.resume_evidence.read_text())
            old_transform=validate_frame_pairs(prior['frame_pairs'])['map_from_world']
            parameters=configuration['slam_toolbox']['ros__parameters']
            parameters.update(mode='localization',map_file_name=str(self.resume_base.resolve()),
                              map_start_pose=list(compose(old_transform,(-3.,-3.,0.))))
            config=self.output/'localization.yaml';config.write_text(yaml.safe_dump(configuration,sort_keys=False))
            super().spawn('ekf',['ros2','launch','group17_localisation','ekf.launch.py','fusion_wall_timeout:=0.75'])
            return super().spawn(name,['ros2','launch','slam_toolbox','localization_launch.py',
                                      'slam_params_file:='+str(config.resolve()),'use_sim_time:=true'])
        return super().spawn(name,args)

    def map_cb(self,msg):
        super().map_cb(msg)
        if self.collision_pub is not None:self.publish_collision_map()

    def checked_move(self,kind,target):
        if kind!='rotate':return super().checked_move(kind,target)
        # Preserve the inherited 5 cm displacement watchdog. Short turns are
        # independently stopped and checked, rather than enlarging that limit
        # for caster displacement during a long continuous rotation.
        while abs(angular_error(target,self.world[2]))>.025:
            delta=angular_error(target,self.world[2])
            intermediate=self.world[2]+max(-.30,min(.30,delta))
            super().checked_move('rotate',intermediate)

    def review_segment(self,start,finish):
        mapped,_=self.mapped_pose()
        transform=compose(mapped,inverse(self.world))
        physical=scene_sweep([start,finish],[(0.,0.)],self.scene,1.13)
        current=sweep_clearance(self.grid(),[compose(transform,start),compose(transform,finish)],[(0.,0.)],1.13)
        result=dict(start_world=start,target_world=finish,physical=physical,current_map=current,
                    simulator_assisted_mapping_only=True,unknown_cells_never_edited=True)
        if (not physical['clear'] or current['outside_map'] or
                any(c['category']!='unknown' for c in current['blocked_cells'])):
            raise RuntimeError('Survey segment rejected by actual scene or known map obstacle')
        return result

    def forward_segment(self,target):
        start=self.world
        record=self.review_segment(start,target)
        record.update(kind='survey_translation',maximum_speed_m_s=.10,maximum_angular_rad_s=.15)
        self.steps.append(record)
        began=time.monotonic();stale_since=None;last_review=began
        dx,dy=target[0]-start[0],target[1]-start[1];length=math.hypot(dx,dy)
        while time.monotonic()-began<60:
            if time.monotonic()-self.world_time>.7 or time.monotonic()-self.odom_time>.7:
                self.command();self.spin()
                stale_since=stale_since or time.monotonic()
                if time.monotonic()-stale_since>2:raise RuntimeError('Survey sensor watchdog expired')
                continue
            stale_since=None
            if self.node.count_publishers('/drive_controller/cmd_vel')!=1:
                raise RuntimeError('Survey velocity ownership lost')
            distance=math.dist(self.world[:2],target[:2])
            if distance<.025:break
            cross=abs((self.world[0]-start[0])*dy-(self.world[1]-start[1])*dx)/length
            if cross>.06:raise RuntimeError('Survey left the bounded straight corridor')
            if time.monotonic()-last_review>1:
                self.review_segment(self.world,target);last_review=time.monotonic()
            angle=math.atan2(target[1]-self.world[1],target[0]-self.world[0])
            error=angular_error(angle,self.world[2])
            v=min(.10,.6*distance) if abs(error)<.15 else 0.
            self.command(v,max(-.15,min(.15,1.3*error)))
            self.spin()
            self.trace.append(dict(stage='assisted_survey',world=self.world,stamp_ns=self.world_stamp_ns))
        else:raise RuntimeError('Survey segment timed out')
        self.stop()
        record.update(final_world=self.world,wall_seconds=time.monotonic()-began,stopped=True)

    def survey_to(self,xy,record_sample=True):
        while math.dist(self.world[:2],xy)>.04:
            dx,dy=xy[0]-self.world[0],xy[1]-self.world[1]
            distance=math.hypot(dx,dy);angle=math.atan2(dy,dx)
            self.checked_move('rotate',angle)
            # Recompute after the small measured caster/body displacement.
            dx,dy=xy[0]-self.world[0],xy[1]-self.world[1];distance=math.hypot(dx,dy)
            step=min(.75,distance)
            target=(self.world[0]+step*dx/distance,self.world[1]+step*dy/distance,angle)
            self.forward_segment(target)
        if record_sample:self.sample()
        print('SURVEY STOP: '+str(self.world),flush=True)

    def assess(self):
        transform=validate_frame_pairs(self.recorder.samples.pairs)['map_from_world']
        source=captured_grid(self.recorder.map_capture)
        grid=overlay_polygons(source,obstacle_polygons(self.scene_config,transform))
        target=transport_targets(self.scene_config['pallet_destination_world'],PEER_OFFSET,transform)
        radius=measured_load_radius(default_profiles(),PEER_OFFSET)['required_robot_radius_m']
        goal=target['map_candidates']['placement_base']
        pickup=compose(compose(transform,self.scene_config['pickup_pallet_world']),inverse(PEER_OFFSET))
        contacts=disk_contacts(grid,goal,radius)
        route=route_preview(grid,pickup,goal,radius,'astar')
        parking=parking_preview(source,transform,self.scene_config,PEER_OFFSET)
        result=dict(map_stamp_ns=self.recorder.map_capture['stamp_ns'],
            source_map_sha256=source_map_digest(source),calibration=transform,
            reference_vehicle_goal_world=target['world']['placement_base'],
            reference_vehicle_goal_map=goal,reference_loaded_radius_m=radius,
            B_endpoint=dict(clear=contacts['clear'],outside_map=contacts['outside_map'],
                blocker_counts=dict(Counter(c['category'] for c in contacts['blocked_cells']))),
            conditional_loaded_route=route,parking=parking,
            peer_load_source='historical_unsynchronized_reference',authorizes_loaded_motion=False)
        self.coverage_history.append(result)
        print('COVERAGE: '+json.dumps(dict(endpoint=result['B_endpoint'],loaded_route=route['status'],
            route_clear=route['clear'],parking_endpoint_clear=parking['endpoint_clear'])),flush=True)
        return result

    def survey(self):
        if self.resume_base:
            # Revalidate the saved map in this new session along the already
            # checked northbound corridor; old pairs are never relabelled.
            start=self.world
            for distance in (.70,1.40):self.survey_to((start[0],start[1]+distance))
            self.recorder.save(self.output)
        else:self.calibrate()
        initial=self.output/'initial_registration';initial.mkdir()
        for name in ('capture.json','registration.json','registration_bundle.json'):
            shutil.copyfile(self.output/name,initial/name)
        if self.resume_base:
            result=self.assess()
            if not result['B_endpoint']['clear'] or not result['conditional_loaded_route']['clear']:
                raise RuntimeError('Restored map does not reproduce B coverage checks')
            return result
        x=self.world[0]
        for xy in [(x,0.),(0.,0.),(0.,3.),(3.3,3.)]:self.survey_to(xy)
        count=self.counts['map'];self.wait(lambda:self.counts['map']>=count+2,25,'new maps after B survey')
        self.sample(refresh=True)
        result=self.assess()
        if not (result['B_endpoint']['clear'] and result['conditional_loaded_route']['clear'] and result['parking']['endpoint_clear']):
            # Additional viewpoints cover the approach and areas hidden by the
            # initial far-range angular sampling. Every segment is rechecked.
            for xy in [(3.3,0.),(0.,0.),(0.,-1.3),(-2.4,-1.3),(-2.4,0.),(0.,0.),(0.,3.),(2.5,3.)]:
                self.survey_to(xy,record_sample=all(math.dist(xy,p['world'][:2])>.3 for p in self.recorder.samples.pairs))
            count=self.counts['map'];self.wait(lambda:self.counts['map']>=count+2,25,'updated map after extra coverage')
            # The final survey point is new and distinct.
            self.sample(refresh=True);result=self.assess()
        if not result['B_endpoint']['clear'] or not result['conditional_loaded_route']['clear']:
            raise RuntimeError('Observed coverage still rejects B/loaded preview; no navigation started')
        return result

    def publish_collision_map(self):
        from nav_msgs.msg import OccupancyGrid
        source=self.grid()
        polygons=obstacle_polygons(self.scene_config,self.nav_transform)
        # The vehicle is empty, so the original pickup pallet remains an obstacle.
        polygons.append(polygon_at(rectangle(-.30,-.40,.60,.80),compose(self.nav_transform,self.pallet)))
        combined=overlay_polygons(source,polygons)
        msg=OccupancyGrid();msg.header=self.map_msg.header;msg.info=self.map_msg.info
        msg.data=[v for row in combined.rows for v in row]
        self.collision_pub.publish(msg)
        self.nav_grid=combined

    def navigate_b(self):
        from rclpy.qos import QoSProfile,DurabilityPolicy,ReliabilityPolicy
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import OccupancyGrid,Path as NavPath
        from std_msgs.msg import String
        from std_srvs.srv import SetBool
        # Independent ROS processes keep MDP solving out of the feedback and
        # watchdog executor, matching production launch architecture.
        if self.resume_base:
            self.survey_to((self.world[0],0.),record_sample=False)
        else:
            self.survey_to((0.,3.),record_sample=False)
            self.survey_to((0.,0.),record_sample=False)
        self.stop()
        self.nav_transform=validate_frame_pairs(self.recorder.samples.pairs)['map_from_world']
        self.node.destroy_publisher(self.command_pub);self.command_pub=None
        qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.collision_pub=self.node.create_publisher(OccupancyGrid,'/mdp/coverage/map',qos)
        self.native_path=None;self.native_planner_status=None;self.native_follower_status=None
        self.node.create_subscription(NavPath,'/mdp/path',lambda m:setattr(self,'native_path',m),qos)
        self.node.create_subscription(String,'/mdp/status',lambda m:setattr(self,'native_planner_status',m.data),qos)
        self.node.create_subscription(String,'/mdp/follower_status',lambda m:setattr(self,'native_follower_status',m.data),qos)
        self.spawn('planner',['ros2','run','mdp_keran','planner','--ros-args','-p','use_sim_time:=true',
            '-p','algorithm:=mdp','-p','goal_mode:=explicit','-p','footprint_profile:=unloaded',
            '-p','robot_radius:=1.23','-p','map_topic:=/mdp/coverage/map','-p','map_timeout:=15.0'])
        self.spawn('follower',['ros2','run','mdp_keran','follower','--ros-args','-p','use_sim_time:=true',
            '-p','enabled:=false','-p','footprint_profile:=unloaded','-p','goal_capture_ratio:=0.2'])
        self.publish_collision_map();self.spin(3.)
        world_goal=transport_targets(self.scene_config['pallet_destination_world'],PEER_OFFSET)['world']['placement_base']
        goal=compose(self.nav_transform,world_goal)
        pub=self.node.create_publisher(PoseStamped,'/goal_pose',10)
        msg=PoseStamped();msg.header.frame_id='map';msg.header.stamp=self.node.get_clock().now().to_msg()
        msg.pose.position.x,msg.pose.position.y=goal[:2]
        msg.pose.orientation.z,msg.pose.orientation.w=math.sin(goal[2]/2),math.cos(goal[2]/2)
        self.wait(lambda:self.native_planner_status=='waiting_for_goal',15,'independent planner startup')
        pub.publish(msg)
        self.wait(lambda:self.native_path is not None and bool(self.native_path.poses),45,'actual-map MDP plan to B')
        points=[self.mapped_pose()[0][:2]]+[(p.pose.position.x,p.pose.position.y) for p in self.native_path.poses]
        if math.dist(points[-1],goal[:2])>1e-6:raise RuntimeError('MDP path endpoint does not match current goal')
        physical=scene_sweep([compose(inverse(self.nav_transform),(*p,0.)) for p in points],[(0.,0.)],self.scene,1.23)
        mapped=sweep_clearance(self.nav_grid,[(*p,0.) for p in points],[(0.,0.)],1.23)
        if not physical['clear'] or not mapped['clear']:raise RuntimeError('Continuous scene/map check rejects MDP path')
        self.spin(1.)
        client=self.node.create_client(SetBool,'/mdp/follower/set_control');self.native_control=client
        self.wait(client.service_is_ready,5,'navigation service')
        future=client.call_async(SetBool.Request(data=True));self.wait(future.done,10,'navigation acquisition')
        if not future.result().success:raise RuntimeError(future.result().message)
        began=time.monotonic();start=list(self.world)
        self.nav_result=dict(passed=False,actual_load='unloaded',start_world=start,goal_world=world_goal,goal_map=goal)
        while time.monotonic()-began<240:
            self.spin()
            ages=dict(world_age_s=time.monotonic()-self.world_time,odom_age_s=time.monotonic()-self.odom_time)
            physical_now=scene_sweep([self.world],[(0.,0.)],self.scene,1.23)
            self.trace.append(dict(stage='autonomous_mdp_B',world=self.world,map=self.mapped_pose()[0],
                stamp_ns=self.world_stamp_ns,follower=self.native_follower_status,**ages))
            if ages['world_age_s']>.7 or ages['odom_age_s']>.7 or not physical_now['clear']:
                self.nav_result['watchdog']=dict(**ages,physical=physical_now)
                raise RuntimeError('Navigation world/sensor envelope check failed')
            if self.native_follower_status=='docking_ready':break
        else:raise RuntimeError('MDP B arrival timed out')
        self.spin(.2)
        acknowledged=client.call_async(SetBool.Request(data=False));self.wait(acknowledged.done,10,'external navigation release acknowledgement')
        if not acknowledged.result().success:raise RuntimeError('Arrival release service rejected')
        self.spin(.2);count=len(self.command_receipts);last=self.command_receipts[-1];self.spin(1.5)
        mapped_pose,_=self.mapped_pose()
        result=dict(actual_load='unloaded',algorithm='mdp',independent_planner_follower_processes=True,
            goal_capture_ratio=.2,
            start_world=start,goal_world=world_goal,goal_map=goal,final_world=list(self.world),final_map=mapped_pose,
            position_error_world_m=math.dist(self.world[:2],world_goal[:2]),
            yaw_error_world_rad=abs(angular_error(self.world[2],world_goal[2])),
            position_error_map_m=math.dist(mapped_pose[:2],goal[:2]),
            yaw_error_map_rad=abs(angular_error(mapped_pose[2],goal[2])),
            last_command_zero=abs(last['linear'])<1e-10 and abs(last['angular'])<1e-10,
            post_release_velocity_messages=len(self.command_receipts)-count,
            stopped_and_released=acknowledged.result().success,
            planned_radius_m=1.23,path_map=points,physical_path=physical,continuous_map_path=mapped,
            wall_seconds=time.monotonic()-began,loaded_physics_accepted=False)
        result['passed']=(result['position_error_world_m']<=.05 and result['yaw_error_world_rad']<=.1 and
            result['position_error_map_m']<=.05 and result['yaw_error_map_rad']<=.1 and
            result['last_command_zero'] and result['post_release_velocity_messages']==0 and result['stopped_and_released'])
        self.nav_result=result
        print('AUTONOMOUS B: '+json.dumps({k:v for k,v in result.items() if k not in ('path_map','physical_path','continuous_map_path')}),flush=True)
        if not result['passed']:raise RuntimeError('Actual B arrival did not meet acceptance limits')
        self.sample()

    def save_map_state(self):
        from slam_toolbox.srv import SerializePoseGraph
        directory=self.output/'saved_map';directory.mkdir(exist_ok=True)
        if self.resume_base:
            for suffix in ('.posegraph','.data'):
                shutil.copyfile(str(self.resume_base)+suffix,directory/('forklift_covered'+suffix))
        else:
            client=self.node.create_client(SerializePoseGraph,'/slam_toolbox/serialize_map')
            self.wait(client.service_is_ready,10,'SLAM serialization service')
            request=SerializePoseGraph.Request(filename=str((directory/'forklift_covered').resolve()))
            future=client.call_async(request);self.wait(future.done,30,'serialized pose graph')
            if future.result().result!=0:raise RuntimeError('SLAM graph serialization failed')
        self.sample(refresh=True)
        bundle=self.recorder.save(self.output)
        record=bundle['map_capture'];palette={-1:205,0:254,100:0}
        if not set(record['data']).issubset(palette):raise RuntimeError('Lossless trinary export requires trinary cells')
        pixels=bytes(palette[record['data'][y*record['width']+x]]
            for y in range(record['height']-1,-1,-1) for x in range(record['width']))
        (directory/'forklift_covered.pgm').write_bytes(f"P5\n{record['width']} {record['height']}\n255\n".encode()+pixels)
        import yaml
        metadata=dict(image='forklift_covered.pgm',mode='trinary',resolution=record['resolution'],
            origin=record['origin'],negate=0,occupied_thresh=.65,free_thresh=.196)
        (directory/'forklift_covered.yaml').write_text(yaml.safe_dump(metadata,sort_keys=False))
        from audit_saved_maps import load_map
        if source_map_digest(load_map(directory/'forklift_covered.yaml'))!=bundle['registration']['source_map_sha256']:
            raise RuntimeError('Saved PGM/YAML changed original SLAM cells or coordinates')
        files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in directory.iterdir() if p.is_file()}
        if not {'forklift_covered.posegraph','forklift_covered.data'}.issubset(files):
            raise RuntimeError('Incomplete serialized SLAM state')
        (directory/'SHA256SUMS.txt').write_text(''.join(f'{sha}  {name}\n' for name,sha in sorted(files.items())))
        return bundle


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--navigate-b',action='store_true')
    parser.add_argument('--resume-map',type=Path,help='Serialized SLAM basename from an actual prior survey')
    parser.add_argument('--resume-evidence',type=Path,help='Prior survey result; old transform is an initialization hint only')
    options=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='208':raise SystemExit('Use isolated simulator ROS_DOMAIN_ID=208')
    if bool(options.resume_map)!=bool(options.resume_evidence):parser.error('Provide both resume arguments')
    run=CoverageRun(options.output,options.resume_map,options.resume_evidence);error=None;bundle=None
    try:
        run.start();run.survey()
        # Preserve a complete map/registration before any later navigation test.
        bundle=run.save_map_state()
        if options.navigate_b:run.navigate_b()
        bundle=run.save_map_state()
        run.assess()
    except Exception as failure:
        error=str(failure);print('COVERAGE STOPPED: '+error,flush=True)
        if run.nav_result is not None:run.nav_result['error']=error
    finally:
        try:
            if run.command_pub is not None and run.odom is not None:run.stop()
            elif hasattr(run,'native_control') and run.native_control.service_is_ready():
                from std_srvs.srv import SetBool
                release=run.native_control.call_async(SetBool.Request(data=False))
                run.wait(release.done,5,'teardown release')
            elif run.follower is not None and run.follower.owns_control:run.follower.release_control('validation_teardown')
        except Exception as failure:error=error or str(failure)
        result=dict(session_id=run.session_id,error=error,passed=bundle is not None and error is None,
            actual_gazebo=True,empty_forks=True,teleported_vehicle=False,unknown_cells_manually_freed=0,
            assisted_survey_not_autonomous_exploration=True,autonomous_B_navigation=run.nav_result,
            loaded_navigation_accepted=False,parking_execution_enabled=False,
            coverage_history=run.coverage_history,steps=run.steps,trace=run.trace,
            frame_pairs=run.recorder.samples.pairs,command_receipts=run.command_receipts,
            scene_sha256=hashlib.sha256(run.scene_file.read_bytes()).hexdigest() if hasattr(run,'scene_file') else None)
        (options.output/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        run.close()
        print(json.dumps({k:v for k,v in result.items() if k not in ('trace','command_receipts','steps','coverage_history','frame_pairs')},indent=2),flush=True)
    if error:raise SystemExit(1)


if __name__=='__main__':main()
