"""Prepare map-bound vehicle goal previews and a loaded-route diagnostic.

This tool never publishes a ROS goal or takes motion ownership. Input captures
must come from the intended live mapping session; internal consistency is not
proof that a supplied file belongs to the simulator currently running.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path
from .astar import create_planner
from .core import Config, GridMap
from .geometry import compose, inverse, pose3, transport_targets, footprint_radius
from .candidate_selection import DockingCapture
from .map_adapter import prepare_grid
from .scene_waypoints import validate_frame_pairs, scene_point
from .spatial_review import polygon_at, rectangle, sweep_clearance


def source_map_digest(grid, frame_id='map'):
    canonical=dict(frame_id=frame_id,width=grid.width,height=grid.height,
                   resolution=float(grid.resolution),
                   origin=[float(v) for v in (*grid.origin,grid.origin_yaw)],
                   data=[v for row in grid.rows for v in row])
    return hashlib.sha256(json.dumps(canonical,sort_keys=True,separators=(',',':'),
                                    allow_nan=False).encode()).hexdigest()


def captured_grid(record):
    if record.get('frame_id')!='map':
        raise ValueError('A map-frame occupancy capture is required')
    stamp=record.get('stamp_ns')
    if isinstance(stamp,bool) or not isinstance(stamp,int) or stamp<=0:
        raise ValueError('A positive map simulation timestamp is required')
    origin=pose3(record['origin'])
    grid=GridMap.from_flat(record['data'],record['width'],record['height'],
                           resolution=record['resolution'],origin=origin[:2],origin_yaw=origin[2])
    return grid


def measured_load_radius(profiles, carried_in_base, pallet_size=(.60,.80)):
    """Enclose the provided load pose; do not assume the historical fixed offset."""
    offset=pose3(carried_in_base)
    unloaded=profiles['profiles']['unloaded']; loaded=profiles['profiles']['loaded']
    footprint_radius(unloaded); footprint_radius(loaded)
    length,width=pallet_size
    if any(not math.isfinite(v) or v<=0 for v in (length,width)):
        raise ValueError('Finite positive pallet dimensions are required')
    corners=polygon_at(rectangle(-length/2,-width/2,length,width),offset)
    physical=max(math.hypot(*p) for p in list(unloaded['hull_xy_m'])+corners)
    allowance=max(unloaded['engineering_allowance_m'],loaded['engineering_allowance_m'])
    minimum=max(loaded['navigation_radius_m'],physical+allowance)
    return dict(carried_in_base_xy_yaw=offset,physical_radius_m=physical,
                engineering_allowance_m=allowance,
                required_robot_radius_m=math.ceil((minimum-1e-12)*100)/100,
                measurement_accuracy_verified=False)


def route_preview(source, start, goal, radius, algorithm):
    planning,factor=prepare_grid(source,2500,allow_unknown=False)
    engine=create_planner(planning,algorithm,Config(
        robot_radius=radius+planning.resolution/math.sqrt(2)))
    try:
        result=engine.plan(planning.world_to_cell(*start[:2]),planning.world_to_cell(*goal[:2]))
    except ValueError:
        return dict(status='outside_map',clear=False,robot_radius_m=radius)
    report=dict(status=result.status,clear=False,robot_radius_m=radius,
                effective_planning_radius_m=engine.config.robot_radius,pooling_factor=factor)
    if result.status=='success':
        points=[start[:2]]+list(result.waypoints)+[goal[:2]]
        sweep=sweep_clearance(source,[(*p,0.) for p in points],[(0.,0.)],radius)
        report.update(clear=sweep['clear'],continuous_map_sweep=sweep,path_map=points)
    return report


def prepare_scene_goals(map_record, registration, expected_session_id, preapproach_world,
                        carried_in_base, profiles, pallet_destination_world=(0.,-1.,0.),
                        carried_pose_source='historical_reference',algorithm='astar',
                        pickup_pallet_world=(1.55,0.,0.)):
    """Bind current supplied frame pairs and map to explicit vehicle targets."""
    source=captured_grid(map_record)
    digest=source_map_digest(source)
    if not expected_session_id or registration.get('session_id')!=expected_session_id:
        raise ValueError('Registration must match the explicitly selected map session')
    if registration.get('source_map_sha256')!=digest:
        raise ValueError('Registration belongs to a different map snapshot')
    pairs=registration['frame_pairs']
    calibration=validate_frame_pairs(pairs)
    if calibration['session_id']!=expected_session_id:
        raise ValueError('Frame samples belong to a different map session')
    if abs(map_record['stamp_ns']-pairs[-1]['map_stamp_ns'])>5_000_000_000:
        raise ValueError('Last frame observation must be within 5 s of this map capture')
    if carried_pose_source not in ('measured_current_session','historical_reference'):
        raise ValueError('Declare the carried-pose evidence source')
    preapproach=pose3(preapproach_world)
    if any(math.dist(preapproach[:2],p)<1e-6 for p in ((.55,0.),(.25,0.))):
        raise ValueError('Legacy Candidate A/B are not accepted navigation handover poses')
    transform=calibration['map_from_world']
    targets=transport_targets(pose3(pallet_destination_world),pose3(carried_in_base),transform)
    load=measured_load_radius(profiles,carried_in_base)
    pickup_map=compose(transform,preapproach)
    entry=compose(compose(inverse(preapproach),pose3(pickup_pallet_world)),(-.30,0.,0.))
    along=entry[0]*math.cos(entry[2])+entry[1]*math.sin(entry[2])
    lateral=-entry[0]*math.sin(entry[2])+entry[1]*math.cos(entry[2])
    capture=DockingCapture().review(along-.90,.90)
    if abs(entry[2])>.35:capture['blockers'].append('docking_capture_heading')
    if abs(lateral)>.15:capture['blockers'].append('docking_capture_lateral')
    if along-.90<.20:capture['blockers'].append('minimum_navigation_tip_gap')
    capture['nominally_compatible']=not capture['blockers']
    b_map=targets['map_candidates']['preplacement_base']
    start=pose3(pairs[-1]['map'])
    unloaded_radius=footprint_radius(profiles['profiles']['unloaded'])['navigation_radius_m']
    return dict(schema_version=1,session_id=expected_session_id,frame_id='map',
        source_map_sha256=digest,map_stamp_ns=map_record['stamp_ns'],
        calibration=calibration,start_pose_map=start,
        goals=dict(pickup_preapproach=dict(pose_world=preapproach,pose_map=pickup_map,
                   docking_capture=capture,
                   joint_docking_approval=False,
                   route=route_preview(source,start,pickup_map,unloaded_radius,algorithm)),
                   B_preplacement=dict(pose_world=targets['world']['preplacement_base'],pose_map=b_map,
                   footprint_profile='loaded',
                   route=route_preview(source,start,b_map,load['required_robot_radius_m'],algorithm))),
        loaded_geometry=load,carried_pose_source=carried_pose_source,
        loaded_route_physically_validated=False,low_obstacle_clearance_verified=False,
        actual_load_retention_verified=False,authorizes_motion=False,
        scope='Caller-supplied capture consistency and map-only route previews; recheck against live /mdp/planning_context before using /goal_pose')


def packaged_json(filename):
    source=Path(__file__).resolve().parents[1]/'config'/filename
    if not source.is_file():
        from ament_index_python.packages import get_package_share_directory
        source=Path(get_package_share_directory('mdp_keran'))/'config'/filename
    return json.loads(source.read_text())


def default_profiles():
    return packaged_json('footprint_profiles.json')


def main(args=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map',type=Path,required=True)
    parser.add_argument('--map-sha256',action='store_true',help='Print the digest for binding the registration record')
    parser.add_argument('--registration',type=Path)
    parser.add_argument('--session-id')
    parser.add_argument('--preapproach-world',type=float,nargs=3)
    parser.add_argument('--carried-in-base',type=float,nargs=3)
    parser.add_argument('--pickup-pallet-world',type=float,nargs=3)
    parser.add_argument('--scene-registry',type=Path,help='Canonical world scene definitions; defaults to packaged scene_waypoints.json')
    parser.add_argument('--carried-source',choices=['measured_current_session','historical_reference'],default='historical_reference')
    parser.add_argument('--algorithm',choices=['mdp','astar'],default='astar')
    parser.add_argument('--output',type=Path)
    options=parser.parse_args(args)
    record=json.loads(options.map.read_text())
    if options.map_sha256:
        print(source_map_digest(captured_grid(record)));return
    if not all((options.registration,options.session_id,options.preapproach_world,options.carried_in_base)):
        parser.error('Supply registration, session-id, preapproach-world and carried-in-base')
    try:
        registry=(json.loads(options.scene_registry.read_text()) if options.scene_registry
                  else packaged_json('scene_waypoints.json'))
        destination=scene_point(registry,'dropoff_B')
        pickup=scene_point(registry,'pickup_pallet')
        if destination['role']!='pallet_destination' or pickup['role']!='pallet_center':
            raise ValueError('The registry must distinguish pallet roles from vehicle goals')
        report=prepare_scene_goals(record,json.loads(options.registration.read_text()),options.session_id,
            options.preapproach_world,options.carried_in_base,default_profiles(),
            carried_pose_source=options.carried_source,algorithm=options.algorithm,
            pallet_destination_world=destination['pose_world_xy_yaw'],
            pickup_pallet_world=(options.pickup_pallet_world if options.pickup_pallet_world is not None
                                else pickup['pose_world_xy_yaw']))
    except (ValueError,KeyError,TypeError) as error:
        parser.error(str(error))
    text=json.dumps(report,indent=2,allow_nan=False)+'\n'
    if options.output:
        options.output.parent.mkdir(parents=True,exist_ok=True);options.output.write_text(text)
    print(text,end='')


if __name__=='__main__':main()
