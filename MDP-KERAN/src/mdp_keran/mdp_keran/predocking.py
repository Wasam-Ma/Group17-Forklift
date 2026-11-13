"""Read-only pre-docking feasibility checks; never publish a goal or velocity."""
import math
from .core import Config, MDPPlanner
from .astar import AStarPlanner
from .map_adapter import prepare_grid
from .geometry import compose, pose3


def rectangle_distance(point, pose, size):
    """Distance to a closed oriented pallet rectangle, including its interior."""
    dx,dy=point[0]-pose[0],point[1]-pose[1]
    c,s=math.cos(pose[2]),math.sin(pose[2])
    x,y=c*dx+s*dy,-s*dx+c*dy
    return math.hypot(max(abs(x)-size[0]/2,0),max(abs(y)-size[1]/2,0))


def source_clearances(grid, point):
    """Distance from the exact target to raw occupied/unknown square boundaries."""
    dx,dy=point[0]-grid.origin[0],point[1]-grid.origin[1]
    c,s=math.cos(grid.origin_yaw),math.sin(grid.origin_yaw)
    x,y=c*dx+s*dy,-s*dx+c*dy
    result={'unknown':math.inf,'occupied':math.inf}
    for j,row in enumerate(grid.rows):
        for i,value in enumerate(row):
            category='unknown' if value==-1 else 'occupied' if value>=65 else None
            if category is None:continue
            distance=math.hypot(max(i*grid.resolution-x,0,x-(i+1)*grid.resolution),
                                max(j*grid.resolution-y,0,y-(j+1)*grid.resolution))
            result[category]=min(result[category],distance)
    return {key:None if math.isinf(value) else value for key,value in result.items()}


def geometric_review(profile, candidate, planning_resolution):
    """All geometry is conditional on the unverified Gazebo-to-map alignment."""
    model=profile['model_assumptions'];x,y,heading=candidate['pose']
    pallet=model['pallet_pose'];size=model['pallet_size_xy_m']
    entry=model['fork_entry_yaw_rad'];c,s=math.cos(entry),math.sin(entry)
    entry_point=(pallet[0]-size[0]/2*math.cos(pallet[2]),
                 pallet[1]-size[0]/2*math.sin(pallet[2]))
    tip=(x+model['fork_tip_from_base_m']*math.cos(heading),
         y+model['fork_tip_from_base_m']*math.sin(heading))
    gap=(entry_point[0]-tip[0])*c+(entry_point[1]-tip[1])*s
    distance=rectangle_distance((x,y),pallet,size)
    radius=profile['robot_radius_m']
    effective=radius+planning_resolution/math.sqrt(2)
    yaw_error=abs(math.atan2(math.sin(heading-entry),math.cos(heading-entry)))
    return dict(conditional_on_map_alignment=True,fork_tip_gap_to_entry_m=gap,
                base_distance_to_pallet_rectangle_m=distance,
                nominal_circle_gap_m=distance-radius,
                inflated_circle_gap_m=distance-effective,
                would_start_insertion=gap<0,
                approach_yaw_matches=yaw_error<=.10,
                circle_clear=distance>effective)


def camera_review(profile, candidate):
    """Pinhole center-of-marker checks only: no occlusion/detection guarantee."""
    m=profile['model_assumptions'];pallet=m['pallet_pose'];marker=m['marker_from_pallet_m']
    c,s=math.cos(pallet[2]),math.sin(pallet[2])
    marker_world=(pallet[0]+c*marker[0]-s*marker[1],pallet[1]+s*marker[0]+c*marker[1])
    x,y,heading=candidate['pose'];c,s=math.cos(heading),math.sin(heading)
    dx,dy=marker_world[0]-x,marker_world[1]-y
    bx,by=c*dx+s*dy,-s*dx+c*dy
    hfov=m['camera_horizontal_fov_rad']
    width,height=m['camera_image_size']
    vfov=2*math.atan(math.tan(hfov/2)*height/width)
    results={}
    for name,mount in m['camera_mounts'].items():
        z=mount[2]+(m.get('fork_lift_m',0) if name=='camera2' else 0)
        forward,lateral,up=bx-mount[0],by-mount[1],marker[2]+m.get('pallet_z_m',0)-z
        pitch=m.get('camera_pitch_rad',0)
        # The model's positive pitch rotates camera forward downward.
        optical_forward=math.cos(pitch)*forward-math.sin(pitch)*up
        optical_up=math.sin(pitch)*forward+math.cos(pitch)*up
        hangle=math.atan2(lateral,optical_forward)
        vangle=math.atan2(optical_up,optical_forward)
        results[name]=dict(forward_range_m=optical_forward,
                           marker_center_in_geometric_fov=(optical_forward>0 and abs(hangle)<=hfov/2 and abs(vangle)<=vfov/2),
                           runtime_visibility_verified=False)
    return results


def review_candidates(profile, source, start=None, calibration=None, session_id=None):
    """Evaluate both candidates against the same grid and inflation as ROS."""
    grid,factor=prepare_grid(source,profile['max_cells'],allow_unknown=profile['allow_unknown'])
    radius=profile['robot_radius_m']+grid.resolution/math.sqrt(2)
    cfg=Config(robot_radius=radius,tolerance=1e-4)
    engine=MDPPlanner(grid,cfg)
    frame=profile['frame_id']
    if frame not in ('world','map'):
        raise ValueError('Candidate frame must be world or map')
    transform=None
    if frame=='world' and calibration is not None:
        if (calibration.get('status')!='verified_local_two_position_samples' or
                not session_id or calibration.get('session_id')!=session_id):
            raise ValueError('A checked transform from the current map session is required')
        transform=pose3(calibration['map_from_world'])
    report=dict(frame_id=profile['frame_id'],map_alignment_verified=profile['map_alignment_verified'],
                source_shape=[source.width,source.height],source_resolution_m=source.resolution,
                source_unknown_cells=sum(v==-1 for row in source.rows for v in row),
                pooling_factor=factor,planning_shape=[grid.width,grid.height],
                planning_resolution_m=grid.resolution,effective_radius_m=radius,
                usable_center_cells=len(engine.states),start_pose_supplied=start is not None,
                start_pose_frame='map',map_frame='map',frame_transform_supplied=transform is not None,
                selected_goal=None,candidates=[])
    for candidate in profile['candidates']:
        pose=candidate['pose']
        if len(pose)!=3 or not all(math.isfinite(v) for v in pose):
            raise ValueError('Candidate pose must contain finite x, y, yaw')
        result=dict(name=candidate['name'],pose=pose,
                    conditional_geometry=geometric_review(profile,candidate,grid.resolution),
                    conditional_camera_geometry=camera_review(profile,candidate),
                    raw_clearances_m=None,route_status='not_tested')
        mapped=tuple(pose) if frame=='map' else compose(transform,pose) if transform is not None else None
        result['pose_map']=mapped
        blockers=[]
        if not profile['map_alignment_verified']:blockers.append('map_frame_alignment_unverified')
        if not profile['docking_standoff_verified']:blockers.append('docking_standoff_unverified')
        if not candidate['aruco_visibility_verified']:blockers.append('aruco_visibility_unverified')
        geometry=result['conditional_geometry']
        if not geometry['circle_clear']:blockers.append('conditional_pallet_circle_clearance_failed')
        if geometry['would_start_insertion']:blockers.append('conditional_fork_tip_past_entry')
        if not geometry['approach_yaw_matches']:blockers.append('entry_heading_mismatch')
        if mapped is None:
            blockers.append('current_session_world_map_transform_required')
            result.update(blockers=blockers,ready_for_acceptance_test=False)
            report['candidates'].append(result)
            continue
        result['raw_clearances_m']=source_clearances(source,mapped)
        try:
            raw_cell=source.world_to_cell(*mapped[:2]);cell=grid.world_to_cell(*mapped[:2])
            result.update(raw_cell=raw_cell,raw_cell_value=source.rows[raw_cell[1]][raw_cell[0]],
                          planning_cell=cell,planning_cell_value=grid.rows[cell[1]][cell[0]],
                          planning_cell_blocked=cell in engine.blocked)
            if cell in engine.blocked:blockers.append('goal_blocked_after_inflation')
            if start is not None:
                start_cell=grid.world_to_cell(*start[:2])
                mdp=engine.plan(start_cell,cell)
                astar=AStarPlanner(grid,cfg).plan(start_cell,cell)
                result.update(route_status=mdp.status,astar_status=astar.status)
                if mdp.status!='success' or astar.status!='success':blockers.append('route_not_available')
            else:blockers.append('robot_start_not_supplied')
        except ValueError:
            blockers.append('start_or_goal_outside_map')
        result.update(blockers=blockers,ready_for_acceptance_test=not blockers)
        report['candidates'].append(result)
    return report
