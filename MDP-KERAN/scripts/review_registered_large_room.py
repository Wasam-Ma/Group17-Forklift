#!/usr/bin/env python3
"""Review actual registered SLAM with a historical peer load; never authorizes motion."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path
import sys

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/mdp_keran'))
from mdp_keran.geometry import compose,inverse,transport_targets
from mdp_keran.scene_goal_delivery import route_preview,measured_load_radius,default_profiles
from mdp_keran.transport import registered_map,overlay_polygons,obstacle_polygons,parking_preview
from mdp_keran.spatial_review import disk_contacts,scene_sweep,polygon_at,rectangle


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--capture-dir',type=Path,required=True)
    parser.add_argument('--peer-reference',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    options=parser.parse_args();options.output.mkdir(parents=True,exist_ok=True)
    capture=json.loads((options.capture_dir/'capture.json').read_text())
    registration=json.loads((options.capture_dir/'registration.json').read_text())
    source,calibration=registered_map(capture,registration,registration['session_id'])
    scene=json.loads((ROOT/'src/mdp_keran/config/large_room_transport.json').read_text())
    reference=json.loads(options.peer_reference.read_text())
    carried=reference['carried_in_forklift_model_xy_yaw']
    transform=calibration['map_from_world']
    targets=transport_targets(scene['pallet_destination_world'],carried,transform,
                               withdrawal_distance=scene['withdrawal_reference_distance_m'])
    load=measured_load_radius(default_profiles(),carried,scene['pallet_size_xy_m'])
    combined=overlay_polygons(source,obstacle_polygons(scene,transform))
    unloaded_map=overlay_polygons(combined,[polygon_at(rectangle(-.30,-.40,.60,.80),
                    compose(transform,scene['pickup_pallet_world']))])
    goal=targets['map_candidates']['placement_base']
    after_pickup=compose(compose(transform,scene['pickup_pallet_world']),inverse(carried))
    approach=compose(transform,(-3.,-3.,0.))
    counts=Counter(v for row in source.rows for v in row)
    contacts=disk_contacts(combined,goal,load['required_robot_radius_m'])
    scene_obstacles={str(i):p for i,p in enumerate(obstacle_polygons(scene,(0.,0.,0.)))}
    endpoint_scene=scene_sweep([targets['world']['placement_base']],[(0.,0.)],scene_obstacles,
                               load['required_robot_radius_m'])
    report=dict(schema_version=1,session_id=registration['session_id'],calibration=calibration,
        source_map_sha256=registration['source_map_sha256'],shape=[source.width,source.height],
        unknown_fraction=counts[-1]/(source.width*source.height),
        peer_carried_pose_source='unsynchronized_historical_stopped_reference',
        current_session_carried_pose_measured=False,loaded_geometry_reference=load,
        vehicle_placement_world=targets['world']['placement_base'],vehicle_placement_map=goal,
        B_endpoint=dict(clear=contacts['clear'],outside_map=contacts['outside_map'],
                        blockers=dict(Counter(c['category'] for c in contacts['blocked_cells']))),
        B_reference_physical_envelope=endpoint_scene,
        conditional_routes=dict(unloaded_preapproach=route_preview(unloaded_map,registration['frame_pairs'][-1]['map'],approach,1.03,'astar'),
                                loaded_after_pickup_to_B=route_preview(combined,after_pickup,goal,load['required_robot_radius_m'],'astar')),
        parking=parking_preview(source,transform,scene,carried),
        pickup_pallet_removed_assumption_for_loaded_preview=True,
        used_as_runtime_transport_plan=False,authorizes_motion=False,
        navigation_and_loaded_physics_accepted=False)
    (options.output/'registered_scene_review.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Circle,Polygon
    if abs(source.origin_yaw)>1e-9:raise ValueError('Plot requires zero map-origin yaw')
    fig,ax=plt.subplots(figsize=(8,8))
    image=[[0 if v==-1 else 1 if v==0 else 2 for v in row] for row in source.rows]
    ax.imshow(image,origin='lower',extent=[source.origin[0],source.origin[0]+source.width*source.resolution,
        source.origin[1],source.origin[1]+source.height*source.resolution],cmap=ListedColormap(['#aaa','#fafafa','#222']))
    for polygon in obstacle_polygons(scene,transform):ax.add_patch(Polygon(polygon,color='orange',alpha=.65))
    for i,pair in enumerate(registration['frame_pairs']):
        p=pair['map'];ax.plot(*p[:2],'bo',label='Exact-time stopped samples' if i==0 else None)
    ax.plot(goal[0],goal[1],'rx',label='B vehicle base (peer load reference)')
    ax.add_patch(Circle(goal[:2],load['required_robot_radius_m'],fill=False,color='red'))
    ax.arrow(goal[0],goal[1],.65*math.cos(goal[2]),.65*math.sin(goal[2]),head_width=.13,color='red')
    b=compose(transform,scene['pallet_destination_world']);ax.plot(*b[:2],'g*',label='Pallet B')
    p=report['parking']['pose_map'];ax.plot(*p[:2],'s',color='purple',label='Parking reserve (preview)')
    ax.set(xlabel='map x (m)',ylabel='map y (m)',title='New Gazebo session: local registration passed; loaded route unapproved')
    ax.legend(loc='upper left',fontsize=8);ax.set_aspect('equal');fig.tight_layout()
    fig.savefig(options.output/'registered_scene_review.png',dpi=160);plt.close(fig)
    print(json.dumps({k:report[k] for k in ('session_id','unknown_fraction','vehicle_placement_world','vehicle_placement_map','B_endpoint')},indent=2))
    print('Routes:',{k:(v['status'],v['clear']) for k,v in report['conditional_routes'].items()})
    print('Parking:',report['parking']['status'])


if __name__=='__main__':main()
