#!/usr/bin/env python3
"""Conditional review of the team's saved 10x10 map; never create a motion plan."""
import argparse
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/mdp_keran'))
from audit_saved_maps import load_map
from mdp_keran.geometry import compose, inverse, transport_targets
from mdp_keran.scene_goal_delivery import default_profiles, route_preview
from mdp_keran.transport import obstacle_polygons, overlay_polygons, parking_preview
from mdp_keran.spatial_review import disk_contacts,scene_sweep


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map-dir', type=Path, default=ROOT/'maps/large_room_20261117')
    parser.add_argument('--output', type=Path, default=ROOT/'evidence/large_room_transport_20261118')
    options = parser.parse_args()
    options.output.mkdir(parents=True, exist_ok=True)
    directory = options.map_dir
    expected = {}
    for line in (directory/'SHA256SUMS.txt').read_text().splitlines():
        sha, name = line.split(None, 1); expected[name.strip()] = sha
    for name, sha in expected.items():
        assert hashlib.sha256((directory/name).read_bytes()).hexdigest() == sha, name
    source = load_map(directory/'forklift_large_room_latest.yaml')
    scene = json.loads((ROOT/'src/mdp_keran/config/large_room_transport.json').read_text())
    observations = [((-2.999240,-2.786220,1.525530),(-.048,.243,1.505)),
                    ((-2.995120,-2.695220,1.525530),(-.043,.334,1.502))]
    fits = [compose(mapped, inverse(world)) for world, mapped in observations]
    transform = (sum(p[0] for p in fits)/2, sum(p[1] for p in fits)/2,
                 math.atan2(sum(math.sin(p[2]) for p in fits),sum(math.cos(p[2]) for p in fits)))
    grid = overlay_polygons(source, obstacle_polygons(scene, transform))
    offset = (.673913,0.,0.)
    targets = transport_targets(scene['pallet_destination_world'], offset, transform,
                                withdrawal_distance=scene['withdrawal_reference_distance_m'])
    goal = targets['map_candidates']['placement_base']
    pickup = compose(compose(transform,scene['pickup_pallet_world']),inverse(offset))
    approach = compose(transform,(-3.,-3.,0.))
    contacts = {}
    for label, pose, radius in [('B_loaded',goal,1.16),('B_unloaded',goal,1.03)]:
        check = disk_contacts(grid,pose,radius)
        contacts[label] = dict(clear=check['clear'],outside_map=check['outside_map'],
                               blocker_counts=dict(Counter(p['category'] for p in check['blocked_cells'])))
    counts = Counter(v for row in source.rows for v in row)
    profiles=default_profiles();unloaded=profiles['profiles']['unloaded']
    obstacles={str(i):p for i,p in enumerate(obstacle_polygons(scene,(0.,0.,0.),placed=True))}
    px,py,_=scene['parking_reserve_world']
    parking_turn=scene_sweep([(px,py,k*math.pi/2) for k in range(5)],
                             unloaded['hull_xy_m'],obstacles,unloaded['engineering_allowance_m'])
    report = dict(schema_version=1, scene=scene, map_source_sha256=expected,
        source_shape=[source.width,source.height],resolution_m=source.resolution,
        occupancy_counts={str(k):v for k,v in counts.items()},
        unknown_fraction=counts[-1]/(source.width*source.height),
        registration=dict(status='provisional_only',estimated_map_from_world=transform,
            observations=observations,baseline_m=math.dist(observations[0][0][:2],observations[1][0][:2]),
            simultaneous=False,timestamps_available=False,passes_runtime_registration=False),
        reference_carried_in_base=offset,carried_pose_source='historical_reference_not_current_measurement',
        reference_vehicle_placement_world=targets['world']['placement_base'],
        reference_vehicle_placement_map=goal,endpoint_contacts=contacts,
        conditional_routes=dict(
            unloaded_preapproach=route_preview(grid,observations[-1][1],approach,1.03,'astar'),
            loaded_to_B=route_preview(grid,pickup,goal,1.16,'astar')),
        parking_reserve=parking_preview(source,transform,scene,offset),
        parking_reference_scene_full_turn=parking_turn,
        source_map_unchanged=True, low_obstacle_added_to_derived_map=True,
        authorizes_motion=False,runtime_goal_selected=None,
        actual_placement_loaded_physics_and_parking_accepted=False)
    (options.output/'map_review.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Circle,Polygon
    fig,ax=plt.subplots(figsize=(8,8))
    # This saved map has zero origin yaw, as verified by its metadata.
    image=[[0 if v==-1 else 1 if v==0 else 2 for v in row] for row in source.rows]
    ax.imshow(image,origin='lower',extent=[source.origin[0],source.origin[0]+source.width*source.resolution,
        source.origin[1],source.origin[1]+source.height*source.resolution],cmap=ListedColormap(['#a3a3a3','#fafafa','#202020']))
    for polygon in obstacle_polygons(scene,transform):ax.add_patch(Polygon(polygon,color='orange',alpha=.7))
    for label,point,color in [('Pallet B',compose(transform,scene['pallet_destination_world']),'green'),
                              ('Vehicle placement (reference)',goal,'red'),('Pickup base (reference)',pickup,'blue')]:
        ax.plot(point[0],point[1],'o',color=color,label=label)
    ax.add_patch(Circle(goal[:2],1.16,fill=False,color='red'))
    park=report['parking_reserve']
    if park.get('pose_map'):
        p=park['pose_map'];ax.plot(p[0],p[1],'s',color='purple',label='Parking reserve (route blocked)')
    ax.set(xlabel='map x (m)',ylabel='map y (m)',title='10x10 saved map — provisional alignment, no motion approval')
    ax.legend(loc='lower right',fontsize=8)
    ax.set_aspect('equal');fig.tight_layout();fig.savefig(options.output/'map_review.png',dpi=160);plt.close(fig)
    print(json.dumps({k:report[k] for k in ('source_shape','unknown_fraction','registration','reference_vehicle_placement_world','endpoint_contacts')},indent=2))
    print('Routes:',{k:(v['status'],v['clear']) for k,v in report['conditional_routes'].items()})
    print('Parking:',park['status'],park.get('pose_world'))


if __name__=='__main__':main()
