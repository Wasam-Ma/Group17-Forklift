"""Map-bound pallet placement goals and conditional parking previews.

All outputs are previews. Motion requires a fresh request, current sensors and
an explicit confirmation for that run in the ROS transport adapter.
"""
import argparse
import hashlib
import json
import math
from pathlib import Path

from .core import GridMap
from .geometry import compose, inverse, pose3, transport_targets
from .scene_goal_delivery import (captured_grid, source_map_digest,
                                  measured_load_radius, route_preview,
                                  default_profiles, packaged_json)
from .scene_waypoints import validate_frame_pairs
from .spatial_review import rectangle, polygon_at, polygon_distance, bounds


TRANSPORT_STATES = ('TRANSPORT', 'TRANSPORT_REQUESTED')


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                    allow_nan=False).encode()).hexdigest()


def ready_request(value, run_id):
    """Match the published pickup_handoff request; lifted is not retention proof."""
    return (isinstance(value, dict) and bool(run_id) and value.get('run_id') == run_id
            and value.get('ready') is True and value.get('inserted') is True
            and value.get('lifted') is True and value.get('state') == 'TRANSPORT_REQUESTED'
            and value.get('required_footprint_profile') == 'loaded'
            and value.get('destination') == 'B'
            and isinstance(value.get('lift_target_m'), (int, float))
            and not isinstance(value.get('lift_target_m'), bool)
            and math.isfinite(value['lift_target_m']) and .02 < value['lift_target_m'] <= .4)


def confirmation_matches(value, run_id, plan_id, now_ns):
    if not isinstance(value, dict):
        return False
    stamp = value.get('stamp_ns')
    return (value.get('run_id') == run_id and value.get('plan_id') == plan_id
            and value.get('actual_load_confirmed') is True
            and isinstance(stamp, int) and not isinstance(stamp, bool)
            and stamp > 0 and 0 <= now_ns-stamp <= 2_000_000_000)


def obstacle_polygons(scene, map_from_world, placed=False):
    polygons = []
    for obstacle in scene['collision_boxes_world']:
        length, width = obstacle['size_xy_m']
        if any(isinstance(v, bool) or not math.isfinite(v) or v <= 0
               for v in (length, width)):
            raise ValueError('Obstacle dimensions must be finite and positive')
        polygons.append(polygon_at(rectangle(-length/2, -width/2, length, width),
                                   compose(map_from_world, obstacle['pose_world_xy_yaw'])))
    if placed:
        length, width = scene['pallet_size_xy_m']
        polygons.append(polygon_at(rectangle(-length/2, -width/2, length, width),
                                   compose(map_from_world, scene['pallet_destination_world'])))
    return polygons


def overlay_polygons(source, polygons):
    """Add collision cells to a copy; never clear SLAM unknowns or obstacles."""
    rows = [list(row) for row in source.rows]
    parent = (*source.origin, source.origin_yaw)
    r = source.resolution
    for polygon in polygons:
        local = [compose(inverse(parent), (*point, 0.))[:2] for point in polygon]
        xmin, ymin, xmax, ymax = bounds(local)
        for j in range(max(0, math.floor(ymin/r)-1), min(source.height, math.ceil(ymax/r)+1)):
            for i in range(max(0, math.floor(xmin/r)-1), min(source.width, math.ceil(xmax/r)+1)):
                if polygon_distance(local, rectangle(i*r, j*r, r, r)) <= 1e-9:
                    rows[j][i] = 100
    return GridMap(rows, r, source.origin, source.origin_yaw)


def registered_map(record, registration, session_id):
    source = captured_grid(record)
    if not session_id or registration.get('session_id') != session_id:
        raise ValueError('Explicit current session_id must match registration')
    if registration.get('source_map_sha256') != source_map_digest(source):
        raise ValueError('Registration must bind this exact source map')
    pairs = registration['frame_pairs']
    calibration = validate_frame_pairs(pairs)
    if calibration['session_id'] != session_id:
        raise ValueError('Pose pairs belong to another session')
    if abs(record['stamp_ns']-pairs[-1]['map_stamp_ns']) > 5_000_000_000:
        raise ValueError('Map and final pose pair must be within 5 s')
    return source, calibration


def make_plan(inputs, profiles=None):
    """Recompute the exact placement base; never trust a caller's stored goal."""
    profiles = default_profiles() if profiles is None else profiles
    scene = inputs['scene']
    if scene.get('scene_id') != 'large_room_10x10':
        raise ValueError('Select the reviewed large_room_10x10 scene explicitly')
    run = inputs['run_id']
    if not isinstance(run, str) or not run.strip():
        raise ValueError('A nonempty pickup/docking run_id is required')
    if inputs.get('carried_pose_source') != 'measured_current_session':
        raise ValueError('Measure the current carried-pallet pose; no historical default')
    carried = pose3(inputs['carried_in_base'])
    source, calibration = registered_map(inputs['map_capture'], inputs['registration'],
                                         inputs['session_id'])
    transform = calibration['map_from_world']
    destination = pose3(scene['pallet_destination_world'])
    targets = transport_targets(destination, carried, transform,
                                withdrawal_distance=scene['withdrawal_reference_distance_m'])
    load = measured_load_radius(profiles, carried, scene['pallet_size_xy_m'])
    start = pose3(inputs.get('start_pose_map', inputs['registration']['frame_pairs'][-1]['map']))
    combined = overlay_polygons(source, obstacle_polygons(scene, transform))
    goal = targets['map_candidates']['placement_base']
    return dict(schema_version=1, plan_id=digest(inputs), run_id=run,
                session_id=inputs['session_id'], frame_id='map',
                source_map_sha256=source_map_digest(source),
                collision_map_sha256=source_map_digest(combined),
                map_stamp_ns=inputs['map_capture']['stamp_ns'], calibration=calibration,
                pallet_destination_world=destination, vehicle_goal_world=targets['world']['placement_base'],
                vehicle_goal_map=goal, preplacement_reference_world=targets['world']['preplacement_base'],
                withdrawal_reference_world=targets['world']['after_reverse_withdrawal_base'],
                loaded_geometry=load,
                route=route_preview(combined, start, goal, load['required_robot_radius_m'], 'astar'),
                actual_load_confirmed=False, authorizes_motion=False,
                parking_execution_enabled=False, placement_completed=False)


def parking_preview(source, transform, scene, carried, profiles=None):
    """Assess the reserved adjacent pose; never execute withdrawal or parking."""
    profiles = default_profiles() if profiles is None else profiles
    target = transport_targets(scene['pallet_destination_world'], carried, transform,
                               withdrawal_distance=scene['withdrawal_reference_distance_m'])
    start = target['map_candidates']['after_reverse_withdrawal_base']
    combined = overlay_polygons(source, obstacle_polygons(scene, transform, placed=True))
    radius = profiles['profiles']['unloaded']['navigation_radius_m']
    bx, by, _ = pose3(scene['pallet_destination_world'])
    world=pose3(scene.get('parking_reserve_world',(bx-2.,by,math.pi)))
    goal=compose(transform,world)
    route=route_preview(combined,start,goal,radius,'astar')
    endpoint=route_preview(combined,goal,goal,radius,'astar')
    return dict(status='conditional_candidate' if route['clear'] else 'reserved_world_pose_route_blocked',
                pose_world=world,pose_map=goal,route=route,endpoint_clear=endpoint['clear'],
                authorizes_motion=False,parking_execution_enabled=False,
                requires_confirmed_placement_lowering_and_complete_withdrawal=True)


def load_plan(path):
    inputs = json.loads(Path(path).read_text())
    return inputs, make_plan(inputs)


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--map', type=Path, required=True)
    parser.add_argument('--registration', type=Path, required=True)
    parser.add_argument('--session-id', required=True)
    parser.add_argument('--run-id', required=True)
    parser.add_argument('--carried-in-base', type=float, nargs=3, required=True)
    parser.add_argument('--start-map', type=float, nargs=3)
    parser.add_argument('--output', type=Path, required=True)
    options = parser.parse_args(args)
    inputs = dict(map_capture=json.loads(options.map.read_text()),
                  registration=json.loads(options.registration.read_text()),
                  session_id=options.session_id, run_id=options.run_id,
                  carried_in_base=options.carried_in_base,
                  carried_pose_source='measured_current_session',
                  scene=packaged_json('large_room_transport.json'))
    if options.start_map is not None:
        inputs['start_pose_map'] = options.start_map
    try:
        report = make_plan(inputs)
    except (ValueError, KeyError, TypeError) as error:
        parser.error(str(error))
    options.output.parent.mkdir(parents=True, exist_ok=True)
    options.output.write_text(json.dumps(inputs, indent=2, allow_nan=False)+'\n')
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == '__main__':
    main()
