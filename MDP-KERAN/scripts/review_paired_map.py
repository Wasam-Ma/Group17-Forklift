#!/usr/bin/env python3
"""Verify a frozen paired map and conditional routes without importing ROS."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/mdp_keran'))
from audit_saved_maps import load_map
from mdp_keran.core import Config, MDPPlanner
from mdp_keran.astar import AStarPlanner
from mdp_keran.geometry import compose, inverse, transport_targets, footprint_radius
from mdp_keran.map_adapter import prepare_grid
from mdp_keran.spatial_review import (snapshot_evidence, disk_contacts, rectangle,
                                    polygon_at, polygon_distance, sweep_clearance, scene_sweep,
                                    planning_contacts, differential_drive_compatible)


def load_inputs(directory, profile):
    if set(profile['source_files_sha256']) != {'snapshot.json', 'session.json', 'map.pgm', 'map.yaml'}:
        raise ValueError('All four capture inputs must be pinned')
    for name, digest in profile['source_files_sha256'].items():
        if name not in ('snapshot.json', 'session.json', 'map.pgm', 'map.yaml'):
            raise ValueError('Unexpected pinned input filename')
        if hashlib.sha256((directory/name).read_bytes()).hexdigest() != digest:
            raise ValueError('Pinned capture file changed: '+name)
    snapshot = json.loads((directory/'snapshot.json').read_text())
    session = json.loads((directory/'session.json').read_text())
    grid, evidence = snapshot_evidence(snapshot, session)
    if evidence['source_grid_sha256'] != profile['source_grid_sha256']:
        raise ValueError('Review profile is pinned to a different map revision')
    for name, digest in session['saved_files_sha256'].items():
        if name not in ('map.pgm', 'map.yaml'):
            raise ValueError('Unexpected saved map filename')
        if hashlib.sha256((directory/name).read_bytes()).hexdigest() != digest:
            raise ValueError('Saved map hash mismatch: '+name)
    image_grid = load_map(directory/'map.yaml')
    if (image_grid.rows != grid.rows or image_grid.resolution != grid.resolution or
            image_grid.origin != grid.origin or image_grid.origin_yaw != grid.origin_yaw):
        raise ValueError('PGM/YAML and snapshot grids do not match exactly')
    evidence['saved_image_matches_snapshot'] = True
    evidence['saved_files_sha256'] = session['saved_files_sha256']
    evidence['capture_utc'] = session['capture_utc']
    evidence['map_pose_time_gap_s'] = (snapshot['pose_stamp_ns']-snapshot['map_stamp_ns'])/1e9
    evidence['stationary_capture'] = session['checks'].get('stationary world/map pairing', False)
    evidence['second_independent_pair_available'] = False
    evidence['pinned_capture_files_verified'] = sorted(profile['source_files_sha256'])
    return grid, snapshot, evidence


def reference_obstacles(profile):
    """Conditional closed-room superset; live scene revision is not attested."""
    scene = dict(front_wall=rectangle(2.95, -3.05, .10, 6.10),
                 side_wall=rectangle(-3.05, 2.95, 6.10, .10),
                 rear_wall=rectangle(-3.05, -3.05, .10, 6.10),
                 back_wall=rectangle(-3.05, -3.05, 6.10, .10),
                 low_box=rectangle(1.85, .85, .30, .30))
    px, py, yaw = profile['pallet_pickup_world']
    length, width = profile['pallet_size_xy_m']
    pickup = polygon_at(rectangle(-length/2, -width/2, length, width), (px, py, yaw))
    return scene, pickup


def exact_waypoints(result, target):
    points = list(result.waypoints)
    if points and math.dist(points[-1], target[:2]) > 1e-9:
        points.append(tuple(target[:2]))
    return points


def ideal_controller_poses(start, points, final_yaw):
    """A rotate/straight diagnostic, not a replay of the live follower."""
    poses = [tuple(start)]
    for x, y in points:
        a = poses[-1]
        if math.dist(a[:2], (x, y)) <= 1e-12:
            continue
        yaw = math.atan2(y-a[1], x-a[0])
        poses.extend([(a[0], a[1], yaw), (x, y, yaw)])
    poses.append((*poses[-1][:2], final_yaw))
    return poses


def build_report(directory, profile):
    grid, snapshot, evidence = load_inputs(directory, profile)
    transform = evidence['map_from_world_snapshot']
    profiles = json.loads((ROOT/'src/mdp_keran/config/footprint_profiles.json').read_text())['profiles']
    import yaml
    params = yaml.safe_load((ROOT/'src/mdp_keran/config/planner.yaml').read_text())['mdp_planner']['ros__parameters']
    if params['allow_unknown'] or profile['allow_unknown']:
        raise ValueError('This review requires the unchanged unknown-blocked policy')
    world = {c['name']: c['pose'] for c in profile['predocking_candidates_world']}
    targets = transport_targets(profile['pallet_target_world'], profile['carried_pallet_in_base'], transform,
                                profile['preplacement_distance_m'], profile['withdrawal_distance_m'])
    world.update(targets['world'])
    world['pickup_loaded'] = compose(profile['pallet_pickup_world'], inverse(profile['carried_pallet_in_base']))
    world['current_base'] = snapshot['operator_world_base_xy_yaw']
    poses = {name: compose(transform, p) for name, p in world.items()}
    poses['current_base'] = snapshot['map_base_xy_yaw']
    planning, factor = prepare_grid(grid, params['max_cells'], params['occupied_threshold'], False)
    scene, pickup = reference_obstacles(profile)
    engine_pairs, planner_summaries = {}, {}
    for name, footprint in profiles.items():
        radius = footprint_radius(footprint)['navigation_radius_m']
        cfg = Config(**{k: params[k] for k in ('discount', 'intended_probability', 'unknown_cost',
                     'proximity_cost', 'proximity_radius', 'tolerance', 'max_iterations', 'occupied_threshold')},
                     robot_radius=radius+planning.resolution/math.sqrt(2))
        started = time.perf_counter()
        mdp, astar = MDPPlanner(planning, cfg), AStarPlanner(planning, cfg)
        engine_pairs[name] = mdp, astar
        planner_summaries[name] = dict(navigation_radius_m=radius, effective_radius_m=cfg.robot_radius,
                                      usable_center_cells=len(mdp.states),
                                      engine_construction_seconds=time.perf_counter()-started,
                                      pose_blocked={key: planning.world_to_cell(*p[:2]) in mdp.blocked
                                                    for key, p in poses.items()})
        planner_summaries[name]['pose_blocker_details'] = {
            key: planning_contacts(grid, planning, factor, p, cfg.robot_radius, cfg.occupied_threshold)
            for key, p in poses.items()}
        assert all(row['blocked'] == planner_summaries[name]['pose_blocked'][key]
                   for key, row in planner_summaries[name]['pose_blocker_details'].items())
    print('Verified hashes/transform; built unchanged production planning masks.', flush=True)
    routes = []
    pairs = [('current_base', c['name'], 'unloaded') for c in profile['predocking_candidates_world']]
    pairs += [('pickup_loaded', 'preplacement_base', 'loaded'),
              ('preplacement_base', 'placement_base', 'loaded'),
              ('placement_base', 'after_reverse_withdrawal_base', 'unloaded')]
    for start, end, load in pairs:
        mdp, astar = engine_pairs[load]
        item = dict(start=start, goal=end, load=load, approved=False, algorithms={})
        for algorithm, engine in [('mdp', mdp), ('astar', astar)]:
            clock = time.perf_counter()
            result = engine.plan(planning.world_to_cell(*poses[start][:2]), planning.world_to_cell(*poses[end][:2]))
            points = exact_waypoints(result, poses[end])
            row = dict(status=result.status, solve_seconds=time.perf_counter()-clock,
                       iterations=result.iterations, waypoints_map=points)
            if result.status == 'success':
                # Include the exact robot-to-first-center connector and final endpoint.
                centerline = [poses[start][:2]]+points
                row['continuous_circle_map'] = sweep_clearance(grid, [(*p, 0) for p in centerline],
                                                                [(0, 0)], profiles[load]['navigation_radius_m'])
                ideal = ideal_controller_poses(poses[start], points, poses[end][2])
                row['ideal_motion_kinematics'] = differential_drive_compatible(ideal)
                world_ideal = [compose(inverse(transform), p) for p in ideal]
                obstacles = dict(scene)
                if load == 'unloaded' and start == 'current_base':
                    obstacles['pickup_pallet_solid_envelope'] = pickup
                row['reference_scene_ideal_polygon'] = scene_sweep(world_ideal, profiles[load]['hull_xy_m'],
                                                                 obstacles, profiles[load]['engineering_allowance_m'])
                circle_distances = {key: min(polygon_distance([a, b], obstacle)
                                             for a, b in zip([world[start][:2]]+[compose(inverse(transform), (*p, 0))[:2] for p in points],
                                                             [compose(inverse(transform), (*p, 0))[:2] for p in points]))
                                    for key, obstacle in obstacles.items()}
                row['reference_scene_circle_planning_gaps_m'] = {key: d-mdp.config.robot_radius
                                                                for key, d in circle_distances.items()}
            item['algorithms'][algorithm] = row
        routes.append(item)
    print('Finished MDP/A* routes; checking continuous sweeps and turning.', flush=True)
    candidates = []
    entry = profile['pallet_pickup_world'][0]-profile['pallet_size_xy_m'][0]/2
    for candidate in profile['predocking_candidates_world']:
        name = candidate['name']
        gap = entry-world[name][0]-profile['fork_tip_forward_m']
        candidates.append(dict(name=name, world_pose=world[name], conditional_map_pose=poses[name],
                               fork_tip_gap_m=gap, would_start_insertion=gap < 0,
                               actual_marker_visibility_verified=False, selected=False,
                               pallet_circle_gap_in_production_m=polygon_distance([world[name][:2]], pickup)
                               -planner_summaries['unloaded']['effective_radius_m']))
    static, turns = {}, {}
    for name in ['current_base', 'predocking_020m_gap', 'pickup_loaded', 'preplacement_base',
                 'placement_base', 'after_reverse_withdrawal_base']:
        load = 'loaded' if name in ('pickup_loaded', 'preplacement_base', 'placement_base') else 'unloaded'
        footprint = profiles[load]
        static[name] = dict(load=load, raw_disk=disk_contacts(grid, poses[name], footprint['navigation_radius_m']),
                            fixed_heading_polygon=sweep_clearance(grid, [poses[name]], footprint['hull_xy_m'],
                                                                  footprint['engineering_allowance_m']))
        p = poses[name]
        full_turn = [(*p[:2], p[2]+i*math.pi/2) for i in range(5)]
        turns[name] = dict(load=load, map_polygon_full_turn=sweep_clearance(grid, full_turn,
                              footprint['hull_xy_m'], footprint['engineering_allowance_m']),
                           map_circle_all_yaw=static[name]['raw_disk'])
        obstacles = dict(scene)
        if name in ('current_base', 'predocking_020m_gap'):
            obstacles['pickup_pallet_solid_envelope'] = pickup
        if name == 'after_reverse_withdrawal_base':
            length, width = profile['pallet_size_xy_m']
            obstacles['deposited_pallet_solid_envelope'] = polygon_at(rectangle(-length/2, -width/2, length, width),
                                                                    profile['pallet_target_world'])
        turns[name]['reference_scene_full_turn'] = scene_sweep([compose(inverse(transform), v) for v in full_turn],
                            footprint['hull_xy_m'], obstacles, footprint['engineering_allowance_m'])
    strokes = {}
    for name, start, end, load in [('loaded_transport_direct_diagnostic', 'pickup_loaded', 'preplacement_base', 'loaded'),
                                  ('placement_approach', 'preplacement_base', 'placement_base', 'loaded'),
                                  ('reverse_withdrawal', 'placement_base', 'after_reverse_withdrawal_base', 'unloaded')]:
        footprint = profiles[load]
        segment = [poses[start], poses[end]]
        strokes[name] = dict(start=start, end=end, load=load,
                            kinematics=differential_drive_compatible(segment),
                            motion_approved=False,
                            polygon_map=sweep_clearance(grid, segment, footprint['hull_xy_m'], footprint['engineering_allowance_m']),
                            circle_map=sweep_clearance(grid, segment, [(0, 0)], footprint['navigation_radius_m']),
                            reference_scene=scene_sweep([world[start], world[end]], footprint['hull_xy_m'], scene,
                                                        footprint['engineering_allowance_m']))
    # A diagonal fixed-yaw sweep permits lateral motion. Also inspect a
    # differential-drive-compatible sequence with turns at both endpoints.
    start, end = 'pickup_loaded', 'preplacement_base'
    sequence = ideal_controller_poses(poses[start], [poses[end][:2]], poses[end][2])
    footprint = profiles['loaded']
    strokes['loaded_transport_rotate_straight_rotate_diagnostic'] = dict(
        start=start, end=end, load='loaded', poses_map=sequence,
        kinematics=differential_drive_compatible(sequence), motion_approved=False,
        scope='candidate motion geometry; production planner rejects its endpoint',
        polygon_map=sweep_clearance(grid, sequence, footprint['hull_xy_m'], footprint['engineering_allowance_m']),
        reference_scene=scene_sweep([compose(inverse(transform), p) for p in sequence],
                                   footprint['hull_xy_m'], scene, footprint['engineering_allowance_m']))
    withdrawal = strokes['reverse_withdrawal']
    withdrawal.update(fork_tip_gap_after_withdrawal_m=profile['withdrawal_distance_m']+profile['carried_pallet_in_base'][0]
                      -profile['fork_tip_forward_m']-profile['pallet_size_xy_m'][0]/2,
                      fork_pallet_overlap_initially_expected=True,
                      fork_pocket_3d_clearance_verified=False,
                      turn_before_fork_clear_approved=False,
                      current_follower_reverse_supported=False,
                      requires_dedicated_reverse_stage=True,
                      deposited_pallet_in_reference_scene_sweep=False)
    # Removing four cells is a diagnostic in a detached in-memory grid only.
    # The saved map, production planner and unknown policy remain unchanged.
    four = [c for c in static['after_reverse_withdrawal_base']['raw_disk']['blocked_cells'] if c['category'] == 'unknown']
    rows = [list(row) for row in grid.rows]
    for c in four:
        x, y = c['cell']; rows[y][x] = 0
    from mdp_keran.core import GridMap
    diagnostic_grid = GridMap(rows, grid.resolution, grid.origin, grid.origin_yaw)
    pooled, _ = prepare_grid(diagnostic_grid, params['max_cells'], params['occupied_threshold'], False)
    counterfactual = dict(scope='four-cell sensitivity in memory only; not a repaired or approved map',
                          unknown_cells=list(c['cell'] for c in four), poses_blocked={}, remaining_blocker_details={})
    for load in ('unloaded', 'loaded'):
        cfg = engine_pairs[load][0].config
        engine = MDPPlanner(pooled, cfg)
        counterfactual['poses_blocked'][load] = {name: pooled.world_to_cell(*poses[name][:2]) in engine.blocked
                                                for name in ('preplacement_base', 'placement_base', 'after_reverse_withdrawal_base')}
        counterfactual['remaining_blocker_details'][load] = {
            name: planning_contacts(diagnostic_grid, pooled, factor, poses[name], cfg.robot_radius)
            for name in ('preplacement_base', 'placement_base', 'after_reverse_withdrawal_base')}
    counterfactual['source_unknown_values_preserved'] = all(grid.rows[c['cell'][1]][c['cell'][0]] == -1 for c in four)
    length, width = profile['pallet_size_xy_m']
    pallet_hull = rectangle(-length/2, -width/2, length, width)
    deposited_pallet = dict(
        map_pose=compose(transform, profile['pallet_target_world']),
        map_footprint=sweep_clearance(grid, [compose(transform, profile['pallet_target_world'])], pallet_hull, .1),
        reference_scene=scene_sweep([profile['pallet_target_world']], pallet_hull, scene, .1),
        support_surface_and_fork_pockets_3d_verified=False, placement_approved=False)
    return dict(schema_version=1, scope='conditional_offline_review_no_motion',
                source_commit=profile['source_commit'], evidence=evidence,
                map_shape=[grid.width, grid.height], map_resolution_m=grid.resolution,
                map_origin=[*grid.origin, grid.origin_yaw],
                map_counts={name: sum(test(v) for row in grid.rows for v in row) for name, test in
                            [('free', lambda v: v == 0), ('occupied', lambda v: v >= 65), ('unknown', lambda v: v == -1)]},
                planner_parameters=params, pooling_factor=factor, planning_resolution_m=planning.resolution,
                planner_profiles=planner_summaries, world_poses=world, conditional_map_poses=poses,
                predocking_candidates=candidates, routes=routes, static_poses=static, turns=turns, strokes=strokes,
                four_unknown_sensitivity=counterfactual, deposited_pallet=deposited_pallet,
                selected_goal=None, autonomous_motion_approved=False,
                blockers=['independent_world_map_pair_missing', 'capture_fusion_not_ready',
                          'reference_scene_and_low_obstacles_unverified', 'marker_capture_and_physical_docking_unverified',
                          'loaded_preplacement_blocked_by_production_planner', 'withdrawal_turn_intersects_unknown',
                          'current_path_follower_is_forward_only',
                          '3d_placement_and_fork_withdrawal_unverified', 'point_b_sensing_team_decision_pending'])


def figures(report, grid, output):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.patches import Circle, Polygon
    from matplotlib.transforms import Affine2D
    import numpy as np
    profiles = json.loads((ROOT/'src/mdp_keran/config/footprint_profiles.json').read_text())['profiles']
    t = Affine2D().rotate(grid.origin_yaw).translate(*grid.origin)
    def background(ax):
        values = [[0 if v == -1 else 2 if v >= 65 else 1 for v in row] for row in grid.rows]
        ax.imshow(values, origin='lower', extent=(0, grid.width*grid.resolution, 0, grid.height*grid.resolution),
                  transform=t+ax.transData, cmap=ListedColormap(['#a7b0bb', '#ffffff', '#17232d']), vmin=0, vmax=2)
        ax.set(xlabel='map x (m)', ylabel='map y (m)', aspect='equal')
    fig, axes = plt.subplots(1, 2, figsize=(13, 6))
    colors = {'unloaded': '#2572b5', 'loaded': '#d77820'}
    labels = {
        'current_base': ('Start', (-45, 22)),
        'predocking_020m_gap': ('Pre-dock', (10, -25)),
        'preplacement_base': ('Pre-place', (-55, 28)),
        'placement_base': ('Place', (14, 8)),
        'after_reverse_withdrawal_base': ('Withdrawn', (-30, -25)),
        'pickup_loaded': ('Loaded start', (12, 18)),
    }
    for ax, load in zip(axes, ('unloaded', 'loaded')):
        background(ax)
        for route in report['routes']:
            if route['load'] != load or route['goal'].startswith('historical'):
                continue
            for algorithm, style in [('mdp', '-'), ('astar', '--')]:
                points = route['algorithms'][algorithm]['waypoints_map']
                if points:
                    points = [report['conditional_map_poses'][route['start']][:2]]+points
                    gap = '20 cm gap' if route['goal'] == 'predocking_020m_gap' else '25 cm gap'
                    x, y = zip(*points);ax.plot(x, y, style, label=algorithm.upper()+' / '+gap, lw=1.8)
        names = ('current_base', 'predocking_020m_gap') if load == 'unloaded' else (
            'pickup_loaded', 'preplacement_base', 'placement_base', 'after_reverse_withdrawal_base')
        for name in names:
            p = report['conditional_map_poses'][name]
            blocked = report['planner_profiles'][load]['pose_blocked'][name]
            ax.scatter(*p[:2], s=32, color='#b93535' if blocked else colors[load], marker='x' if blocked else 'o')
            label, offset = labels[name]
            ax.annotate(label, p[:2], xytext=offset, textcoords='offset points', fontsize=8,
                        arrowprops={'arrowstyle':'-', 'lw':.5})
        if load == 'loaded':
            ax.text(.04, .95, 'MDP / A*: pre-placement goal blocked\nNo loaded planner route accepted',
                    transform=ax.transAxes, va='top', color='#a62525', fontsize=9,
                    bbox={'facecolor':'white', 'alpha':.9, 'edgecolor':'none'})
        ax.set(xlim=(-3.2, 3.2), ylim=(-3.2, 3.2), title=load+': frozen map; unknown blocked')
        if ax.get_legend_handles_labels()[0]:ax.legend(fontsize=8, loc='upper left')
    fig.suptitle('Conditional paired-map planning | world/map pairing NOT verified | NO MOTION')
    fig.tight_layout();fig.savefig(output/'paired_routes.png', dpi=180);plt.close(fig)
    fig, ax = plt.subplots(figsize=(8, 7));background(ax)
    start = report['conditional_map_poses']['placement_base'];end = report['conditional_map_poses']['after_reverse_withdrawal_base']
    hull = profiles['unloaded']['hull_xy_m']
    for p, label in [(start, 'placement / start withdrawing'), (end, 'withdrawn / yaw unchanged')]:
        ax.add_patch(Polygon(polygon_at(hull, p), fill=False, edgecolor='#2572b5', lw=2))
        ax.add_patch(Circle(p[:2], 1.03, fill=False, linestyle='--', edgecolor='#b93535'))
        ax.annotate(label, p[:2], xytext=(5, 8), textcoords='offset points', fontsize=8)
    ax.plot([start[0], end[0]], [start[1], end[1]], color='#2572b5', lw=2)
    offsets = {(21, 28):(-65, 8), (22, 29):(-65, 24), (24, 24):(20, -24), (25, 25):(20, 0)}
    for cell in report['static_poses']['after_reverse_withdrawal_base']['raw_disk']['blocked_cells']:
        if cell['category'] == 'unknown':
            ax.add_patch(Polygon(cell['corners_map'], facecolor='#e62e2e', edgecolor='#e62e2e'))
            mid=np.mean(cell['corners_map'], axis=0)
            ax.annotate(str(cell['cell']), mid, xytext=offsets[tuple(cell['cell'])], textcoords='offset points',
                        fontsize=8, arrowprops={'arrowstyle':'-', 'lw':.6})
    for cell in report['four_unknown_sensitivity']['remaining_blocker_details']['unloaded']['after_reverse_withdrawal_base']['source_blockers']:
        x, y = cell['cell'];r = grid.resolution
        corners = polygon_at(rectangle(x*r, y*r, r, r), (*grid.origin, grid.origin_yaw))
        ax.add_patch(Polygon(corners, facecolor='#ed9b30', edgecolor='#ed9b30'))
        ax.annotate('Additional pooled blocker '+str(cell['cell']), np.mean(corners, axis=0),
                    xytext=(25, -55), textcoords='offset points', fontsize=8,
                    arrowprops={'arrowstyle':'-', 'lw':.6})
    ax.set(xlim=(-2.6, .7), ylim=(-2.6, .4), title='Withdrawal: four disk contacts plus a pooling blocker\nFixed-yaw hull outlined in blue; 1.03 m circle dashed in red')
    fig.tight_layout();fig.savefig(output/'withdrawal_unknown_cells.png', dpi=180);plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--profile', type=Path, default=ROOT/'src/mdp_keran/config/paired_map_review.json')
    parser.add_argument('--map-directory', type=Path)
    parser.add_argument('--output', type=Path, default=ROOT/'evidence/paired_map_20261113')
    args = parser.parse_args()
    profile = json.loads(args.profile.read_text())
    directory = args.map_directory or ROOT/profile['map_directory']
    report = build_report(directory, profile)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/'review.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
    grid = load_map(directory/'map.yaml');figures(report, grid, args.output)
    print(json.dumps(dict(selected_goal=report['selected_goal'], autonomous_motion_approved=False,
                         routes=[dict(start=r['start'], goal=r['goal'], statuses={k: v['status'] for k, v in r['algorithms'].items()}) for r in report['routes']],
                         blockers=report['blockers']), indent=2))


if __name__ == '__main__':
    main()
