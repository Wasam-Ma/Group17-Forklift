#!/usr/bin/env python3
"""Frozen-map exploration and Point B coverage diagnostics; no ROS or motion."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import time
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'src/mdp_keran'))
from review_paired_map import load_inputs, reference_obstacles, ideal_controller_poses
from mdp_keran.core import Config
from mdp_keran.exploration import ExplorationConfig, select_exploration_goal, grid_key
from mdp_keran.geometry import select_radius, compose, inverse
from mdp_keran.spatial_review import scene_sweep


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'evidence/exploration_20261114')
    args = parser.parse_args()
    profile = json.loads((ROOT/'src/mdp_keran/config/paired_map_review.json').read_text())
    source, snapshot, evidence = load_inputs(ROOT/profile['map_directory'], profile)
    original_key = grid_key(source)
    params = yaml.safe_load((ROOT/'src/mdp_keran/config/exploration.yaml').read_text())['mdp_exploration']['ros__parameters']
    config = ExplorationConfig(**{key: params[key] for key in asdict(ExplorationConfig())})
    planner_params = yaml.safe_load((ROOT/'src/mdp_keran/config/planner.yaml').read_text())['mdp_planner']['ros__parameters']
    planner_config = Config(**{key: planner_params[key] for key in ('discount', 'intended_probability', 'unknown_cost',
                            'proximity_cost', 'proximity_radius', 'tolerance', 'max_iterations', 'occupied_threshold')})
    profiles = json.loads((ROOT/'src/mdp_keran/config/footprint_profiles.json').read_text())
    b_cells = [(24, 24), (25, 25), (21, 28), (22, 29), (23, 23)]
    centers = [source.cell_to_world(c) for c in b_cells]
    half = source.resolution/2
    b_focus = [min(p[0] for p in centers)-half, min(p[1] for p in centers)-half,
               max(p[0] for p in centers)+half, max(p[1] for p in centers)+half]
    scene, pallet = reference_obstacles(profile)
    scene['pickup_pallet'] = pallet
    rows = []
    for focus_name, bounds in [('all_frontiers', None), ('B_exit_unknowns', b_focus)]:
        for load in ('unloaded', 'loaded'):
            for algorithm in ('astar', 'mdp'):
                began = time.perf_counter()
                report = select_exploration_goal(source, snapshot['map_base_xy_yaw'], select_radius(profiles, load),
                                                 config, planner_config, algorithm, focus_bounds=bounds)
                row = dict(focus=focus_name, profile=load, algorithm=algorithm,
                           solve_seconds=time.perf_counter()-began, report=report, approved_for_motion=False)
                if report['status'] == 'success':
                    ideal = ideal_controller_poses(snapshot['map_base_xy_yaw'], report['path_map'], report['selected_pose'][2])
                    world = [compose(inverse(evidence['map_from_world_snapshot']), p) for p in ideal]
                    footprint = profiles['profiles'][load]
                    row['conditional_reference_scene'] = scene_sweep(world, footprint['hull_xy_m'], scene,
                                                                     footprint['engineering_allowance_m']+config.extra_clearance)
                rows.append(row)
                print(json.dumps(dict(focus=focus_name, profile=load, algorithm=algorithm, status=report['status'],
                                      goal=report['selected_pose'], visible=len(report['visible_unknown_cells']),
                                      seconds=row['solve_seconds'],
                                      reference_clear=row.get('conditional_reference_scene', {}).get('clear'))), flush=True)
    assert grid_key(source) == original_key
    report = dict(scope='conditional offline goal provider; not sensor, localization or motion acceptance',
                  source_grid_sha256=evidence['source_grid_sha256'], world_map_alignment_verified=False,
                  source_map_unchanged=True, configuration=asdict(config), B_focus_bounds_map=b_focus,
                  B_unknown_cells=[dict(cell=c, value=source.rows[c[1]][c[0]]) for c in b_cells],
                  sensor_range_FOV_and_origin_calibrated=False, autonomous_motion_approved=False, results=rows)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output/'frozen_map_review.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')


if __name__ == '__main__':
    main()
