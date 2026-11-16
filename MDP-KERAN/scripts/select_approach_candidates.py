#!/usr/bin/env python3
"""Reproduce conditional approach selection on the pinned map; no ROS or motion."""
import argparse
from dataclasses import asdict
import json
import math
from pathlib import Path
import sys
import time
import yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'src/mdp_keran'))
from review_paired_map import load_inputs
from mdp_keran.astar import create_planner
from mdp_keran.core import Config
from mdp_keran.geometry import compose, select_radius
from mdp_keran.map_adapter import prepare_grid
from mdp_keran.candidate_selection import ApproachConfig, select_approach


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'evidence/self_defined_navigation_20261114')
    args=parser.parse_args()
    profile=json.loads((ROOT/'src/mdp_keran/config/paired_map_review.json').read_text())
    source,snapshot,evidence=load_inputs(ROOT/profile['map_directory'],profile)
    params=yaml.safe_load((ROOT/'src/mdp_keran/config/planner.yaml').read_text())['mdp_planner']['ros__parameters']
    contract=ApproachConfig(**{name:params['approach_'+name] for name in asdict(ApproachConfig())})
    profiles=json.loads((ROOT/'src/mdp_keran/config/footprint_profiles.json').read_text())
    planning,factor=prepare_grid(source,params['max_cells'],params['occupied_threshold'],False)
    target=compose(evidence['map_from_world_snapshot'],profile['pallet_pickup_world'])
    rows=[]
    for load in ('unloaded','loaded'):
        radius=select_radius(profiles,load)
        cfg=Config(**{k:params[k] for k in ('discount','intended_probability','unknown_cost',
                   'proximity_cost','proximity_radius','tolerance','max_iterations','occupied_threshold')},
                   robot_radius=radius+contract.extra_clearance+planning.resolution/math.sqrt(2))
        for algorithm in ('mdp','astar'):
            start=time.perf_counter()
            report,result=select_approach(source,create_planner(planning,algorithm,cfg),
                                         snapshot['map_base_xy_yaw'],target,radius,contract,evaluate_all=True)
            rows.append(dict(profile=load,algorithm=algorithm,solve_seconds=time.perf_counter()-start,
                             report=report,iterations=None if result is None else result.iterations))
    output=dict(scope='conditional frozen-map selection only; no motion',
                source_grid_sha256=evidence['source_grid_sha256'],
                world_map_alignment_verified=False,target_pose_map_conditional=target,
                source_grid_unchanged=True,autonomous_motion_approved=False,
                configuration=asdict(contract),pooling_factor=factor,results=rows)
    args.output.mkdir(parents=True,exist_ok=True)
    (args.output/'candidate_selection.json').write_text(json.dumps(output,indent=2,allow_nan=False)+'\n')
    print(json.dumps([dict(profile=r['profile'],algorithm=r['algorithm'],status=r['report']['status'],
                           selected_pose=r['report']['selected_pose'],
                           selected_tip_gap_m=r['report']['selected_tip_gap_m']) for r in rows],indent=2))


if __name__=='__main__':main()
