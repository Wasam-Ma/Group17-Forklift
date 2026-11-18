#!/usr/bin/env python3
"""Exercise the existing Keran MDP/A* cores on SDF-derived geometry grids.

This is a compatibility check with current conservative pooling/inflation, not a
SLAM or motion test. No occupancy map is published or supplied to a running robot.
"""
import argparse
from dataclasses import replace
import hashlib
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
from validate_geometry import ROOT, RES, EXTENT, parse_scene, pallet_rect, segment_rect


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mdp-package',type=Path,
        default=Path('/home/ir/桌面/MDP-KERAN/src/mdp_keran'))
    options=parser.parse_args()
    sys.path.insert(0,str(options.mdp_package.resolve()))
    from mdp_keran.core import GridMap, Config
    from mdp_keran.astar import create_planner
    from mdp_keran.map_adapter import prepare_grid
    suite=json.loads((ROOT/'acceptance_suite.json').read_text())
    review=json.loads((ROOT/'validation/geometry_report.json').read_text())
    xs=EXTENT[0]+RES*(np.arange(round((EXTENT[1]-EXTENT[0])/RES))+.5)
    ys=EXTENT[2]+RES*(np.arange(round((EXTENT[3]-EXTENT[2])/RES))+.5)
    xx,yy=np.meshgrid(xs,ys)
    checks=[]
    for scene in review['scenes']:
        static,_=parse_scene(ROOT/'worlds'/(scene['scene']+'.sdf'))
        for leg in ('empty_to_predocking','reference_loaded_to_B','conditional_post_withdrawal_parking'):
            obstacles=list(static)
            if leg=='empty_to_predocking':
                obstacles.append(pallet_rect(suite['pickup_pallet_world'],'pickup_floor_pallet'))
            if leg=='conditional_post_withdrawal_parking':
                obstacles.append(pallet_rect(suite['pallet_destination_world'],'placed_pallet_at_B'))
            occupied=np.zeros(xx.shape,dtype=bool)
            for _,r in obstacles:
                occupied|=(xx+RES/2>=r[0])&(xx-RES/2<=r[2])&(yy+RES/2>=r[1])&(yy-RES/2<=r[3])
            rows=np.where(occupied,100,0).astype(int).tolist()
            source=GridMap(rows,resolution=RES,origin=(EXTENT[0],EXTENT[2]))
            grid,factor=prepare_grid(source,max_cells=2500,allow_unknown=False)
            request=scene[leg]
            radius=request['planning_radius_m']
            config=Config(robot_radius=radius+grid.resolution/math.sqrt(2))
            start=grid.world_to_cell(*request['start_world'][:2])
            goal=grid.world_to_cell(*request['goal_world'][:2])
            for algorithm in ('mdp','astar'):
                begin=time.monotonic()
                engine=create_planner(grid,algorithm,config)
                result=engine.plan(start,goal)
                record={'scene':scene['scene'],'leg':leg,'algorithm':algorithm,'status':result.status,
                        'wall_seconds':time.monotonic()-begin,'pooling_factor':factor,
                        'planning_cells':grid.width*grid.height,'planning_resolution_m':grid.resolution,
                        'physical_planning_radius_m':radius,'effective_grid_radius_m':config.robot_radius,
                        'start_cell':start,'goal_cell':goal,'path_cells':len(result.path),
                        'iterations':result.iterations,'converged':result.converged,
                        'bellman_residual':result.residual if math.isfinite(result.residual) else None,
                        'oracle_grid_only':True,'authorizes_motion':False}
                if result.status=='success':
                    points=[request['start_world'][:2]]+list(result.waypoints)+[request['goal_world'][:2]]
                    minimum=min(segment_rect(a,b,r)-radius
                                for a,b in zip(points,points[1:]) for _,r in obstacles)
                    record['continuous_SDF_sweep_buffer_m']=minimum
                    record['passed']=minimum>0 and (algorithm=='astar' or result.converged)
                else:record['passed']=False
                checks.append(record)
                print(scene['scene'],leg,algorithm,result.status,'PASS' if record['passed'] else 'FAIL',flush=True)
    hashes={str(p.relative_to(options.mdp_package)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (options.mdp_package/'mdp_keran').glob('*.py')}
    output={'all_passed':all(c['passed'] for c in checks),'source_package':str(options.mdp_package.resolve()),
            'source_sha256':hashes,'checks':checks,'scope':'Offline core compatibility on known geometry; not full mission acceptance'}
    (ROOT/'validation/navigation_core_report.json').write_text(json.dumps(output,indent=2)+'\n')
    if not output['all_passed']:raise SystemExit(1)


if __name__=='__main__':main()
