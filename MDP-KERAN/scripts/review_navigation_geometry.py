#!/usr/bin/env python3
"""Audit saved maps and conditional transport targets without ROS or motion."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/mdp_keran'))
from audit_saved_maps import load_map
from mdp_keran.core import Config, MDPPlanner
from mdp_keran.map_adapter import prepare_grid
from mdp_keran.geometry import footprint_radius, transport_targets
from mdp_keran.predocking import review_candidates

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, default=ROOT/'evidence/review_20261113/geometry')
    args = parser.parse_args();args.output.mkdir(parents=True, exist_ok=True)
    profiles = json.loads((ROOT/'src/mdp_keran/config/footprint_profiles.json').read_text())
    candidate_profile = json.loads((ROOT/'src/mdp_keran/config/predocking_candidates.json').read_text())
    references = ROOT/'references/upstream-20261113'
    confirmation = json.loads((references/'docs/geometry-handoff/docs/geometry/target_confirmation.json').read_text())
    manifest = json.loads((references/'MANIFEST.json').read_text())
    targets = transport_targets((0, -1, 0), (.673913, 0, 0))
    snapshot = transport_targets((0, -1, 0), (.673913, 0, 0), confirmation['world_to_map_transform']['xy_yaw'])
    targets['historical_map_snapshot_candidates'] = snapshot['map_candidates']
    targets['historical_map_transform_sim_stamp'] = confirmation['world_to_map_transform']['sim_stamp']
    targets['current_map_transform_verified'] = False
    targets['reference_geometry_branch'] = manifest['branches']['docs/geometry-handoff']['commit']
    reports = []
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    for path in sorted((references/'sushma-localisation-slam/maps').glob('*.yaml')):
        source = load_map(path);grid, factor = prepare_grid(source)
        fig, axes = plt.subplots(1, 3, figsize=(14, 4.8))
        classes = [[0 if v == -1 else 2 if v >= 65 else 1 for v in row] for row in source.rows]
        axes[0].imshow(classes, origin='lower', cmap=ListedColormap(['#aaaaaa', '#ffffff', '#111111']), vmin=0, vmax=2)
        axes[0].set_title('Saved SLAM: gray unknown / white free')
        for ax, name in zip(axes[1:], ('unloaded', 'loaded')):
            bounds = footprint_radius(profiles['profiles'][name])
            effective = bounds['navigation_radius_m']+grid.resolution/math.sqrt(2)
            engine = MDPPlanner(grid, Config(robot_radius=effective))
            report = dict(map_file=path.name, map_yaml_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                          image_sha256=hashlib.sha256(path.with_suffix('.pgm').read_bytes()).hexdigest(),
                          map_commit=manifest['branches']['sushma-localisation-slam']['commit'],
                          source_shape=[source.width, source.height], source_resolution_m=source.resolution,
                          unknown_fraction=sum(v == -1 for row in source.rows for v in row)/(source.width*source.height),
                          footprint_profile=name, **bounds, pooling_factor=factor,
                          planning_resolution_m=grid.resolution, effective_radius_m=effective,
                          traversable_centers=len(engine.states), current_start_supplied=False,
                          real_navigation_accepted=False, transport_candidates=[])
            for phase, point in snapshot['map_candidates'].items():
                item=dict(phase=phase, map_pose_historical_snapshot=point, approved=False)
                try:
                    cell=grid.world_to_cell(*point[:2]);item['blocked_after_inflation']=cell in engine.blocked
                except ValueError:item['outside_map']=True
                report['transport_candidates'].append(item)
            if name == 'unloaded':report['predocking_review']=review_candidates(candidate_profile, source)
            reports.append(report)
            mask = [[0 if (x, y) in engine.blocked else 1 for x in range(grid.width)] for y in range(grid.height)]
            ax.imshow(mask, origin='lower', cmap=ListedColormap(['#505050', '#53b675']), vmin=0, vmax=1)
            ax.set_title(f'{name}: radius {bounds["navigation_radius_m"]:.2f} m\n{len(engine.states)} usable centers')
        for ax in axes:ax.set(xlabel='Grid column', ylabel='Grid row')
        fig.suptitle(path.stem+' | unknown blocked; no target approved')
        fig.tight_layout();fig.savefig(args.output/(path.stem+'_profiles.png'), dpi=170);plt.close(fig)
    result = dict(schema_version=1, date='2026-11-13', profiles=profiles,
                  point_b_candidates=targets, maps=reports,
                  blockers=['approved_map_revision_missing', 'current_map_start_missing',
                            'approved_predocking_goal_missing', 'current_world_to_map_missing',
                            'live_docking_acceptance_pending', 'allowance_calibration_pending'])
    (args.output/'review.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    print(json.dumps([dict(map=r['map_file'], profile=r['footprint_profile'],
                           unknown_fraction=r['unknown_fraction'], usable_centers=r['traversable_centers']) for r in reports], indent=2))


if __name__ == '__main__':main()
