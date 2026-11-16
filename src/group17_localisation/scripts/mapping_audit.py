#!/usr/bin/env python3
"""Read-only coverage review of a live snapshot or saved PGM/YAML map."""
import argparse
import json
from pathlib import Path
from mapping_checks import Grid, build_review, load_map_yaml, svg_review


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--snapshot', type=Path)
    source.add_argument('--map-yaml', type=Path)
    parser.add_argument('--profile', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--map-from-world', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                        help='Explicit PROVISIONAL fixture correspondence; never assumed identity')
    args = parser.parse_args(argv)
    try:
        map_base = None
        transform = args.map_from_world
        if args.snapshot:
            snapshot = json.loads(args.snapshot.read_text())
            if snapshot['schema_version'] != 1:
                raise ValueError('Unsupported snapshot schema')
            grid = Grid(**snapshot['grid'])
            if snapshot['source_grid_sha256'] != grid.digest():
                raise ValueError('Snapshot grid hash mismatch; do not mix or edit capture files')
            map_base = snapshot.get('map_base_xy_yaw')
            transform = transform or snapshot.get('map_from_world_snapshot_xy_yaw')
        else:
            grid = load_map_yaml(args.map_yaml)
        report = build_review(grid, json.loads(args.profile.read_text()), map_base, transform)
        if args.snapshot:
            report.update(source_snapshot=str(args.snapshot),
                          source_capture_input_observation_pass=snapshot.get('input_observation_pass', False),
                          map_stamp_ns=snapshot.get('map_stamp_ns'),
                          pose_stamp_ns=snapshot.get('pose_stamp_ns'))
        args.output.mkdir(parents=True, exist_ok=False)
        (args.output/'coverage.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
        (args.output/'coverage.svg').write_text(svg_review(grid, report))
        print(json.dumps(report, indent=2, allow_nan=False))
        print('Wrote coverage review. Navigation, camera and low-obstacle checks remain separate.')
        return 0
    except (ValueError, KeyError, TypeError, OSError) as exc:
        print(f'Coverage review stopped: {exc}')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
