#!/usr/bin/env python3
"""Audit saved trinary maps without ROS; do not infer navigation goals."""
import argparse
import json
import math
from pathlib import Path
import sys
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'src/mdp_keran'))
from PIL import Image
import yaml
from mdp_keran.core import GridMap, Config, MDPPlanner
from mdp_keran.map_adapter import prepare_grid


def load_map(path):
    metadata = yaml.safe_load(path.read_text())
    if metadata.get('mode', 'trinary') != 'trinary':
        raise ValueError('Only trinary map files are supported')
    image = Image.open(path.parent/metadata['image']).convert('L')
    pixels = list(image.getdata())
    width, height = image.size
    data = []
    for y in range(height-1, -1, -1):
        row = []
        for x in range(width):
            probability = pixels[y*width+x]/255
            if not metadata.get('negate', 0):
                probability = 1-probability
            row.append(100 if probability > metadata['occupied_thresh'] else
                       0 if probability < metadata['free_thresh'] else -1)
        data.append(row)
    return GridMap(data, metadata['resolution'], metadata['origin'][:2], metadata['origin'][2])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('maps', type=Path)
    parser.add_argument('--output', type=Path, default=Path('evidence/local_integration'))
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    reports = []
    for path in sorted(args.maps.glob('*.yaml')):
        source = load_map(path)
        grid, factor = prepare_grid(source)
        engine = MDPPlanner(grid, Config(robot_radius=1.03+grid.resolution/math.sqrt(2)))
        report = dict(map=path.name, original_shape=[source.width,source.height],
                      unknown_cells=sum(v==-1 for row in source.rows for v in row),
                      factor=factor, planning_shape=[grid.width,grid.height],
                      traversable_centers=len(engine.states), radius_m=1.03,
                      allow_unknown=False)
        reports.append(report)
        fig, axes = plt.subplots(1,2,figsize=(11,4.5))
        source_classes = [[0 if v == -1 else 2 if v >= 65 else 1 for v in row]
                          for row in source.rows]
        axes[0].imshow(source_classes,origin='lower',vmin=0,vmax=2,
                       cmap=ListedColormap(['#aaaaaa','#ffffff','#101010']))
        axes[0].set_title('Source: gray unknown / white free / black occupied')
        mask = [[0 if (x,y) in engine.blocked else 1 for x in range(grid.width)]
                for y in range(grid.height)]
        axes[1].imshow(mask,origin='lower',vmin=0,vmax=1,cmap=ListedColormap(['#505050','#53b675']))
        axes[1].set_title(f'Conservative planning mask: {len(engine.states)} usable centers')
        for ax in axes:
            ax.set_xlabel('Grid x (column)'); ax.set_ylabel('Grid y (row)')
        fig.suptitle(path.stem+' | unknown blocked; 1.03 m provisional radius')
        fig.tight_layout(); fig.savefig(args.output/(path.stem+'_audit.png'),dpi=160)
        plt.close(fig)
    (args.output/'saved_maps.json').write_text(json.dumps(reports,indent=2))
    print(json.dumps(reports,indent=2))


if __name__ == '__main__':
    main()
