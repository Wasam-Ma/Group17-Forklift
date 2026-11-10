"""Matplotlib value heatmaps and world-coordinate route comparisons."""

import math
from pathlib import Path
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.collections import PolyCollection
from matplotlib.patches import Patch


def _polygon(grid, x, y):
    c, s = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    return [(grid.origin[0] + grid.resolution * (c * px - s * py),
             grid.origin[1] + grid.resolution * (s * px + c * py))
            for px, py in ((x, y), (x + 1, y), (x + 1, y + 1), (x, y + 1))]


def plot_results(planner, results, start, goal, output, show=False):
    """Save a map and, when available, a separate MDP value panel.

    Rotated map cells and all waypoints use the same world coordinates.
    Obstacles and inflation are masked from values. Unknown cells are hatched.
    """
    grid = planner.grid
    mdp = results.get('mdp')
    has_values = mdp is not None and bool(mdp.values)
    fig, axes = plt.subplots(1, 2 if has_values else 1,
                             figsize=(14 if has_values else 8, 6), squeeze=False)
    for index, ax in enumerate(axes[0]):
        heatmap = has_values and index == 0
        cells, values = [], []
        for y in range(grid.height):
            for x in range(grid.width):
                cell = (x, y)
                polygon = _polygon(grid, x, y)
                if cell in planner.blocked:
                    color = '#253246' if grid.rows[y][x] >= planner.config.occupied_threshold else '#a7afbb'
                    ax.add_collection(PolyCollection([polygon], facecolors=color, edgecolors='white', linewidths=0.3))
                elif heatmap and cell in mdp.values:
                    cells.append(polygon)
                    values.append(mdp.values[cell])
                else:
                    ax.add_collection(PolyCollection([polygon], facecolors='#f4f6fa', edgecolors='#d6dce5', linewidths=0.4))
                if grid.rows[y][x] == -1 and cell not in planner.blocked:
                    ax.add_collection(PolyCollection([polygon], facecolors='none', edgecolors='#7c8799', hatch='///', linewidths=0.3, zorder=2))
        if heatmap:
            collection = PolyCollection(cells, cmap='viridis', edgecolors='#ffffff30', linewidths=0.3)
            collection.set_array(np.asarray(values))
            ax.add_collection(collection)
            fig.colorbar(collection, ax=ax, shrink=0.8, label='Expected discounted return V(s)')
        for name, result in results.items():
            if heatmap and name != 'mdp':
                continue
            if result.path:
                points = [grid.cell_to_world(cell) for cell in result.path]
                xs, ys = zip(*points)
                ax.plot(xs, ys, 'o-' if name == 'mdp' else 's--',
                        color='#ef633d' if name == 'mdp' else '#2581d4',
                        markersize=4, linewidth=2, label=name.upper() + ' waypoints', zorder=4)
        for cell, marker, color, label in ((start, 'o', '#16a36a', 'Start'), (goal, '*', '#e9ae16', 'Goal')):
            if grid.contains(cell):
                ax.scatter(*grid.cell_to_world(cell), marker=marker, c=color,
                           s=160, edgecolors='black', zorder=5, label=label)
        ax.autoscale_view()
        ax.set_aspect('equal')
        ax.set_xlabel('World x (m)')
        ax.set_ylabel('World y (m)')
        ax.set_title('MDP value heatmap + nominal path' if heatmap else '2D waypoint comparison')
        handles, labels = ax.get_legend_handles_labels()
        handles += [Patch(facecolor='#253246', label='Occupied'),
                    Patch(facecolor='#a7afbb', label='Inflated / boundary margin'),
                    Patch(facecolor='white', hatch='///', label='Unknown')]
        ax.legend(handles=handles, fontsize=8, loc='best')
    status = ' | '.join(name.upper() + ': ' + result.status for name, result in results.items())
    fig.suptitle(status + ('\nGoal is terminal: V(goal) = 0; entry reward = +100' if has_values else ''))
    fig.tight_layout()
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(output, dpi=170, bbox_inches='tight')
    if show:
        plt.show()
    plt.close(fig)
    return output
