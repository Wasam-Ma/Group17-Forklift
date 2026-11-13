"""Compare planners on shared handmade maps and export figures and metrics."""

import argparse
import csv
import math
from pathlib import Path
from time import perf_counter
from astar_planner import create_planner
from mdp_planner import Config, GridMap


def scenarios():
    empty = [[0] * 14 for _ in range(10)]
    obstacles = [row[:] for row in empty]
    for y in range(2, 7):
        obstacles[y][7] = 100
    for y in range(6, 9):
        for x in range(2, 6):
            obstacles[y][x] = -1
    blocked = [row[:] for row in empty]
    for y in range(10):
        blocked[y][7] = 100
    return {'empty': empty, 'obstacles_unknown': obstacles, 'blocked': blocked}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--algorithm', choices=['mdp', 'astar', 'both'], default='both')
    parser.add_argument('--output', type=Path, default=Path(__file__).resolve().parent / 'figures')
    parser.add_argument('--show', action='store_true', help='Open interactive plot windows')
    args = parser.parse_args()
    if not args.show:
        import matplotlib
        matplotlib.use('Agg')
    from visualization import plot_results
    args.output.mkdir(parents=True, exist_ok=True)
    records = []
    start, goal = (2, 4), (11, 4)
    algorithms = ['mdp', 'astar'] if args.algorithm == 'both' else [args.algorithm]
    for name, rows in scenarios().items():
        grid = GridMap(rows, resolution=0.5)
        results = {}
        for algorithm in algorithms:
            begin = perf_counter()
            planner = create_planner(grid, algorithm, Config(proximity_radius=1.0))
            initialized = perf_counter()
            result = planner.plan(start, goal)
            finished = perf_counter()
            results[algorithm] = result
            length = sum(math.dist(a, b) for a, b in zip(result.waypoints, result.waypoints[1:])) if result.status == 'success' else None
            records.append(dict(scenario=name, algorithm=algorithm, status=result.status,
                                preprocessing_s=initialized - begin, planning_s=finished - initialized,
                                path_length_m=length, waypoints=len(result.path),
                                value_iterations=result.iterations if algorithm == 'mdp' else '',
                                expanded_nodes=getattr(result, 'expanded_nodes', ''),
                                bellman_residual=result.residual if result.values else ''))
            print(name, algorithm, result.status, 'length_m=', length)
        plot_results(planner, results, start, goal, args.output / (name + '.png'), args.show)
    with (args.output / 'metrics.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(records[0]))
        writer.writeheader()
        writer.writerows(records)


if __name__ == '__main__':
    main()
