"""Check optimality against independent Dijkstra and exercise plot export."""

import heapq
import math
import random
import tempfile
import unittest
from pathlib import Path
from astar_planner import AStarPlanner, create_planner
from mdp_planner import Config, GridMap, MDPPlanner


def dijkstra(grid, start, goal):
    queue, costs = [(0, start)], {start: 0}
    while queue:
        cost, (x, y) = heapq.heappop(queue)
        if cost > costs[x, y]:
            continue
        if (x, y) == goal:
            return cost
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                nx, ny = x + dx, y + dy
                if not (dx or dy) or not (0 <= nx < grid.width and 0 <= ny < grid.height):
                    continue
                if grid.rows[ny][nx] >= 65:
                    continue
                if dx and dy and (grid.rows[y][nx] >= 65 or grid.rows[ny][x] >= 65):
                    continue
                candidate = cost + math.hypot(dx, dy) * grid.resolution
                if candidate < costs.get((nx, ny), math.inf):
                    costs[nx, ny] = candidate
                    heapq.heappush(queue, (candidate, (nx, ny)))
    return math.inf


class AStarTests(unittest.TestCase):
    def test_optimality_on_random_grids(self):
        rng = random.Random(42)
        for _ in range(30):
            rows = [[100 if rng.random() < 0.25 else 0 for _ in range(8)] for _ in range(8)]
            rows[0][0] = rows[7][7] = 0
            grid = GridMap(rows, resolution=0.3)
            result = AStarPlanner(grid).plan((0, 0), (7, 7))
            expected = dijkstra(grid, (0, 0), (7, 7))
            if math.isinf(expected):
                self.assertEqual(result.status, 'unreachable')
            else:
                self.assertEqual(result.status, 'success')
                self.assertAlmostEqual(result.path_cost, expected)
                self.assertAlmostEqual(sum(math.dist(a, b) for a, b in zip(result.waypoints, result.waypoints[1:])), expected)

    def test_corner_and_endpoints(self):
        planner = AStarPlanner(GridMap([[0, 100], [100, 0]]))
        self.assertEqual(planner.plan((0, 0), (1, 1)).status, 'unreachable')
        self.assertEqual(planner.plan((-1, 0), (1, 1)).status, 'invalid_start')
        self.assertEqual(planner.plan((0, 0), (1, 0)).status, 'invalid_goal')
        result = planner.plan((0, 0), (0, 0))
        self.assertEqual(result.path, [(0, 0)])
        self.assertEqual(result.path_cost, 0)

    def test_unknown_and_map_update(self):
        planner = AStarPlanner(GridMap([[0, -1, 0]]))
        self.assertEqual(planner.plan((0, 0), (2, 0)).status, 'success')
        planner.update_map(GridMap([[0, 100, 0]]))
        self.assertEqual(planner.plan((0, 0), (2, 0)).status, 'unreachable')

    def test_shared_inflation_and_switch(self):
        grid = GridMap([[0] * 6 for _ in range(6)])
        cfg = Config(robot_radius=0.6)
        mdp, astar = create_planner(grid, 'mdp', cfg), create_planner(grid, 'astar', cfg)
        self.assertIsInstance(mdp, MDPPlanner)
        self.assertIsInstance(astar, AStarPlanner)
        self.assertEqual(mdp.blocked, astar.blocked)
        self.assertEqual(astar.plan((0, 0), (3, 3)).status, 'invalid_start')
        with self.assertRaises(ValueError):
            create_planner(grid, 'invalid')

    def test_plot_rotated_map_and_failures(self):
        import matplotlib
        matplotlib.use('Agg')
        from visualization import plot_results, _polygon
        grid = GridMap([[0] * 4 for _ in range(4)], origin=(3, -2), origin_yaw=0.7)
        polygon = _polygon(grid, 1, 1)
        center = tuple(sum(point[i] for point in polygon) / 4 for i in (0, 1))
        for actual, expected in zip(center, grid.cell_to_world((1, 1))):
            self.assertAlmostEqual(actual, expected)
        planner = MDPPlanner(grid)
        results = {'mdp': planner.plan((1, 1), (2, 2)), 'astar': AStarPlanner(grid).plan((1, 1), (2, 2))}
        with tempfile.TemporaryDirectory() as directory:
            for name, subset in [('both', results), ('astar', {'astar': results['astar']}),
                                 ('failed', {'mdp': planner.plan((-1, 0), (2, 2))})]:
                path = plot_results(planner, subset, (1, 1), (2, 2), Path(directory) / (name + '.png'))
                self.assertGreater(path.stat().st_size, 1000)


if __name__ == '__main__':
    unittest.main()
