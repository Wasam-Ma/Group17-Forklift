"""Deterministic shortest-distance A* baseline on the shared grid model."""

import heapq
import math
from dataclasses import dataclass
from mdp_planner import MDPPlanner, PlanResult


@dataclass
class AStarResult(PlanResult):
    path_cost: float = math.inf
    expanded_nodes: int = 0


class AStarPlanner(MDPPlanner):
    """Reuse occupancy, inflation and corner rules; minimize distance or steps.

    Unknown cells are traversable. Unlike the MDP objective, this baseline
    does not add risk penalties, discount rewards, or model motion noise.
    """

    def __init__(self, grid, config=None, cost_mode='distance'):
        if cost_mode not in ('distance', 'steps'):
            raise ValueError("cost_mode must be 'distance' or 'steps'")
        self.cost_mode = cost_mode
        super().__init__(grid, config)

    def plan(self, start, goal):
        result = AStarResult('invalid_start', map_version=self.map_version)
        if not self.grid.contains(start) or start in self.blocked:
            return result
        if not self.grid.contains(goal) or goal in self.blocked:
            result.status = 'invalid_goal'
            return result

        def heuristic(cell):
            dx, dy = abs(cell[0] - goal[0]), abs(cell[1] - goal[1])
            if self.cost_mode == 'steps':
                return max(dx, dy)
            return (max(dx, dy) + (math.sqrt(2) - 1) * min(dx, dy)) * self.grid.resolution

        costs, parents = {start: 0.0}, {}
        queue = [(heuristic(start), 0.0, start)]
        while queue:
            _, cost, state = heapq.heappop(queue)
            if cost > costs[state]:
                continue
            result.expanded_nodes += 1
            if state == goal:
                path = [goal]
                while path[-1] != start:
                    path.append(parents[path[-1]])
                result.path = list(reversed(path))
                result.waypoints = [self.grid.cell_to_world(c) for c in result.path]
                result.status, result.path_cost = 'success', cost
                return result
            for action in range(8):
                target, collision = self._move(state, action)
                if collision:
                    continue
                edge = 1.0 if self.cost_mode == 'steps' else math.hypot(target[0] - state[0], target[1] - state[1]) * self.grid.resolution
                candidate = cost + edge
                if candidate < costs.get(target, math.inf):
                    costs[target] = candidate
                    parents[target] = state
                    heapq.heappush(queue, (candidate + heuristic(target), candidate, target))
        result.status = 'unreachable'
        return result

    def simulate(self, *args, **kwargs):
        raise NotImplementedError('A* returns a route, not an MDP policy; use a common controller for execution comparisons')


def create_planner(grid, algorithm='mdp', config=None, astar_cost_mode='distance'):
    """Switch planning algorithms with one parameter."""
    if algorithm == 'mdp':
        return MDPPlanner(grid, config)
    if algorithm == 'astar':
        return AStarPlanner(grid, config, cost_mode=astar_cost_mode)
    raise ValueError("algorithm must be 'mdp' or 'astar'")
