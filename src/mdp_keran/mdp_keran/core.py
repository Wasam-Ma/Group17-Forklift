"""Grid MDP for an autonomous forklift navigation layer."""

from copy import deepcopy
import logging
from time import perf_counter
from collections import deque
from dataclasses import dataclass, field
import math
import random
from typing import Dict, List, Optional, Tuple

try:
    import numpy as np
    from scipy.ndimage import distance_transform_edt
except ImportError:
    distance_transform_edt = None

Cell = Tuple[int, int]
# Directions are counterclockwise in a Cartesian grid with increasing y upward.
DIRECTIONS = ((1, 0), (1, 1), (0, 1), (-1, 1),
              (-1, 0), (-1, -1), (0, -1), (1, -1))


@dataclass(frozen=True)
class Config:
    discount: float = 0.95
    intended_probability: float = 0.8
    goal_reward: float = 100.0
    collision_reward: float = -100.0
    step_reward: float = -1.0
    unknown_cost: float = 4.0
    proximity_cost: float = 3.0
    proximity_radius: float = 2.0
    robot_radius: float = 0.0
    occupied_threshold: int = 65
    tolerance: float = 1e-7
    max_iterations: int = 2000

    def __post_init__(self):
        for name, value in vars(self).items():
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise ValueError(name + " must be finite and numeric")
        if not 0 <= self.discount <= 1:
            raise ValueError("discount must be in [0, 1]")
        if self.discount == 1 and (self.intended_probability != 1 or self.step_reward >= 0):
            raise ValueError("discount=1 requires deterministic motion and negative step reward")
        if not 0 < self.intended_probability <= 1:
            raise ValueError("intended_probability must be in (0, 1]")
        for name in ("unknown_cost", "proximity_cost", "proximity_radius", "robot_radius"):
            if getattr(self, name) < 0:
                raise ValueError(name + " must be nonnegative")
        if not isinstance(self.occupied_threshold, int) or not 1 <= self.occupied_threshold <= 100:
            raise ValueError("occupied_threshold must be an integer in [1, 100]")
        if self.tolerance <= 0 or not isinstance(self.max_iterations, int) or self.max_iterations < 1:
            raise ValueError("Invalid convergence settings")


@dataclass(frozen=True)
class GridMap:
    """Rows increase in y; cells are (x, y). Unknown=-1, occupancy=0..100."""

    rows: Tuple[Tuple[int, ...], ...]
    resolution: float = 1.0
    origin: Tuple[float, float] = (0.0, 0.0)
    origin_yaw: float = 0.0

    def __post_init__(self):
        object.__setattr__(self, "rows", tuple(tuple(row) for row in self.rows))
        object.__setattr__(self, "origin", tuple(self.origin))
        if not self.rows or not self.rows[0] or any(len(row) != len(self.rows[0]) for row in self.rows):
            raise ValueError("Map must be a nonempty rectangular grid")
        if any(not isinstance(v, int) or not -1 <= v <= 100 for row in self.rows for v in row):
            raise ValueError("Occupancy must be integer -1 or 0..100")
        if not math.isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError("resolution must be positive and finite")
        if len(self.origin) != 2 or not all(math.isfinite(v) for v in (*self.origin, self.origin_yaw)):
            raise ValueError("Invalid map origin")

    @classmethod
    def from_flat(cls, data, width, height, **kwargs):
        """Accept row-major occupancy data from a future ROS adapter."""
        data = tuple(data)
        if not isinstance(width, int) or not isinstance(height, int) or width <= 0 or height <= 0 or len(data) != width * height:
            raise ValueError("Invalid flat map dimensions")
        return cls(tuple(data[y * width:(y + 1) * width] for y in range(height)), **kwargs)

    def with_updated_occupancy(self, before: bytes, after: bytes):
        """Reuse immutable rows when the map geometry stays unchanged."""
        width = self.width
        if len(before) != width*self.height or len(after) != len(before):
            raise ValueError("Invalid flat map dimensions")
        data = memoryview(after).cast('b')
        rows = list(self.rows)
        for y in range(self.height):
            lo, hi = y*width, (y+1)*width
            if before[lo:hi] != after[lo:hi]:
                row = tuple(data[lo:hi])
                if min(row) < -1 or max(row) > 100:
                    raise ValueError("Occupancy must be integer -1 or 0..100")
                rows[y] = row
        # Geometry and unchanged rows were already validated by the original grid.
        updated = object.__new__(type(self))
        object.__setattr__(updated, "rows", tuple(rows))
        object.__setattr__(updated, "resolution", self.resolution)
        object.__setattr__(updated, "origin", self.origin)
        object.__setattr__(updated, "origin_yaw", self.origin_yaw)
        return updated

    @property
    def width(self):
        return len(self.rows[0])

    @property
    def height(self):
        return len(self.rows)

    def contains(self, cell):
        return (len(cell) == 2 and all(isinstance(v, int) for v in cell)
                and 0 <= cell[0] < self.width and 0 <= cell[1] < self.height)

    def cell_to_world(self, cell):
        if not self.contains(cell):
            raise ValueError("Cell outside map")
        x, y = ((v + 0.5) * self.resolution for v in cell)
        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        return (self.origin[0] + c * x - s * y, self.origin[1] + s * x + c * y)

    def world_to_cell(self, x, y):
        c, s = math.cos(self.origin_yaw), math.sin(self.origin_yaw)
        dx, dy = x - self.origin[0], y - self.origin[1]
        cell = (math.floor((c * dx + s * dy) / self.resolution),
                math.floor((-s * dx + c * dy) / self.resolution))
        if not self.contains(cell):
            raise ValueError("World position outside map")
        return cell


@dataclass(frozen=True)
class Outcome:
    probability: float
    next_state: Cell
    reward: float
    collision: bool = False


@dataclass
class PlanResult:
    status: str
    converged: bool = False
    iterations: int = 0
    residual: float = math.inf
    values: Dict[Cell, float] = field(default_factory=dict)
    policy: Dict[Cell, int] = field(default_factory=dict)
    path: List[Cell] = field(default_factory=list)
    waypoints: List[Tuple[float, float]] = field(default_factory=list)
    map_version: int = 0
    deltas: List[float] = field(default_factory=list)
    bellman_residuals: Dict[Cell, float] = field(default_factory=dict)
    goal: Optional[Cell] = None


class MDPPlanner:
    def __init__(self, grid: GridMap, config: Optional[Config] = None):
        self.config = config or Config()
        self.map_version = 0
        self.update_map(grid)

    def update_map(self, grid: GridMap):
        """Replace the snapshot and invalidate results; call plan to replan."""
        self.grid = grid
        self.map_version += 1
        self._cached_policy = None
        cfg = self.config
        obstacles = [(x, y) for y, row in enumerate(grid.rows)
                     for x, value in enumerate(row) if value >= cfg.occupied_threshold]
        distances = None
        if obstacles and distance_transform_edt is not None:
            # On a half-cell lattice, occupied squares include their boundaries.
            # Sampling at cell centers gives the exact distance to those squares.
            free = np.ones((grid.height * 2 + 1, grid.width * 2 + 1), dtype=bool)
            for x, y in obstacles:
                free[2*y:2*y+3, 2*x:2*x+3] = False
            distances = distance_transform_edt(free)[1::2, 1::2] * .5
        self.blocked = set(obstacles)
        self.clearance = {}
        for y in range(grid.height):
            for x in range(grid.width):
                # Distance is measured to occupied square boundaries, in meters.
                distance = (float(distances[y, x]) * grid.resolution if distances is not None else min(
                    (math.hypot(max(abs(x - ox) - 0.5, 0), max(abs(y - oy) - 0.5, 0))
                     * grid.resolution for ox, oy in obstacles), default=math.inf))
                self.clearance[x, y] = distance
                border = min(x + 0.5, y + 0.5, grid.width - x - 0.5,
                             grid.height - y - 0.5) * grid.resolution
                if cfg.robot_radius > 0 and min(distance, border) <= cfg.robot_radius:
                    self.blocked.add((x, y))
        self.states = tuple((x, y) for y in range(grid.height) for x in range(grid.width)
                            if (x, y) not in self.blocked)

    def _move(self, state, action):
        dx, dy = DIRECTIONS[action]
        x, y = state
        target = (x + dx, y + dy)
        collision = not self.grid.contains(target) or target in self.blocked
        if dx and dy:
            collision = collision or (x + dx, y) in self.blocked or (x, y + dy) in self.blocked
        return (state, True) if collision else (target, False)

    def transitions(self, state: Cell, action: int, goal: Cell):
        """Collision attempts stay in place; terminal goal has zero future reward."""
        if state not in self.clearance or state in self.blocked or action not in range(8):
            raise ValueError("Invalid state or action")
        if state == goal:
            return (Outcome(1.0, goal, 0.0),)
        cfg = self.config
        p = cfg.intended_probability
        outcomes = []
        for direction, probability in ((action, p), ((action - 1) % 8, (1 - p) / 2),
                                       ((action + 1) % 8, (1 - p) / 2)):
            if probability == 0:
                continue
            target, collision = self._move(state, direction)
            if collision:
                reward = cfg.collision_reward
            elif target == goal:
                reward = cfg.goal_reward
            else:
                reward = cfg.step_reward
                if self.grid.rows[target[1]][target[0]] == -1:
                    reward -= cfg.unknown_cost
                if cfg.proximity_radius > 0:
                    reward -= cfg.proximity_cost * max(0.0, 1 - self.clearance[target] / cfg.proximity_radius)
            outcomes.append(Outcome(probability, target, reward, collision))
        return tuple(outcomes)

    def admissible_actions(self, state):
        """Only choose collision-free intended moves; slips can still collide."""
        return tuple(a for a in range(8) if not self._move(state, a)[1])

    def goal_component(self, goal):
        """Return cells geometrically connected to the goal without corner cutting."""
        queue, seen = deque([goal]), {goal}
        while queue:
            state = queue.popleft()
            for action in self.admissible_actions(state):
                target, _ = self._move(state, action)
                if target not in seen:
                    seen.add(target)
                    queue.append(target)
        return seen

    def bellman_update(self, values, goal):
        """Independently apply the Bellman operator on the goal-connected domain."""
        updated = {goal: 0.0}
        for state in values:
            if state == goal:
                continue
            updated[state] = max(
                sum(o.probability * (o.reward + self.config.discount * values[o.next_state])
                    for o in self.transitions(state, action, goal))
                for action in self.admissible_actions(state))
        return updated

    def plan(self, start: Cell, goal: Cell) -> PlanResult:
        result = PlanResult("invalid_start", map_version=self.map_version, goal=goal)
        if not self.grid.contains(start) or start in self.blocked:
            return result
        if not self.grid.contains(goal) or goal in self.blocked:
            result.status = "invalid_goal"
            return result
        began = perf_counter()
        cached = self._cached_policy
        if cached is not None and cached.goal == goal:
            result = deepcopy(cached)
            return self._finish_plan(result, start, goal, began, reused=True)
        connected = self.goal_component(goal)
        if start not in connected:
            result.status = "unreachable"
            return result
        cfg = self.config
        # Unreachable components are deliberately excluded, especially for gamma=1.
        model = {state: {action: self.transitions(state, action, goal)
                         for action in self.admissible_actions(state)}
                 for state in self.states if state in connected and state != goal}
        values = dict.fromkeys((s for s in self.states if s in connected), 0.0)

        def q_value(outcomes, current):
            return sum(o.probability * (o.reward + cfg.discount * current[o.next_state]) for o in outcomes)

        for iteration in range(1, cfg.max_iterations + 1):
            updated = {goal: 0.0}
            for state, actions in model.items():
                updated[state] = max(q_value(action, values) for action in actions.values())
            delta = max(abs(updated[state] - values[state]) for state in values)
            result.deltas.append(delta)
            values = updated
            if delta < cfg.tolerance:
                break
        checked = self.bellman_update(values, goal)
        result.bellman_residuals = {s: abs(checked[s] - values[s]) for s in values}
        residual = max(result.bellman_residuals.values(), default=0.0)
        result.values, result.iterations, result.residual = values, iteration, residual
        result.converged = result.deltas[-1] < cfg.tolerance and residual < cfg.tolerance
        result.policy = {state: max(actions, key=lambda a: q_value(actions[a], values))
                         for state, actions in model.items()}
        if result.converged:
            self._cached_policy = deepcopy(result)
        return self._finish_plan(result, start, goal, began, reused=False)

    def _finish_plan(self, result, start, goal, began, *, reused):
        logging.getLogger('mdp_policy').info(
            'MDP policy: map_version=%d start=%s goal=%s reused=%s iterations=%d '
            'converged=%s elapsed_s=%.4f',
            self.map_version, start, goal, reused, 0 if reused else result.iterations,
            result.converged, perf_counter()-began)
        if not result.converged:
            result.status = "not_converged"
            return result
        if start not in result.values:
            result.status = "unreachable"
            return result
        state, seen = start, {start}
        path = [start]
        while state != goal:
            target, collision = self._move(state, result.policy[state])
            if collision or target in seen:
                result.status = "policy_cycle"
                return result
            path.append(target)
            seen.add(target)
            state = target
        result.status, result.path = "success", path
        result.waypoints = [self.grid.cell_to_world(cell) for cell in path]
        return result

    def simulate(self, result: PlanResult, start: Cell, goal: Cell,
                 seed: int = 0, max_steps: int = 1000):
        """Sample a policy with a fixed seed; this is not a physics simulation."""
        if result.map_version != self.map_version or not result.converged:
            raise ValueError("Policy is stale or not converged")
        if start not in result.values or goal != result.goal:
            raise ValueError("Start or goal does not match the policy")
        if not isinstance(max_steps, int) or max_steps < 0:
            raise ValueError("max_steps must be nonnegative")
        rng, state, path = random.Random(seed), start, [start]
        reward, discounted_return, collisions = 0.0, 0.0, 0
        min_clearance = self.clearance[start]
        traveled_distance = 0.0
        for step in range(max_steps):
            if state == goal:
                break
            outcomes = self.transitions(state, result.policy[state], goal)
            sample, cumulative, selected = rng.random(), 0.0, outcomes[-1]
            for outcome in outcomes:
                cumulative += outcome.probability
                if sample < cumulative:
                    selected = outcome
                    break
            traveled_distance += math.dist(state, selected.next_state) * self.grid.resolution
            state = selected.next_state
            min_clearance = min(min_clearance, self.clearance[state])
            discounted_return += self.config.discount ** step * selected.reward
            reward += selected.reward
            collisions += int(selected.collision)
            path.append(state)
        return {"status": "success" if state == goal else "timeout", "path": path,
                "steps": len(path) - 1, "collision_attempts": collisions, "reward": reward,
                "discounted_return": discounted_return, "min_clearance_m": min_clearance,
                "distance_m": traveled_distance}
