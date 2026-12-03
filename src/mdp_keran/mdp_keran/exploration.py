"""Known-space observation goals and bounded coverage progress; no ROS or motion."""
from array import array
from collections import defaultdict
from dataclasses import dataclass, replace
import hashlib
import heapq
import json
import math
from .core import Config
from .astar import create_planner
from .geometry import pose3
from .map_adapter import LIVE_PLANNING_MAX_RESOLUTION, prepare_grid
from .spatial_review import sweep_clearance
from .tracking import straight_run_waypoints


@dataclass(frozen=True)
class ExplorationConfig:
    observation_range: float = 3.0
    field_of_view: float = math.pi
    extra_clearance: float = .05
    minimum_travel: float = .30
    minimum_gain_area: float = .01
    focused_minimum_gain_cells: int = 1
    exclusion_radius: float = .50
    max_cells: int = 2500
    visibility_candidates: int = 64
    route_candidates: int = 4
    map_wait_seconds: float = 20.0
    execution_timeout: float = 120.0
    max_failed_steps: int = 3

    def __post_init__(self):
        for name, value in vars(self).items():
            if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value) or value <= 0:
                raise ValueError(name+' must be positive and finite')
        for name in ('max_cells', 'visibility_candidates', 'route_candidates', 'max_failed_steps', 'focused_minimum_gain_cells'):
            if not isinstance(getattr(self, name), int):
                raise ValueError(name+' must be an integer')
        if self.field_of_view > 2*math.pi or self.route_candidates > self.visibility_candidates:
            raise ValueError('Invalid field of view or candidate limits')


def grid_key(grid, encoded_cells=None):
    """Content identity, including the map coordinate geometry."""
    digest = hashlib.sha256(repr(grid_geometry(grid)).encode())
    if encoded_cells is not None:
        digest.update(encoded_cells)
    else:
        for row in grid.rows:
            digest.update(array('b', row))
    return digest.hexdigest()


def grid_geometry(grid):
    return (grid.width, grid.height, grid.resolution, grid.origin, grid.origin_yaw)


def validate_focus(bounds):
    if bounds is None or bounds == [] or bounds == ():
        return None
    if (not isinstance(bounds, (list, tuple)) or len(bounds) != 4 or any(isinstance(v, bool) or not isinstance(v, (int, float)) or
                              not math.isfinite(v) for v in bounds) or
            bounds[0] >= bounds[2] or bounds[1] >= bounds[3]):
        raise ValueError('Focus bounds must be finite [xmin, ymin, xmax, ymax] in the current map frame')
    return tuple(bounds)


def frontier_cells(grid):
    """First unknown cells sharing an edge with an explicitly free cell."""
    return [(x, y) for y, row in enumerate(grid.rows) for x, value in enumerate(row)
            if value == -1 and any(grid.contains((x+dx, y+dy)) and grid.rows[y+dy][x+dx] == 0
                                  for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)))]


def ray_cells(grid, start, finish):
    """Supercover traversal, including both sides of grid-line/corner touches."""
    c, s = math.cos(grid.origin_yaw), math.sin(grid.origin_yaw)
    def local(p):
        x, y = p[0]-grid.origin[0], p[1]-grid.origin[1]
        return ((c*x+s*y)/grid.resolution, (-s*x+c*y)/grid.resolution)
    x, y = local(start)
    bx, by = local(finish)
    dx, dy = bx-x, by-y
    ix, iy = math.floor(x), math.floor(y)
    tx, ty = math.floor(bx), math.floor(by)
    sx, sy = (1 if dx > 0 else -1), (1 if dy > 0 else -1)
    ax = ((ix+1-x) if dx > 0 else (x-ix))/abs(dx) if abs(dx) > 1e-12 else math.inf
    ay = ((iy+1-y) if dy > 0 else (y-iy))/abs(dy) if abs(dy) > 1e-12 else math.inf
    stepx, stepy = (1/abs(dx) if abs(dx) > 1e-12 else math.inf), (1/abs(dy) if abs(dy) > 1e-12 else math.inf)
    parallel_x = abs(dx) <= 1e-12 and abs(x-round(x)) < 1e-10
    parallel_y = abs(dy) <= 1e-12 and abs(y-round(y)) < 1e-10
    seen = set()
    def touched(i, j):
        cells = [(i, j)]
        if parallel_x: cells += [(i-1, j)]
        if parallel_y: cells += [(i, j-1)]
        if parallel_x and parallel_y: cells += [(i-1, j-1)]
        for cell in cells:
            if cell not in seen:
                seen.add(cell)
                yield cell
    # The footprint check also covers these cells at the sensor/base origin.
    yield from touched(ix, iy)
    for _ in range(abs(tx-ix)+abs(ty-iy)+3):
        if (ix, iy) == (tx, ty):
            return
        if abs(ax-ay) < 1e-10:
            yield from touched(ix+sx, iy)
            yield from touched(ix, iy+sy)
            ix, iy = ix+sx, iy+sy
            ax, ay = ax+stepx, ay+stepy
        elif ax < ay:
            ix, ax = ix+sx, ax+stepx
        else:
            iy, ay = iy+sy, ay+stepy
        yield from touched(ix, iy)


def visible_frontier(grid, origin, target):
    """Do not count unknown cells behind the first unknown or an occluder."""
    for cell in ray_cells(grid, origin, grid.cell_to_world(target)):
        if not grid.contains(cell):
            return False
        value = grid.rows[cell[1]][cell[0]]
        if cell == target:
            return value == -1
        if value != 0:
            return False
    return False


def reachable_distances(engine, start):
    costs, queue = {start: 0.0}, [(0.0, start)]
    while queue:
        distance, cell = heapq.heappop(queue)
        if distance > costs[cell]:
            continue
        for action in engine.admissible_actions(cell):
            other, _ = engine._move(cell, action)
            new = distance+math.dist(cell, other)*engine.grid.resolution
            if new < costs.get(other, math.inf):
                costs[other] = new
                heapq.heappush(queue, (new, other))
    return costs


def select_exploration_goal(source, start, base_radius, config=None,
                            planner_config=None, algorithm='mdp', excluded=(), focus_bounds=None, *,
                            exclude_goal=None, travel_cost_weight=1.0, coarse_frontiers=False):
    """Rank bounded observation candidates, then verify the chosen route.

    Visibility is a planar base-centered hypothesis, not a sensor measurement.
    Unknown cells remain obstacles; even a failed search never relaxes geometry.
    """
    config = config or ExplorationConfig()
    focus_bounds = validate_focus(focus_bounds)
    start = pose3(start)
    if isinstance(base_radius, bool) or not math.isfinite(base_radius) or base_radius <= 0:
        raise ValueError('A positive geometry-derived radius is required')
    radius = base_radius+config.extra_clearance
    cfg = planner_config or Config()
    # Explicitly free source cells are the only motion/observation surface.
    # prepare_grid already blocks unknown; other nonzero occupancy is blocked too.
    from .core import GridMap
    strict = GridMap([[100 if v != 0 else 0 for v in row] for row in source.rows],
                     source.resolution, source.origin, source.origin_yaw)
    planning, factor = prepare_grid(strict, config.max_cells, cfg.occupied_threshold, False,
                                    max_resolution=LIVE_PLANNING_MAX_RESOLUTION)
    cfg = replace(cfg, robot_radius=radius+planning.resolution/math.sqrt(2))
    engine = create_planner(planning, algorithm, cfg)
    frontiers = frontier_cells(source)
    if focus_bounds:
        xmin, ymin, xmax, ymax = focus_bounds
        frontiers = [f for f in frontiers if xmin <= source.cell_to_world(f)[0] <= xmax
                     and ymin <= source.cell_to_world(f)[1] <= ymax]
    report = dict(status='no_informative_reachable_goal', selected_pose=None, path_map=[],
                  visible_unknown_cells=[], source_map_modified=False, unknown_traversal=False,
                  map_key=grid_key(source), frontier_cells=len(frontiers),
                  focus_bounds_map=focus_bounds,
                  unknown_cells=sum(v == -1 for row in source.rows for v in row),
                  source_cells=source.width*source.height, base_radius_m=base_radius,
                  reserved_radius_m=radius, planning_radius_m=cfg.robot_radius,
                  pooling_factor=factor, reachable_cells=0, visibility_candidates_evaluated=0,
                  route_candidates_evaluated=0, search_limited=False,
                  best_visible_boundary_cells=0, route_rejections={},
                  sensing_assumption='base-centered planar range/FOV; predicted first-boundary area only',
                  provider_controls_motion=False)
    if report['unknown_cells'] == 0:
        report['status'] = 'no_unknown_cells_in_snapshot'
        return report
    if focus_bounds and not frontiers:
        report['status'] = 'no_frontier_in_focus'
        return report
    try:
        cell = planning.world_to_cell(*start[:2])
    except ValueError:
        cell = None
    if cell is None or cell in engine.blocked:
        report['status'] = 'invalid_start'
        return report
    distances = reachable_distances(engine, cell)
    report['reachable_cells'] = len(distances)
    points = [(f, source.cell_to_world(f)) for f in frontiers]
    # Rank using one weighted representative per 25 cm bin. Only shortlisted
    # directions expand those bins and raytrace against the original map.
    bin_size = LIVE_PLANNING_MAX_RESOLUTION
    bins = defaultdict(list)
    if coarse_frontiers:
        for f, point in points:
            bins[tuple(math.floor(v/bin_size) for v in point)].append((f, point))
        representatives = {k: (members[0][1], members) for k, members in bins.items()}
    geometric = []
    minimum_cells = (config.focused_minimum_gain_cells if focus_bounds else
                     max(1, math.ceil(config.minimum_gain_area/source.resolution**2-1e-9)))
    report['minimum_gain_cells_required'] = minimum_cells
    for goal_cell, distance in distances.items():
        goal = planning.cell_to_world(goal_cell)
        if ((exclude_goal is not None and exclude_goal(goal))
                or distance < config.minimum_travel
                or any(math.dist(goal, p[:2]) <= config.exclusion_radius for p in excluded)):
            continue
        if coarse_frontiers:
            reach = math.ceil(config.observation_range/bin_size)
            gx, gy = (math.floor(v/bin_size) for v in goal)
            nearby = []
            for iy in range(gy-reach, gy+reach+1):
                for ix in range(gx-reach, gx+reach+1):
                    entry = representatives.get((ix, iy))
                    if entry is not None and math.dist(goal, entry[0]) <= config.observation_range:
                        nearby.append(entry)
        else:
            nearby = [(p, [(f, p)]) for f, p in points if math.dist(goal, p) <= config.observation_range]
        if not nearby or sum(len(members) for _, members in nearby) < minimum_cells:
            continue
        nearest, _ = min(nearby, key=lambda item: (math.dist(goal, item[0]), item[1][0][0]))
        heading = math.atan2(nearest[1]-goal[1], nearest[0]-goal[0])
        facing = [members for p, members in nearby if abs(math.atan2(
            math.sin(math.atan2(p[1]-goal[1], p[0]-goal[0])-heading),
            math.cos(math.atan2(p[1]-goal[1], p[0]-goal[0])-heading))) <= config.field_of_view/2+1e-10]
        gain = sum(map(len, facing))
        geometric.append((-gain/(1+travel_cost_weight*distance), distance, goal_cell, goal, heading, facing))
    geometric.sort(key=lambda item: item[:3])
    report['search_limited'] = len(geometric) > config.visibility_candidates
    informative = []
    for _, distance, goal_cell, goal, heading, facing in geometric[:config.visibility_candidates]:
        visible = []
        for members in facing:
            for f, point in members:
                if coarse_frontiers:
                    angle = math.atan2(point[1]-goal[1], point[0]-goal[0])-heading
                    if (math.dist(point, goal) > config.observation_range
                            or abs(math.remainder(angle, 2*math.pi)) > config.field_of_view/2+1e-10):
                        continue
                if visible_frontier(source, goal, f):
                    visible.append(f)
        report['visibility_candidates_evaluated'] += 1
        report['best_visible_boundary_cells'] = max(report['best_visible_boundary_cells'], len(visible))
        if len(visible) >= minimum_cells:
            area = len(visible)*source.resolution**2
            informative.append((-area/(1+travel_cost_weight*distance), distance, goal_cell, goal, heading, visible))
    informative.sort(key=lambda item: item[:3])
    report['search_limited'] |= len(informative) > config.route_candidates
    for _, _, goal_cell, goal, heading, visible in informative[:config.route_candidates]:
        result = engine.plan(cell, goal_cell)
        report['route_candidates_evaluated'] += 1
        if result.status != 'success':
            report['route_rejections'][result.status] = report['route_rejections'].get(result.status, 0)+1
            continue
        path = [start[:2]]+result.waypoints
        sweep_path = [path[0], *straight_run_waypoints(path[0], path[1:])] if coarse_frontiers else path
        sweep = sweep_clearance(source, [(*p, 0) for p in sweep_path], [(0, 0)], radius,
                                contacts_only=coarse_frontiers)
        if not sweep['clear']:
            report['route_rejections']['continuous_clearance'] = report['route_rejections'].get('continuous_clearance', 0)+1
            continue
        report.update(status='success', selected_pose=(*goal, heading), path_map=path,
                      visible_unknown_cells=visible, predicted_boundary_area_m2=len(visible)*source.resolution**2,
                      path_length_m=sum(math.dist(a, b) for a, b in zip(path, path[1:])),
                      map_sweep=sweep, planner_status=result.status, planner_iterations=result.iterations)
        return report
    return report


class CoverageSession:
    """Proposal-ID lifecycle; the consumer attests stopping and control release."""
    def __init__(self, config=None):
        self.config = config or ExplorationConfig()
        self.phase = 'ready'
        self.proposal = self.proposal_id = self.geometry = None
        self.excluded = []
        self.failed_steps = 0
        self.deadline = math.inf
        self.arrival_stamp_ns = 0
        self.post_arrival_map = False
        self.resolved_cells = 0
        self.execution_open = False

    def offer(self, report, proposal_id, grid):
        if self.phase not in ('ready', 'proposed') or report['status'] != 'success':
            raise ValueError('Cannot offer a goal in the current phase')
        self.proposal, self.proposal_id = report, proposal_id
        self.geometry = grid_geometry(grid)
        self.phase = 'proposed'

    def withdraw(self):
        if self.phase == 'proposed':
            self.phase = 'ready'
            self.proposal = self.proposal_id = None

    def event(self, proposal_id, event, now, map_stamp_ns, stopped_and_released=False):
        if proposal_id != self.proposal_id or not proposal_id:
            raise ValueError('Stale or unknown proposal_id')
        if event == 'started' and self.phase == 'proposed':
            self.phase = 'navigating'
            self.execution_open = True
            self.deadline = now+self.config.execution_timeout
        elif event == 'arrived' and self.phase == 'navigating' and stopped_and_released is True:
            self.phase = 'observing'
            self.execution_open = False
            self.deadline = now+self.config.map_wait_seconds
            self.arrival_stamp_ns = map_stamp_ns
            self.post_arrival_map = False
            self.resolved_cells = 0
        elif (event == 'failed' and (self.phase in ('navigating', 'observing') or self.phase.startswith('paused_'))
              and stopped_and_released is True):
            self.execution_open = False
            old_phase = self.phase
            self.fail_step()
            if old_phase in ('paused_map_geometry_changed', 'paused_map_frame_changed'):
                self.phase = old_phase
        else:
            raise ValueError('Invalid event/phase or missing stopped_and_released attestation')

    def fail_step(self):
        self.excluded.append(self.proposal['selected_pose'])
        self.failed_steps += 1
        self.phase = 'paused_no_progress' if self.failed_steps >= self.config.max_failed_steps else 'ready'
        self.proposal_id = None

    def update(self, grid, stamp_ns, now):
        if self.phase in ('proposed', 'navigating', 'observing') and grid_geometry(grid) != self.geometry:
            self.phase = 'paused_map_geometry_changed'
            return
        if self.phase == 'observing' and stamp_ns > self.arrival_stamp_ns:
            self.post_arrival_map = True
            self.resolved_cells = sum(grid.rows[y][x] != -1 for x, y in self.proposal['visible_unknown_cells'])
            enough = (self.resolved_cells >= self.config.focused_minimum_gain_cells
                      if self.proposal.get('focus_bounds_map') else
                      self.resolved_cells*grid.resolution**2+1e-10 >= self.config.minimum_gain_area)
            if enough:
                self.phase, self.failed_steps, self.proposal_id = 'ready', 0, None
                return
        if self.phase == 'navigating' and now >= self.deadline:
            self.phase = 'paused_execution_timeout'
        elif self.phase == 'observing' and now >= self.deadline:
            if self.post_arrival_map:
                self.fail_step()
            else:
                self.phase = 'paused_map_timeout'
