"""Select a conservative map-frame pre-approach pose, without ROS or motion."""
from dataclasses import dataclass
import math
from .geometry import compose, pose3
from .spatial_review import rectangle, polygon_at, polygon_distance, sweep_clearance
from .core import GridMap
from .astar import create_planner, AStarPlanner


@dataclass(frozen=True)
class DockingCapture:
    """Pinned Imi interface limits; nominal geometry is not visual acceptance."""
    minimum_entry_range: float = 0.95
    maximum_entry_range: float = 1.842
    handover_tip_gap: float = 0.20
    maximum_alignment_travel: float = 0.35
    alignment_reserve: float = 0.05

    def __post_init__(self):
        for key,value in vars(self).items():
            if isinstance(value,bool) or not isinstance(value,(int,float)) or not math.isfinite(value) or value<=0:
                raise ValueError('Docking limit must be positive and finite: '+key)
        if self.minimum_entry_range>=self.maximum_entry_range:
            raise ValueError('Invalid docking entry range')
        if self.alignment_reserve>=self.maximum_alignment_travel:
            raise ValueError('Alignment reserve consumes the complete docking travel budget')

    def review(self,tip_gap,fork_tip_forward):
        entry=fork_tip_forward+tip_gap
        travel=abs(tip_gap-self.handover_tip_gap)
        blockers=[]
        if not self.minimum_entry_range<=entry<=self.maximum_entry_range:
            blockers.append('docking_entry_range')
        if travel+self.alignment_reserve>self.maximum_alignment_travel+1e-10:
            blockers.append('docking_alignment_travel')
        return dict(entry_range_m=entry,nominal_alignment_travel_m=travel,
                    alignment_reserve_m=self.alignment_reserve,blockers=blockers,
                    actual_visibility_and_capture_verified=False)


@dataclass(frozen=True)
class ApproachConfig:
    pallet_length: float = 0.60
    pallet_width: float = 0.80
    fork_tip_forward: float = 0.90
    minimum_tip_gap: float = 0.20
    preferred_tip_gap: float = 0.30
    candidate_tip_gaps: tuple = (0.20, 0.25, 0.30, 0.35, 0.40, 0.50, 0.60, 0.70, 0.80, 1.00)
    extra_clearance: float = 0.05
    docking_capture: DockingCapture | None = DockingCapture()

    def __post_init__(self):
        for key in ('pallet_length', 'pallet_width', 'fork_tip_forward',
                    'minimum_tip_gap', 'preferred_tip_gap', 'extra_clearance'):
            value = getattr(self, key)
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
                raise ValueError(key+' must be positive and finite')
        gaps = tuple(self.candidate_tip_gaps)
        if self.preferred_tip_gap < self.minimum_tip_gap:
            raise ValueError('Preferred gap must not be smaller than minimum_tip_gap')
        if not 1 <= len(gaps) <= 20 or any(isinstance(v, bool) or not isinstance(v, (int, float))
                or not math.isfinite(v) or v < self.minimum_tip_gap for v in gaps):
            raise ValueError('Supply 1..20 finite gaps no smaller than minimum_tip_gap')
        object.__setattr__(self, 'candidate_tip_gaps', tuple(sorted(set(gaps))))
        if self.docking_capture is not None and not isinstance(self.docking_capture,DockingCapture):
            raise ValueError('docking_capture must be DockingCapture or None for an explicit numeric fixture')


def candidates_for_target(target, config):
    """Target is the pallet center; yaw faces inward through its local -X face."""
    target = pose3(target)
    return [dict(tip_gap_m=gap,
                 pose=compose(target, (-config.pallet_length/2-config.fork_tip_forward-gap, 0, 0)))
            for gap in config.candidate_tip_gaps]


def select_approach(source, engine, start, target, base_radius, config=None, evaluate_all=False):
    """Filter candidates before ranking preferred gap, path length, and clearance.

    The engine must use the same source snapshot, unknown-blocked pooling, and
    base_radius + extra_clearance + half planning-cell diagonal inflation.
    A full circular envelope covers final-yaw alignment and intermediate turns.
    This function neither asserts frame calibration nor enables control.
    """
    config = config or ApproachConfig()
    start, target = pose3(start), pose3(target)
    if not math.isfinite(base_radius) or base_radius < config.fork_tip_forward:
        raise ValueError('A positive geometry-derived base radius is required')
    required_radius = base_radius+config.extra_clearance
    if engine.config.robot_radius+1e-10 < required_radius+engine.grid.resolution/math.sqrt(2):
        raise ValueError('Planner inflation does not include the approach clearance')
    if any(value == -1 for row in engine.grid.rows for value in row):
        raise ValueError('Approach planning must block unknown cells')
    try:
        initial_cell=engine.grid.world_to_cell(*start[:2])
    except ValueError:
        initial_cell=None
    if initial_cell is None or initial_cell in engine.blocked:
        return dict(status='no_safe_candidate', selected_pose=None, selected_tip_gap_m=None,
                    candidates=[], blockers=['invalid_start']), None
    pallet = polygon_at(rectangle(-config.pallet_length/2, -config.pallet_width/2,
                                  config.pallet_length, config.pallet_width), target)
    # A currently supplied map-frame target is an obstacle even if high-mounted
    # LiDAR misses it. Add it only to a private planning copy, never to SLAM.
    rows = [list(row) for row in engine.grid.rows]
    added = 0
    resolution = engine.grid.resolution
    for j, row in enumerate(rows):
        for i, value in enumerate(row):
            cell = polygon_at(rectangle(i*resolution, j*resolution, resolution, resolution),
                              (*engine.grid.origin, engine.grid.origin_yaw))
            if value < engine.config.occupied_threshold and polygon_distance(cell, pallet) <= 1e-10:
                row[i] = 100
                added += 1
    overlay = GridMap(rows, resolution, engine.grid.origin, engine.grid.origin_yaw)
    engine = create_planner(overlay, 'astar' if isinstance(engine, AStarPlanner) else 'mdp', engine.config)
    evaluations = [dict(candidate, blockers=[], selected=False, final_yaw_rad=target[2])
                   for candidate in candidates_for_target(target, config)]
    for candidate in evaluations:
        if config.docking_capture is not None:
            capture=config.docking_capture.review(candidate['tip_gap_m'],config.fork_tip_forward)
            candidate['docking_capture']=capture
            candidate['blockers'].extend(capture['blockers'])
    accepted = []
    try:
        start_cell = engine.grid.world_to_cell(*start[:2])
    except ValueError:
        return dict(status='invalid_start', selected_pose=None, selected_tip_gap_m=None, candidates=[]), None
    order = sorted(range(len(evaluations)), key=lambda i: (
        round(abs(evaluations[i]['tip_gap_m']-config.preferred_tip_gap), 12), i))
    for index in order:
        candidate = evaluations[index]
        if candidate['blockers']:
            continue
        deviation = round(abs(candidate['tip_gap_m']-config.preferred_tip_gap), 12)
        if accepted and not evaluate_all and deviation > min(item[0][0] for item in accepted):
            candidate['not_evaluated'] = 'lower_gap_priority'
            continue
        pose = candidate['pose']
        row = candidate
        # Remain outside the complete planning envelope before any docking.
        goal_pallet_gap = polygon_distance([pose[:2]], pallet)-engine.config.robot_radius
        row['goal_pallet_planning_gap_m'] = goal_pallet_gap
        if goal_pallet_gap <= 1e-10:
            row['blockers'].append('pallet_goal_clearance')
            continue
        try:
            goal_cell = engine.grid.world_to_cell(*pose[:2])
        except ValueError:
            row['blockers'].append('goal_outside_map')
            continue
        result = engine.plan(start_cell, goal_cell)
        row['planner_status'] = result.status
        if result.status != 'success':
            row['blockers'].append('route_'+result.status)
            continue
        points = [start[:2]]+list(result.waypoints)+[pose[:2]]
        # Check both exact-pose connectors, not just grid-center endpoints.
        sweep = sweep_clearance(source, [(*p, 0) for p in points], [(0, 0)], required_radius)
        pallet_clearance = min(polygon_distance([a, b], pallet) for a, b in zip(points, points[1:]))
        row.update(path_map=points, map_sweep=sweep,
                   path_length_m=sum(math.dist(a, b) for a, b in zip(points, points[1:])),
                   path_pallet_clearance_m=pallet_clearance-required_radius)
        if not sweep['clear']:
            row['blockers'].append('continuous_map_clearance')
        if pallet_clearance <= required_radius+1e-10:
            row['blockers'].append('continuous_pallet_clearance')
        if not row['blockers']:
            gaps = [v-required_radius for v in sweep['clearance_lower_bounds_m'].values() if v is not None]
            row['minimum_reserved_clearance_m'] = min(gaps+[pallet_clearance-required_radius])
            rank = (deviation, row['path_length_m'],
                    -row['minimum_reserved_clearance_m'], index)
            accepted.append((rank, row, result))
    report = dict(status='no_safe_candidate', selected_pose=None, selected_tip_gap_m=None,
                  candidates=evaluations, base_radius_m=base_radius,
                  reserved_radius_m=required_radius,
                  planning_radius_m=engine.config.robot_radius,
                  local_target_overlay=dict(cells_added=added, source_map_modified=False),
                  ranking='preferred_tip_gap, path_length, descending_clearance, stable_index',
                  all_candidates_evaluated=evaluate_all,
                  docking_capture_limits=(None if config.docking_capture is None else vars(config.docking_capture)),
                  contract='navigation arrival only; no docking or motion enable')
    if not accepted:
        return report, None
    _, chosen, result = min(accepted, key=lambda item: item[0])
    chosen['selected'] = True
    report.update(status='success', selected_pose=chosen['pose'],
                  selected_tip_gap_m=chosen['tip_gap_m'])
    return report, result
