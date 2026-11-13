"""Observation visibility, full-body routes, and bounded coverage progress."""
from dataclasses import replace
import math
import pytest
from mdp_keran.core import GridMap
from mdp_keran.geometry import compose
from mdp_keran.exploration import (ExplorationConfig, CoverageSession, select_exploration_goal,
                                   ray_cells, visible_frontier, grid_key)


def fixture_grid():
    return GridMap([[0 if x < 30 else -1 for x in range(40)] for _ in range(40)], .25)


def selected():
    grid = fixture_grid()
    return grid, select_exploration_goal(grid, (2., 5., 0.), .25, algorithm='astar')


def test_goal_stays_known_with_complete_route_and_faces_observation():
    grid, report = selected()
    assert report['status'] == 'success'
    assert report['map_sweep']['clear']
    assert report['selected_pose'][0]+report['reserved_radius_m'] < 7.5
    assert math.cos(report['selected_pose'][2]) > 0
    assert all(grid.rows[y][x] == -1 for x, y in report['visible_unknown_cells'])
    assert report['predicted_boundary_area_m2'] >= .01
    assert report['provider_controls_motion'] is False


def test_exclusions_choose_a_different_safe_observation_position():
    grid, first = selected()
    report = select_exploration_goal(grid, (2., 5., 0.), .25, algorithm='astar', excluded=[first['selected_pose']])
    assert report['status'] == 'success'
    assert math.dist(report['selected_pose'][:2], first['selected_pose'][:2]) > .50


def test_source_is_immutable_and_unknown_is_never_relabeled_free():
    grid = fixture_grid()
    key = grid_key(grid)
    report = select_exploration_goal(grid, (2., 5., 0.), .25, algorithm='astar')
    assert grid_key(grid) == key == report['map_key']
    assert report['unknown_cells'] == 400 and not report['unknown_traversal']


def test_visibility_rejects_wall_and_hidden_unknown():
    rows = [[0]*6 for _ in range(4)]
    rows[1][3] = -1
    rows[1][2] = 100
    assert not visible_frontier(GridMap(rows), (.5, 1.5), (3, 1))
    rows[1][2] = -1
    assert not visible_frontier(GridMap(rows), (.5, 1.5), (3, 1))
    assert visible_frontier(GridMap(rows), (.5, 1.5), (2, 1))


def test_corner_and_grid_line_occlusion_are_conservative():
    rows = [[0]*4 for _ in range(4)]
    rows[2][2], rows[0][1] = -1, 100
    assert not visible_frontier(GridMap(rows), (.5, .5), (2, 2))
    assert (0, 1) in list(ray_cells(GridMap(rows), (1., .5), (1., 3.5)))


def test_rotation_and_translation_preserve_safe_map_frame_semantics():
    grid = fixture_grid()
    transform = (4., -3., .7)
    rotated = GridMap(grid.rows, grid.resolution, transform[:2], transform[2])
    report = select_exploration_goal(rotated, compose(transform, (2., 5., 0.)), .25, algorithm='astar')
    assert report['status'] == 'success' and report['map_sweep']['clear']
    assert math.cos(report['selected_pose'][2]-transform[2]) > 0


def test_no_unknown_is_only_a_snapshot_statement():
    report = select_exploration_goal(GridMap([[0]*20 for _ in range(20)]), (5., 5., 0.), 1.03, algorithm='astar')
    assert report['status'] == 'no_unknown_cells_in_snapshot' and report['selected_pose'] is None


def test_no_observation_range_does_not_relax_vehicle_or_unknown_policy():
    grid = fixture_grid()
    report = select_exploration_goal(grid, (2., 5., 0.), .25,
                                     replace(ExplorationConfig(), observation_range=.2), algorithm='astar')
    assert report['status'] == 'no_informative_reachable_goal'
    assert report['selected_pose'] is None and report['base_radius_m'] == .25


def test_map_frame_focus_restricts_predicted_cells_without_claiming_completion():
    grid = fixture_grid()
    report = select_exploration_goal(grid, (2., 5., 0.), .25, algorithm='astar', focus_bounds=(7.5, 4., 8., 6.))
    assert report['status'] == 'success'
    assert all(4. <= grid.cell_to_world(c)[1] <= 6. for c in report['visible_unknown_cells'])
    empty = select_exploration_goal(grid, (2., 5., 0.), .25, algorithm='astar', focus_bounds=(1., 1., 2., 2.))
    assert empty['status'] == 'no_frontier_in_focus'


@pytest.mark.parametrize('bounds', [0, False, [2, 0, 1, 1], [0, 0, float('inf'), 1]])
def test_invalid_focus_does_not_silently_expand_to_whole_map(bounds):
    with pytest.raises(ValueError):
        select_exploration_goal(fixture_grid(), (2., 5., 0.), .25, algorithm='astar', focus_bounds=bounds)


def test_focused_small_hole_can_progress_one_measured_cell_without_crossing_it():
    grid = fixture_grid()
    config = replace(ExplorationConfig(), minimum_gain_area=1.0)
    report = select_exploration_goal(grid, (2., 5., 0.), .25, config, algorithm='astar',
                                     focus_bounds=(7.5, 4., 8., 4.25))
    assert report['status'] == 'success' and report['minimum_gain_cells_required'] == 1
    assert len(report['visible_unknown_cells']) == 1 and report['map_sweep']['clear']
    session = CoverageSession(config)
    session.offer(report, 'boot:1', grid)
    begin_observation(session)
    rows = [list(row) for row in grid.rows]
    x, y = report['visible_unknown_cells'][0]
    rows[y][x] = 100  # A newly observed obstacle is also information, never free space.
    session.update(GridMap(rows, grid.resolution), 21, 2)
    assert session.phase == 'ready' and grid.rows[y][x] == -1


def test_uncertain_occupancy_is_neither_a_corridor_nor_transparent():
    rows = [list(row) for row in fixture_grid().rows]
    for row in rows:
        row[20] = 50
    report = select_exploration_goal(GridMap(rows, .25), (2., 5., 0.), .25,
                                     replace(ExplorationConfig(), observation_range=8.), algorithm='astar')
    assert report['status'] == 'no_informative_reachable_goal'


@pytest.mark.parametrize('radius,start', [(1.16, (.1, .1, 0)), (1.03, (-1., 0., 0.))])
def test_blocked_or_outside_start_is_rejected(radius, start):
    report = select_exploration_goal(fixture_grid(), start, radius, algorithm='astar')
    assert report['status'] == 'invalid_start' and report['selected_pose'] is None


@pytest.mark.parametrize('changes', [{'extra_clearance':0}, {'minimum_gain_area':float('nan')},
                                    {'field_of_view':7}, {'route_candidates':100}, {'max_cells':False}])
def test_invalid_policy_is_rejected(changes):
    with pytest.raises(ValueError):
        replace(ExplorationConfig(), **changes)


def session_fixture():
    grid, report = selected()
    session = CoverageSession(replace(ExplorationConfig(), minimum_gain_area=.125))
    session.offer(report, 'boot:1', grid)
    return grid, report, session


def begin_observation(session):
    session.event('boot:1', 'started', 0, 10)
    session.event('boot:1', 'arrived', 1, 20, True)


def test_old_id_and_unconfirmed_stop_cannot_advance_step():
    grid, report, session = session_fixture()
    with pytest.raises(ValueError): session.event('old:1', 'started', 0, 10)
    session.event('boot:1', 'started', 0, 10)
    with pytest.raises(ValueError): session.event('boot:1', 'arrived', 1, 20)
    assert session.phase == 'navigating' and session.execution_open


def test_only_new_post_arrival_local_coverage_unlocks_next_goal():
    grid, report, session = session_fixture()
    begin_observation(session)
    rows = [list(row) for row in grid.rows]
    for x, y in report['visible_unknown_cells'][:2]: rows[y][x] = 0
    improved = GridMap(rows, grid.resolution)
    session.update(improved, 20, 2)
    assert session.phase == 'observing'
    session.update(improved, 21, 3)
    assert session.phase == 'ready' and session.resolved_cells == 2


def test_unrelated_map_change_is_not_local_progress():
    grid, report, session = session_fixture()
    begin_observation(session)
    rows = [list(row) for row in grid.rows]
    rows[0][39] = 0
    session.update(GridMap(rows, grid.resolution), 21, 3)
    assert session.phase == 'observing' and session.resolved_cells == 0


def test_no_gain_excludes_position_and_bounded_attempts_pause():
    grid, report, session = session_fixture()
    for i in range(3):
        if i:
            session.offer(report, 'boot:1', grid)
        begin_observation(session)
        session.update(grid, 21, 22)
    assert session.phase == 'paused_no_progress'
    assert session.failed_steps == 3 and len(session.excluded) == 3


def test_missing_map_updates_pause_without_inventing_progress():
    grid, report, session = session_fixture()
    begin_observation(session)
    session.update(grid, 20, 22)
    assert session.phase == 'paused_map_timeout' and session.resolved_cells == 0


def test_execution_timeout_retains_open_control_until_qualified_failure():
    grid, report, session = session_fixture()
    session.event('boot:1', 'started', 0, 10)
    session.update(grid, 11, 121)
    assert session.phase == 'paused_execution_timeout' and session.execution_open
    with pytest.raises(ValueError): session.event('boot:1', 'failed', 122, 11)
    session.event('boot:1', 'failed', 122, 11, True)
    assert session.phase == 'ready' and not session.execution_open


def test_geometry_change_does_not_reinterpret_old_map_cells():
    grid, report, session = session_fixture()
    begin_observation(session)
    session.update(GridMap(grid.rows, grid.resolution, (.01, 0)), 21, 3)
    assert session.phase == 'paused_map_geometry_changed'
