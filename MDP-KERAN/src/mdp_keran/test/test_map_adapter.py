"""Regression tests for conservative map ingestion and coordinate conventions."""
import math
import pytest
from mdp_keran.core import GridMap, Config
from mdp_keran.astar import create_planner
from mdp_keran.map_adapter import prepare_grid


def test_team_map_dimensions():
    grid, factor = prepare_grid(GridMap([[0]*118 for _ in range(109)], .05))
    assert factor == 3
    assert (grid.width, grid.height) == (40, 37)
    assert grid.width*grid.height <= 2500
    assert grid.resolution == pytest.approx(.15)
    assert all(row[-1] == 100 for row in grid.rows)
    assert all(v == 100 for v in grid.rows[-1])


def test_pooling_priorities_and_unknown_policy():
    source = GridMap([[0, -1, 0, 100], [0, 0, -1, 0]])
    allowed, factor = prepare_grid(source, 2, allow_unknown=True)
    assert factor == 2
    assert allowed.rows == ((-1, 100),)
    blocked, _ = prepare_grid(source, 2)
    assert blocked.rows == ((100, 100),)


def test_rotated_origin_preserved():
    source = GridMap([[0]*6 for _ in range(6)], .05, (-2.936,-2.484), math.pi/3)
    grid, factor = prepare_grid(source, 4)
    assert grid.origin == source.origin and grid.origin_yaw == source.origin_yaw
    for y in range(6):
        for x in range(6):
            world = source.cell_to_world((x,y))
            assert grid.world_to_cell(*world) == (x//factor,y//factor)


def test_unknown_obstacles_receive_inflation():
    source = GridMap([[0]*7 for _ in range(7)])
    rows = [list(row) for row in source.rows]
    rows[3][3] = -1
    grid, _ = prepare_grid(GridMap(rows))
    engine = create_planner(grid, 'mdp', Config(robot_radius=.6))
    assert (3,3) in engine.blocked and (2,3) in engine.blocked


@pytest.mark.parametrize('algorithm', ['mdp','astar'])
@pytest.mark.parametrize('scenario', ['open','detour','narrow','unreachable'])
def test_large_map_navigation(algorithm, scenario):
    rows = [[0]*120 for _ in range(120)]
    if scenario != 'open':
        for y in range(120 if scenario == 'unreachable' else (80 if scenario == 'narrow' else 66)):
            rows[y][60] = 100
    grid, factor = prepare_grid(GridMap(rows, .05))
    radius = 1.03 + grid.resolution/math.sqrt(2)
    engine = create_planner(grid, algorithm, Config(robot_radius=radius,tolerance=1e-4))
    start, goal = grid.world_to_cell(1.5,3.0), grid.world_to_cell(4.5,3.0)
    result = engine.plan(start,goal)
    assert result.status == ('unreachable' if scenario in ('unreachable','narrow') else 'success')
    assert all(cell not in engine.blocked for cell in result.path)
    if result.path:
        assert result.path[0] == start and result.path[-1] == goal


@pytest.mark.parametrize('limit', [0,-1,1.5,True])
def test_invalid_limit(limit):
    with pytest.raises(ValueError):
        prepare_grid(GridMap([[0]]),limit)


def test_thin_map_respects_limit():
    grid, _ = prepare_grid(GridMap([[0]*10001]),2500)
    assert grid.width*grid.height <= 2500
