"""Reachability, pallet overlays, exact connectors, and required final heading."""
from dataclasses import replace
import math
import pytest
from mdp_keran.core import GridMap, Config
from mdp_keran.astar import AStarPlanner
from mdp_keran.map_adapter import prepare_grid
from mdp_keran.candidate_selection import ApproachConfig, DockingCapture, candidates_for_target, select_approach

TOY=ApproachConfig(fork_tip_forward=.20, preferred_tip_gap=.60, docking_capture=None)


def engine(source, config=None):
    config = config or TOY
    grid, _ = prepare_grid(source, 2500, allow_unknown=False)
    return AStarPlanner(grid, Config(robot_radius=.25+config.extra_clearance+grid.resolution/math.sqrt(2)))


def empty():
    return GridMap([[0]*40 for _ in range(40)], .25, (-5, -5))


def test_selects_preferred_feasible_gap_and_preserves_source():
    grid=empty();before=grid.rows
    report,result=select_approach(grid,engine(grid),(-1,0,0),(2,0,0),.25,TOY)
    assert report['status']=='success' and result.status=='success'
    assert report['selected_tip_gap_m']==pytest.approx(.60)
    assert report['selected_pose']==pytest.approx((.9,0,0))
    assert report['local_target_overlay']['cells_added']>0
    assert grid.rows==before
    assert sum(row['selected'] for row in report['candidates'])==1


def test_unknown_wall_prevents_every_candidate():
    rows=[list(row) for row in empty().rows]
    for row in rows:row[20]=-1
    grid=GridMap(rows,.25,(-5,-5))
    report,result=select_approach(grid,engine(grid),(-2,0,0),(2,0,0),.25,TOY)
    assert report['status']=='no_safe_candidate' and result is None
    assert grid.rows[0][20]==-1


def test_target_overlay_routes_around_pallet_instead_of_through_it():
    grid=empty()
    report,result=select_approach(grid,engine(grid),(4,0,math.pi),(2,0,0),.25,TOY)
    assert result.status=='success'
    chosen=next(row for row in report['candidates'] if row['selected'])
    assert chosen['path_pallet_clearance_m']>0
    assert any(abs(y)>.5 for x,y in chosen['path_map'])


def test_rotated_target_generates_matching_heading_and_entry_axis():
    config=ApproachConfig()
    row=candidates_for_target((1,2,math.pi/2),config)[2]
    assert row['pose']==pytest.approx((1,.5,math.pi/2))


def test_exact_start_connector_inside_target_is_rejected():
    grid=empty()
    report,result=select_approach(grid,engine(grid),(2,0,0),(2,0,0),.25,TOY)
    assert result is None and report['status']=='no_safe_candidate'


def test_missing_clearance_inflation_is_rejected():
    grid=empty()
    unsafe=AStarPlanner(grid,Config(robot_radius=.25))
    with pytest.raises(ValueError,match='inflation'):
        select_approach(grid,unsafe,(-1,0,0),(2,0,0),.25,TOY)


@pytest.mark.parametrize('changes',[{'candidate_tip_gaps':(.1,)},
    {'extra_clearance':0.0},{'preferred_tip_gap':float('nan')},
    {'pallet_width':-1.0},{'candidate_tip_gaps':()}])
def test_invalid_contract_parameters_are_rejected(changes):
    with pytest.raises(ValueError):replace(ApproachConfig(),**changes)


def test_far_candidates_rejected_even_when_the_map_route_exists():
    source=GridMap([[0]*100 for _ in range(100)],.1,(-5.,-5.))
    grid,_=prepare_grid(source,2500,allow_unknown=False)
    config=ApproachConfig(preferred_tip_gap=.60)
    planner=AStarPlanner(grid,Config(robot_radius=1.03+config.extra_clearance+grid.resolution/math.sqrt(2)))
    report,result=select_approach(source,planner,(-1.,0.,0.),(1.55,0.,0.),1.03,config,evaluate_all=True)
    assert result.status=='success' and report['selected_tip_gap_m']<=.50
    far=[c for c in report['candidates'] if c['tip_gap_m']>=.60]
    assert far and all('docking_alignment_travel' in c['blockers'] and not c['selected'] for c in far)
    assert not next(c for c in report['candidates'] if c['selected'])['docking_capture']['actual_visibility_and_capture_verified']


def test_capture_range_and_travel_budgets_are_both_enforced():
    limits=DockingCapture()
    assert not limits.review(.35,.90)['blockers']
    assert 'docking_alignment_travel' in limits.review(.60,.90)['blockers']
    assert 'docking_entry_range' in limits.review(.35,.20)['blockers']
    with pytest.raises(ValueError):DockingCapture(alignment_reserve=.35)
