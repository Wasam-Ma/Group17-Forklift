"""Shortcuts must preserve obstacles, unknown cells and closed corner contacts."""
import math
import pytest
from mdp_keran.core import GridMap,Config
from mdp_keran.astar import create_planner
from mdp_keran.geometry import compose
from mdp_keran.map_adapter import prepare_grid
from mdp_keran.path_smoothing import known_line_of_sight,safe_waypoints
from mdp_keran.spatial_review import sweep_clearance


def test_corner_and_edge_contacts_are_not_shortcuts():
    g=GridMap([[0]*4 for _ in range(4)],1.)
    assert not known_line_of_sight(g,{(1,0)},(.5,.5),(1.5,1.5))
    assert not known_line_of_sight(g,{(1,0)},(1.,.2),(1.,.8))
    assert known_line_of_sight(g,{(1,0)},(.5,.5),(.9,1.5))


def test_rotated_grid_and_outside_or_nonfinite_endpoints():
    g=GridMap([[0]*4 for _ in range(4)],.2,(5.,-2.),math.pi/2)
    world=lambda p:compose((5.,-2.,math.pi/2),(*p,0.))[:2]
    a,b=world((.1,.1)),world((.3,.3))
    assert not known_line_of_sight(g,{(1,0)},a,b)
    assert known_line_of_sight(g,set(),a,b)
    assert not known_line_of_sight(g,set(),a,world((1.,1.)))
    assert not known_line_of_sight(g,set(),a,(math.nan,0.))


@pytest.mark.parametrize('barrier',[-1,100])
def test_simplification_keeps_detour_and_continuous_body_clearance(barrier):
    rows=[[0]*40 for _ in range(40)]
    for y in range(28):rows[y][20]=barrier
    source=GridMap(rows,.1);grid,_=prepare_grid(source,10000,allow_unknown=False)
    radius=.12;engine=create_planner(grid,'astar',Config(robot_radius=radius+grid.resolution/math.sqrt(2)))
    start,goal=(1.,1.),(3.,1.)
    solved=engine.plan(grid.world_to_cell(*start),grid.world_to_cell(*goal))
    assert solved.status=='success'
    assert not known_line_of_sight(grid,engine.blocked,start,goal)
    targets=safe_waypoints(grid,engine.blocked,start,list(solved.waypoints)+[goal])
    assert len(targets)>1 and targets[-1]==goal and len(targets)<len(solved.waypoints)
    check=sweep_clearance(source,[(*p,0.) for p in [start]+targets],[(0.,0.)],radius)
    assert check['clear']
    assert all(source.rows[y][20]==barrier for y in range(28))
