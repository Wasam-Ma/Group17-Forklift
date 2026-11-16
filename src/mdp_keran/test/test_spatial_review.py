"""Frozen-map identity, rigid sweeps and conservative unknown-space regression."""
import copy
import hashlib
import json
import math
import pytest
from mdp_keran.core import GridMap
from mdp_keran.geometry import compose, inverse
from mdp_keran.spatial_review import (snapshot_evidence, rectangle, polygon_distance,
                                    polygon_at, sweep_pieces, sweep_clearance, disk_contacts,
                                    scene_sweep)
from mdp_keran.spatial_review import planning_contacts, differential_drive_compatible
from mdp_keran.map_adapter import prepare_grid


def paired():
    raw = dict(width=2, height=1, resolution=.05, origin=[-1, -2, 0],
               data=[0, -1], frame_id='map')
    digest = hashlib.sha256(json.dumps(raw, sort_keys=True, separators=(',', ':')).encode()).hexdigest()
    world, transform = (.8, -.2, .3), (-.1, .4, .6)
    map_base = compose(transform, world)
    odom_base = (.2, -.3, .1)
    snapshot = dict(grid=raw, source_grid_sha256=digest, operator_world_base_xy_yaw=world,
                    map_base_xy_yaw=map_base, map_from_world_snapshot_xy_yaw=transform,
                    map_odom_xy_yaw=compose(map_base, inverse(odom_base)), odom_base_xy_yaw=odom_base,
                    map_stamp_ns=10, pose_stamp_ns=20)
    session = dict(map=dict(source_grid_sha256=digest), input_observation_pass=False,
                   checks={'fusion READY': False, 'map fresh': True})
    return snapshot, session


def test_transform_is_recomputed_but_one_pair_never_verifies_alignment():
    snapshot, session = paired()
    grid, result = snapshot_evidence(snapshot, session)
    assert grid.rows == ((0, -1),)
    assert result['map_from_world_snapshot'] == pytest.approx((-.1, .4, .6))
    assert not result['independently_verified_alignment']
    assert not result['input_observation_pass']
    assert result['failed_capture_checks'] == ['fusion READY']


@pytest.mark.parametrize('field', ['data', 'transform', 'chain', 'frame'])
def test_mismatched_evidence_is_rejected(field):
    snapshot, session = paired()
    if field == 'data':
        snapshot['grid']['data'][0] = 100
    elif field == 'transform':
        snapshot['map_from_world_snapshot_xy_yaw'] = (0, 0, 0)
    elif field == 'chain':
        snapshot['odom_base_xy_yaw'] = (0, 0, 0)
    else:
        snapshot['grid']['frame_id'] = 'world'
    with pytest.raises(ValueError):
        snapshot_evidence(snapshot, session)


def test_closed_polygon_distance_includes_touching_crossing_and_containment():
    square = rectangle(0, 0, 1, 1)
    assert polygon_distance(square, rectangle(1, .2, .5, .5)) == 0
    assert polygon_distance(square, [(-1, .5), (2, .5)]) == 0
    assert polygon_distance(square, rectangle(.2, .2, .1, .1)) == 0
    assert polygon_distance(square, rectangle(2, 2, .5, .5)) == pytest.approx(math.sqrt(2))
    assert polygon_distance([(0, 0)], [(1, 0)]) == 1


def test_unknown_is_preserved_even_when_fixed_heading_polygon_fits():
    rows = [[0]*40 for _ in range(40)]
    rows[12][12] = -1
    grid = GridMap(rows, .1, (-2, -2))
    hull = rectangle(-.7, -.2, 1.6, .4)
    assert not disk_contacts(grid, (0, 0, 0), 1.03)['clear']
    assert sweep_clearance(grid, [(0, 0, 0)], hull, .1)['clear']
    assert grid.rows[12][12] == -1


def test_continuous_translation_finds_obstacle_between_clear_endpoints():
    rows = [[0]*60 for _ in range(60)]
    rows[30][30] = 100
    grid = GridMap(rows, .1, (-3, -3))
    hull = rectangle(-.1, -.1, .2, .2)
    assert sweep_clearance(grid, [(-1, .05, 0)], hull, 0)['clear']
    assert sweep_clearance(grid, [(1, .05, 0)], hull, 0)['clear']
    report = sweep_clearance(grid, [(-1, .05, 0), (1, .05, 0)], hull, 0)
    assert not report['clear']
    assert {'cell': [30, 30], 'category': 'occupied'} in report['blocked_cells']


def test_rotating_vertex_arc_is_covered_between_endpoints():
    hull = rectangle(-.05, -.05, 1.05, .1)
    pieces = list(sweep_pieces([(0, 0, 0), (0, 0, math.pi/2)], hull, max_angle_step=math.pi/2))
    envelope, padding = pieces[0]
    for k in range(101):
        for vertex in polygon_at(hull, (0, 0, k/100*math.pi/2)):
            assert polygon_distance([vertex], envelope) <= padding+1e-10
    assert padding > 0


def test_full_turn_can_hit_unknown_when_start_heading_is_clear():
    rows = [[0]*60 for _ in range(60)]
    rows[37][37] = -1
    grid = GridMap(rows, .1, (-3, -3))
    hull = rectangle(-.2, -.05, 1.4, .1)
    assert sweep_clearance(grid, [(0, 0, 0)], hull, 0)['clear']
    assert not sweep_clearance(grid, [(0, 0, i*math.pi/2) for i in range(5)], hull, 0)['clear']


def test_rotated_map_origin_and_outside_map_are_not_ignored():
    rows = [[0]*20 for _ in range(20)]
    rows[10][10] = -1
    grid = GridMap(rows, .1, (2, 3), math.pi/2)
    pose = compose((2, 3, math.pi/2), (1.05, 1.05, 0))
    assert not disk_contacts(grid, pose, .01)['clear']
    assert not sweep_clearance(grid, [pose], rectangle(-.01, -.01, .02, .02), 0)['clear']
    empty = GridMap([[0]*20 for _ in range(20)], .1)
    assert not disk_contacts(empty, (.1, 1, 0), .2)['clear']
    assert sweep_clearance(empty, [(.1, 1, 0)], rectangle(-.2, -.1, .4, .2), 0)['outside_map']


def test_low_obstacle_is_an_independent_scene_check():
    hull = rectangle(-.2, -.2, .4, .4)
    scene = {'low_box': rectangle(.9, -.1, .2, .2)}
    result = scene_sweep([(0, 0, 0), (2, 0, 0)], hull, scene, .1)
    assert result['blockers'] == ['low_box']


@pytest.mark.parametrize('margin', [-.1, float('nan'), float('inf')])
def test_invalid_allowance_is_rejected(margin):
    grid = GridMap([[0]*4 for _ in range(4)])
    with pytest.raises(ValueError):
        sweep_clearance(grid, [(2, 2, 0)], rectangle(-.1, -.1, .2, .2), margin)


def test_pooling_blocker_is_traced_to_unknown_at_snapped_center():
    rows = [[0]*12 for _ in range(12)]
    rows[2][2] = -1
    source = GridMap(rows, .1)
    pooled, factor = prepare_grid(source, max_cells=36)
    pose = (.58, .58, 0)
    assert disk_contacts(source, pose, .15)['clear']
    report = planning_contacts(source, pooled, factor, pose, .15)
    assert report['blocked']
    assert report['center_map'] == pytest.approx([.5, .5])
    assert report['source_blockers'] == [dict(cell=[2, 2], value=-1, category='unknown')]
    assert source.rows[2][2] == -1


@pytest.mark.parametrize('poses,expected', [
    ([(0, 0, 0), (1, 1, 0)], False),
    ([(0, 0, 0), (0, 0, math.pi/4), (1, 1, math.pi/4), (1, 1, 0)], True),
    ([(0, 0, 0), (-1, 0, 0)], True),
    ([(0, 0, 0), (1, 0, math.pi/4)], False),
])
def test_sweep_is_not_automatically_a_differential_drive_motion(poses, expected):
    assert differential_drive_compatible(poses)['compatible'] is expected
