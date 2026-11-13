"""Physical pre-docking constraints and fail-closed acceptance checks."""
import copy
import json
import math
from pathlib import Path
import pytest
from mdp_keran.core import GridMap
from mdp_keran.predocking import rectangle_distance,geometric_review,camera_review,review_candidates,source_clearances


@pytest.fixture
def profile():
    return json.loads((Path(__file__).resolve().parents[1]/'config/predocking_candidates.json').read_text())


def test_a_fork_has_already_passed_pallet_entry(profile):
    result=geometric_review(profile,profile['candidates'][0],.15)
    assert result['fork_tip_gap_to_entry_m']==pytest.approx(-.20)
    assert result['would_start_insertion'] and not result['circle_clear']


def test_b_has_tip_gap_but_fails_current_circle(profile):
    result=geometric_review(profile,profile['candidates'][1],.15)
    assert result['fork_tip_gap_to_entry_m']==pytest.approx(.10)
    assert result['nominal_circle_gap_m']==pytest.approx(-.03)
    assert not result['would_start_insertion'] and not result['circle_clear']


def test_oriented_rectangle_distance():
    assert rectangle_distance((0,0),(0,0,0),(.6,.8))==0
    assert rectangle_distance((1,0),(0,0,math.pi/2),(.6,.8))==pytest.approx(.6)


def test_pure_camera_geometry_is_not_a_detection_guarantee(profile):
    result=camera_review(profile,profile['candidates'][1])
    assert result['camera2']['forward_range_m']==pytest.approx(.658)
    assert result['camera2']['marker_center_in_geometric_fov']
    assert not result['camera1']['marker_center_in_geometric_fov']
    assert not result['camera2']['runtime_visibility_verified']


def test_unknown_distance_respects_rotated_origin():
    grid=GridMap([[-1,0]],.1,(2,3),math.pi/2)
    assert source_clearances(grid,(1.95,3.15))['unknown']==pytest.approx(.05)


def test_free_target_pixel_does_not_allow_robot_over_unknown(profile):
    profile['frame_id']='map'  # An explicit toy-map fixture, not a world/map identity assumption.
    rows=[[0]*40 for _ in range(40)]
    rows[20][22]=-1
    report=review_candidates(profile,GridMap(rows,.15,(-3,-3)))
    candidate=report['candidates'][1]
    assert candidate['raw_cell_value']==0
    assert candidate['planning_cell_blocked']
    assert 'goal_blocked_after_inflation' in candidate['blockers']


def test_no_start_or_alignment_never_selects_a_goal(profile):
    report=review_candidates(profile,GridMap([[0]*40 for _ in range(40)],.15,(-3,-3)))
    assert report['selected_goal'] is None
    for candidate in report['candidates']:
        assert not candidate['ready_for_acceptance_test']
        assert 'map_frame_alignment_unverified' in candidate['blockers']
        assert 'current_session_world_map_transform_required' in candidate['blockers']
        assert candidate['pose_map'] is None


def test_clear_synthetic_goal_can_be_checked_by_both_algorithms(profile):
    profile=copy.deepcopy(profile)
    profile['frame_id']='map'
    profile['candidates']=[dict(name='synthetic',pose=[0.,0.,0.],aruco_visibility_verified=True)]
    profile['map_alignment_verified']=True
    profile['docking_standoff_verified']=True
    report=review_candidates(profile,GridMap([[0]*40 for _ in range(40)],.15,(-3,-3)),start=(-.3,0))
    candidate=report['candidates'][0]
    assert candidate['route_status']=='success' and candidate['astar_status']=='success'
    assert candidate['ready_for_acceptance_test']
    # A successful offline check still never writes a selected navigation goal.
    assert report['selected_goal'] is None


def test_world_candidates_cannot_be_silently_used_as_map_coordinates(profile):
    profile['map_alignment_verified']=True
    report=review_candidates(profile,GridMap([[0]*40 for _ in range(40)],.15,(-3,-3)),start=(0,0))
    assert all(c['pose_map'] is None and c['route_status']=='not_tested' for c in report['candidates'])
    assert all('current_session_world_map_transform_required' in c['blockers'] for c in report['candidates'])


def test_world_candidates_use_checked_transform_and_reject_other_session(profile):
    calibration=dict(status='verified_local_two_position_samples',session_id='current',map_from_world=(10.,0.,0.))
    source=GridMap([[0]*40 for _ in range(40)],.15,(7,-3))
    report=review_candidates(profile,source,start=(10.,0.),calibration=calibration,session_id='current')
    assert report['candidates'][1]['pose_map']==(10.25,0.,0.)
    assert report['candidates'][1]['raw_cell_value']==0
    with pytest.raises(ValueError,match='current map session'):
        review_candidates(profile,source,calibration=calibration,session_id='old')
