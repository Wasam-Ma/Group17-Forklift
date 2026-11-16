"""Scene identity, map registration, and pallet/base distinction."""
import json
from pathlib import Path
import pytest
from mdp_keran.geometry import compose
from mdp_keran.scene_waypoints import scene_point, validate_frame_pairs, point_in_current_map


def registry():
    return json.loads((Path(__file__).resolve().parents[1]/'config/scene_waypoints.json').read_text())


def pairs():
    transform = (.2, -.1, .3)
    return [dict(session_id='capture-1',world=p,map=compose(transform,p),world_stamp_ns=i*10**9,map_stamp_ns=i*10**9)
            for i,p in enumerate(((0.,0.,0.),(-.3,0.,.1)),1)]


def test_canonical_candidate_b_is_distinct_from_pallet_destination():
    r = registry()
    assert scene_point(r,'predocking_candidate_B')['pose_world_xy_yaw'] == (.25,0.,0.)
    assert scene_point(r,'dropoff_B')['pose_world_xy_yaw'] == (0.,-1.,0.)
    assert not scene_point(r,'predocking_candidate_A')['navigation_accepted']
    assert not scene_point(r,'predocking_candidate_B')['navigation_accepted']


def test_two_synchronized_separated_positions_register_rotated_frame():
    result = validate_frame_pairs(pairs())
    assert result['map_from_world'] == pytest.approx((.2,-.1,.3))
    assert result['baseline_m'] == pytest.approx(.3)
    point = point_in_current_map(registry(),'predocking_candidate_B',result,'capture-1')
    assert point == pytest.approx(compose((.2,-.1,.3),(.25,0,0)))
    assert not result['authorizes_motion']


@pytest.mark.parametrize('change', ['one','same_position','old_session','time_gap','translation_error','yaw_error','replayed_stamp'])
def test_invalid_registration_cannot_be_accepted(change):
    samples = pairs()
    if change == 'one': samples = samples[:1]
    elif change == 'same_position': samples[1] = dict(samples[0])
    elif change == 'old_session': samples[1]['session_id'] = 'old'
    elif change == 'time_gap': samples[1]['world_stamp_ns'] += 500_000_000
    elif change == 'translation_error': samples[1]['map'] = (1.,1.,.4)
    elif change == 'yaw_error': samples[1]['map'] = (*samples[1]['map'][:2],1.)
    elif change == 'replayed_stamp':
        samples[1]['world_stamp_ns'] = samples[1]['map_stamp_ns'] = samples[0]['world_stamp_ns']
    with pytest.raises(ValueError): validate_frame_pairs(samples)


def test_destination_is_not_a_base_goal_and_old_session_is_rejected():
    result = validate_frame_pairs(pairs())
    with pytest.raises(ValueError,match='carried-pallet'):
        point_in_current_map(registry(),'dropoff_B',result,'capture-1')
    with pytest.raises(ValueError,match='current map session'):
        point_in_current_map(registry(),'predocking_candidate_B',result,'other-capture')


@pytest.mark.parametrize('session',[1,True,{},'   '])
def test_session_identity_must_be_an_explicit_nonempty_string(session):
    samples=pairs()
    for p in samples:p['session_id']=session
    with pytest.raises(ValueError,match='identifier'):validate_frame_pairs(samples)
