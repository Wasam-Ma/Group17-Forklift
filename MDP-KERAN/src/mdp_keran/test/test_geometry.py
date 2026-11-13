"""Geometry bounds, rigid transforms and production profile safety floors."""
import json
import math
from pathlib import Path
import pytest
from mdp_keran.geometry import compose, inverse, transport_targets, footprint_radius, select_radius


@pytest.fixture
def profiles():
    return json.loads((Path(__file__).resolve().parents[1]/'config/footprint_profiles.json').read_text())


def test_measured_loaded_bound_and_unloaded_forks_are_enclosed(profiles):
    for name in ('unloaded', 'loaded'):
        profile = profiles['profiles'][name]
        result = footprint_radius(profile)
        assert result['rounding_extra_m'] >= 0
        # Rotation of the fixed hull cannot escape the circular envelope.
        for angle in (0, .7, math.pi/2, math.pi):
            for x, y in profile['hull_xy_m']:
                px, py, _ = compose((0, 0, angle), (x, y, 0))
                assert math.hypot(px, py)+.1 <= result['navigation_radius_m']
    assert footprint_radius(profiles['profiles']['loaded'])['physical_radius_m'] == pytest.approx(1.052856368)


def test_loaded_launch_cannot_reuse_unloaded_radius(profiles):
    assert select_radius(profiles, 'loaded') == 1.16
    assert select_radius(profiles, 'unloaded') == 1.03
    assert select_radius(profiles, 'loaded', '1.20') == 1.20
    for name, override in [('loaded', '1.03'), ('loaded', 'nan'), ('unloaded', '-1'), ('wrong', '')]:
        with pytest.raises(ValueError):
            select_radius(profiles, name, override)


def test_point_b_is_converted_from_pallet_to_vehicle():
    result = transport_targets((0, -1, 0), (.673913, 0, 0))
    assert result['world']['preplacement_base'] == pytest.approx((-.973913, -1, 0))
    assert result['world']['placement_base'] == pytest.approx((-.673913, -1, 0))
    assert result['world']['after_reverse_withdrawal_base'] == pytest.approx((-1.373913, -1, 0))
    assert result['map_candidates'] is None and result['selected_goal'] is None and not result['approved']


def test_yawed_lateral_load_and_rotated_map_reconstruct_destination():
    pallet, carried, transform = (2, -3, 1.2), (.7, .08, -.3), (-1, 2, .6)
    result = transport_targets(pallet, carried, transform)
    base = result['world']['placement_base']
    assert compose(base, carried) == pytest.approx(pallet)
    assert compose(result['map_candidates']['placement_base'], carried) == pytest.approx(compose(transform, pallet))
    assert compose(base, inverse(base)) == pytest.approx((0, 0, 0))


@pytest.mark.parametrize('pose', [(float('nan'), 0, 0), (0, float('inf'), 0), (0, 0), (True, 0, 0)])
def test_invalid_pose_rejected(pose):
    with pytest.raises(ValueError):
        transport_targets(pose, (.7, 0, 0))
