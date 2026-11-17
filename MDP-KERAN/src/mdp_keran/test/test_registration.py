"""Evidence gates reject stationary replays, clock resets and false pairing."""
from copy import deepcopy
import pytest
from mdp_keran.registration import StationarySamples
from mdp_keran.geometry import compose
from mdp_keran.transport import registered_map


def stationary(samples, x, began):
    for i in range(101):
        now = began+i*.01
        stamp = round(now*1e9)
        samples.observe_world(stamp, (x, -3., 0.), now)
        samples.observe_odom(stamp, 0., 0., 0., now)
    return stamp, now


def take(samples, x, began, refresh=False):
    stamp, now = stationary(samples, x, began)
    return samples.add(stamp, (x,-3.,0.), compose((3.,3.,.01),(x,-3.,0.)), stamp, now, refresh)


def complete():
    samples = StationarySamples('actual-session')
    for x,t in [(-3.,1.),(-3.3,3.),(-3.6,5.)]:take(samples,x,t)
    record = dict(frame_id='map',stamp_ns=6_000_000_000,width=2,height=2,
                  resolution=.1,origin=[0.,0.,0.],data=[0,0,-1,100])
    return samples, record


def test_three_distinct_stopped_positions_bind_exact_map_for_runtime_consumer():
    samples, record = complete()
    bundle = samples.bundle(record)
    _, checked = registered_map(record,bundle['registration'],'actual-session')
    assert checked['baseline_m']==pytest.approx(.6)
    assert checked['map_from_world']==pytest.approx((3.,3.,.01))
    assert not bundle['authorizes_motion']
    changed=deepcopy(record);changed['data'][0]=100
    with pytest.raises(ValueError,match='exact source map'):
        registered_map(changed,bundle['registration'],'actual-session')


def test_latest_tf_is_not_substituted_for_exact_observation_time():
    samples=StationarySamples('live');stamp,now=stationary(samples,-3.,1.)
    with pytest.raises(ValueError,match='exact Gazebo'):
        samples.add(stamp,(-3.,-3.,0.),(0.,0.,0.),stamp-1,now)


@pytest.mark.parametrize('fault',['moving_odom','world_drift','stale','insufficient_dwell','invented_pose'])
def test_motion_staleness_and_invented_world_are_rejected(fault):
    samples=StationarySamples('live');stamp,now=stationary(samples,-3.,1.)
    world=(-3.,-3.,0.)
    if fault=='moving_odom':samples.odom[-1]=(stamp,(.1,0.,0.),now)
    if fault=='world_drift':samples.world[-10]=(stamp-90_000_000,(-2.9,-3.,0.),now-.09)
    if fault=='stale':now+=1.
    if fault=='insufficient_dwell':samples.odom.clear()
    if fault=='invented_pose':world=(-2.,-3.,0.)
    with pytest.raises(ValueError):samples.add(stamp,world,(0.,0.,0.),stamp,now)


def test_replay_small_baseline_and_clock_reset_cannot_become_registration():
    samples=StationarySamples('live');take(samples,-3.,1.)
    with pytest.raises(ValueError,match='distinct'):take(samples,-3.1,3.)
    assert len(samples.pairs)==1
    samples.observe_world(1_000_000_000,(-3.,-3.,0.),6.)
    assert samples.invalid
    with pytest.raises(ValueError,match='Clock reset'):samples.bundle({})


def test_two_samples_cannot_complete_and_refresh_does_not_add_position():
    samples=StationarySamples('live');take(samples,-3.,1.);take(samples,-3.3,3.)
    with pytest.raises(ValueError,match='Three'):samples.bundle({})
    take(samples,-3.3,5.,refresh=True)
    assert len(samples.pairs)==2


def test_map_time_must_be_near_final_pair():
    samples,record=complete();record['stamp_ns']+=6_000_000_000
    with pytest.raises(ValueError,match='within 5'):samples.bundle(record)
