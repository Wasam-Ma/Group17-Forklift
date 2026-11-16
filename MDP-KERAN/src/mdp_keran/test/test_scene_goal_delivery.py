"""Map/session binding and measured-load effects without vehicle motion."""
from copy import deepcopy
import json
from pathlib import Path
import pytest
from mdp_keran.geometry import compose
from mdp_keran.scene_goal_delivery import (captured_grid,source_map_digest,
    measured_load_radius,prepare_scene_goals)


def profiles():
    return json.loads((Path(__file__).resolve().parents[1]/'config/footprint_profiles.json').read_text())


def capture():
    record=dict(frame_id='map',stamp_ns=2_000_000_000,width=80,height=80,
                resolution=.1,origin=[-4.,-4.,0.],data=[0]*6400)
    transform=(.12,-.08,.1)
    pairs=[dict(session_id='test-session',world=p,map=compose(transform,p),
                world_stamp_ns=i*10**9,map_stamp_ns=i*10**9)
           for i,p in enumerate(((-.3,0.,0.),(0.,0.,0.)),1)]
    registration=dict(session_id='test-session',source_map_sha256=source_map_digest(captured_grid(record)),frame_pairs=pairs)
    return record,registration


def prepare(record,registration,**kw):
    return prepare_scene_goals(record,registration,'test-session',(0.,0.,0.),(.70,0.,0.),profiles(),**kw)


def test_goals_use_current_transform_and_supplied_carried_offset():
    record,registration=capture();report=prepare(record,registration)
    b=report['goals']['B_preplacement']
    assert b['pose_world']==pytest.approx((-1.,-1.,0.))
    assert b['pose_map']==pytest.approx(compose((.12,-.08,.1),(-1.,-1.,0.)))
    assert b['route']['clear']
    assert report['loaded_geometry']['required_robot_radius_m']==pytest.approx(1.18)
    assert not report['authorizes_motion'] and not report['loaded_route_physically_validated']
    assert report['carried_pose_source']=='historical_reference'
    assert not report['goals']['pickup_preapproach']['joint_docking_approval']


@pytest.mark.parametrize('change',['hash','session','pair_session','stale','replayed'])
def test_wrong_or_stale_capture_is_rejected(change):
    record,registration=capture()
    if change=='hash':record['data'][0]=-1
    elif change=='session':registration['session_id']='other'
    elif change=='pair_session':registration['frame_pairs'][-1]['session_id']='other'
    elif change=='stale':record['stamp_ns']=12_000_000_000
    elif change=='replayed':registration['frame_pairs'][-1]['map_stamp_ns']=10**9
    with pytest.raises(ValueError):prepare(record,registration)


@pytest.mark.parametrize('legacy',[(.55,0.,0.),(.25,0.,0.)])
def test_legacy_points_cannot_be_reintroduced_as_handover_goals(legacy):
    record,registration=capture()
    with pytest.raises(ValueError,match='Legacy'):
        prepare_scene_goals(record,registration,'test-session',legacy,(.673913,0,0),profiles())


def test_rotated_load_expands_the_planning_envelope():
    import math
    fixed=measured_load_radius(profiles(),(.673913,0.,0.))
    rotated=measured_load_radius(profiles(),(.673913,0.,math.pi/2))
    assert fixed['required_robot_radius_m']==pytest.approx(1.16)
    assert rotated['required_robot_radius_m']>fixed['required_robot_radius_m']


def test_unknown_barrier_stays_blocked_and_source_is_preserved():
    record,registration=capture()
    for j in range(record['height']):record['data'][j*record['width']+35]=-1
    registration['source_map_sha256']=source_map_digest(captured_grid(record))
    before=deepcopy(record);report=prepare(record,registration)
    assert not report['goals']['B_preplacement']['route']['clear']
    assert record==before


def test_wrong_final_heading_is_not_reported_as_a_compatible_handover():
    import math
    record,registration=capture()
    report=prepare_scene_goals(record,registration,'test-session',(0.,0.,math.pi),
                               (.673913,0,0),profiles())
    check=report['goals']['pickup_preapproach']['docking_capture']
    assert not check['nominally_compatible'] and 'docking_capture_heading' in check['blockers']


def test_cli_uses_the_selected_canonical_destination_instead_of_a_hardcoded_B(tmp_path,capsys):
    from mdp_keran.scene_goal_delivery import main
    record,registration=capture()
    registry=json.loads((Path(__file__).resolve().parents[1]/'config/scene_waypoints.json').read_text())
    registry['points']['dropoff_B']['pose_world_xy_yaw']=[.1,-1.,0.]
    for name,value in [('map',record),('registration',registration),('registry',registry)]:
        (tmp_path/(name+'.json')).write_text(json.dumps(value))
    main(['--map',str(tmp_path/'map.json'),'--registration',str(tmp_path/'registration.json'),
          '--scene-registry',str(tmp_path/'registry.json'),'--session-id','test-session',
          '--preapproach-world','0','0','0','--carried-in-base','.70','0','0'])
    result=json.loads(capsys.readouterr().out)
    assert result['goals']['B_preplacement']['pose_world']==pytest.approx((-.9,-1.,0.))
    assert not result['authorizes_motion']
