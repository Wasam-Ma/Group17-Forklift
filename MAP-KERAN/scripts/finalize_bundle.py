#!/usr/bin/env python3
"""Collect final fixture receipts, trial schedule and a portable delivery archive."""
import csv
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import zipfile

ROOT=Path(__file__).resolve().parents[1]


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    suite=json.loads((ROOT/'acceptance_suite.json').read_text())
    geometry=json.loads((ROOT/'validation/geometry_report.json').read_text())
    core=json.loads((ROOT/'validation/navigation_core_report.json').read_text())
    smoke=json.loads((ROOT/'validation/gazebo_smoke_summary.json').read_text())
    markers=json.loads((ROOT/'validation/marker_patterns.json').read_text())
    assert geometry['all_geometric_checks_passed'] and core['all_passed'] and smoke['all_passed'] and markers['all_passed']
    assert len(core['checks'])==18 and len(smoke['results'])==3
    worlds={s['id']:sha(ROOT/'worlds'/(s['id']+'.sdf')) for s in suite['scenes']}
    assert set(worlds)=={s['scene'] for s in smoke['results']}
    sdf_results=[]
    for scene in suite['scenes']:
        result=subprocess.run(['gz','sdf','-k',str(ROOT/'worlds'/(scene['id']+'.sdf'))],capture_output=True,text=True,timeout=20)
        assert result.returncode==0 and 'Valid.' in result.stdout
        sdf_results.append({'scene':scene['id'],'passed':True,'output':result.stdout.strip()})
    for result in smoke['results']:
        assert result['world_sha256']==worlds[result['scene']]
        assert not result['remaining_owned_processes'] and result['motion_commands_sent']==0
        folder=ROOT/'validation'/(result['scene']+'_gazebo')
        text=(folder/'launch.log').read_text()
        match=re.search(r'Acceptance scene .*?; runtime (.*?); no automatic mission',text)
        assert match,'Missing runtime receipt'
        runtime=Path(match.group(1)); generated=folder/'generated';generated.mkdir(exist_ok=True)
        for name in ('session.json','forklift.urdf','controllers.yaml','bridge.yaml'):
            shutil.copy2(runtime/name,generated/name)

    provenance=json.loads((ROOT/'config/provenance.json').read_text())
    for item in provenance['vendor_files_unchanged']:
        assert sha(ROOT/'vendor/group17_forklift'/item['relative_path'])==item['sha256']
    assert sha(ROOT/'config/footprint_profiles.json')==provenance['footprint_reference']['sha256']

    evaluation=ROOT/'evaluation';evaluation.mkdir(exist_ok=True)
    columns=['run_id','scene','planner','pair_index','seed','start_world_x','start_world_y','start_world_yaw',
             'pallet_A_world_x','pallet_A_world_y','pallet_A_world_yaw','pallet_B_world_x','pallet_B_world_y','pallet_B_world_yaw',
             'registration_session_id','map_digest','actual_load_confirmed','full_transfer_success','failure_reason',
             'completion_time_s','path_length_m','collision_count','minimum_clearance_m','localisation_error_m',
             'localisation_yaw_error_rad','pallet_B_position_error_m','pallet_B_yaw_error_rad','evidence_directory']
    with (evaluation/'trials_template.csv').open('w',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=columns);writer.writeheader()
        for scene in suite['scenes']:
            for pair,seed in enumerate(suite['evaluation']['trial_seeds'],1):
                for planner in ('mdp','astar'):
                    row=dict(run_id=f'{scene["id"]}_{planner}_{pair:02}',scene=scene['id'],planner=planner,pair_index=pair,seed=seed)
                    for label,pose in [('start',suite['robot_start_world']),('pallet_A',suite['pickup_pallet_world']),
                                       ('pallet_B',suite['pallet_destination_world'])]:
                        for coordinate,value in zip(('x','y','yaw'),pose):row[f'{label}_world_{coordinate}']=value
                    writer.writerow(row)
    summary={'suite_id':suite['suite_id'],'world_sha256':worlds,
             'sdf_schema_checks':sdf_results,'geometry_qualified':True,'navigation_core_checks_passed':18,
             'stationary_gazebo_scenes_passed':3,'marker_pattern_checks_passed':6,
             'vendor_assets_unchanged':True,'motion_commands_sent':0,'completed_full_mission_trials':0,
             'actual_loaded_transport_accepted':False,'docking_accepted':False,'placement_accepted':False,
             'parking_execution_enabled':False,'authorizes_motion':False,
             'supported_environment':'ROS 2 Jazzy / Gazebo Harmonic',
             'start_changed_from_legacy_team_fixture':True,
             'remaining_validation':['Fresh SLAM and current-session world/map alignment',
                 'Actual pre-docking capture/camera/heading and control handover',
                 'Current load geometry and explicit cargo confirmation',
                 'Actual loaded transport, placement/lowering/withdrawal and repeated complete-mission trials',
                 'B marker ID 23 vision configuration and pallet-level acceptance criteria']}
    (ROOT/'validation/summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    lines=['# Fixture qualification results','',
           '**All three final worlds passed geometry, current navigation-core compatibility and actual stationary Gazebo loading.**','',
           '| World | Interior obstacles | Loaded preview length | Buffer beyond 1.23 m | MDP/A* core | Actual Gazebo stationary |',
           '|---|---:|---:|---:|---|---|']
    for item in geometry['scenes']:
        leg=item['reference_loaded_to_B']
        lines.append(f'| {item["scene"]} | {item["interior_obstacle_count"]} | {leg["length_m"]:.2f} m | {leg["minimum_clearance_beyond_planning_radius_m"]:.3f} m | 6/6 pass | pass |')
    lines+=['','The preview uses a conservative all-heading disk and an extra 0.10 m route reserve. It is not the measured physical path of a loaded vehicle.',
        '', 'Checks:','', '- 3 SDF files pass `gz sdf -k`.',
        '- 9 geometric legs pass: empty-to-candidate, conditional loaded-to-B and conditional post-withdrawal parking in each world.',
        '- 18 checks pass with the existing Keran MDP/A* cores, conservative pooling at <=2,500 cells, unknown blocking and unchanged radii/settings.',
        '- 3 actual Jazzy/Harmonic simulations loaded the real unchanged robot/pallet, active drive/lift/joint-state controllers, scan, odometry, joints and both rendered cameras.',
        '- 6 SDF marker-pattern checks decode IDs 17 and 23. Actual docking-range camera detection is not claimed.',
        '- Stationary simulator checks sent zero motion commands and left no owned processes running.',
        '', 'No full transfer trials have been run. Navigation arrival, current-load retention, docking takeover, placement, withdrawal, parking execution and success-rate targets are not accepted by these fixture checks.',
        '', 'Draft failures in `validation/design_v1/` and `design_v2/` are historical and excluded from final acceptance. They motivated larger coarse-grid corridors; body dimensions, MDP rewards/probabilities, unknown policy and safety inflation were not weakened.',
        '', 'The first draft failed conservative coarse-grid connectivity. A second draft was geometrically reachable but exposed an MDP policy cycle. The final layout has space for both cores while retaining an eastern loaded detour and eleven clutter obstacles.',
        '', 'Headless Gazebo required ROS launch to escalate shutdown from SIGINT to SIGTERM after its 5 s grace period in the local VM. The owned children were then checked closed; this is recorded in launch logs.',
        '', 'Full file provenance and final world hashes are in `validation/summary.json`, `config/provenance.json` and `SHA256SUMS.txt`.']
    (ROOT/'VALIDATION.md').write_text('\n'.join(lines)+'\n')
    for path in [ROOT/'run_scene.sh',*list((ROOT/'scripts').glob('*.py'))]:path.chmod(0o755)
    def deliver(path):
        relative=path.relative_to(ROOT)
        return (path.is_file() and relative.parts[0]!='runtime' and '__pycache__' not in relative.parts
                and path.suffix not in ('.pyc','.zip') and path.name not in ('SHA256SUMS.txt','PACKAGE_RECEIPT.json'))
    files=sorted(p for p in ROOT.rglob('*') if deliver(p))
    (ROOT/'SHA256SUMS.txt').write_text(''.join(f'{sha(p)}  {p.relative_to(ROOT)}\n' for p in files))
    archive=ROOT/'Group17_Acceptance_Maps_20261119.zip'
    with zipfile.ZipFile(archive,'w',compression=zipfile.ZIP_DEFLATED,compresslevel=6) as bundle:
        for path in files+[ROOT/'SHA256SUMS.txt']:
            bundle.write(path,Path('Map')/path.relative_to(ROOT))
    with zipfile.ZipFile(archive) as bundle:assert bundle.testzip() is None
    receipt={'archive':archive.name,'sha256':sha(archive),'bytes':archive.stat().st_size,
             'payload_files':len(files)+1,'runtime_excluded':True,'github_modified':False}
    (ROOT/'PACKAGE_RECEIPT.json').write_text(json.dumps(receipt,indent=2)+'\n')
    print(json.dumps({'all_fixture_checks_passed':True,'offline_core_checks':18,'actual_gazebo_worlds':3,'package':receipt},indent=2))


if __name__=='__main__':main()
