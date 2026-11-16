#!/usr/bin/env python3
"""Check installed production profiles with motion disabled and no map source."""
import json
import argparse
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=Path(__file__).resolve().parents[1]/'evidence/keran_interfaces_20261117/launch_profiles')
    out=parser.parse_args().output
    out.mkdir(parents=True,exist_ok=True);results=[]
    for profile, expected in [('unloaded',1.03),('loaded',1.16)]:
        path=out/(profile+'_launch.log')
        with path.open('w') as log:
            process=subprocess.Popen(['ros2','launch','mdp_keran','navigation.launch.py',
                'enabled:=false','use_sim_time:=false','footprint_profile:='+profile],
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            try:
                time.sleep(3)
                assert process.poll() is None,path.read_text()
                query=subprocess.run(['ros2','param','get','/mdp_planner','robot_radius'],
                                     capture_output=True,text=True,timeout=8)
                assert query.returncode==0 and str(expected) in query.stdout,query.stdout+query.stderr
                query_profile=subprocess.run(['ros2','param','get','/mdp_follower','footprint_profile'],capture_output=True,text=True,timeout=8)
                assert query_profile.returncode==0 and profile in query_profile.stdout
                query_state=subprocess.run(['ros2','param','get','/mdp_follower','require_task_state'],capture_output=True,text=True,timeout=8)
                assert query_state.returncode==0 and 'True' in query_state.stdout
                assert '[ERROR]' not in path.read_text(),path.read_text()
            finally:
                if process.poll() is None:process.send_signal(signal.SIGINT)
                process.wait(timeout=12)
        results.append(dict(profile=profile,launch_started=True,enabled=False,installed_robot_radius_m=expected,
                            follower_profile_matches=True,current_task_state_required=True))
    process=subprocess.run(['ros2','launch','mdp_keran','navigation.launch.py','enabled:=false',
        'footprint_profile:=loaded','robot_radius:=1.03'],capture_output=True,text=True,timeout=10)
    assert process.returncode!=0 and 'requires robot_radius >= 1.16' in process.stdout+process.stderr
    results.append(dict(unsafe_loaded_override_rejected=True))
    (out/'launch_smoke.json').write_text(json.dumps(results,indent=2)+'\n')
    print(json.dumps(results,indent=2))


if __name__=='__main__':main()
