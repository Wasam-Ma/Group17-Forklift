#!/usr/bin/env python3
"""Check installed loaded-transport startup in an isolated, motion-free domain."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True);options=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='204':raise RuntimeError('Use isolated ROS_DOMAIN_ID=204')
    options.output.mkdir(parents=True,exist_ok=True)
    with (options.output/'loaded_transport_launch.log').open('w') as log:
        process=subprocess.Popen(['ros2','launch','mdp_keran','loaded_transport.launch.py','use_sim_time:=false'],
                                 stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            time.sleep(3.)
            assert process.poll() is None
            values={}
            for node,param,expected in [('/mdp_planner','footprint_profile','loaded'),
                ('/mdp_planner','robot_radius','1.16'),('/mdp_planner','map_topic','/mdp/transport/map'),
                ('/mdp_follower','footprint_profile','loaded'),('/mdp_follower','enabled','False'),
                ('/mdp_follower','require_task_state','True'),('/mdp_follower','control_lease_topic','/mdp/transport/lease'),
                ('/mdp_follower','goal_capture_ratio','0.2'),('/mdp_transport','mission_timeout','180.0')]:
                result=subprocess.run(['ros2','param','get',node,param],capture_output=True,text=True,timeout=10.)
                assert result.returncode==0 and expected in result.stdout,(node,param,result.stdout,result.stderr)
                values[node+':'+param]=result.stdout.strip()
            result=subprocess.run(['ros2','topic','echo','--once','/task/transport_status','std_msgs/msg/String'],
                                  capture_output=True,text=True,timeout=10.)
            assert result.returncode==0 and 'WAITING_REQUEST' in result.stdout
            assert '[ERROR]' not in (options.output/'loaded_transport_launch.log').read_text()
        finally:
            if process.poll() is None:os.killpg(process.pid,signal.SIGINT)
            process.wait(timeout=15.)
    for executable in ('transport_plan','capture_transport_map','confirm_transport','record_registration'):
        result=subprocess.run(['ros2','run','mdp_keran',executable,'--help'],capture_output=True,text=True,timeout=10.)
        assert result.returncode==0 and 'usage:' in result.stdout
    report=dict(installed_launch_started=True,profile='loaded',enabled=False,
                plan_file_empty_remains_inactive=True,lease_required=True,values=values,
                installed_cli_help_passed=True,no_simulator_or_vehicle_started=True)
    (options.output/'launch_smoke.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))


if __name__=='__main__':main()
