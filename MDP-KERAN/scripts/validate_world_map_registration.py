#!/usr/bin/env python3
"""Isolated 10x10 Gazebo calibration, with bounded empty-fork movements only.

Requires the pinned team sim/localisation overlays. Ground-truth assistance is
used only for calibration, never reported as navigation or transport acceptance.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import re
import sys
import time

from validate_gazebo_waypoints import SceneRun, ROOT
from mdp_keran.registration_node import RegistrationRecorder
from mdp_keran.geometry import compose, inverse
from mdp_keran.spatial_review import scene_sweep, sweep_clearance
from mdp_keran.transport import registered_map


class RegistrationRun(SceneRun):
    def __init__(self, output, scene_assistance=False):
        super().__init__(output)
        self.scene_assistance = scene_assistance
        self.recorder = RegistrationRecorder(self.node, self.session_id)
        self.corridor_reviews = []

    def sample(self, refresh=False):
        deadline = time.monotonic()+20
        error = None
        while time.monotonic() < deadline:
            self.spin()
            try:
                pair = self.recorder.sample(refresh)
                print('Exact-time stationary sample: '+json.dumps(pair),flush=True)
                return pair
            except ValueError as failure:
                error = str(failure)
        raise RuntimeError('Could not record stationary sample: '+str(error))

    def start(self):
        self.spawn('sim',['ros2','launch','group17_forklift','sim.launch.py',
                         'gui:=false','sensors:=true','large_room:=true','pallet:=true'])
        self.spawn('slam',['ros2','launch','group17_localisation','localisation.launch.py',
                          'fusion_wall_timeout:=0.75'])
        self.wait(lambda:self.world is not None and self.pallet is not None and self.counts['map']>=3
                  and self.counts['scan']>10 and self.odom is not None,180,'large-room simulator/SLAM')
        match = re.search(r'Generated simulation files: (.+)',(self.output/'sim.log').read_text())
        if match is None:raise RuntimeError('Generated scene path unavailable')
        runtime=Path(match.group(1).split('; scene:',1)[0].strip())
        self.scene_file=runtime/'world.sdf'
        self.scene=self.read_scene(self.scene_file)
        if math.dist(self.world[:2],(-3.,-3.))>.05 or math.dist(self.pallet[:2],(-1.45,-3.))>.05:
            raise RuntimeError('Spawn poses differ from pinned large-room scene')
        # Save generated files for independent inspection after temporary cleanup.
        for source in runtime.glob('*'):
            if source.is_file() and source.suffix in ('.sdf','.urdf','.yaml'):
                (self.output/source.name).write_bytes(source.read_bytes())
        self.stop()
        self.save_map('initial_map.json')
        self.sample()
        print('Pinned new 10x10 scene and actual SLAM stationary; empty forks',flush=True)

    def checked_move(self,kind,target):
        start=self.world
        finish=(start[0],start[1],target) if kind=='rotate' else target
        mapped,_=self.mapped_pose()
        provisional=compose(mapped,inverse(start))
        mapped_finish=compose(provisional,finish)
        actual=scene_sweep([start,finish],[(0.,0.)],self.scene,1.08)
        actual['scope']='actual generated Gazebo collision boxes and observed pickup pallet pose; calibration only'
        grid_check=sweep_clearance(self.grid(),[mapped,mapped_finish],[(0.,0.)],1.08)
        review=dict(kind=kind,start_world=start,target_world=finish,physical=actual,
                    current_map=grid_check,provisional_transform_for_corridor_only=provisional)
        self.corridor_reviews.append(review)
        known_obstacle_clear=(not grid_check['outside_map'] and
                              all(c['category']=='unknown' for c in grid_check['blocked_cells']))
        review['scene_assisted_unknown_mapping']=(not grid_check['clear'] and self.scene_assistance)
        if (not actual['clear'] or not known_obstacle_clear or
                (not grid_check['clear'] and not self.scene_assistance)):
            self.save_map('blocked_map.json')
            raise RuntimeError('Physical scene/current SLAM rejects calibration corridor; movement withheld')
        self.verified_diagnostic(kind,target)

    def calibrate(self):
        if self.scene_assistance:
            angle=self.world[2]
            self.checked_move('rotate',angle+.35)
            self.checked_move('rotate',angle)
            self.wait(lambda:self.counts['map']>=5,35,'SLAM coverage after bounded scan sweep')
        # Straight reverse strokes remain behind the pickup pallet. Full disk
        # checks include all orientations and exceed the unloaded 1.03 m profile.
        for _ in range(2):
            target=(self.world[0]-.30,self.world[1],self.world[2])
            self.checked_move('translate',target)
            self.sample()
        self.spin(1.)
        self.sample(refresh=True)
        bundle=self.recorder.save(self.output)
        _,calibration=registered_map(bundle['map_capture'],bundle['registration'],self.session_id)
        print('REGISTRATION PASSED: '+json.dumps(calibration),flush=True)
        return bundle


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--stationary-only',action='store_true')
    parser.add_argument('--allow-scene-assisted-mapping',action='store_true',
                        help='Simulator only: use full generated collision scene for bounded calibration through unmapped cells; never edits SLAM')
    options=parser.parse_args()
    if os.environ.get('ROS_DOMAIN_ID')!='205':
        raise SystemExit('This isolated simulator harness requires ROS_DOMAIN_ID=205')
    run=RegistrationRun(options.output,options.allow_scene_assisted_mapping)
    error,bundle=None,None
    try:
        run.start()
        if not options.stationary_only:bundle=run.calibrate()
    except Exception as failure:
        error=str(failure)
        print('Calibration stopped: '+error,flush=True)
    finally:
        try:
            if run.odom is not None:run.stop()
        except Exception as failure:
            error=error or str(failure)
        result=dict(session_id=run.session_id,error=error,passed=bundle is not None and error is None,
            actual_gazebo=True,synthetic_map=False,teleported_vehicle=False,empty_forks=True,
            assisted_calibration_only=True,navigation_acceptance=False,transport_acceptance=False,
            counts=run.counts,corridor_reviews=run.corridor_reviews,steps=run.steps,
            frame_pairs=run.recorder.samples.pairs,trace=run.trace,
            command_receipts=run.command_receipts,source_sha256=run.source_sha256,
            scene_sha256=hashlib.sha256(run.scene_file.read_bytes()).hexdigest() if hasattr(run,'scene_file') else None)
        (options.output/'result.json').write_text(json.dumps(result,indent=2)+'\n')
        run.close()
        print(json.dumps({k:v for k,v in result.items() if k not in ('trace','command_receipts','source_sha256','corridor_reviews','steps')},indent=2),flush=True)
    if error:raise SystemExit(1)


if __name__=='__main__':main()
