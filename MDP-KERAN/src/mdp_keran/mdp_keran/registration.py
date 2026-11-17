"""Stationary, exact-time world/map registration; no motion authorization."""
from collections import deque
import math

from .geometry import pose3
from .scene_waypoints import validate_frame_pairs
from .scene_goal_delivery import captured_grid, source_map_digest


class StationarySamples:
    """Reject replay, motion and insufficient spatial evidence before recording."""
    def __init__(self, session_id, dwell=.75, separation=.25, baseline=.50):
        if not isinstance(session_id, str) or not session_id.strip():
            raise ValueError('Identify the current simulation/map session')
        self.session_id = session_id
        self.dwell, self.separation, self.baseline = dwell, separation, baseline
        self.world, self.odom = deque(maxlen=5000), deque(maxlen=5000)
        self.pairs = []
        self.invalid = False

    def _append(self, history, stamp_ns, value, received):
        if isinstance(stamp_ns, bool) or not isinstance(stamp_ns, int) or stamp_ns <= 0:
            return False
        if history and stamp_ns <= history[-1][0]:
            if stamp_ns < history[-1][0]-1_000_000_000:
                self.invalid = True
            return False
        history.append((stamp_ns, value, received))
        return True

    def observe_world(self, stamp_ns, pose, received):
        return self._append(self.world, stamp_ns, pose3(pose), received)

    def observe_odom(self, stamp_ns, vx, vy, wz, received):
        values = (vx, vy, wz)
        if not all(math.isfinite(v) for v in values):
            self.invalid = True
            return False
        return self._append(self.odom, stamp_ns, values, received)

    def stationary(self, stamp_ns, now):
        if self.invalid or not self.world or not self.odom:
            return False
        if any(now-h[-1][2] > .7 or now < h[-1][2] for h in (self.world, self.odom)):
            return False
        if any(abs(h[-1][0]-stamp_ns) > 200_000_000 for h in (self.world, self.odom)):
            return False
        windows = []
        for history in (self.world, self.odom):
            rows = [r for r in history if stamp_ns-int((self.dwell+.15)*1e9) <= r[0] <= stamp_ns]
            if len(rows) < 3 or (rows[-1][0]-rows[0][0])/1e9 < self.dwell:
                return False
            if rows[-1][2]-rows[0][2] < self.dwell:
                return False
            windows.append(rows)
        poses, speeds = windows
        reference = poses[-1][1]
        if any(math.dist(p[:2], reference[:2]) > .01 or
               abs(math.atan2(math.sin(p[2]-reference[2]), math.cos(p[2]-reference[2]))) > .01
               for _, p, _ in poses):
            return False
        return all(math.hypot(v[0], v[1]) <= .02 and abs(v[2]) <= .03
                   for _, v, _ in speeds)

    def add(self, world_stamp_ns, world, mapped, map_stamp_ns, now, refresh=False):
        if map_stamp_ns != world_stamp_ns:
            raise ValueError('Resolve TF at the exact Gazebo observation timestamp')
        if not self.stationary(world_stamp_ns, now):
            raise ValueError('Fresh stationary world and odometry history required')
        world, mapped = pose3(world), pose3(mapped)
        observation = next((p for s, p, _ in self.world if s == world_stamp_ns), None)
        if observation != world:
            raise ValueError('World pose must be the recorded Gazebo observation')
        if self.pairs and world_stamp_ns <= self.pairs[-1]['world_stamp_ns']:
            raise ValueError('Replayed sample')
        if refresh:
            if not self.pairs or math.dist(world[:2], self.pairs[-1]['world'][:2]) > .01:
                raise ValueError('Refresh only the same stationary position')
        elif any(math.dist(world[:2], p['world'][:2]) < self.separation for p in self.pairs):
            raise ValueError('Move to a distinct stationary sampling position')
        pair = dict(session_id=self.session_id, world=list(world), map=list(mapped),
                    world_stamp_ns=world_stamp_ns, map_stamp_ns=map_stamp_ns,
                    synchronization='tf_lookup_at_gazebo_stamp', stationary_verified=True)
        if refresh:
            self.pairs[-1] = pair
        else:
            self.pairs.append(pair)
        return pair

    def bundle(self, map_capture):
        if self.invalid:
            raise ValueError('Clock reset detected; start a new collector/session')
        if len(self.pairs) < 3:
            raise ValueError('Three distinct stationary positions required')
        calibration = validate_frame_pairs(self.pairs, minimum_baseline=self.baseline,
                                           maximum_stamp_gap=.001)
        if abs(map_capture['stamp_ns']-self.pairs[-1]['map_stamp_ns']) > 5_000_000_000:
            raise ValueError('Capture map within 5 seconds of final pose pair')
        registration = dict(schema_version=1, session_id=self.session_id,
                            source_map_sha256=source_map_digest(captured_grid(map_capture)),
                            frame_pairs=self.pairs, calibration=calibration,
                            sampling='three_stationary_positions_exact_time_tf',
                            authorizes_motion=False)
        return dict(schema_version=1, session_id=self.session_id, map_capture=map_capture,
                    registration=registration, authorizes_motion=False)
