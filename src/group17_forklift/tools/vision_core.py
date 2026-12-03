"""ROS-independent geometry, bounded docking and pickup checks (metres/radians)."""
from dataclasses import dataclass
from collections import deque
import math
import statistics


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def rotate(a, x, y):
    return math.cos(a)*x-math.sin(a)*y, math.sin(a)*x+math.cos(a)*y


def quat_matrix(q):
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        raise ValueError('Invalid quaternion')
    n = math.sqrt(sum(v*v for v in q))
    if n < 1e-9:
        raise ValueError('Zero quaternion')
    x,y,z,w = [v/n for v in q]
    return [[1-2*(y*y+z*z),2*(x*y-z*w),2*(x*z+y*w)],
            [2*(x*y+z*w),1-2*(x*x+z*z),2*(y*z-x*w)],
            [2*(x*z-y*w),2*(y*z+x*w),1-2*(x*x+y*y)]]


def quaternion_yaw(q):
    matrix = quat_matrix(q)
    return math.atan2(matrix[1][0], matrix[0][0])


def matrix_quat(m):
    # Select the largest component to handle rotations near pi reliably.
    candidates = [1+m[0][0]-m[1][1]-m[2][2],
                  1-m[0][0]+m[1][1]-m[2][2],
                  1-m[0][0]-m[1][1]+m[2][2],
                  1+m[0][0]+m[1][1]+m[2][2]]
    i = max(range(4), key=lambda j:candidates[j])
    v = math.sqrt(max(0.0,candidates[i]))/2
    if v < 1e-9:
        raise ValueError('Invalid rotation matrix')
    d = 4*v
    if i == 0: q=[v,(m[0][1]+m[1][0])/d,(m[0][2]+m[2][0])/d,(m[2][1]-m[1][2])/d]
    elif i == 1: q=[(m[0][1]+m[1][0])/d,v,(m[1][2]+m[2][1])/d,(m[0][2]-m[2][0])/d]
    elif i == 2: q=[(m[0][2]+m[2][0])/d,(m[1][2]+m[2][1])/d,v,(m[1][0]-m[0][1])/d]
    else: q=[(m[2][1]-m[1][2])/d,(m[0][2]-m[2][0])/d,(m[1][0]-m[0][1])/d,v]
    return q


def transform_pose(t, q, p, r):
    m = quat_matrix(q)
    point = [t[i]+sum(m[i][j]*p[j] for j in range(3)) for i in range(3)]
    result = [[sum(m[i][k]*r[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return point,result


def entry_from_marker(point, rotation):
    # Printed marker +Z points out of the pallet front. Pallet +X points in.
    direction = [-rotation[i][2] for i in range(3)]
    if math.hypot(*direction[:2]) < 0.7 or abs(direction[2]) > 0.4:
        raise ValueError('Marker normal is inconsistent with an upright pallet')
    yaw = math.atan2(direction[1],direction[0])
    return point[0]+0.002*math.cos(yaw),point[1]+0.002*math.sin(yaw),yaw


def select_marker_candidate(candidates, error_limit=2.0, ambiguity_px=0.15,
                            normal_limit=0.04):
    """Reject unresolved planar normals instead of turning a tie into steering.

    Each candidate contains point, rotation and pixel RMS error. Thresholds
    are engineering quality gates, not a calibrated confidence interval.
    """
    usable=[]
    for candidate in candidates:
        p,r,e=candidate['point'],candidate['rotation'],candidate['error']
        values=[*p,e,*[v for row in r for v in row]]
        if (not all(math.isfinite(v) for v in values) or not 0.02<p[2]<3.0
                or r[2][2]>-0.3 or e>error_limit):
            continue
        usable.append(candidate)
    if not usable:raise ValueError('pose_quality_rejected')
    usable.sort(key=lambda c:c['error'])
    best=usable[0];spread=0.0
    for other in usable[1:]:
        if other['error']>best['error']+ambiguity_px:continue
        cosine=sum(best['rotation'][i][2]*other['rotation'][i][2] for i in range(3))
        spread=max(spread,math.acos(max(-1.0,min(1.0,cosine))))
    if spread>normal_limit:raise ValueError('ambiguous_marker_normal')
    return best,spread


class PoseContinuity:
    """Require three consistent fixed-frame observations; never invent a pose."""
    def __init__(self):
        self.anchor = None
        self.count = 0
        self.stamp = None

    def accept(self, pose, stamp):
        if self.stamp is not None and stamp <= self.stamp:
            return False
        if self.stamp is None or stamp-self.stamp > 0.5:
            self.anchor, self.count = None, 0
        self.stamp = stamp
        if self.anchor is not None:
            distance = math.hypot(pose[0]-self.anchor[0], pose[1]-self.anchor[1])
            angle = abs(wrap(pose[2]-self.anchor[2]))
            if distance > 0.03 or angle > 0.04:
                self.count = 0
                return False
        else:
            self.anchor = tuple(pose)
        self.count += 1
        return self.count >= 3


def interpolate_odometry(history, stamp, max_gap=0.15):
    """Interpolate at image acquisition time, never substitute current odometry."""
    for (ta, a), (tb, b) in zip(history, list(history)[1:]):
        if ta <= stamp <= tb and 0 < tb-ta <= max_gap:
            f = (stamp-ta)/(tb-ta)
            return (a[0]+f*(b[0]-a[0]), a[1]+f*(b[1]-a[1]),
                    wrap(a[2]+f*wrap(b[2]-a[2])))
    if history and abs(history[-1][0]-stamp) < 1e-6:
        return history[-1][1]
    return None


class DockObservationFilter:
    """Filter a stationary approach target in private fused-odometry coordinates.

    Only the docking entry estimate is filtered. Raw 3D marker observations
    used to verify lifting remain independent. Repeats do not refresh time.
    """
    def __init__(self):
        self.samples = deque(maxlen=5)
        self.estimate = None
        self.stamp = None

    def update(self, observation, image_odom):
        ex, ey, yaw, stamp = observation
        if self.stamp is not None and stamp <= self.stamp:
            return False
        if self.stamp is None or stamp-self.stamp > .5:
            self.samples.clear(); self.estimate = None
        x, y = rotate(image_odom[2], ex, ey)
        target = (image_odom[0]+x, image_odom[1]+y, wrap(image_odom[2]+yaw))
        if self.estimate is not None:
            if (math.hypot(target[0]-self.estimate[0], target[1]-self.estimate[1]) > .04
                    or abs(wrap(target[2]-self.estimate[2])) > .08):
                # A rejected image must not refresh the accepted-pose watchdog.
                return False
        self.samples.append(target)
        median_yaw = wrap(target[2]+statistics.median(wrap(p[2]-target[2]) for p in self.samples))
        median = (statistics.median(p[0] for p in self.samples),
                  statistics.median(p[1] for p in self.samples), median_yaw)
        if self.estimate is None:
            self.estimate = median
        else:
            alpha = 1-math.exp(-(stamp-self.stamp)/.25)
            a = self.estimate
            self.estimate = (a[0]+alpha*(median[0]-a[0]), a[1]+alpha*(median[1]-a[1]),
                             wrap(a[2]+alpha*wrap(median[2]-a[2])))
        self.stamp = stamp
        return len(self.samples) >= 3

    def in_base(self, odom):
        if self.estimate is None or self.stamp is None or len(self.samples) < 3:
            return None
        x, y = rotate(-odom[2], self.estimate[0]-odom[0], self.estimate[1]-odom[1])
        return x, y, wrap(self.estimate[2]-odom[2]), self.stamp


@dataclass
class DockConfig:
    start_distance: float = 1.50  # camera-to-marker start range
    tip_offset: float = 0.90
    handover_gap: float = 0.25  # fork-tip to pallet-entry gap, not camera range
    insertion_depth: float = 0.50
    range_uncertainty: float = 0.04
    lateral_tolerance: float = 0.010
    yaw_tolerance: float = 0.020
    completion_threshold: float = 0.004  # remaining insertion distance
    max_speed: float = 0.025
    approach_speed_multiplier: float = 1.0
    max_yaw_rate: float = 0.06
    heading_gain: float = 0.45
    line_gain: float = 4.0
    yaw_rate_damping: float = 0.15
    angular_acceleration: float = 0.12
    turn_first_enter: float = 0.10
    turn_first_exit: float = 0.035
    max_alignment_travel: float = 0.35
    max_alignment_turn: float = 0.6
    input_timeout: float = 0.5
    acquisition_timeout: float = 2.0
    total_timeout: float = 92.0
    insert_timeout: float = 60.0
    stable_frames: int = 5

    def validate(self):
        for name,value in vars(self).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError('Configuration must be finite and positive: '+name)
        if self.insertion_depth+self.range_uncertainty > 0.54+1e-9:
            raise ValueError('Insertion plus range uncertainty exceeds the reviewed 0.54 m limit')
        if self.max_speed > 0.075 or self.max_yaw_rate > 0.3:
            raise ValueError('Docking velocity exceeds this initial fixture limit')
        if self.approach_speed_multiplier > 5.0:
            raise ValueError('Approach speed multiplier must not exceed 5')
        if self.stable_frames < 3 or int(self.stable_frames) != self.stable_frames:
            raise ValueError('At least three distinct stable frames are required')
        if self.turn_first_exit >= self.turn_first_enter:
            raise ValueError('Turn-first hysteresis thresholds are reversed')


class Docking:
    def __init__(self, config=None):
        self.c = config or DockConfig()
        self.c.validate()
        self.state = 'DISABLED'
        self.reason = ''
        self.aligned = False
        self.inserted = False
        self.telemetry = {}

    def start(self, now, odom):
        self.state,self.reason = 'ALIGN',''
        self.aligned,self.inserted = False,False
        self.start_time,self.start_odom = now,tuple(odom)
        self.stable,self.last_frame = 0,None
        self.insert_origin = None
        self.capture_bad_since = None
        self.capture_good_frames = 0
        self.capture_stamp = None
        self.backoff = False
        self.backoff_count = 0
        self.last_command_time = now
        self.last_angular = 0.0
        self.turn_first = False
        self.telemetry = {}

    def disable(self):
        self.state = 'DISABLED'
        self.aligned,self.inserted = False,False

    def fail(self, reason):
        self.state,self.reason = 'FAILED',reason
        self.aligned,self.inserted = False,False
        return 0.0,0.0

    def stopped(self):
        # Safety stops bypass the slew limiter, including marker loss.
        self.last_angular = 0.0
        return 0.0, 0.0

    def controlled(self, now, linear, heading, yaw_rate):
        dt = max(0., min(.10, now-self.last_command_time))
        desired = self.c.heading_gain*heading-self.c.yaw_rate_damping*yaw_rate
        desired = max(-self.c.max_yaw_rate, min(self.c.max_yaw_rate, desired))
        delta = self.c.angular_acceleration*dt
        angular = max(self.last_angular-delta, min(self.last_angular+delta, desired))
        self.last_angular, self.last_command_time = angular, now
        self.telemetry.update(heading_error=heading, measured_yaw_rate=yaw_rate,
                              command_v=linear, command_w=angular, turn_first=self.turn_first)
        return linear, angular

    def step(self, now, odom, odom_age, observation, visible, vision_age, yaw_rate=0.0):
        if self.state == 'DISABLED':
            return None  # Released: publish no velocity, including zero.
        if self.state == 'FAILED':
            return 0.0,0.0
        if self.state == 'DONE':
            return None
        if not all(math.isfinite(x) for x in (*odom, yaw_rate)) or odom_age > self.c.input_timeout:
            return self.fail('stale_odometry')
        if now-self.start_time > self.c.total_timeout:
            return self.fail('docking_timeout')
        if self.state == 'INSERT':
            # Expected close-range marker loss is allowed ONLY in this bounded,
            # explicitly entered phase. Fresh odometry remains mandatory.
            dx,dy = rotate(-self.insert_origin[2],odom[0]-self.insert_origin[0],odom[1]-self.insert_origin[1])
            yaw_error = wrap(self.insert_origin[2]-odom[2])
            if now-self.insert_time > self.c.insert_timeout:
                return self.fail('insertion_timeout')
            if abs(dy) > 0.015 or abs(yaw_error) > 0.025:
                return self.fail('insertion_alignment_error')
            remaining = self.insert_distance-dx
            self.telemetry.update(insertion_progress=dx,insertion_remaining=remaining,
                                  insertion_lateral_error=dy,insertion_yaw_error=yaw_error)
            if remaining < -0.015 or dx < -0.015:
                return self.fail('insertion_displacement_error')
            if remaining <= self.c.completion_threshold:
                entry = self.telemetry.get('insertion_entry_in_base')
                if entry is not None:
                    entry_x, entry_y, entry_yaw = entry
                    center_x = entry_x + .30*math.cos(entry_yaw)
                    center_y = entry_y + .30*math.sin(entry_yaw)
                    cx, cy = rotate(yaw_error, center_x-dx, center_y-dy)
                    self.telemetry['inserted_pallet_in_base'] = (cx, cy, wrap(entry_yaw+yaw_error))
                self.state,self.inserted = 'DONE',True
                return 0.0,0.0
            if dx > self.best_progress+0.002:
                self.best_progress,self.last_progress = dx,now
            if now-self.last_progress > 5.0:
                return self.fail('no_insertion_progress')
            return min(self.c.max_speed,max(0.004,max(.7, self.c.max_speed/.10)*remaining)),max(-0.04,min(0.04,1.5*yaw_error))
        if vision_age > self.c.input_timeout:
            if observation is None and now-self.start_time < self.c.acquisition_timeout:
                self.reason = 'waiting_for_initial_valid_marker'
                self.last_command_time = now
                return self.stopped()
            return self.fail('stale_or_lost_marker')
        if not visible or observation is None:
            self.stable = 0
            self.last_command_time = now
            return self.stopped()
        ex,ey,yaw,frame_stamp = observation
        if not all(math.isfinite(x) for x in observation):
            return self.fail('invalid_marker_pose')
        # Camera2 is 0.34 m forward of base, entry is 0.002 m behind marker.
        line_error = -math.sin(yaw)*ex+math.cos(yaw)*ey
        self.telemetry.update(entry_x=ex, entry_y=ey, pallet_yaw=yaw, line_error=line_error,
                              observation_stamp=frame_stamp)
        if ex-0.342 > self.c.start_distance or ex < 0.95 or abs(line_error) > 0.15 or abs(yaw) > 0.35:
            self.capture_good_frames = 0
            self.stable = 0
            if self.capture_bad_since is None:self.capture_bad_since = now
            detail = f'ex={ex:.4f},line={line_error:.4f},yaw={yaw:.4f}'
            self.reason = 'capture_observation_rejected: '+detail
            if now-self.capture_bad_since >= self.c.input_timeout:
                return self.fail('outside_docking_capture_limits: '+detail)
            self.last_command_time = now
            return self.stopped()
        if frame_stamp != self.capture_stamp:
            self.capture_stamp = frame_stamp
            self.capture_good_frames += 1
        if self.capture_good_frames < 3:
            self.reason = 'waiting_for_stable_capture'
            self.last_command_time = now
            return self.stopped()
        self.capture_bad_since = None
        self.reason = '' 
        if math.hypot(odom[0]-self.start_odom[0],odom[1]-self.start_odom[1]) > self.c.max_alignment_travel:
            return self.fail('alignment_travel_limit')
        if abs(wrap(odom[2]-self.start_odom[2])) > self.c.max_alignment_turn:
            return self.fail('alignment_turn_limit')
        gap = ex*math.cos(yaw)+ey*math.sin(yaw)-self.c.tip_offset
        self.telemetry['fork_tip_gap'] = gap
        # A differential-drive vehicle needs longitudinal room to correct a
        # lateral error. Back away before approaching the staging pose again.
        if not self.backoff and abs(line_error) > self.c.lateral_tolerance and gap < self.c.handover_gap+0.05:
            self.backoff_count += 1
            if self.backoff_count > 2:return self.fail('alignment_not_converged')
            self.backoff = True
        if self.backoff:
            if gap < self.c.handover_gap+0.25:
                return self.controlled(now, -min(.015,self.c.max_speed), yaw, yaw_rate)
            self.backoff = False
        if abs(line_error) <= self.c.lateral_tolerance and abs(yaw) <= self.c.yaw_tolerance and abs(gap-self.c.handover_gap) <= 0.015:
            if frame_stamp != self.last_frame:
                self.stable += 1
                self.last_frame = frame_stamp
            if self.stable >= self.c.stable_frames:
                self.aligned = True
                self.state = 'INSERT'
                self.insert_origin = tuple(odom)
                self.insert_time,self.last_progress = now,now
                self.best_progress = 0.0
                self.insert_distance = gap+self.c.insertion_depth
                self.telemetry.update(handover_gap_measured=gap,
                                      insertion_target_distance=self.insert_distance,
                                      insertion_origin_odom=self.insert_origin,
                                      insertion_entry_in_base=(ex, ey, yaw))
            self.last_command_time = now
            return self.stopped()
        self.stable,self.last_frame = 0,frame_stamp
        # Track the pallet's approach line. Position-point chasing at a tiny
        # stand-off can turn a differential-drive vehicle away from the marker.
        if (abs(yaw) <= self.c.yaw_tolerance
                and abs(line_error) <= self.c.lateral_tolerance
                and abs(ey) <= self.c.lateral_tolerance
                and gap > self.c.handover_gap + .015):
            cruise = min(.045, .6*self.c.max_speed)
            gain = cruise/.10 if self.c.max_speed > .025 else .6
            linear = min(cruise, gain*(gap-self.c.handover_gap)) * self.c.approach_speed_multiplier
            self.turn_first = False
            self.last_angular, self.last_command_time = 0.0, now
            self.telemetry.update(command_v=linear, command_w=0.0, turn_first=False)
            return linear, 0.0
        heading = wrap(yaw+max(-.20,min(.20,math.atan(self.c.line_gain*line_error))))
        if abs(heading) > self.c.turn_first_enter:self.turn_first = True
        elif abs(heading) < self.c.turn_first_exit:self.turn_first = False
        remaining = gap-self.c.handover_gap
        if abs(remaining) <= 0.015:
            return self.controlled(now, 0.0, yaw, yaw_rate)
        linear = math.copysign(min(.025, self.c.max_speed, max(.004, .6*abs(remaining))), remaining)
        if self.turn_first:linear = 0.0
        return self.controlled(now,linear,heading,yaw_rate)


def pickup_evidence(baseline, current, lift_delta, stationary):
    """Both samples: (marker odom-Z, marker XYZ in fork frame).

    Seeing a marker, or an empty raised fork, is insufficient. The pallet must
    rise with the forks while retaining its relative fork pose.
    """
    values = [baseline[0],current[0],lift_delta,*baseline[1],*current[1]]
    if not all(math.isfinite(x) for x in values) or not stationary:
        return False
    rise = current[0]-baseline[0]
    relative_change = math.sqrt(sum((x-y)**2 for x,y in zip(current[1],baseline[1])))
    return lift_delta >= 0.05 and rise >= 0.04 and abs(rise-lift_delta) <= 0.02 and relative_change <= 0.025
