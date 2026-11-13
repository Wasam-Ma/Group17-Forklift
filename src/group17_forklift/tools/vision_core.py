"""ROS-independent geometry, bounded docking and pickup checks (metres/radians)."""
from dataclasses import dataclass
import math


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


@dataclass
class DockConfig:
    start_distance: float = 1.50  # camera-to-marker start range
    tip_offset: float = 0.90
    handover_gap: float = 0.20
    insertion_depth: float = 0.50
    range_uncertainty: float = 0.04
    lateral_tolerance: float = 0.010
    yaw_tolerance: float = 0.020
    completion_threshold: float = 0.004  # remaining insertion distance
    max_speed: float = 0.03
    max_yaw_rate: float = 0.15
    max_alignment_travel: float = 0.35
    max_alignment_turn: float = 0.6
    input_timeout: float = 0.5
    total_timeout: float = 90.0
    insert_timeout: float = 60.0
    stable_frames: int = 5

    def validate(self):
        for name,value in vars(self).items():
            if not math.isfinite(value) or value <= 0:
                raise ValueError('Configuration must be finite and positive: '+name)
        if self.insertion_depth+self.range_uncertainty > 0.54+1e-9:
            raise ValueError('Insertion plus range uncertainty exceeds the reviewed 0.54 m limit')
        if self.max_speed > 0.05 or self.max_yaw_rate > 0.3:
            raise ValueError('Docking velocity exceeds this initial fixture limit')
        if self.stable_frames < 3 or int(self.stable_frames) != self.stable_frames:
            raise ValueError('At least three distinct stable frames are required')


class Docking:
    def __init__(self, config=None):
        self.c = config or DockConfig()
        self.c.validate()
        self.state = 'DISABLED'
        self.reason = ''
        self.aligned = False
        self.inserted = False

    def start(self, now, odom):
        self.state,self.reason = 'ALIGN',''
        self.aligned,self.inserted = False,False
        self.start_time,self.start_odom = now,tuple(odom)
        self.stable,self.last_frame = 0,None
        self.insert_origin = None
        self.backoff = False
        self.backoff_count = 0

    def disable(self):
        self.state = 'DISABLED'
        self.aligned,self.inserted = False,False

    def fail(self, reason):
        self.state,self.reason = 'FAILED',reason
        self.aligned,self.inserted = False,False
        return 0.0,0.0

    def step(self, now, odom, odom_age, observation, visible, vision_age):
        if self.state == 'DISABLED':
            return None  # Released: publish no velocity, including zero.
        if self.state == 'FAILED':
            return 0.0,0.0
        if self.state == 'DONE':
            return None
        if not all(math.isfinite(x) for x in odom) or odom_age > self.c.input_timeout:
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
            if remaining < -0.015 or dx < -0.015:
                return self.fail('insertion_displacement_error')
            if remaining <= self.c.completion_threshold:
                self.state,self.inserted = 'DONE',True
                return 0.0,0.0
            if dx > self.best_progress+0.002:
                self.best_progress,self.last_progress = dx,now
            if now-self.last_progress > 5.0:
                return self.fail('no_insertion_progress')
            return min(self.c.max_speed,max(0.004,0.7*remaining)),max(-0.04,min(0.04,1.5*yaw_error))
        if vision_age > self.c.input_timeout:
            return self.fail('stale_or_lost_marker')
        if not visible or observation is None:
            self.stable = 0
            return 0.0,0.0
        ex,ey,yaw,frame_stamp = observation
        if not all(math.isfinite(x) for x in observation):
            return self.fail('invalid_marker_pose')
        # Camera2 is 0.34 m forward of base, entry is 0.002 m behind marker.
        line_error = -math.sin(yaw)*ex+math.cos(yaw)*ey
        if ex-0.342 > self.c.start_distance or ex < 0.95 or abs(line_error) > 0.15 or abs(yaw) > 0.35:
            return self.fail('outside_docking_capture_limits')
        if math.hypot(odom[0]-self.start_odom[0],odom[1]-self.start_odom[1]) > self.c.max_alignment_travel:
            return self.fail('alignment_travel_limit')
        if abs(wrap(odom[2]-self.start_odom[2])) > self.c.max_alignment_turn:
            return self.fail('alignment_turn_limit')
        gap = ex*math.cos(yaw)+ey*math.sin(yaw)-self.c.tip_offset
        # A differential-drive vehicle needs longitudinal room to correct a
        # lateral error. Back away before approaching the staging pose again.
        if not self.backoff and abs(line_error) > self.c.lateral_tolerance and gap < 0.25:
            self.backoff_count += 1
            if self.backoff_count > 2:return self.fail('alignment_not_converged')
            self.backoff = True
        if self.backoff:
            if gap < 0.45:
                return -0.02,max(-self.c.max_yaw_rate,min(self.c.max_yaw_rate,1.2*yaw))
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
            return 0.0,0.0
        self.stable,self.last_frame = 0,frame_stamp
        # Track the pallet's approach line. Position-point chasing at a tiny
        # stand-off can turn a differential-drive vehicle away from the marker.
        heading = yaw+max(-0.20,min(0.20,math.atan2(2.0*line_error,0.25)))
        angular = max(-self.c.max_yaw_rate,min(self.c.max_yaw_rate,1.5*heading))
        remaining = gap-self.c.handover_gap
        if abs(remaining) <= 0.015:
            return 0.0,max(-self.c.max_yaw_rate,min(self.c.max_yaw_rate,1.5*yaw))
        linear = math.copysign(min(self.c.max_speed,max(0.004,0.6*abs(remaining))),remaining)
        if abs(heading)>0.15:linear*=0.5
        return linear,angular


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
