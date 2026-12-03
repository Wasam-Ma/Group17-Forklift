"""Conservative differential-drive rotate-and-track waypoint controller."""
import math


class ArrivalGate:
    """Require distinct post-stop odometry samples spanning a quiet interval."""
    def __init__(self, hold_seconds=.5, linear_tolerance=.02, angular_tolerance=.03):
        values = (hold_seconds, linear_tolerance, angular_tolerance)
        if any(not math.isfinite(v) or v <= 0 for v in values):
            raise ValueError('Arrival hold and speed tolerances must be positive and finite')
        self.hold_seconds, self.linear_tolerance, self.angular_tolerance = values
        self.reset()

    def reset(self):
        self.start_sequence = self.last_sequence = None
        self.quiet_since = None

    def begin(self, sequence):
        if self.start_sequence is None:
            self.start_sequence = self.last_sequence = sequence

    def observe(self, sequence, received_time, linear_speed, angular_speed):
        if self.start_sequence is None or sequence <= self.last_sequence:
            return False
        self.last_sequence = sequence
        if (not all(math.isfinite(v) for v in (received_time, linear_speed, angular_speed))
                or abs(linear_speed) > self.linear_tolerance or abs(angular_speed) > self.angular_tolerance):
            self.quiet_since = None
            return False
        if self.quiet_since is None:
            self.quiet_since = received_time
        return received_time-self.quiet_since >= self.hold_seconds


PLACEMENT_LATERAL_LIMIT = .10
B_APPROACH_TOPIC = '/mapping/delivery_approach_path'


def straight_run_waypoints(start, waypoints):
    """Keep turns and the final pose while dropping intermediate straight-line points."""
    if not waypoints:
        return []
    kept = [start]
    for current, following in zip(waypoints, waypoints[1:]):
        previous = kept[-1]
        ax, ay = current[0]-previous[0], current[1]-previous[1]
        bx, by = following[0]-current[0], following[1]-current[1]
        if abs(ax*by-ay*bx) > 1e-9 or ax*bx+ay*by < 0:
            kept.append(current)
    return kept[1:] + [waypoints[-1]]


def command(x, y, heading, target, speed, angular_limit, tolerance, turn_threshold, *, braking_acceleration=None):
    dx, dy = target[0]-x, target[1]-y
    distance = math.hypot(dx,dy)
    if distance <= tolerance:
        return 0.0,0.0,True
    error = math.atan2(math.sin(math.atan2(dy,dx)-heading),math.cos(math.atan2(dy,dx)-heading))
    angular = max(-angular_limit,min(angular_limit,1.8*error))
    distance_limit = 0.8 * distance
    if braking_acceleration is not None:
        distance_limit = min(4.0 * distance,
                             math.sqrt(2 * braking_acceleration * max(0., distance - tolerance)))
    linear = 0.0 if abs(error)>turn_threshold else min(speed,distance_limit)*max(0.0,math.cos(error))
    return linear,angular,False
