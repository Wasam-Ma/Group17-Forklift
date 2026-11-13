"""Conservative differential-drive rotate-and-track waypoint controller."""
import math


def command(x, y, heading, target, speed, angular_limit, tolerance, turn_threshold):
    dx, dy = target[0]-x, target[1]-y
    distance = math.hypot(dx,dy)
    if distance <= tolerance:
        return 0.0,0.0,True
    error = math.atan2(math.sin(math.atan2(dy,dx)-heading),math.cos(math.atan2(dy,dx)-heading))
    angular = max(-angular_limit,min(angular_limit,1.8*error))
    linear = 0.0 if abs(error)>turn_threshold else min(speed,0.8*distance)*max(0.0,math.cos(error))
    return linear,angular,False
