"""Canonical scene points and independently checked same-session SE(2) pairs."""
import math
from .geometry import compose, inverse, pose3


def scene_point(registry, identifier):
    if registry.get('canonical_frame') != 'world':
        raise ValueError('Scene definitions must use Gazebo world')
    try:
        point = registry['points'][identifier]
    except KeyError as error:
        raise ValueError('Unknown scene point: '+identifier) from error
    return dict(point, pose_world_xy_yaw=pose3(point['pose_world_xy_yaw']))


def validate_frame_pairs(pairs, minimum_baseline=.20, xy_tolerance=.05,
                         yaw_tolerance=.05, maximum_stamp_gap=.10):
    """Verify a local transform from distinct, synchronized physical positions.

    This validates only these samples in this map session. It never certifies
    global localization accuracy or authorizes an endpoint/control action.
    """
    for value in (minimum_baseline, xy_tolerance, yaw_tolerance, maximum_stamp_gap):
        if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
            raise ValueError('Calibration limits must be positive and finite')
    if len(pairs) < 2:
        raise ValueError('At least two independent world/map samples are required')
    if any(not isinstance(p.get('session_id'),str) or not p['session_id'].strip() for p in pairs):
        raise ValueError('A nonempty string map-session identifier is required')
    sessions = {p.get('session_id') for p in pairs}
    if len(sessions) != 1 or None in sessions or '' in sessions:
        raise ValueError('All pairs must belong to one identified map session')
    prepared = []
    previous_stamps = (0, 0)
    for pair in pairs:
        world, mapped = pose3(pair['world']), pose3(pair['map'])
        stamps = (pair['world_stamp_ns'], pair['map_stamp_ns'])
        if any(isinstance(v, bool) or not isinstance(v, int) or v <= 0 for v in stamps):
            raise ValueError('Positive simulation timestamps are required')
        if abs(stamps[0]-stamps[1])/1e9 > maximum_stamp_gap:
            raise ValueError('World/map observation timestamps are not synchronized')
        if any(current <= previous for current,previous in zip(stamps,previous_stamps)):
            raise ValueError('Replayed or out-of-order frame observations')
        previous_stamps = stamps
        prepared.append((world, mapped, compose(mapped, inverse(world))))
    baseline = max(math.dist(a[0][:2], b[0][:2]) for a in prepared for b in prepared)
    if baseline < minimum_baseline:
        raise ValueError('Samples do not span the required position baseline')
    transforms = [row[2] for row in prepared]
    heading = math.atan2(sum(math.sin(t[2]) for t in transforms), sum(math.cos(t[2]) for t in transforms))
    transform = (sum(t[0] for t in transforms)/len(transforms), sum(t[1] for t in transforms)/len(transforms), heading)
    errors = []
    for world, mapped, _ in prepared:
        predicted = compose(transform, world)
        errors.append(dict(xy_m=math.dist(predicted[:2], mapped[:2]),
                           yaw_rad=abs(math.atan2(math.sin(predicted[2]-mapped[2]), math.cos(predicted[2]-mapped[2])))))
    if any(e['xy_m'] > xy_tolerance or e['yaw_rad'] > yaw_tolerance for e in errors):
        raise ValueError('World/map samples disagree beyond local registration limits')
    return dict(status='verified_local_two_position_samples', session_id=next(iter(sessions)),
                map_from_world=transform, samples=len(pairs), baseline_m=baseline, errors=errors,
                global_localization_accuracy_verified=False, authorizes_motion=False)


def point_in_current_map(registry, identifier, calibration, session_id):
    if (calibration.get('status') != 'verified_local_two_position_samples' or
            calibration.get('session_id') != session_id):
        raise ValueError('A checked transform from the current map session is required')
    point = scene_point(registry, identifier)
    if point['role'] == 'pallet_destination':
        raise ValueError('Convert the carried-pallet offset to a vehicle goal first')
    return compose(pose3(calibration['map_from_world']), point['pose_world_xy_yaw'])
