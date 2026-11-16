"""Offline footprint bounds and planar vehicle/pallet pose composition."""
import math


def pose3(value):
    if len(value) != 3 or any(isinstance(v, bool) or not isinstance(v, (int, float))
                              or not math.isfinite(v) for v in value):
        raise ValueError('Pose must contain finite numeric x, y, yaw')
    # TF adapters can return NumPy float64 values. Normalize at the geometry
    # boundary so clearance predicates and JSON reports use built-in scalars.
    return tuple(float(v) for v in value)


def compose(a, b):
    """Compose T_parent_mid and T_mid_child into T_parent_child."""
    x, y, angle = pose3(a)
    bx, by, ba = pose3(b)
    c, s = math.cos(angle), math.sin(angle)
    return (x+c*bx-s*by, y+s*bx+c*by,
            math.atan2(math.sin(angle+ba), math.cos(angle+ba)))


def inverse(pose):
    x, y, angle = pose3(pose)
    c, s = math.cos(angle), math.sin(angle)
    return (-c*x-s*y, s*x-c*y, -angle)


def transport_targets(pallet_world, carried_in_base, world_to_map=None,
                      approach_distance=0.30, withdrawal_distance=0.70):
    """Return candidates only; a current transform and route approval are external."""
    for distance in (approach_distance, withdrawal_distance):
        if not math.isfinite(distance) or distance < 0:
            raise ValueError('Approach and withdrawal distances must be nonnegative')
    placement = compose(pallet_world, inverse(carried_in_base))
    world = dict(placement_base=placement,
                 preplacement_base=compose(placement, (-approach_distance, 0, 0)),
                 after_reverse_withdrawal_base=compose(placement, (-withdrawal_distance, 0, 0)))
    return dict(approved=False, selected_goal=None, world=world,
                map_candidates=None if world_to_map is None else
                {key: compose(world_to_map, value) for key, value in world.items()})


def footprint_radius(profile):
    """Enclose every supplied hull vertex for arbitrary in-place vehicle yaw."""
    points = profile['hull_xy_m']
    if len(points) < 3:
        raise ValueError('A footprint requires at least three vertices')
    distances = []
    for point in points:
        if len(point) != 2:
            raise ValueError('Footprint vertices must contain x and y')
        x, y, _ = pose3((*point, 0))
        distances.append(math.hypot(x, y))
    margin = profile['engineering_allowance_m']
    radius = profile['navigation_radius_m']
    if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
           or v < 0 for v in (margin, radius)):
        raise ValueError('Footprint margin and radius must be finite and nonnegative')
    physical = max(distances)
    if radius + 1e-12 < physical + margin:
        raise ValueError('Navigation radius does not enclose geometry plus allowance')
    return dict(physical_radius_m=physical, engineering_allowance_m=margin,
                navigation_radius_m=radius, rounding_extra_m=radius-physical-margin)


def select_radius(profiles, name, override=None):
    """Production launch overrides can enlarge, but never shrink, the profile."""
    if name not in profiles['profiles']:
        raise ValueError('Unknown footprint profile: '+name)
    minimum = footprint_radius(profiles['profiles'][name])['navigation_radius_m']
    radius = minimum if override in (None, '') else float(override)
    if not math.isfinite(radius) or radius < minimum:
        raise ValueError(f'{name} requires robot_radius >= {minimum:.2f} m')
    return radius
