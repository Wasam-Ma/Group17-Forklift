"""Offline evidence and continuous planar clearance checks; no ROS or motion.

Polygon sweeps are diagnostics for a specified rigid motion. They do not replace
the production circle planner, establish a world/map calibration, or certify
three-dimensional fork insertion and withdrawal.
"""
import hashlib
import json
import math
from .core import GridMap
from .geometry import compose, inverse, pose3

EPS = 1e-10


def angle_error(a, b):
    return abs(math.atan2(math.sin(a-b), math.cos(a-b)))


def snapshot_evidence(snapshot, session):
    """Recompute the grid digest and both pose compositions independently."""
    raw = snapshot['grid']
    if raw.get('frame_id') != 'map':
        raise ValueError('Paired grid must remain in map; do not relabel frames')
    grid = GridMap.from_flat(raw['data'], raw['width'], raw['height'],
                            resolution=raw['resolution'], origin=raw['origin'][:2],
                            origin_yaw=raw['origin'][2])
    digest = hashlib.sha256(json.dumps(raw, sort_keys=True,
                                      separators=(',', ':')).encode()).hexdigest()
    if digest != snapshot['source_grid_sha256'] or digest != session['map']['source_grid_sha256']:
        raise ValueError('Snapshot/session grid digest mismatch')
    world_base = pose3(snapshot['operator_world_base_xy_yaw'])
    map_base = pose3(snapshot['map_base_xy_yaw'])
    transform = compose(map_base, inverse(world_base))
    stored = pose3(snapshot['map_from_world_snapshot_xy_yaw'])
    chain = compose(snapshot['map_odom_xy_yaw'], snapshot['odom_base_xy_yaw'])
    errors = dict(transform_xy_m=math.dist(transform[:2], stored[:2]),
                  transform_yaw_rad=angle_error(transform[2], stored[2]),
                  tf_chain_xy_m=math.dist(chain[:2], map_base[:2]),
                  tf_chain_yaw_rad=angle_error(chain[2], map_base[2]))
    if max(errors.values()) > 1e-8:
        raise ValueError('Inconsistent paired pose composition')
    return grid, dict(source_grid_sha256=digest, map_from_world_snapshot=transform,
                      composition_errors=errors, paired_observations=1,
                      independently_verified_alignment=False,
                      input_observation_pass=session['input_observation_pass'],
                      failed_capture_checks=[k for k, v in session['checks'].items() if not v],
                      map_stamp_ns=snapshot['map_stamp_ns'], pose_stamp_ns=snapshot['pose_stamp_ns'],
                      scope='single sequential stationary pair; conditional geometry only')


def cross(a, b, c):
    return (b[0]-a[0])*(c[1]-a[1])-(b[1]-a[1])*(c[0]-a[0])


def convex_hull(points):
    points = sorted(set(tuple(p) for p in points))
    if not points or any(len(p) != 2 or not all(math.isfinite(v) for v in p) for p in points):
        raise ValueError('Finite planar polygon points are required')
    if len(points) < 3:
        return points
    lower, upper = [], []
    for target, seq in ((lower, points), (upper, reversed(points))):
        for p in seq:
            while len(target) >= 2 and cross(target[-2], target[-1], p) <= 0:
                target.pop()
            target.append(p)
    return lower[:-1]+upper[:-1]


def polygon_at(hull, pose):
    return [compose(pose, (*point, 0))[:2] for point in hull]


def edges(poly):
    return list(zip(poly, poly[1:]+poly[:1]))


def point_segment_distance(point, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length = dx*dx+dy*dy
    t = 0 if length == 0 else max(0, min(1, ((point[0]-a[0])*dx+(point[1]-a[1])*dy)/length))
    return math.hypot(point[0]-a[0]-t*dx, point[1]-a[1]-t*dy)


def segments_intersect(a, b, c, d):
    if (max(a[0], b[0])+EPS < min(c[0], d[0]) or
            max(c[0], d[0])+EPS < min(a[0], b[0]) or
            max(a[1], b[1])+EPS < min(c[1], d[1]) or
            max(c[1], d[1])+EPS < min(a[1], b[1])):
        return False
    return cross(a, b, c)*cross(a, b, d) <= EPS and cross(c, d, a)*cross(c, d, b) <= EPS


def contains(poly, p):
    if len(poly) < 3:
        return False
    signs = [cross(a, b, p) for a, b in edges(poly)]
    return min(signs) >= -EPS or max(signs) <= EPS


def polygon_distance(a, b):
    """Distance between closed convex sets, including points and segments."""
    if contains(a, b[0]) or contains(b, a[0]):
        return 0.0
    ae, be = edges(a), edges(b)
    if any(segments_intersect(p, q, r, s) for p, q in ae for r, s in be):
        return 0.0
    return min(min(point_segment_distance(p, r, s) for p in a for r, s in be),
               min(point_segment_distance(p, r, s) for p in b for r, s in ae))


def bounds(poly):
    return min(p[0] for p in poly), min(p[1] for p in poly), max(p[0] for p in poly), max(p[1] for p in poly)


def bounds_distance(a, b):
    return math.hypot(max(a[0]-b[2], b[0]-a[2], 0), max(a[1]-b[3], b[1]-a[3], 0))


def rectangle(x, y, width, height):
    return [(x, y), (x+width, y), (x+width, y+height), (x, y+height)]


def disk_contacts(grid, pose, radius):
    """Exact closed disk/cell-square intersections, including map boundary."""
    if not math.isfinite(radius) or radius < 0:
        raise ValueError('Disk radius must be finite and nonnegative')
    x, y, _ = compose(inverse((*grid.origin, grid.origin_yaw)), pose3(pose))
    cells = []
    resolution = grid.resolution
    for j, row in enumerate(grid.rows):
        for i, value in enumerate(row):
            if value == 0:
                continue
            distance = math.hypot(max(i*resolution-x, 0, x-(i+1)*resolution),
                                  max(j*resolution-y, 0, y-(j+1)*resolution))
            if distance <= radius+EPS:
                category = 'unknown' if value == -1 else 'occupied' if value >= 65 else 'uncertain'
                corners = rectangle(i*resolution, j*resolution, resolution, resolution)
                cells.append(dict(cell=[i, j], category=category, distance_m=distance,
                                  corners_map=polygon_at(corners, (*grid.origin, grid.origin_yaw))))
    outside = min(x, y, grid.width*resolution-x, grid.height*resolution-y) <= radius+EPS
    return dict(radius_m=radius, clear=not cells and not outside, outside_map=outside,
                blocked_cells=cells)


def planning_contacts(source, planning, factor, pose, radius, threshold=65):
    """Trace a blocked planning center back to the original measured cells.

    Query the snapped center used by the planner, not the exact requested pose.
    Keep unknown source values intact even though pooling represents them as 100.
    """
    if not isinstance(factor, int) or factor < 1:
        raise ValueError('Pooling factor must be a positive integer')
    cell = planning.world_to_cell(*pose[:2])
    center = planning.cell_to_world(cell)
    contacts = disk_contacts(planning, (*center, 0), radius)
    blocks, sources = [], {}
    for contact in contacts['blocked_cells']:
        x, y = contact['cell']
        if planning.rows[y][x] < threshold:
            continue
        raw = []
        for j in range(y*factor, min((y+1)*factor, source.height)):
            for i in range(x*factor, min((x+1)*factor, source.width)):
                value = source.rows[j][i]
                if value == -1 or value >= threshold:
                    entry = dict(cell=[i, j], value=value,
                                 category='unknown' if value == -1 else 'occupied')
                    raw.append(entry)
                    sources[i, j] = entry
        blocks.append(dict(planning_cell=[x, y], distance_m=contact['distance_m'],
                           source_cells=raw, partial_edge=(x+1)*factor > source.width or
                           (y+1)*factor > source.height))
    return dict(blocked=bool(blocks) or contacts['outside_map'],
                requested_pose=list(pose), planning_cell=list(cell), center_map=list(center),
                effective_radius_m=radius, outside_map=contacts['outside_map'],
                blocked_pool_cells=blocks,
                source_blockers=[sources[k] for k in sorted(sources)])


def differential_drive_compatible(poses, tolerance=1e-8):
    """Check a rotate/straight sequence; no speed or tracking claim is made.

    A straight segment may drive forward or backward, but may not translate
    sideways. Simultaneous translation/rotation needs an explicit curved model.
    """
    if not math.isfinite(tolerance) or tolerance <= 0:
        raise ValueError('Kinematic tolerance must be finite and positive')
    poses = [pose3(p) for p in poses]
    if not poses:
        raise ValueError('Motion sequence must not be empty')
    invalid = []
    for i, (a, b) in enumerate(zip(poses, poses[1:])):
        dx, dy = b[0]-a[0], b[1]-a[1]
        lateral = -math.sin(a[2])*dx+math.cos(a[2])*dy
        translating = math.hypot(dx, dy) > tolerance
        if translating and (abs(lateral) > tolerance or angle_error(a[2], b[2]) > tolerance):
            invalid.append(i)
    return dict(compatible=not invalid, invalid_segments=invalid,
                scope='ideal rotate/straight or reverse geometry, not live controller validation')


def sweep_pieces(poses, hull, max_angle_step=0.05):
    """Conservative convex envelopes for linear translation/shortest yaw arcs.

    A rotating vertex deviates from its endpoint chord by at most r*theta^2/8
    (the interpolation error bound). Add this padding to each convex envelope.
    Thus the result covers the motion between samples, not just sampled poses.
    """
    poses = [pose3(p) for p in poses]
    if not poses:
        raise ValueError('Sweep requires at least one pose')
    if not math.isfinite(max_angle_step) or not 0 < max_angle_step <= math.pi:
        raise ValueError('Invalid angle subdivision')
    hull = convex_hull(hull)
    radius = max(math.hypot(*p) for p in hull)
    if len(poses) == 1:
        yield polygon_at(hull, poses[0]), 0.0
        return
    for a, b in zip(poses, poses[1:]):
        delta = math.atan2(math.sin(b[2]-a[2]), math.cos(b[2]-a[2]))
        steps = max(1, math.ceil(abs(delta)/max_angle_step))
        def at(t):
            return (a[0]+(b[0]-a[0])*t, a[1]+(b[1]-a[1])*t, a[2]+delta*t)
        for i in range(steps):
            polygon = convex_hull(polygon_at(hull, at(i/steps))+polygon_at(hull, at((i+1)/steps)))
            yield polygon, radius*(delta/steps)**2/8


def same_route_cells(previous, current, poses, radius, *, ignore_unknown=False):
    """Test whether a circular route's collision inputs changed on this map."""
    geometry = lambda g: (g.width, g.height, g.resolution, g.origin, g.origin_yaw)
    if geometry(previous) != geometry(current):
        return False
    transform = inverse((*current.origin, current.origin_yaw))
    points = [compose(transform, pose) for pose in poses]
    r = current.resolution
    for a, b in zip(points, points[1:]):
        x0 = max(0, math.ceil((min(a[0], b[0])-radius-EPS)/r)-1)
        x1 = min(current.width, math.floor((max(a[0], b[0])+radius+EPS)/r)+1)
        y0 = max(0, math.ceil((min(a[1], b[1])-radius-EPS)/r)-1)
        y1 = min(current.height, math.floor((max(a[1], b[1])+radius+EPS)/r)+1)
        for y in range(y0, y1):
            before, after = previous.rows[y][x0:x1], current.rows[y][x0:x1]
            if before != after and (not ignore_unknown or any(
                    a != b and (a > 0 or b > 0) for a, b in zip(before, after))):
                return False
    return True


def recheck_circular_route(grid, pose, route, radius, ignore_unknown, previous):
    if previous is not None:
        old_grid, old_start, old_check = previous
        if same_route_cells(old_grid, grid, (old_start, *route), radius, ignore_unknown=ignore_unknown):
            return old_start, old_check
    return pose, sweep_clearance(
        grid, [pose, *route], [(0., 0.)], radius,
        ignore_unknown=ignore_unknown, contacts_only=True)


def sweep_clearance(grid, poses, hull, margin, *, ignore_unknown=False, contacts_only=False):
    """Check an entire rigid sweep against every nonfree square and map edge."""
    if not math.isfinite(margin) or margin < 0:
        raise ValueError('Margin must be finite and nonnegative')
    local = [compose(inverse((*grid.origin, grid.origin_yaw)), p) for p in poses]
    r = grid.resolution
    pieces = list(sweep_pieces(local, hull))
    obstacles = []
    if not contacts_only:
        for j, row in enumerate(grid.rows):
            for i, value in enumerate(row):
                if value != 0 and (value != -1 or not ignore_unknown):
                    poly = rectangle(i*r, j*r, r, r)
                    obstacles.append((i, j, value, poly, bounds(poly)))
    contacts = set()
    nearest = dict(unknown=math.inf, occupied=math.inf, uncertain=math.inf, boundary=math.inf)
    max_padding, piece_count = 0.0, 0
    for poly, padding in pieces:
        piece_count += 1
        max_padding = max(max_padding, padding)
        b = bounds(poly)
        nearest['boundary'] = min(nearest['boundary'], b[0]-padding, b[1]-padding,
                                  grid.width*r-b[2]-padding, grid.height*r-b[3]-padding)
        if contacts_only:
            reach = margin + padding + EPS
            xmin = max(0, math.ceil((b[0]-reach)/r)-1)
            xmax = min(grid.width, math.floor((b[2]+reach)/r)+1)
            ymin = max(0, math.ceil((b[1]-reach)/r)-1)
            ymax = min(grid.height, math.floor((b[3]+reach)/r)+1)
            obstacles = []
            for j in range(ymin, ymax):
                for i in range(xmin, xmax):
                    value = grid.rows[j][i]
                    if value != 0 and (value != -1 or not ignore_unknown):
                        cell = rectangle(i*r, j*r, r, r)
                        obstacles.append((i, j, value, cell, bounds(cell)))
        for i, j, value, cell, cb in obstacles:
            category = 'unknown' if value == -1 else 'occupied' if value >= 65 else 'uncertain'
            if bounds_distance(b, cb)-padding > max(nearest[category], margin)+EPS:
                continue
            distance = polygon_distance(poly, cell)-padding
            nearest[category] = min(nearest[category], distance)
            if distance <= margin+EPS:
                contacts.add((i, j, category))
    return dict(clear=not contacts and nearest['boundary'] > margin+EPS,
                margin_m=margin, continuous_envelope_pieces=piece_count,
                maximum_interpolation_padding_m=max_padding,
                clearance_lower_bounds_m={k: None if math.isinf(v) else v for k, v in nearest.items()},
                blocked_cells=[dict(cell=[x, y], category=c) for x, y, c in sorted(contacts)],
                outside_map=nearest['boundary'] <= margin+EPS)


def scene_sweep(poses, hull, obstacles, margin):
    """Separate reference-scene check; never inserts obstacles into a SLAM map."""
    nearest = {name: math.inf for name in obstacles}
    for poly, padding in sweep_pieces(poses, hull):
        for name, obstacle in obstacles.items():
            nearest[name] = min(nearest[name], polygon_distance(poly, obstacle)-padding)
    return dict(clear=all(v > margin+EPS for v in nearest.values()), margin_m=margin,
                clearance_lower_bounds_m=nearest,
                blockers=[k for k, v in nearest.items() if v <= margin+EPS],
                scope='conditional reference fixture; not a measured live scene or 3D fork test')
