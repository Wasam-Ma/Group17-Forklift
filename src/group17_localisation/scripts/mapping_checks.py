"""Map delivery checks, with no ROS imports and no motion or goal publication.

Coverage is a necessary condition only. It is deliberately not a path planner,
SLAM accuracy measurement, low-obstacle detector or navigation approval.
"""
from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path


def finite(values, size=None):
    if size is not None and len(values) != size:
        raise ValueError(f'Expected {size} values')
    if not all(isinstance(v, (int, float)) and not isinstance(v, bool)
               and math.isfinite(v) for v in values):
        raise ValueError('Expected finite numeric values')
    return [float(v) for v in values]


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def planar_quaternion(values):
    x, y, z, w = finite(values, 4)
    norm = math.sqrt(x*x+y*y+z*z+w*w)
    if abs(norm-1.0) > 0.001:
        raise ValueError('Quaternion must have unit norm')
    x, y, z, w = [v/norm for v in (x, y, z, w)]
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    pitch = math.asin(max(-1.0, min(1.0, 2*(w*y-z*x))))
    if max(abs(roll), abs(pitch)) > 0.03:
        raise ValueError('Nonplanar pose cannot be used for this 2D audit')
    return math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def compose(a, b):
    ax, ay, at = finite(a, 3)
    bx, by, bt = finite(b, 3)
    c, s = math.cos(at), math.sin(at)
    return [ax+c*bx-s*by, ay+s*bx+c*by, wrap(at+bt)]


def inverse(pose):
    x, y, theta = finite(pose, 3)
    c, s = math.cos(theta), math.sin(theta)
    return [-c*x-s*y, s*x-c*y, -theta]


def frame_from_base_pair(map_base, world_base):
    """T_map_world = T_map_base * inverse(T_world_base), one snapshot only."""
    return compose(map_base, inverse(world_base))


@dataclass
class Grid:
    width: int
    height: int
    resolution: float
    origin: list
    data: list
    frame_id: str = 'map'

    def __post_init__(self):
        if any(type(v) is not int or v <= 0 for v in (self.width, self.height)):
            raise ValueError('Map dimensions must be positive integers')
        if self.width*self.height > 4_000_000:
            raise ValueError('Map is too large for this diagnostic tool')
        self.resolution = finite([self.resolution])[0]
        if not 0.001 <= self.resolution <= 2.0:
            raise ValueError('Invalid map resolution')
        self.origin = finite(self.origin, 3)
        if self.frame_id != 'map':
            raise ValueError('Expected map frame; do not relabel odom/world as map')
        if len(self.data) != self.width*self.height:
            raise ValueError('Map data length does not match dimensions')
        if any(type(v) is not int or not -1 <= v <= 100 for v in self.data):
            raise ValueError('Occupancy values must be integers in -1..100')

    def local(self, xy):
        return compose(inverse(self.origin), [*finite(xy, 2), 0.0])[:2]

    def map_xy(self, x, y):
        return compose(self.origin, [x, y, 0.0])[:2]

    def to_dict(self):
        return dict(width=self.width, height=self.height, resolution=self.resolution,
                    origin=self.origin, data=self.data, frame_id=self.frame_id)

    def digest(self):
        return hashlib.sha256(json.dumps(self.to_dict(), sort_keys=True,
                                        separators=(',', ':')).encode()).hexdigest()


def cell_class(value):
    # Uncertain probabilities stay uncertain instead of becoming free space.
    return ('unknown' if value < 0 else 'free' if value <= 19 else
            'occupied' if value >= 65 else 'uncertain')


def summary(grid):
    counts = dict.fromkeys(('free', 'occupied', 'unknown', 'uncertain'), 0)
    for value in grid.data:
        counts[cell_class(value)] += 1
    return dict(width=grid.width, height=grid.height, resolution_m=grid.resolution,
                origin_xy_yaw=grid.origin, cells=len(grid.data), counts=counts,
                unknown_fraction=counts['unknown']/len(grid.data),
                source_grid_sha256=grid.digest(), original_resolution_preserved=True)


def coverage(grid, pose, radius):
    """Intersect a disk with closed cell squares, including map boundaries.

    The disk is the supplied conservative footprint radius plus review margin.
    An occupied/uncertain/unknown/out-of-map intersection fails coverage.
    This neither checks routes between disks nor invisible low obstacles.
    """
    pose = finite(pose, 3)
    radius = finite([radius])[0]
    if not 0.0 < radius <= 3.0:
        raise ValueError('Review radius must be in (0, 3] metres')
    x, y = grid.local(pose[:2])
    r = grid.resolution
    # Include the cell on either side of a touching grid boundary.
    lo_x, hi_x = math.floor((x-radius)/r)-1, math.floor((x+radius)/r)+1
    lo_y, hi_y = math.floor((y-radius)/r)-1, math.floor((y+radius)/r)+1
    if (hi_x-lo_x+1)*(hi_y-lo_y+1) > 1_000_000:
        raise ValueError('Review disk is too large for this diagnostic resolution')
    counts = dict.fromkeys(('free', 'occupied', 'unknown', 'uncertain', 'outside'), 0)
    bounds = None
    for j in range(lo_y, hi_y+1):
        for i in range(lo_x, hi_x+1):
            dx = max(i*r-x, 0.0, x-(i+1)*r)
            dy = max(j*r-y, 0.0, y-(j+1)*r)
            if math.hypot(dx, dy) > radius+1e-12:
                continue
            kind = ('outside' if not (0 <= i < grid.width and 0 <= j < grid.height)
                    else cell_class(grid.data[j*grid.width+i]))
            counts[kind] += 1
            if kind != 'free':
                if bounds is None:
                    bounds = [i, j, i, j]
                else:
                    bounds = [min(bounds[0], i), min(bounds[1], j),
                              max(bounds[2], i), max(bounds[3], j)]
    corners = None
    if bounds:
        i, j, k, l = bounds
        corners = [grid.map_xy(a*r, b*r) for a, b in
                   ((i, j), (k+1, j), (k+1, l+1), (i, l+1))]
    return dict(pose_map_xy_yaw=pose, review_radius_m=radius, cell_counts=counts,
                coverage_only_pass=not any(v for k, v in counts.items() if k != 'free'),
                blocked_patch_corners_map_xy=corners)


def pgm_bytes(grid):
    """Conservative trinary export, top row first as required by map_server."""
    classes = {'free': 254, 'occupied': 0, 'unknown': 205, 'uncertain': 205}
    pixels = bytes(classes[cell_class(grid.data[y*grid.width+x])]
                   for y in range(grid.height-1, -1, -1) for x in range(grid.width))
    return f'P5\n{grid.width} {grid.height}\n255\n'.encode()+pixels


def read_pgm(raw):
    """Read 8-bit P5/P2 without skipping binary pixels that equal whitespace."""
    index = 0

    def token():
        nonlocal index
        while index < len(raw):
            if raw[index] == 35:
                end = raw.find(b'\n', index)
                index = len(raw) if end < 0 else end+1
            elif raw[index] in b' \t\r\n':
                index += 1
            else:
                break
        start = index
        while index < len(raw) and raw[index] not in b' \t\r\n#':
            index += 1
        if start == index:
            raise ValueError('Truncated PGM header/data')
        return raw[start:index]

    magic = token()
    width, height, maximum = int(token()), int(token()), int(token())
    if width <= 0 or height <= 0 or width*height > 4_000_000 or maximum != 255:
        raise ValueError('Expected bounded 8-bit PGM')
    if magic == b'P5':
        if index >= len(raw) or raw[index] not in b' \t\r\n':
            raise ValueError('Missing PGM binary separator')
        index += 2 if raw[index:index+2] == b'\r\n' else 1
        pixels = list(raw[index:])
    elif magic == b'P2':
        pixels = [int(token()) for _ in range(width*height)]
    else:
        raise ValueError('Only P5/P2 PGM is supported')
    if len(pixels) != width*height or any(not 0 <= v <= 255 for v in pixels):
        raise ValueError('Invalid PGM raster length/value')
    return width, height, pixels


def load_map_yaml(path):
    import yaml  # declared runtime dependency; ROS-independent audit otherwise
    path = Path(path)
    meta = yaml.safe_load(path.read_text())
    if meta.get('mode', 'trinary') != 'trinary' or meta.get('negate', 0) not in (0, 1):
        raise ValueError('Expected a trinary map with negate=0 or 1')
    free, occupied = finite([meta['free_thresh'], meta['occupied_thresh']], 2)
    if not 0.0 < free < occupied < 1.0:
        raise ValueError('Invalid occupancy thresholds')
    w, h, pixels = read_pgm((path.parent/meta['image']).read_bytes())
    data = []
    for y in range(h-1, -1, -1):
        for x in range(w):
            p = pixels[y*w+x]/255
            p = p if meta.get('negate', 0) else 1-p
            data.append(100 if p >= occupied else 0 if p <= free else -1)
    return Grid(w, h, meta['resolution'], meta['origin'], data)


def save_map(grid, directory):
    directory = Path(directory)
    pgm = pgm_bytes(grid)
    (directory/'map.pgm').write_bytes(pgm)
    # JSON list/scalars are also valid YAML; quote the fixed basename explicitly.
    metadata = (f'image: map.pgm\nmode: trinary\nresolution: {grid.resolution!r}\n'
                f'origin: {json.dumps(grid.origin)}\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    (directory/'map.yaml').write_text(metadata)
    return {'map.pgm': hashlib.sha256(pgm).hexdigest(),
            'map.yaml': hashlib.sha256(metadata.encode()).hexdigest()}


def build_review(grid, profile, map_base=None, map_world=None):
    if profile['schema_version'] != 1 or profile['reference_frame'] != 'world':
        raise ValueError('Expected version 1 world-fixture profile')
    if map_base is not None:
        map_base = finite(map_base, 3)
    if map_world is not None:
        map_world = finite(map_world, 3)
    unloaded, model_radius, margin = finite([
        profile['unloaded_review_radius_m'], profile['loaded_model_radius_m'],
        profile['loaded_review_margin_m']], 3)
    loaded = model_radius+margin
    if margin < 0.0 or model_radius < 1.05285636796716 or unloaded < 0.975:
        raise ValueError('Review envelope cannot undercut supplied model bounds')
    poses = []
    if map_base is not None:
        poses.append(dict(name='current_base', source='live_TF',
                          coverage=coverage(grid, map_base, unloaded)))
    if map_world is not None:
        names = set()
        for goal in profile['review_poses']:
            if (goal['load'] not in ('loaded', 'unloaded') or not isinstance(goal['name'], str)
                    or not goal['name'] or goal['name'] in names):
                raise ValueError('Review poses require unique names and explicit load state')
            names.add(goal['name'])
            radius = loaded if goal['load'] == 'loaded' else unloaded
            pose = compose(map_world, goal['world_xy_yaw'])
            poses.append(dict(name=goal['name'], source='fixture_world_to_map_snapshot',
                              load=goal['load'], coverage=coverage(grid, pose, radius)))
    return dict(schema_version=1, scope='coverage_review_only_not_navigation_approval',
                map=summary(grid), map_from_world_snapshot_xy_yaw=map_world,
                world_map_alignment_verified=False, selected_navigation_goal=None,
                route_executed=False, low_obstacles_verified=False,
                review_poses=poses,
                next_checks=['Expand known-free coverage around failed review disks; '
                             'do not edit unknown cells into free space.',
                             'Keran must validate a continuous route, final heading and '
                             'current planner inflation on this exact map revision.',
                             'Confirm low obstacles and pallet geometry independently of '
                             'the high-mounted 2D LiDAR scan.',
                             'Imi must validate actual marker view and docking capture.',
                             'Refresh world/map correspondence after SLAM corrections.'])


def svg_review(grid, report):
    """Simple offline review image in map-local metres; contains no path claim."""
    import html
    colors = dict(free='#ffffff', occupied='#20252a', unknown='#9ca3af', uncertain='#dfbb64')
    r = grid.resolution
    width, height = grid.width*r, grid.height*r
    elements = []
    for j in range(grid.height):
        i = 0
        while i < grid.width:
            kind = cell_class(grid.data[j*grid.width+i])
            end = i+1
            while end < grid.width and cell_class(grid.data[j*grid.width+end]) == kind:
                end += 1
            elements.append(f'<rect x="{i*r:.5f}" y="{height-(j+1)*r:.5f}" '
                            f'width="{(end-i)*r:.5f}" height="{r:.5f}" fill="{colors[kind]}"/>')
            i = end
    for row in report['review_poses']:
        check = row['coverage']
        x, y = grid.local(check['pose_map_xy_yaw'][:2])
        color = '#138e52' if check['coverage_only_pass'] else '#b91c1c'
        elements += [f'<circle cx="{x}" cy="{height-y}" r="{check["review_radius_m"]}" '
                     f'fill="none" stroke="{color}" stroke-width="0.025"/>',
                     f'<text x="{x}" y="{height-y}" font-size="0.12" '
                     f'fill="{color}">{html.escape(row["name"])}</text>']
    return (f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="-2 -2 {width+4} {height+4}">'
            '<rect x="-2" y="-2" width="100%" height="100%" fill="#e5e7eb"/>'
            '<text x="0" y="-0.6" font-size="0.18">COVERAGE ONLY — no approved route</text>'
            + ''.join(elements)+'</svg>\n')


def motion_summary(samples):
    if not samples:
        return dict(samples=0, motion_observed=False, max_translation_m=0.0, max_yaw_rad=0.0)
    x, y, yaw = samples[0]['pose']
    distance = max(math.hypot(s['pose'][0]-x, s['pose'][1]-y) for s in samples)
    angle = max(abs(wrap(s['pose'][2]-yaw)) for s in samples)
    return dict(samples=len(samples), motion_observed=distance >= 0.10 or angle >= 0.15,
                max_translation_m=distance, max_yaw_rad=angle,
                scope='pose_change_only_not_accuracy_or_ground_truth')
