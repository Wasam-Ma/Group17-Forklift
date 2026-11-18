#!/usr/bin/env python3
"""Qualify SDF collision geometry using conservative all-heading disk routes.

These fully known geometry grids are offline oracles, never SLAM maps or motion
permits. The floor pallet is present before pickup, absent during transport and
present at B for the conditional post-withdrawal parking check.
"""
import heapq
import json
import math
import os
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
os.environ.setdefault('MPLCONFIGDIR', str(ROOT / 'runtime/matplotlib'))
import numpy as np

RES = .05
EXTENT = (-5.2, 5.2, -5.2, 5.2)
PREVIEW_RESERVE = .10


def compose(a, b):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c*b[0] - s*b[1], a[1] + s*b[0] + c*b[1], a[2] + b[2])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c*a[0] - s*a[1], s*a[0] - c*a[1], -a[2])


def point_rect(p, r):
    return math.hypot(max(r[0]-p[0], 0., p[0]-r[2]), max(r[1]-p[1], 0., p[1]-r[3]))


def point_segment(p, a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    length2 = dx*dx + dy*dy
    t = max(0., min(1., ((p[0]-a[0])*dx+(p[1]-a[1])*dy)/length2)) if length2 else 0.
    return math.hypot(p[0]-a[0]-t*dx, p[1]-a[1]-t*dy)


def segment_rect(a, b, r):
    lo, hi = 0., 1.
    for start, delta, lower, upper in [(a[0], b[0]-a[0], r[0], r[2]),
                                       (a[1], b[1]-a[1], r[1], r[3])]:
        if abs(delta) < 1e-12:
            if not lower <= start <= upper:
                lo, hi = 1., 0.
                break
        else:
            p, q = (lower-start)/delta, (upper-start)/delta
            lo, hi = max(lo, min(p, q)), min(hi, max(p, q))
    if lo <= hi:
        return 0.
    return min(point_rect(a, r), point_rect(b, r),
               *(point_segment(p, a, b) for p in [(r[0], r[1]), (r[0], r[3]),
                                                  (r[2], r[1]), (r[2], r[3])]))


def clear_segment(a, b, obstacles, radius):
    return all(segment_rect(a, b, r) > radius + 1e-9 for _, r in obstacles)


def parse_scene(path):
    """Read actual generated SDF colliders, rather than trusting drawing metadata."""
    world = ET.parse(path).getroot().find('world')
    rectangles = []
    pallet = world.find("model[@name='pallet']")
    assert pallet.findtext('static') == 'false', 'Pallet must remain dynamic'
    p = list(map(float, pallet.findtext('pose').split()))
    assert p[:2] == [-1.45, -3.], 'Pickup pose changed'
    assert len(pallet.findall('link/collision')) == 5, 'Pallet pocket geometry changed'
    assert not pallet.findall('.//joint'), 'No artificial payload attachment is permitted'
    heights = {}
    for item in world.findall('model'):
        name = item.get('name')
        if item.findtext('static') != 'true' or name == 'ground':
            continue
        pose = list(map(float, item.findtext('pose', '0 0 0 0 0 0').split()))
        assert abs(pose[5]) < 1e-9
        for link in item.findall('link'):
            lp = list(map(float, link.findtext('pose', '0 0 0 0 0 0').split()))
            for collision in link.findall('collision'):
                cp = list(map(float, collision.findtext('pose', '0 0 0 0 0 0').split()))
                sx, sy, sz = map(float, collision.findtext('geometry/box/size').split())
                assert abs(cp[5]) < 1e-9 and abs(lp[5]) < 1e-9
                x, y = pose[0]+lp[0]+cp[0], pose[1]+lp[1]+cp[1]
                rectangles.append((name, (x-sx/2, y-sy/2, x+sx/2, y+sy/2)))
                heights[name] = (pose[2]+lp[2]+cp[2]-sz/2, pose[2]+lp[2]+cp[2]+sz/2)
    return rectangles, heights


def pallet_rect(pose, name):
    assert abs(math.sin(pose[2])) < 1e-9
    return (name, (pose[0]-.3, pose[1]-.4, pose[0]+.3, pose[1]+.4))


def oracle_route(start, goal, obstacles, radius):
    xs = EXTENT[0] + RES*(np.arange(round((EXTENT[1]-EXTENT[0])/RES)) + .5)
    ys = EXTENT[2] + RES*(np.arange(round((EXTENT[3]-EXTENT[2])/RES)) + .5)
    xx, yy = np.meshgrid(xs, ys)
    blocked = np.zeros(xx.shape, dtype=bool)
    # Half-cell diagonal covers cell corners; it is not part of the physical body.
    cell_radius = radius + PREVIEW_RESERVE + RES / math.sqrt(2)
    for _, r in obstacles:
        dx = np.maximum(np.maximum(r[0]-xx, 0), xx-r[2])
        dy = np.maximum(np.maximum(r[1]-yy, 0), yy-r[3])
        blocked |= np.hypot(dx, dy) <= cell_radius
    def index(p):
        return (int(round((p[0]-EXTENT[0])/RES-.5)), int(round((p[1]-EXTENT[2])/RES-.5)))
    def coord(i):
        return (float(xs[i[0]]), float(ys[i[1]]))
    source, target = index(start), index(goal)
    for label, point, cell in [('start', start, source), ('goal', goal, target)]:
        if (not 0 <= cell[0] < len(xs) or not 0 <= cell[1] < len(ys)
                or blocked[cell[1], cell[0]] or not clear_segment(point, coord(cell), obstacles, radius+PREVIEW_RESERVE)):
            raise RuntimeError(f'{label} rejected with radius {radius}: {point}')
    queue, distance, previous = [(0., source)], {source: 0.}, {}
    directions = [(a,b) for a in (-1,0,1) for b in (-1,0,1) if a or b]
    while queue:
        _, current = heapq.heappop(queue)
        if current == target:
            break
        for dx, dy in directions:
            nxt = (current[0]+dx, current[1]+dy)
            if not 0 <= nxt[0] < len(xs) or not 0 <= nxt[1] < len(ys) or blocked[nxt[1],nxt[0]]:
                continue
            if dx and dy and (blocked[current[1],nxt[0]] or blocked[nxt[1],current[0]]):
                continue
            cost = distance[current] + math.hypot(dx,dy)*RES
            if cost + 1e-12 < distance.get(nxt, math.inf):
                distance[nxt], previous[nxt] = cost, current
                heuristic = math.hypot(nxt[0]-target[0],nxt[1]-target[1])*RES
                heapq.heappush(queue, (cost+heuristic, nxt))
    if source != target and target not in previous:
        raise RuntimeError('No conservative all-heading route')
    cells, cursor = [target], target
    while cursor != source:
        cursor = previous[cursor]
        cells.append(cursor)
    raw = [tuple(start[:2])] + [coord(c) for c in reversed(cells)] + [tuple(goal[:2])]
    path, i = [raw[0]], 0
    while i < len(raw)-1:
        j = len(raw)-1
        while j > i+1 and not clear_segment(raw[i],raw[j],obstacles,radius+PREVIEW_RESERVE):
            j -= 1
        if not clear_segment(raw[i],raw[j],obstacles,radius+PREVIEW_RESERVE):
            raise RuntimeError('Continuous swept-disk segment rejected')
        path.append(raw[j]); i = j
    margin, closest = min((segment_rect(a,b,r)-radius, name)
                          for a,b in zip(path,path[1:]) for name,r in obstacles)
    length = sum(math.dist(a,b) for a,b in zip(path,path[1:]))
    return {'status': 'geometry_pass', 'start_world': list(start), 'goal_world': list(goal),
            'planning_radius_m': radius, 'source_grid_resolution_m': RES,
            'additional_preview_reserve_m': PREVIEW_RESERVE,
            'grid_corner_allowance_m': RES/math.sqrt(2), 'path_xy_world': path,
            'length_m': length, 'minimum_clearance_beyond_planning_radius_m': margin,
            'closest_obstacle': closest, 'full_heading_disk_clear_along_entire_path': margin > 0,
            'final_heading_rad': goal[2], 'authorizes_motion': False}


def geometry_report(suite):
    profiles = json.loads((ROOT/'config/footprint_profiles.json').read_text())
    hull = profiles['profiles']['unloaded']['hull_xy_m']
    unloaded = max(math.hypot(x,y) for x,y in hull)
    offset = suite['historical_load_reference_base']
    pallet_corners = [compose(offset,(x,y,0.))[:2] for x in (-.3,.3) for y in (-.4,.4)]
    loaded = max(unloaded, *(math.hypot(x,y) for x,y in pallet_corners))
    required = math.ceil((loaded+.10)*100)/100
    assert required == suite['reference_loaded_planning_radius_m']
    assert unloaded+.10 <= suite['unloaded_planning_radius_m']
    return {'unloaded_hull_bounds_xy_m': [min(x for x,y in hull),min(y for x,y in hull),
                                         max(x for x,y in hull),max(y for x,y in hull)],
            'unloaded_max_rotation_radius_m': unloaded, 'reference_loaded_rotation_radius_m': loaded,
            'engineering_allowance_m': .10, 'required_loaded_radius_rounded_up_m': required,
            'physical_dimensions_not_shrunk': True,
            'reference_load_is_current_measurement': False}


def run():
    suite = json.loads((ROOT/'acceptance_suite.json').read_text())
    geometry = geometry_report(suite)
    offset = suite['historical_load_reference_base']
    loaded_start = compose(suite['pickup_pallet_world'], inverse(offset))
    loaded_goal = compose(suite['pallet_destination_world'], inverse(offset))
    withdrawn = (loaded_goal[0]-math.cos(loaded_goal[2]), loaded_goal[1]-math.sin(loaded_goal[2]), math.pi)
    reports = []
    for scene in suite['scenes']:
        obstacles, heights = parse_scene(ROOT/'worlds'/(scene['id']+'.sdf'))
        for item in scene['obstacles']:
            low, high = heights[item['id']]
            assert low < .975 < high, 'Route obstacles must intersect the existing LiDAR scan plane'
        floor_pallet = pallet_rect(suite['pickup_pallet_world'], 'pickup_floor_pallet')
        placed_pallet = pallet_rect(suite['pallet_destination_world'], 'placed_pallet_at_B')
        empty = oracle_route(suite['robot_start_world'], suite['predocking_candidate_world'],
                             obstacles+[floor_pallet], suite['unloaded_planning_radius_m'])
        loaded = oracle_route(loaded_start, loaded_goal, obstacles, suite['reference_loaded_planning_radius_m'])
        parking = oracle_route(withdrawn, suite['parking_reserve_world'], obstacles+[placed_pallet],
                               suite['unloaded_planning_radius_m'])
        # Withdrawal intersects pallet pockets by design. Only static obstacles can
        # be qualified here; true insertion/lowering/withdrawal needs a 3D test.
        withdrawal_static_clear = clear_segment(loaded_goal, withdrawn, obstacles,
                                                suite['unloaded_planning_radius_m'])
        assert withdrawal_static_clear
        record = {'scene': scene['id'], 'interior_obstacle_count': len(scene['obstacles']),
                  'empty_to_predocking': empty, 'reference_loaded_to_B': loaded,
                  'conditional_post_withdrawal_parking': parking,
                  'reference_reverse_withdrawal_static_obstacles_clear': withdrawal_static_clear,
                  'withdrawal_length_m': 1., 'withdrawal_3d_pocket_test_passed': False,
                  'docking_capture_verified': False, 'actual_loaded_transport_verified': False,
                  'obstacles': [{'id': name,'bounds_xy': rect} for name,rect in obstacles]}
        reports.append(record)
        print(scene['id'], 'PASS', 'loaded length', round(loaded['length_m'],3),
              'buffer beyond 1.23m',round(loaded['minimum_clearance_beyond_planning_radius_m'],3))
    assert reports[1]['reference_loaded_to_B']['length_m'] > reports[0]['reference_loaded_to_B']['length_m']+.1
    report = {'suite_id': suite['suite_id'], 'all_geometric_checks_passed': True,
              'scope': 'SDF-derived static geometry oracle; not navigation or mission acceptance',
              'body_geometry': geometry, 'scenes': reports, 'authorizes_motion': False}
    (ROOT/'validation/geometry_report.json').write_text(json.dumps(report,indent=2)+'\n')
    plot(suite, report)
    return report


def plot(suite, report):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle, Polygon
    colors = [('empty_to_predocking','#13854b','Empty / predocking'),
              ('reference_loaded_to_B','#1464c4','Loaded reference / B'),
              ('conditional_post_withdrawal_parking','#dd8510','Parking reserve')]
    def draw(ax, item):
        for obstacle in item['obstacles']:
            x0,y0,x1,y1 = obstacle['bounds_xy']
            ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,facecolor='#728498',edgecolor='#354153'))
        for key,color,label in colors:
            route=item[key]; xy=np.array(route['path_xy_world'])
            ax.plot(xy[:,0],xy[:,1],'-o',color=color,lw=2.2,ms=3,label=label)
            g=route['goal_world'];ax.arrow(g[0],g[1],.45*math.cos(g[2]),.45*math.sin(g[2]),
                                         width=.025,color=color,length_includes_head=True)
        for point,label,color in [(suite['pickup_pallet_world'],'A pallet','#8d5a30'),
                                  (suite['pallet_destination_world'],'B pallet target','#1a9a56')]:
            ax.add_patch(Rectangle((point[0]-.3,point[1]-.4),.6,.8,facecolor=color,alpha=.65))
            ax.text(point[0],point[1]-.65,label,ha='center',fontsize=8)
        g=item['reference_loaded_to_B']['goal_world']
        ax.add_patch(Circle(g[:2],1.23,fill=False,ls='--',lw=1,color='#1464c4',alpha=.65))
        start=suite['robot_start_world'];ax.plot(start[0],start[1],'ks',ms=6)
        ax.text(start[0],start[1]+.23,'Start',ha='center',fontsize=8)
        ax.plot([4.99,4.99],[2.8,3.2],color='#842aa3',lw=4)
        ax.text(4.7,2.5,'ID 23',ha='right',fontsize=7,color='#842aa3')
        ax.set(xlim=(-5.25,5.25),ylim=(-5.25,5.25),aspect='equal',xlabel='world x [m]',ylabel='world y [m]')
        ax.set_xticks(range(-5,6));ax.set_yticks(range(-5,6));ax.grid(alpha=.15)
        ax.set_title(item['scene']+'\n'+str(item['interior_obstacle_count'])+' interior obstacles',fontsize=11)
    fig,axes=plt.subplots(1,3,figsize=(17,7))
    for ax,item in zip(axes,report['scenes']):draw(ax,item)
    handles,labels=axes[0].get_legend_handles_labels()
    fig.legend(handles,labels,loc='lower center',ncol=3,bbox_to_anchor=(.5,.01))
    fig.suptitle('Group 17 acceptance worlds | 10 x 10 m | known-geometry previews, not SLAM results',fontsize=14)
    fig.tight_layout(rect=[0,.12,1,.95]);fig.savefig(ROOT/'previews/three_worlds_overview.png',dpi=180)
    fig.savefig(ROOT/'previews/three_worlds_overview.svg')
    plt.close(fig)
    for item in report['scenes']:
        fig,ax=plt.subplots(figsize=(7,7));draw(ax,item)
        ax.legend(fontsize=8,loc='lower right');fig.tight_layout()
        fig.savefig(ROOT/'previews'/(item['scene']+'.png'),dpi=180);plt.close(fig)


if __name__ == '__main__':
    run()
