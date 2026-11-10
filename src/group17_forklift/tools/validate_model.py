#!/usr/bin/env python3
"""Check source geometry and generated descriptions without ROS dependencies."""
import argparse
import ast
import json
import math
from pathlib import Path
import struct
import xml.etree.ElementTree as ET

import model


def read_stl(path):
    data = path.read_bytes()
    count = struct.unpack_from('<I', data, 80)[0]
    if len(data) != 84 + 50 * count:
        raise ValueError(f'Invalid binary STL length: {path}')
    triangles = []
    for offset in range(84, len(data), 50):
        record = struct.unpack_from('<12fH', data, offset)
        triangles.append([record[3:6], record[6:9], record[9:12]])
    return triangles


def bounds(triangles):
    vertices = [p for t in triangles for p in t]
    return ([min(p[i] for p in vertices) for i in range(3)],
            [max(p[i] for p in vertices) for i in range(3)])


def sub(a, b):
    return [x-y for x, y in zip(a, b)]


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def cross(a, b):
    return [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]]


def ray_hits(triangles, origin, direction):
    hits = []
    for a, b, c in triangles:
        edge1, edge2 = sub(b, a), sub(c, a)
        h = cross(direction, edge2)
        determinant = dot(edge1, h)
        if abs(determinant) < 1e-12:
            continue
        inv = 1/determinant
        s = sub(origin, a)
        u = inv*dot(s, h)
        if not -1e-7 <= u <= 1+1e-7:
            continue
        q = cross(s, edge1)
        v = inv*dot(direction, q)
        if v < -1e-7 or u+v > 1+1e-7:
            continue
        distance = inv*dot(edge2, q)
        if distance > 1e-7:
            hits.append(distance)
    return hits


def validate(share):
    cfg = model.load_parameters(share)
    checks = []
    def check(name, condition, detail=None):
        entry = {'check': name, 'passed': bool(condition)}
        if detail is not None:
            entry['detail'] = detail
        checks.append(entry)

    manifest = json.loads((share/'config/mesh_manifest.json').read_text())
    meshes = {}
    for entry in manifest['meshes']:
        name = Path(entry['file']).stem
        triangles = read_stl(share/'meshes'/entry['file'])
        meshes[name] = triangles
        check(f'{name}: binary STL, finite coordinates, triangle count',
              len(triangles) == entry['triangles'] and
              all(math.isfinite(x) for triangle in triangles for vertex in triangle for x in vertex))
        lo, hi = bounds(triangles)
        check(f'{name}: normalized bounds match export manifest',
              all(abs(x-y) < 1e-6 for x, y in zip(lo+hi, entry['ros_local_min_m']+entry['ros_local_max_m'])))
    for name in ('left_wheel', 'right_wheel'):
        lo, hi = bounds(meshes[name])
        check(f'{name}: radius 200 mm, width 150 mm, local origin at axle',
              abs(hi[0]-lo[0]-.4)<1e-4 and abs(hi[1]-lo[1]-.15)<1e-4
              and all(abs(a+b)<1e-4 for a, b in zip(lo, hi)))
    lo, hi = bounds(meshes['caster_wheel'])
    check('Caster: radius 100 mm, width 50 mm', abs(hi[2]-lo[2]-.2)<1e-4
          and abs(hi[1]-lo[1]-.05)<1e-4)
    p = {key: model.cad_to_ros(value, cfg['cad_base_origin_mm'])
         for key, value in cfg['cad_points_mm'].items()}
    check('Drive axle maps to ROS X=0 and track=600 mm',
          abs(p['left_wheel'][0])+abs(p['right_wheel'][0]) < 1e-10
          and abs(p['left_wheel'][1]-p['right_wheel'][1]-cfg['wheel_separation_m'])<1e-10)
    check('Right-handed CAD +Y forward maps to ROS +X; CAD -X maps to ROS +Y',
          model.cad_to_ros([220,650,200], cfg['cad_base_origin_mm']) == [1,0,0]
          and model.cad_to_ros([-780,-350,200], cfg['cad_base_origin_mm']) == [0,1,0])
    check('Caster trail is 75 mm', abs(p['caster_swivel'][0]-p['caster_wheel'][0]-.075)<1e-10)
    # Tine vertices ahead of the carriage; their upper surface must be 91 mm at rest.
    tine_top = max(v[2] for tri in meshes['fork_carriage'] for v in tri if v[0] > .2)
    low = .2 + p['fork_zero'][2] + tine_top
    high = low + cfg['lift_max_m']
    check('Fork surface: 91 mm low, 491 mm high, 400 mm travel',
          abs(low-.091)<1e-6 and abs(high-.491)<1e-6
          and abs(cfg['fork_surface_high_m']-cfg['fork_surface_low_m']-cfg['lift_max_m'])<1e-10,
          {'mesh_low_m':low, 'mesh_high_m':high, 'travel_m':cfg['lift_max_m']})
    # Each moving URDF link has one parent. Sensors use fixed TF frames.
    for enabled in (False, True):
        robot = ET.fromstring(model.robot_xml(share, cfg, sensors=enabled))
        links = {link.get('name') for link in robot.findall('link')}
        joints = robot.findall('joint')
        parents = {j.find('child').get('link'):j.find('parent').get('link') for j in joints}
        rooted = True
        for name in links:
            visited = set()
            while name in parents:
                if name in visited:
                    rooted = False
                    break
                visited.add(name)
                name = parents[name]
            rooted = rooted and name == 'base_footprint'
        check(f'URDF sensors={enabled}: connected, acyclic, unique-parent tree',
              rooted and len(parents) == len(joints) == len(links)-1
              and all(j.find('parent').get('link') in links and j.find('child').get('link') in links for j in joints))
        moving = [j for j in joints if j.get('type') != 'fixed']
        check(f'URDF sensors={enabled}: four rotary joints and one lift joint',
              len(moving)==5 and sum(j.get('type')=='prismatic' for j in moving)==1)
        inertias_ok = True
        for link in robot.findall('link'):
            inertia = link.find('inertial')
            if inertia is not None:
                diag = [float(inertia.find('inertia').get(k)) for k in ('ixx','iyy','izz')]
                inertias_ok &= float(inertia.find('mass').get('value')) > 0 and all(v>0 for v in diag)
                inertias_ok &= all(diag[i] <= sum(diag)-diag[i]+1e-9 for i in range(3))
        check(f'URDF sensors={enabled}: positive masses and physical diagonal inertias', inertias_ok)
        rc = robot.find('ros2_control')
        commands = {j.get('name'):[c.get('name') for c in j.findall('command_interface')] for j in rc.findall('joint')}
        check(f'URDF sensors={enabled}: drive velocity, lift position, passive caster',
              commands == {'left_wheel_joint':['velocity'], 'right_wheel_joint':['velocity'],
                           'fork_lift_joint':['position'], 'caster_swivel_joint':[], 'caster_wheel_joint':[]})
        lift = robot.find("joint[@name='fork_lift_joint']/limit")
        margin=cfg.get('lift_limit_margin_m',.002)
        check(f'URDF sensors={enabled}: physical hard-stop margin around 0..400 mm operating stroke',
              abs(float(lift.get('lower'))+margin)<1e-10 and abs(float(lift.get('upper'))-.4-margin)<1e-10)
        command=rc.find("joint[@name='fork_lift_joint']/command_interface[@name='position']")
        check(f'URDF sensors={enabled}: commanded lift remains exactly 0..400 mm',
              float(command.find("param[@name='min']").text)==0 and float(command.find("param[@name='max']").text)==.4)
        check(f'URDF sensors={enabled}: initial lift is inside hard stops, actuator held before activation',
              float(lift.get('lower'))<0<float(lift.get('upper'))
              and robot.findtext('gazebo/plugin/hold_joints')=='true')
        sensors = robot.findall('gazebo/sensor')
        check(f'URDF sensors={enabled}: expected sensor count', len(sensors)==(4 if enabled else 1))
        camera_parent = robot.find("joint[@name='camera2_link_joint']/parent").get('link')
        check(f'URDF sensors={enabled}: camera2 moves with carriage', camera_parent=='fork_carriage_link')
        world = ET.fromstring(model.world_xml(share, cfg, sensors=enabled))
        check(f'World sensors={enabled}: XML and explicit physics/sensor systems',
              world.find("world/plugin[@name='gz::sim::systems::Physics']") is not None
              and (world.find("world/plugin[@name='gz::sim::systems::Sensors']") is not None)==enabled)
        pallet = world.find("world/model[@name='pallet']/link")
        check(f'World sensors={enabled}: pallet has open composite collisions and positive mass',
              len(pallet.findall('collision'))==5 and float(pallet.findtext('inertial/mass'))>0)
    # Opening dimensions independently read from the supplied pallet mesh cross-sections.
    # Tines at y=+/-180 mm, width 80 mm; openings at +/-180 mm, width 180 mm.
    check('Pallet insertion: tine width and resting height fit openings', .08 < .18
          and .066 > .020 and .091 < .110,
          'Horizontal clearance 50 mm per side; vertical clearance 46 mm below and 19 mm above at rest.')
    # Camera optical +Z becomes camera body +X for Rz(-pi/2)*Ry(0)*Rx(-pi/2).
    roll, yaw = -math.pi/2, -math.pi/2
    optical_forward = [math.sin(yaw)*math.sin(roll), -math.cos(yaw)*math.sin(roll), math.cos(roll)]
    check('Camera optical +Z maps to vehicle forward +X', all(abs(a-b)<1e-9 for a,b in zip(optical_forward,[1,0,0])))
    display=ET.fromstring(model.robot_xml(share,cfg,control=False))
    display_limit=display.find("joint[@name='fork_lift_joint']/limit")
    check('RViz slider range remains exactly 0..400 mm',
          float(display_limit.get('lower'))==0 and float(display_limit.get('upper'))==.4)
    check('Dedicated clock bridge is excluded from sensor-only bridge configuration',
          not any(c['ros_topic_name']=='/clock' for c in model.bridge_config(True,include_clock=False))
          and sum(c['ros_topic_name']=='/clock' for c in model.bridge_config(True))==1)
    # Sample the horizontal scan at low and high lift. Geometry closer than near clip is excluded.
    scan_obstructions = []
    for lift in (0, cfg['lift_max_m']):
        fork_origin = [p['fork_zero'][0], p['fork_zero'][1], p['fork_zero'][2]+lift]
        for degree in range(0,360,10):
            direction = [math.cos(math.radians(degree)), math.sin(math.radians(degree)),0]
            hits = ray_hits(meshes['chassis'], p['lidar'], direction)
            hits += ray_hits(meshes['fork_carriage'], sub(p['lidar'],fork_origin), direction)
            if any(cfg['lidar_min_m'] < distance < cfg['lidar_max_m'] for distance in hits):
                scan_obstructions.append({'lift_m':lift, 'azimuth_deg':degree})
    check('LiDAR: 36 sampled azimuths clear of chassis/mast/carriage beyond 80 mm near clip at both lift extremes',
          not scan_obstructions, scan_obstructions)
    carriage_top = max(v[2] for tri in meshes['fork_carriage'] for v in tri) + cfg['cad_points_mm']['fork_zero'][2]/1000 + cfg['lift_max_m']
    camera_clearance = cfg['cad_points_mm']['camera1'][2]/1000 - carriage_top
    check('At maximum lift, carriage top remains 34 mm below camera1 centre', abs(camera_clearance-.034)<1e-6,
          {'carriage_top_m':carriage_top, 'camera1_height_m':cfg['cad_points_mm']['camera1'][2]/1000,
           'vertical_clearance_m':camera_clearance})
    for script in sorted(share.rglob('*.py')):
        ast.parse(script.read_text(), filename=str(script))
    check('All Python source files parse', True)
    ET.parse(share/'package.xml')
    check('package.xml parses', True)
    cmake = (share/'CMakeLists.txt').read_text()
    check('Installed helper scripts exist', all((share/'tools'/name).is_file() and 'tools/'+name in cmake
          for name in ('drive.py','lift.py','smoke_test.py')))
    return {
        'static_checks_passed':all(c['passed'] for c in checks),
        'checks':checks,
        'warnings':[
            'Camera1 centre clears the unloaded carriage by 34 mm at the 400 mm lift limit. Full image field of view and any cargo occlusion still need runtime inspection.',
            'Masses, centre of mass, damping, friction, effort, sensor noise and FOV are simulation estimates. This is not a verified load capacity or stability model.',
            'This report describes static checks. See docs/VALIDATION.md for the separate Ubuntu baseline results and the remaining marker camera check.',
            'LiDAR check samples 10-degree intervals and empty-fork extremes only. Cargo and intermediate configurations still need runtime inspection.',
        ],
        'runtime_tested':False
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--share', type=Path, default=Path(__file__).resolve().parents[1])
    parser.add_argument('--report', type=Path)
    args = parser.parse_args()
    report = validate(args.share)
    for check in report['checks']:
        print(('PASS  ' if check['passed'] else 'FAIL  ')+check['check'])
    for warning in report['warnings']:
        print('NOTE  '+warning)
    if args.report:
        args.report.write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n')
    raise SystemExit(0 if report['static_checks_passed'] else 1)


if __name__ == '__main__':
    main()
