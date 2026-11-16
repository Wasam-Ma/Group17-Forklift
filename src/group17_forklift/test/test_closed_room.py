"""Offline world checks; launch wrappers are stubbed, not executed under ROS."""
import hashlib
import importlib.util
import itertools
import json
import math
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

PACKAGE = Path(__file__).resolve().parents[1]
SHARE = Path('/tmp/group17_fixture_reference')


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


MODEL = load('room_model', PACKAGE/'tools/model.py')
CONFIG = MODEL.load_parameters(PACKAGE)
# SHA-256 of pre-change model.py world output at commit 9f137b5, using the
# committed robot_parameters.json and fixed SHARE above. Bits: sensors/pallet/marker.
DEFAULT_HASHES = {
    '000': '84a9db44dd2af850e6fe007ebd5f8dbb18e73708446f929f3129abbc1aab264c',
    '001': '84a9db44dd2af850e6fe007ebd5f8dbb18e73708446f929f3129abbc1aab264c',
    '010': 'e33f6f22d06dce1f5b21af5fae7db366ffc800e434c3ef6a6efb5ecbf66ca473',
    '011': '65478bb201281b2b224b19b30b46b1d557c8f4d135eb656ced060c1bdecb6f78',
    '100': '1c4924c4cedbdd7d86b64903296161362e8edad3a3fa127b58ce78236a07ba2b',
    '101': '1c4924c4cedbdd7d86b64903296161362e8edad3a3fa127b58ce78236a07ba2b',
    '110': 'fb94cccb559445d878e3d19707b9ada7e64821b69b67742eca497e259926ab61',
    '111': '4a34c5602ad655b361c2a15b536593167f7b7dd4b717be580c44a02c73ce13f3',
}


def world(closed, **kwargs):
    return ET.fromstring(MODEL.world_xml(SHARE, CONFIG, closed_room=closed, **kwargs)).find('world')


def box(node, tag='collision'):
    shape = node.find('link/'+tag)
    return ([float(v) for v in shape.findtext('pose').split()[:3]],
            [float(v) for v in shape.findtext('geometry/box/size').split()])


def ray_hit(position, direction, center, size):
    """Independent slab intersection with a collision box, no sensor model."""
    near, far = 0.0, math.inf
    for p, d, c, s in zip(position, direction, center, size):
        lo, hi = c-s/2, c+s/2
        if abs(d) < 1e-12:
            if not lo <= p <= hi:
                return None
        else:
            a, b = sorted(((lo-p)/d, (hi-p)/d))
            near, far = max(near, a), min(far, b)
            if near > far:
                return None
    return near


class ClosedRoomTests(unittest.TestCase):
    def test_default_world_is_byte_identical_for_all_original_flags(self):
        for flags in itertools.product((False, True), repeat=3):
            key = ''.join(str(int(v)) for v in flags)
            with self.subTest(flags=flags):
                implicit = MODEL.world_xml(SHARE, CONFIG, *flags)
                explicit = MODEL.world_xml(SHARE, CONFIG, *flags, closed_room=False)
                self.assertEqual(implicit, explicit)
                # Compare against Jetty history after reversing only the two
                # documented Harmonic serialization changes (version / URI).
                canonical = ET.fromstring(implicit)
                self.assertEqual(canonical.attrib['version'], '1.9')
                canonical.set('version', '1.12')
                for uri in canonical.iter('uri'):
                    if uri.text and uri.text.startswith('/'):
                        uri.text = Path(uri.text).as_uri()
                normalized = ET.tostring(canonical, encoding='unicode', xml_declaration=True)
                self.assertEqual(hashlib.sha256(normalized.encode()).hexdigest(), DEFAULT_HASHES[key])

    def test_four_static_walls_match_their_collision_geometry(self):
        walls = [n for n in world(True).findall('model') if n.attrib['name'].endswith('_wall')]
        self.assertEqual(len(walls), 4)
        for wall in walls:
            self.assertEqual(wall.findtext('static'), 'true')
            self.assertEqual(box(wall), box(wall, 'visual'))
            center, size = box(wall)
            self.assertEqual(center[2], 1.1)
            self.assertEqual(size[2], 2.2)

    def test_clear_interior_and_corner_overlap(self):
        walls = {n.attrib['name']: box(n) for n in world(True).findall('model')
                 if n.attrib['name'].endswith('_wall')}
        x_inner = walls['front_wall'][0][0] - walls['front_wall'][1][0]/2
        y_inner = walls['side_wall'][0][1] - walls['side_wall'][1][1]/2
        self.assertAlmostEqual(2*x_inner, 5.9)
        self.assertAlmostEqual(2*y_inner, 5.9)
        for x, y in itertools.product((-3.0, 3.0), repeat=2):
            # Both neighbouring walls must cover the corner, with positive
            # overlap beyond the intersection rather than a numerical seam.
            covering = [1 for c, s in walls.values()
                        if abs(x-c[0]) < s[0]/2 and abs(y-c[1]) < s[1]/2]
            self.assertEqual(len(covering), 2)

    def test_every_lidar_direction_intersects_a_boundary_within_range(self):
        walls = [box(n) for n in world(True).findall('model') if n.attrib['name'].endswith('_wall')]
        p = MODEL.cad_to_ros(CONFIG['cad_points_mm']['lidar'], CONFIG['cad_base_origin_mm'])
        p[2] += .2  # base_link height; only analytic boundary visibility is tested.
        for i in range(360):
            a = 2*math.pi*i/360
            hits = [d for c, s in walls if (d := ray_hit(p, (math.cos(a), math.sin(a), 0), c, s)) is not None]
            self.assertTrue(hits, i)
            self.assertGreater(min(hits), CONFIG['lidar_min_m'])
            self.assertLess(min(hits), CONFIG['lidar_max_m'])

    def test_original_scene_retains_open_directions(self):
        walls = [box(n) for n in world(False).findall('model') if n.attrib['name'].endswith('_wall')]
        self.assertEqual(len(walls), 2)
        self.assertTrue(all(ray_hit((.1, 0, .975), (-1, -1, 0), c, s) is None for c, s in walls))

    def test_floor_low_box_pallet_marker_and_plugins_are_preserved(self):
        original, closed = world(False, sensors=True), world(True, sensors=True)
        for name in ('ground', 'low_box', 'pallet'):
            self.assertEqual(ET.tostring(original.find(f"model[@name='{name}']")),
                             ET.tostring(closed.find(f"model[@name='{name}']")))
        for tag in ('physics', 'scene', 'light'):
            self.assertEqual(ET.tostring(original.find(tag)), ET.tostring(closed.find(tag)))
        self.assertEqual([ET.tostring(v) for v in original.findall('plugin')],
                         [ET.tostring(v) for v in closed.findall('plugin')])

    def test_optional_pallet_and_marker_flags_still_work(self):
        self.assertIsNone(world(True, pallet=False).find("model[@name='pallet']"))
        pallet = world(True, pallet_marker=False).find("model[@name='pallet']")
        self.assertFalse(any(v.attrib['name'].startswith('pallet_marker_') for v in pallet.findall('link/visual')))


class Action:
    def __init__(self, *args, **kwargs):
        self.args, self.kwargs = args, kwargs


class LaunchWiringTests(unittest.TestCase):
    def load_launch(self):
        modules = {name: types.ModuleType(name) for name in (
            'ament_index_python', 'ament_index_python.packages', 'launch',
            'launch.actions', 'launch.events', 'launch.event_handlers',
            'launch.launch_description_sources', 'launch.substitutions',
            'launch_ros', 'launch_ros.actions', 'launch_ros.parameter_descriptions')}
        modules['ament_index_python.packages'].get_package_share_directory = lambda _: str(PACKAGE)
        modules['launch'].LaunchDescription = list
        for name in ('DeclareLaunchArgument', 'OpaqueFunction', 'IncludeLaunchDescription',
                     'RegisterEventHandler', 'LogInfo', 'LogError', 'EmitEvent'):
            setattr(modules['launch.actions'], name, Action)
        modules['launch.events'].Shutdown = Action
        modules['launch.event_handlers'].OnProcessExit = Action
        modules['launch.launch_description_sources'].PythonLaunchDescriptionSource = Action
        class Configuration:
            def __init__(self, name):
                self.name = name
            def perform(self, context):
                return context[self.name]
        modules['launch.substitutions'].LaunchConfiguration = Configuration
        modules['launch_ros.actions'].Node = Action
        modules['launch_ros.parameter_descriptions'].ParameterValue = Action
        with patch.dict(sys.modules, modules):
            return load('closed_room_launch', PACKAGE/'launch/sim.launch.py')

    def test_launch_argument_is_opt_in(self):
        launch = self.load_launch()
        args = launch.generate_launch_description()
        room = next(a for a in args if a.args and a.args[0] == 'closed_room')
        self.assertEqual(room.kwargs['default_value'], 'false')

    def test_setup_forwards_both_modes_to_generated_world(self):
        launch = self.load_launch()
        for closed, expected in (('false', 2), ('true', 4)):
            context = dict(sensors='true', gui='true', pallet='true',
                           pallet_marker='true', rviz='false', closed_room=closed)
            with self.subTest(closed=closed), tempfile.TemporaryDirectory() as folder:
                with patch.object(launch.tempfile, 'mkdtemp', return_value=folder):
                    nodes = launch.setup(context)
                tree = ET.parse(Path(folder)/'world.sdf')
                walls = [n for n in tree.findall('world/model') if n.attrib['name'].endswith('_wall')]
                self.assertEqual(len(walls), expected)
                self.assertEqual(ET.parse(Path(folder)/'forklift.urdf').getroot().tag, 'robot')
                self.assertIn('closed_room' if closed == 'true' else 'two-wall', nodes[0].kwargs['msg'])


if __name__ == '__main__':
    unittest.main()
