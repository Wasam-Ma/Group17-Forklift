"""Capture-wrapper regressions with explicit ROS stubs, not a DDS/VM test."""
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import mapping_handoff as subject
from mapping_checks import Grid


def ns(**kwargs):
    return types.SimpleNamespace(**kwargs)


class FakeNode:
    def __init__(self, *args):
        self.clock_ns = 100*10**9
        self.created_subscriptions = []

    def set_parameters(self, params):
        pass

    def get_clock(self):
        return ns(now=lambda: ns(nanoseconds=self.clock_ns))

    def create_subscription(self, msg_type, topic, callback, qos):
        self.created_subscriptions.append((topic, callback))
        return object()

    def get_publishers_info_by_topic(self, topic):
        if topic == '/tf':
            return [ns(node_namespace='/', node_name='slam_toolbox', endpoint_gid=b'\x01'),
                    ns(node_namespace='/', node_name='drive_controller', endpoint_gid=b'\x02')]
        return [ns(node_namespace='/', node_name='source', endpoint_gid=b'\x03')]


def make_node(mapping_only=False, world=None):
    names = ('rclpy', 'rclpy.duration', 'rclpy.node', 'rclpy.parameter', 'rclpy.qos',
             'rclpy.time', 'nav_msgs.msg', 'sensor_msgs.msg', 'std_msgs.msg',
             'tf2_msgs.msg', 'tf2_ros')
    modules = {n: types.ModuleType(n) for n in names}
    modules['rclpy.node'].Node = FakeNode
    modules['rclpy.duration'].Duration = lambda **kwargs: None
    modules['rclpy.parameter'].Parameter = lambda *a, **kw: None
    modules['rclpy.qos'].QoSProfile = lambda **kw: kw
    modules['rclpy.qos'].ReliabilityPolicy = ns(BEST_EFFORT=1)
    modules['rclpy.qos'].DurabilityPolicy = ns(TRANSIENT_LOCAL=1)
    modules['rclpy.time'].Time = lambda *a, **kw: None
    for module, messages in [('nav_msgs.msg', ['OccupancyGrid', 'Odometry']),
                             ('sensor_msgs.msg', ['Imu', 'LaserScan']),
                             ('std_msgs.msg', ['String']), ('tf2_msgs.msg', ['TFMessage'])]:
        for name in messages:
            setattr(modules[module], name, type(name, (), {}))
    modules['tf2_ros'].Buffer = lambda **kw: object()
    modules['tf2_ros'].TransformListener = lambda *a: object()
    modules['tf2_ros'].TransformException = RuntimeError
    args = ns(mapping_only=mapping_only, require_motion=False, world_base=world)
    with patch.dict(sys.modules, modules):
        return subject.capture_type(args)()


class CaptureTests(unittest.TestCase):
    def setUp(self):
        self.node = make_node()
        self.wall = patch.object(subject.time, 'monotonic', return_value=100.0)
        self.wall.start()
        self.addCleanup(self.wall.stop)

    def healthy(self):
        n = self.node
        for topic, frame in [('/map', 'map'), ('/scan', 'lidar_link'), ('/imu', 'imu_link'),
                             ('/drive_controller/odom', 'odom'),
                             ('/localisation/odometry/filtered', 'docking_odom'),
                             ('/localisation/fusion_status', 'docking_odom')]:
            n.note(topic, n.clock_ns, frame, 15.0 if topic == '/map' else 0.5)
        n.health = dict(state='READY', ready=True, frame_id='docking_odom')
        n.grid = Grid(2, 2, 0.1, [0, 0, 0], [0]*4)
        n.grid_stamp = n.clock_ns
        n.samples = [dict(arrival=100.0, stamp_ns=n.clock_ns+i, pose=[0, 0, 0],
                          map_odom=[0, 0, 0], odom_base=[0, 0, 0]) for i in range(5)]
        n.clock_start, n.clock_end = 99*10**9, n.clock_ns
        n.tf_sources = {('map', 'odom', '01', '/tf'): 100.0,
                        ('odom', 'base_footprint', '02', '/tf'): 100.0}

    def test_complete_observation_is_not_mission_approval(self):
        self.healthy()
        result, snapshot = self.node.result()
        self.assertTrue(result['input_observation_pass'])
        self.assertFalse(result['localisation_accuracy_measured'])
        self.assertFalse(result['route_and_pickup_verified'])
        self.assertFalse(snapshot['world_map_alignment_verified'])
        self.assertIsNone(snapshot['map_from_world_snapshot_xy_yaw'])

    def test_lyrical_nested_message_info_matches_graph_gid(self):
        self.healthy()
        self.node.tf_sources = {}
        for parent, child, gid in [('map', 'odom', b'\x01'),
                                    ('odom', 'base_footprint', b'\x02')]:
            message = ns(transforms=[ns(header=ns(frame_id=parent), child_frame_id=child)])
            info = {'publisher_gid': {'implementation_identifier': 'rmw_fastrtps_cpp', 'data': gid}}
            self.node.on_tf('/tf', message, info)
        result, _ = self.node.result()
        self.assertTrue(result['checks']['map -> odom one observed authority'])
        self.assertTrue(result['checks']['odom -> base_footprint one observed authority'])

    def test_unavailable_gid_is_reported_not_accepted_or_crashed(self):
        self.healthy()
        message = ns(transforms=[ns(header=ns(frame_id='odom'), child_frame_id='base_footprint')])
        self.node.on_tf('/tf', message, {'publisher_gid': None})
        result, _ = self.node.result()
        self.assertFalse(result['checks']['odom -> base_footprint one observed authority'])

    def test_gid_formats_and_invalid_values(self):
        self.assertEqual(subject.gid_hex([1, 2, 3]), '010203')
        self.assertEqual(subject.gid_hex({'data': b'\x01\x02\x03'}), '010203')
        for value in (None, b'', [0, 0, 0], {'data': None}, 'string', [-1]):
            with self.subTest(value=value):
                self.assertIsNone(subject.gid_hex(value))

    def test_filter_predictions_do_not_hide_stale_imu(self):
        self.healthy()
        self.node.streams['/imu']['stamp_ns'] -= 2*10**9
        result, _ = self.node.result()
        self.assertFalse(result['input_observation_pass'])
        self.assertFalse(result['checks']['/imu fresh'])

    def test_missing_tf_is_not_a_snapshot(self):
        self.healthy()
        self.node.samples = []
        result, snapshot = self.node.result()
        self.assertFalse(result['input_observation_pass'])
        self.assertIsNone(snapshot)

    def test_duplicate_tf_authority_fails(self):
        self.healthy()
        self.node.tf_sources[('odom', 'base_footprint', '04', '/tf')] = 100.0
        result, _ = self.node.result()
        self.assertFalse(result['checks']['odom -> base_footprint one observed authority'])

    def test_wrong_parent_or_static_odom_tf_fails(self):
        self.healthy()
        self.node.tf_sources = {('world', 'odom', '01', '/tf_static'): 100.0}
        result, _ = self.node.result()
        self.assertFalse(result['input_observation_pass'])

    def test_duplicates_cannot_refresh_arrival(self):
        self.healthy()
        before = dict(self.node.streams['/imu'])
        with patch.object(subject.time, 'monotonic', return_value=101.0):
            self.assertFalse(self.node.note('/imu', self.node.clock_ns, 'imu_link'))
        self.assertEqual(before, self.node.streams['/imu'])

    def test_paused_clock_fails_wall_freshness(self):
        self.healthy()
        with patch.object(subject.time, 'monotonic', return_value=102.0):
            result, _ = self.node.result()
        self.assertFalse(result['checks']['/imu fresh'])
        self.assertFalse(result['checks']['recent planar TF chain'])

    def test_startup_clock_wait_does_not_count_as_malformed(self):
        self.node.clock_ns = 0
        self.assertFalse(self.node.note('/imu', 1_000_000_000, 'imu_link'))
        self.assertFalse(self.node.streams)
        self.assertFalse(self.node.rejected)

    def test_single_manual_pair_stays_provisional(self):
        self.node = make_node(world=[1.0, 0.0, 0.0])
        self.healthy()
        result, snapshot = self.node.result()
        self.assertTrue(result['checks']['stationary world/map pairing'])
        self.assertEqual(snapshot['map_from_world_snapshot_xy_yaw'], [-1.0, 0.0, 0.0])
        self.assertFalse(snapshot['world_map_alignment_verified'])

    def test_motion_rejects_stationary_world_pair(self):
        self.node = make_node(world=[1.0, 0.0, 0.0])
        self.healthy()
        self.node.samples[-1]['odom_base'] = [0.02, 0.0, 0.0]
        result, snapshot = self.node.result()
        self.assertFalse(result['checks']['stationary world/map pairing'])
        self.assertIsNone(snapshot['map_from_world_snapshot_xy_yaw'])


if __name__ == '__main__':
    unittest.main()
