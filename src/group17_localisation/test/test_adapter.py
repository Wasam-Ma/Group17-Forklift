"""Exercise wrapper callbacks with stubs; not a live ROS/DDS or EKF test."""
import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import Mock, patch

SCRIPTS = Path(__file__).resolve().parents[1] / 'scripts'
sys.path.insert(0, str(SCRIPTS))
from fusion_checks import FusionGate, SensorInputGuard


def ns(**values):
    return types.SimpleNamespace(**values)


def load_adapter():
    modules = {name: types.ModuleType(name) for name in (
        'rclpy', 'rclpy.clock', 'rclpy.node', 'rclpy.qos', 'nav_msgs',
        'nav_msgs.msg', 'sensor_msgs', 'sensor_msgs.msg', 'std_msgs', 'std_msgs.msg')}
    modules['rclpy.node'].Node = type('Node', (), {})
    modules['rclpy.clock'].Clock = object
    modules['rclpy.clock'].ClockType = ns(STEADY_TIME=1)
    modules['rclpy.qos'].qos_profile_sensor_data = object()
    for name, value in [('nav_msgs.msg', 'Odometry'), ('sensor_msgs.msg', 'Imu'), ('std_msgs.msg', 'String')]:
        setattr(modules[name], value, type(value, (), {}))
    modules['std_msgs.msg'].String = lambda **kwargs: ns(**kwargs)
    spec = importlib.util.spec_from_file_location('adapter_test_subject', SCRIPTS / 'covariance_adapter.py')
    module = importlib.util.module_from_spec(spec)
    with patch.dict(sys.modules, modules):
        spec.loader.exec_module(module)
    return module


class AdapterTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.module = load_adapter()

    def setUp(self):
        self.node = object.__new__(self.module.CovarianceAdapter)
        self.node.clock_queue = self.module.ClockArrivalQueue()
        self.node.clock_queue_fault = None
        self.node.gate = FusionGate(timeout=.35, warmup=.5)
        self.node.input_guard = SensorInputGuard(timeout=.35)
        self.node.clock_ns = 10*10**9
        self.node.get_clock = lambda: ns(now=lambda: ns(nanoseconds=self.node.clock_ns))
        self.node.p = lambda name: {'assumed_wheel_velocity_variance': .0025,
                                   'assumed_imu_yaw_rate_variance': .0004}[name]
        for name in ('odom_pub', 'imu_pub', 'filtered_pub', 'status_pub'):
            setattr(self.node, name, Mock())
        self.node.previous_status = None
        self.node.get_logger = Mock(return_value=Mock())

    def header(self, frame):
        stamp = self.node.clock_ns
        return ns(frame_id=frame, stamp=ns(sec=stamp//10**9, nanosec=stamp % 10**9))

    def odom(self, filtered=False):
        covariance = [0.0]*36
        if filtered:
            for index in (0, 7, 35):
                covariance[index] = .01
        return ns(header=self.header('docking_odom' if filtered else 'odom'),
                  child_frame_id='base_footprint',
                  pose=ns(pose=ns(position=ns(x=0.0, y=0.0, z=0.0),
                                  orientation=ns(x=0.0, y=0.0, z=0.0, w=1.0)),
                          covariance=list(covariance)),
                  twist=ns(twist=ns(linear=ns(x=0.0, y=0.0, z=0.0),
                                    angular=ns(x=0.0, y=0.0, z=0.0)),
                           covariance=list(covariance)))

    def imu(self):
        return ns(header=self.header('imu_link'), angular_velocity=ns(x=0.0, y=0.0, z=0.0),
                  angular_velocity_covariance=[0.0]*9)

    def step(self, wall, wheel=True, imu=True, filtered=True):
        self.node.clock_ns = int((10+wall)*10**9)
        with patch.object(self.module.time, 'monotonic', return_value=wall):
            if wheel:
                self.node.odom_callback(self.odom())
            if imu:
                self.node.imu_callback(self.imu())
            if filtered:
                self.node.filtered_callback(self.odom(filtered=True))

    def warm(self):
        for i in range(8):
            self.step(i/10)
        self.assertEqual(self.node.gate.state, 'READY')
        self.assertGreater(self.node.filtered_pub.publish.call_count, 0)

    def test_no_fused_output_without_both_sensor_sources(self):
        for i in range(8):
            self.step(i/10, imu=False)
        self.node.filtered_pub.publish.assert_not_called()

    def test_imu_loss_blocks_even_when_ekf_prediction_keeps_arriving(self):
        self.warm()
        for i in range(8, 13):
            self.step(i/10, imu=False)
        self.assertEqual(self.node.gate.state, 'FAULT')
        count = self.node.filtered_pub.publish.call_count
        self.step(1.3)
        self.assertEqual(self.node.filtered_pub.publish.call_count, count)

    def test_known_gyro_variance_is_preserved_and_source_is_not_mutated(self):
        message = self.imu()
        message.angular_velocity_covariance[8] = .03
        with patch.object(self.module.time, 'monotonic', return_value=0):
            self.node.imu_callback(message)
        corrected = self.node.imu_pub.publish.call_args.args[0]
        self.assertIsNot(corrected, message)
        self.assertEqual(corrected.angular_velocity_covariance[8], .03)
        self.assertEqual(message.angular_velocity_covariance[8], .03)

    def test_unknown_wheel_covariance_gets_provisional_variance(self):
        message = self.odom()
        with patch.object(self.module.time, 'monotonic', return_value=0):
            self.node.odom_callback(message)
        self.assertEqual(self.node.odom_pub.publish.call_args.args[0].twist.covariance[0], .0025)
        self.assertEqual(message.twist.covariance[0], 0)

    def test_gyro_unavailable_sentinel_is_not_a_healthy_imu(self):
        message = self.imu()
        message.angular_velocity_covariance[0] = -1.0
        with patch.object(self.module.time, 'monotonic', return_value=0):
            self.node.imu_callback(message)
        self.node.imu_pub.publish.assert_not_called()

    def test_bad_ekf_frame_locks_output_after_ready(self):
        self.warm()
        message = self.odom(filtered=True)
        message.header.frame_id = 'odom'
        with patch.object(self.module.time, 'monotonic', return_value=.71):
            self.node.filtered_callback(message)
        self.assertEqual(self.node.gate.state, 'FAULT')

    def test_nonfinite_prediction_never_forwards(self):
        message = self.odom(filtered=True)
        message.twist.twist.angular.z = float('nan')
        with patch.object(self.module.time, 'monotonic', return_value=0):
            self.node.filtered_callback(message)
        self.node.filtered_pub.publish.assert_not_called()

    def filter_fault(self):
        self.warm()
        for i in range(8, 13):
            self.step(i/10, filtered=False)
        self.assertEqual(self.node.gate.state, 'FAULT')
        self.assertIn('filter', self.node.gate.reason)

    def test_filter_timeout_keeps_valid_wheel_and_imu_inputs_flowing(self):
        self.filter_fault()
        wheel_count = self.node.odom_pub.publish.call_count
        imu_count = self.node.imu_pub.publish.call_count
        filtered_count = self.node.filtered_pub.publish.call_count
        for i in range(13, 19):
            self.step(i/10)
        self.assertEqual(self.node.odom_pub.publish.call_count, wheel_count + 6)
        self.assertEqual(self.node.imu_pub.publish.call_count, imu_count + 6)
        self.assertEqual(self.node.filtered_pub.publish.call_count, filtered_count)
        self.assertEqual(self.node.gate.state, 'FAULT')

    def test_first_fresh_input_after_outage_feeds_ekf_but_latches_output(self):
        self.warm()
        counts = [pub.publish.call_count for pub in
                  (self.node.odom_pub, self.node.imu_pub, self.node.filtered_pub)]
        self.step(1.2)
        self.assertEqual(self.node.gate.state, 'FAULT')
        self.assertEqual(self.node.odom_pub.publish.call_count, counts[0] + 1)
        self.assertEqual(self.node.imu_pub.publish.call_count, counts[1] + 1)
        self.assertEqual(self.node.filtered_pub.publish.call_count, counts[2])

    def test_stale_future_duplicate_and_old_sensor_stamps_block_after_fault(self):
        self.filter_fault()
        # Duplicate/old messages remain within the age window; freshness alone
        # must not let replayed measurements reach the EKF after a fault.
        self.node.clock_ns = 11_300_000_000
        for offset in (-.5, .051, -.1, -.15):
            for factory, callback, publisher in (
                    (self.odom, self.node.odom_callback, self.node.odom_pub),
                    (self.imu, self.node.imu_callback, self.node.imu_pub)):
                with self.subTest(offset=offset, factory=factory.__name__):
                    message = factory()
                    stamp = round(self.node.clock_ns + offset*1e9)
                    message.header.stamp = ns(sec=stamp//10**9, nanosec=stamp % 10**9)
                    count = publisher.publish.call_count
                    with patch.object(self.module.time, 'monotonic', return_value=1.3):
                        callback(message)
                    self.assertEqual(publisher.publish.call_count, count)
        self.step(1.4)
        self.assertEqual(self.node.gate.state, 'FAULT')

    def test_malformed_sources_still_block_after_fault(self):
        self.filter_fault()
        self.node.clock_ns = 11_300_000_000
        cases = [('wheel', 'frame'), ('wheel', 'nan'), ('wheel', 'covariance'),
                 ('imu', 'frame'), ('imu', 'nan'), ('imu', 'sentinel')]
        for source, error in cases:
            with self.subTest(source=source, error=error):
                message = self.odom() if source == 'wheel' else self.imu()
                publisher = self.node.odom_pub if source == 'wheel' else self.node.imu_pub
                callback = self.node.odom_callback if source == 'wheel' else self.node.imu_callback
                if error == 'frame':
                    message.header.frame_id = 'incorrect_frame'
                elif error == 'nan':
                    if source == 'wheel':
                        message.twist.twist.linear.x = float('nan')
                    else:
                        message.angular_velocity.z = float('nan')
                elif error == 'covariance':
                    message.twist.covariance[0] = -1.0
                else:
                    message.angular_velocity_covariance[0] = -1.0
                count = publisher.publish.call_count
                with patch.object(self.module.time, 'monotonic', return_value=1.3):
                    callback(message)
                self.assertEqual(publisher.publish.call_count, count)

    def test_fault_status_preserves_first_timeout_timing_after_inputs_resume(self):
        import copy
        import json
        self.filter_fault()
        first_fault = copy.deepcopy(self.node.gate.first_fault)
        self.step(1.3)
        with patch.object(self.module.time, 'monotonic', return_value=1.3):
            self.node.tick()
        status = json.loads(self.node.status_pub.publish.call_args.args[0].data)
        self.assertEqual(status['first_fault'], first_fault)
        self.assertEqual(status['first_fault']['source'], 'filter')
        self.assertFalse(status['ready'])
        self.assertTrue(status['first_fault']['sources']['filter']['wall_timeout'])
        self.assertFalse(status['first_fault']['sources']['wheel']['wall_timeout'])


if __name__ == '__main__':
    unittest.main()
