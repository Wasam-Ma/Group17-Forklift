"""Pure stdlib regression checks; no ROS graph or EKF execution is claimed."""

import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from fusion_checks import FusionGate, checked_covariance


class CovarianceTests(unittest.TestCase):
    def test_unknown_imu_covariance_receives_selected_provisional_variance(self):
        original = [0.0] * 9
        actual = checked_covariance(original, 9, 8, 0.0004)
        self.assertEqual(actual, [0.0] * 8 + [0.0004])
        self.assertEqual(original, [0.0] * 9)

    def test_unknown_wheel_covariance_receives_vx_variance(self):
        actual = checked_covariance([0.0] * 36, 36, 0, 0.0025)
        self.assertEqual(actual[0], 0.0025)
        self.assertEqual(actual[1:], [0.0] * 35)

    def test_existing_nonzero_uncertainty_is_preserved(self):
        original = [0.01, 0.002, 0.0, 0.002, 0.02, 0.0, 0.0, 0.0, 0.03]
        self.assertEqual(checked_covariance(original, 9, 8, 0.0004), original)

    def test_unavailable_imu_yaw_rate_is_rejected(self):
        covariance = [-1.0] + [0.0] * 8
        with self.assertRaises(ValueError):
            checked_covariance(covariance, 9, 8, 0.0004)
        self.assertEqual(checked_covariance(covariance, 9, 8, 0.0004, True), covariance)

    def test_missing_selected_variance_in_nonzero_matrix_is_rejected(self):
        with self.assertRaises(ValueError):
            checked_covariance([0.1] + [0.0] * 8, 9, 8, 0.0004)

    def test_invalid_entries_shape_index_and_fallback_are_rejected(self):
        cases = [([0.0] * 8, 9, 8, 0.1),
                 ([0.0] * 9, 3, 8, 0.1),
                 ([0.0] * 9, 9, 1, 0.1),
                 ([0.0] * 9, 9, 8, 0.0),
                 ([0.0] * 9, 9, 8, math.inf),
                 ([math.nan] + [0.0] * 8, 9, 8, 0.1),
                 ([0.0] * 8 + [math.inf], 9, 8, 0.1),
                 ([0.0] * 8 + [-0.1], 9, 8, 0.1)]
        for args in cases:
            with self.subTest(args=args), self.assertRaises(ValueError):
                checked_covariance(*args)

    def test_nonsymmetric_covariance_is_rejected(self):
        with self.assertRaises(ValueError):
            checked_covariance([1.0, .1, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0], 9, 8, .1)

    def test_positive_diagonals_do_not_hide_indefinite_matrix(self):
        # All pairwise correlations are below one; the full matrix is still
        # indefinite, so checking the diagonal alone would be insufficient.
        with self.assertRaises(ValueError):
            checked_covariance([1.0, -.9, -.9, -.9, 1.0, -.9, -.9, -.9, 1.0], 9, 8, .1)

    def test_singular_positive_semidefinite_matrix_is_valid(self):
        matrix = [1.0] * 9
        self.assertEqual(checked_covariance(matrix, 9, 8, .1), matrix)

    def test_zero_variance_cannot_have_nonzero_correlation(self):
        with self.assertRaises(ValueError):
            checked_covariance([0.0, .1, 0.0, .1, 1.0, 0.0, 0.0, 0.0, 1.0], 9, 8, .1)


class FusionGateTests(unittest.TestCase):
    def ros(self, wall):
        return 10_000_000_000 + int(round(wall * 1e9))

    def feed(self, gate, wall, sources=FusionGate.SOURCES):
        ros = self.ros(wall)
        for name in sources:
            self.assertTrue(gate.observe(name, ros, wall, ros))

    def ready_gate(self):
        gate = FusionGate(warmup=0.0)
        self.feed(gate, 0.0)
        self.assertTrue(gate.ready(0.0, self.ros(0.0)))
        return gate

    def test_requires_all_three_sources(self):
        gate = FusionGate(warmup=0.0)
        self.feed(gate, 0.0, ('wheel', 'filter'))
        self.assertFalse(gate.ready(0.0, self.ros(0.0)))
        self.assertIn('imu', gate.reason)

    def test_continuously_fresh_sources_must_complete_warmup(self):
        gate = FusionGate()
        for wall in (0.0, .2, .4):
            self.feed(gate, wall)
            self.assertFalse(gate.ready(wall, self.ros(wall)))
        self.feed(gate, .5)
        self.assertTrue(gate.ready(.5, self.ros(.5)))
        self.assertEqual(gate.state, 'READY')

    def test_fresh_filter_predictions_cannot_hide_missing_imu(self):
        gate = self.ready_gate()
        for wall in (.1, .2, .3):
            self.feed(gate, wall, ('wheel', 'filter'))
            self.assertTrue(gate.ready(wall, self.ros(wall)))
        self.assertFalse(gate.ready(.36, self.ros(.36)))
        self.assertEqual(gate.state, 'FAULT')
        self.assertIn('imu', gate.reason)

    def test_first_new_message_after_outage_cannot_hide_the_outage(self):
        gate = self.ready_gate()
        self.assertFalse(gate.observe('wheel', self.ros(.4), .4, self.ros(.4)))
        self.assertEqual(gate.state, 'FAULT')

    def test_fault_latches_even_when_sources_resume(self):
        gate = self.ready_gate()
        gate.reject('imu', 'unavailable covariance')
        for name in gate.SOURCES:
            self.assertFalse(gate.observe(name, self.ros(.1), .1, self.ros(.1)))
        self.assertFalse(gate.ready(.1, self.ros(.1)))
        self.assertEqual(gate.state, 'FAULT')

    def test_reject_before_ready_requires_replacement_source_and_new_warmup(self):
        gate = FusionGate(warmup=.2)
        self.feed(gate, 0.0)
        self.assertFalse(gate.ready(0.0, self.ros(0.0)))
        gate.reject('imu', 'nonfinite yaw rate')
        self.assertFalse(gate.ready(.1, self.ros(.1)))
        self.feed(gate, .1)
        self.assertFalse(gate.ready(.1, self.ros(.1)))
        self.feed(gate, .3)
        self.assertTrue(gate.ready(.3, self.ros(.3)))

    def test_expired_source_resets_warmup_before_readiness(self):
        gate = FusionGate(warmup=.5)
        self.feed(gate, 0.0)
        self.assertFalse(gate.ready(0.0, self.ros(0.0)))
        self.feed(gate, .4)
        self.assertFalse(gate.ready(.4, self.ros(.4)))
        self.feed(gate, .6)
        self.assertFalse(gate.ready(.6, self.ros(.6)))

    def test_duplicate_stamp_does_not_refresh_source_freshness(self):
        gate = self.ready_gate()
        self.assertFalse(gate.observe('imu', self.ros(0.0), .2, self.ros(.2)))
        self.feed(gate, .2, ('wheel', 'filter'))
        self.assertTrue(gate.ready(.2, self.ros(.2)))
        self.assertFalse(gate.ready(.36, self.ros(.36)))
        self.assertEqual(gate.state, 'FAULT')

    def test_in_window_out_of_order_stamp_does_not_replace_newer_sample(self):
        gate = self.ready_gate()
        self.feed(gate, .1)
        self.assertFalse(gate.observe('imu', self.ros(.05), .15, self.ros(.15)))
        self.assertEqual(gate._samples['imu'][0], self.ros(.1))
        self.assertEqual(gate.state, 'READY')

    def test_old_source_stamp_is_rejected_even_with_recent_arrival(self):
        gate = self.ready_gate()
        self.assertFalse(gate.observe('imu', self.ros(-.3), .1, self.ros(.1)))
        self.assertEqual(gate.state, 'FAULT')

    def test_future_stamp_beyond_tolerance_is_rejected(self):
        gate = FusionGate(warmup=0.0)
        self.assertFalse(gate.observe('imu', self.ros(.051), 0.0, self.ros(0.0)))
        self.assertEqual(gate.state, 'WAITING')
        self.assertTrue(gate.observe('imu', self.ros(.05), 0.0, self.ros(0.0)))

    def test_zero_or_noninteger_timestamp_does_not_count_as_source(self):
        for stamp in (0, -1, True, math.nan, 10.0):
            gate = FusionGate(warmup=0.0)
            self.assertFalse(gate.observe('imu', stamp, 0.0, self.ros(0.0)))
            self.assertFalse(gate.ready(0.0, self.ros(0.0)))

    def test_ros_clock_regression_after_ready_latches_fault(self):
        gate = self.ready_gate()
        self.assertFalse(gate.ready(.1, self.ros(-.1)))
        self.assertEqual(gate.state, 'FAULT')
        self.assertIn('backwards', gate.reason)

    def test_ros_clock_regression_before_ready_clears_previous_epoch(self):
        gate = FusionGate(warmup=0.0)
        self.feed(gate, .1, ('wheel', 'filter'))
        self.assertFalse(gate.ready(.2, self.ros(0.0)))
        self.assertEqual(gate._samples, {})
        self.feed(gate, .3)
        self.assertTrue(gate.ready(.3, self.ros(.3)))

    def test_paused_ros_clock_still_expires_sources_on_wall_time(self):
        gate = self.ready_gate()
        self.assertFalse(gate.ready(.36, self.ros(0.0)))
        self.assertEqual(gate.state, 'FAULT')

    def test_invalid_clock_after_ready_latches_fault(self):
        gate = self.ready_gate()
        self.assertFalse(gate.ready(.1, 0))
        self.assertEqual(gate.state, 'FAULT')

    def test_monotonic_clock_regression_after_ready_latches_fault(self):
        gate = self.ready_gate()
        self.assertTrue(gate.ready(.1, self.ros(.1)))
        self.assertFalse(gate.ready(.05, self.ros(.2)))
        self.assertEqual(gate.state, 'FAULT')

    def test_constructor_rejects_invalid_time_limits(self):
        for kwargs in ({'timeout':0}, {'timeout':math.nan}, {'warmup':-1}, {'warmup':math.inf}):
            with self.subTest(kwargs=kwargs), self.assertRaises(ValueError):
                FusionGate(**kwargs)

    def test_unknown_source_is_programmer_error(self):
        gate = FusionGate()
        with self.assertRaises(ValueError):
            gate.observe('camera', self.ros(0.0), 0.0, self.ros(0.0))


if __name__ == '__main__':
    unittest.main()
