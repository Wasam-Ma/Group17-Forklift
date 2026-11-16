"""Offline geometry/file tests. No ROS, SLAM, EKF or Gazebo is executed."""
import copy
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from mapping_checks import (Grid, build_review, cell_class, compose, coverage,
                            frame_from_base_pair, inverse, motion_summary,
                            pgm_bytes, planar_quaternion, read_pgm, save_map,
                            summary, svg_review)
import mapping_audit
from contextlib import redirect_stdout
import io


def grid():
    return Grid(100, 100, 0.1, [-5.0, -5.0, 0.0], [0]*10_000)


class MappingTests(unittest.TestCase):
    def setUp(self):
        self.g = grid()
        self.profile = json.loads((ROOT/'config/mapping_fixture.json').read_text())

    def test_quaternion_yaw_and_nonplanar_rejection(self):
        self.assertAlmostEqual(planar_quaternion([0.0, 0.0, math.sin(0.4), math.cos(0.4)]), 0.8)
        for q in ([0, 0, 0, 0], [1, 0, 0, 0], [0, 0, float('nan'), 1]):
            with self.subTest(q=q), self.assertRaises(ValueError):
                planar_quaternion(q)

    def test_se2_rotated_frame_roundtrip(self):
        frame, pose = [1.2, -0.7, 1.1], [-0.2, 2.0, -0.4]
        result = compose(inverse(frame), compose(frame, pose))
        for a, b in zip(result, pose):
            self.assertAlmostEqual(a, b)

    def test_world_map_pair_does_not_assume_identity(self):
        true_frame, world = [1.1, -2.0, math.pi/2], [0.4, 0.2, -0.8]
        result = frame_from_base_pair(compose(true_frame, world), world)
        for a, b in zip(result, true_frame):
            self.assertAlmostEqual(a, b)

    def test_invalid_grid_rejected(self):
        good = self.g.to_dict()
        cases = [dict(width=True), dict(height=0), dict(data=[0]),
                 dict(resolution=float('nan')), dict(origin=[0, 0, float('inf')]),
                 dict(frame_id='world'), dict(data=[True]*10_000)]
        for change in cases:
            with self.subTest(change=list(change)), self.assertRaises(ValueError):
                Grid(**(good | change))

    def test_trinary_probability_policy(self):
        self.assertEqual([cell_class(x) for x in (-1, 0, 19, 20, 64, 65, 100)],
                         ['unknown', 'free', 'free', 'uncertain', 'uncertain', 'occupied', 'occupied'])

    def test_free_disk_passes(self):
        self.assertTrue(coverage(self.g, [0, 0, 0], 1.03)['coverage_only_pass'])

    def test_unknown_cannot_be_free(self):
        self.g.data[50*100+50] = -1
        result = coverage(self.g, [0, 0, 0], 1.03)
        self.assertFalse(result['coverage_only_pass'])
        self.assertEqual(result['cell_counts']['unknown'], 1)
        self.assertIsNotNone(result['blocked_patch_corners_map_xy'])

    def test_uncertain_is_not_free(self):
        self.g.data[50*100+50] = 30
        self.assertFalse(coverage(self.g, [0, 0, 0], 1.03)['coverage_only_pass'])

    def test_cell_square_intersection_not_just_its_center(self):
        g = Grid(5, 5, 1.0, [0, 0, 0], [0]*25)
        g.data[2*5+3] = 100  # [3,4] x [2,3], centre farther than radius
        result = coverage(g, [2.5, 2.5, 0], 0.6)
        self.assertEqual(result['cell_counts']['occupied'], 1)

    def test_map_boundary_is_blocked(self):
        result = coverage(self.g, [-4.5, 0, 0], 1.03)
        self.assertGreater(result['cell_counts']['outside'], 0)
        self.assertFalse(result['coverage_only_pass'])

    def test_rotated_map_coverage(self):
        self.g.origin = [3.0, 2.0, math.pi/2]
        center = compose(self.g.origin, [5.0, 5.0, 0.0])
        self.assertTrue(coverage(self.g, center, 1.03)['coverage_only_pass'])
        self.g.data[50*100+50] = -1
        self.assertFalse(coverage(self.g, center, 1.03)['coverage_only_pass'])

    def test_source_map_digest_includes_origin_and_orientation(self):
        before = self.g.digest()
        other = Grid(**self.g.to_dict())
        self.assertEqual(before, other.digest())
        other.origin = [0.0, 0.0, 0.1]
        self.assertNotEqual(before, other.digest())

    def test_counts_no_cell_limit_or_downsampling(self):
        self.g.data[0], self.g.data[1] = -1, 100
        result = summary(self.g)
        self.assertEqual(result['cells'], 10_000)
        self.assertEqual(result['counts']['free'], 9998)
        self.assertEqual(result['resolution_m'], 0.1)

    def test_export_vertical_orientation_and_unknown(self):
        g = Grid(2, 2, 0.05, [-1, 2, 0.3], [0, 100, -1, 30])
        w, h, pixels = read_pgm(pgm_bytes(g))
        self.assertEqual((w, h, pixels), (2, 2, [205, 205, 254, 0]))

    def test_binary_whitespace_first_pixel_preserved(self):
        for value in (9, 10, 13, 32, 35):
            with self.subTest(value=value):
                self.assertEqual(read_pgm(b'P5\n1 1\n255\n'+bytes([value]))[2], [value])

    def test_pgm_comments_and_ascii(self):
        self.assertEqual(read_pgm(b'P2\n#map\n2 1\n255\n0 205\n')[2], [0, 205])

    def test_truncated_binary_rejected(self):
        with self.assertRaises(ValueError):
            read_pgm(b'P5\n2 2\n255\n\x00\x00')

    def test_map_files_roundtrip_metadata_and_hashes(self):
        with tempfile.TemporaryDirectory() as directory:
            hashes = save_map(self.g, directory)
            p = Path(directory)
            self.assertEqual(read_pgm((p/'map.pgm').read_bytes())[:2], (100, 100))
            self.assertIn('resolution: 0.1', (p/'map.yaml').read_text())
            self.assertIn('origin: [-5.0, -5.0, 0.0]', (p/'map.yaml').read_text())
            self.assertTrue(all(len(v) == 64 for v in hashes.values()))

    def test_no_implicit_world_map_alignment_or_goal_selection(self):
        result = build_review(self.g, self.profile, [0, 0, 0])
        self.assertEqual(len(result['review_poses']), 1)
        self.assertIsNone(result['map_from_world_snapshot_xy_yaw'])
        self.assertIsNone(result['selected_navigation_goal'])
        self.assertFalse(result['world_map_alignment_verified'])

    def test_fixture_goals_and_loaded_margin(self):
        result = build_review(self.g, self.profile, [0, 0, 0], [0.2, -0.3, 0.0])
        rows = {r['name']: r['coverage'] for r in result['review_poses']}
        self.assertAlmostEqual(rows['predocking_020m_gap']['pose_map_xy_yaw'][0], 0.35)
        self.assertAlmostEqual(rows['B_placement']['review_radius_m'], 1.15285636796716)
        self.assertFalse(result['route_executed'])
        self.assertFalse(result['low_obstacles_verified'])

    def test_inadequate_loaded_radius_rejected(self):
        for changes in ({'loaded_model_radius_m': 1.03}, {'loaded_review_margin_m': -0.01},
                        {'unloaded_review_radius_m': 0.9}, {'loaded_review_margin_m': float('nan')}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                build_review(self.g, self.profile | changes)

    def test_duplicate_goal_names_and_wrong_load_rejected(self):
        for bad in ('duplicate', 'wrong_load'):
            profile = copy.deepcopy(self.profile)
            if bad == 'duplicate':
                profile['review_poses'].append(profile['review_poses'][0])
            else:
                profile['review_poses'][0]['load'] = 'unknown'
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                build_review(self.g, profile, map_world=[0, 0, 0])

    def test_svg_labels_are_escaped(self):
        profile = copy.deepcopy(self.profile)
        profile['review_poses'][0]['name'] = '<script>'
        report = build_review(self.g, profile, map_world=[0, 0, 0])
        svg = svg_review(self.g, report)
        self.assertNotIn('<script>', svg)
        self.assertIn('&lt;script&gt;', svg)

    def test_motion_translation_and_wrap_around(self):
        rows = [dict(pose=[0.0, 0.0, math.pi-0.01]),
                dict(pose=[0.12, 0.0, -math.pi+0.01])]
        result = motion_summary(rows)
        self.assertTrue(result['motion_observed'])
        self.assertAlmostEqual(result['max_yaw_rad'], 0.02)

    def test_stationary_or_empty_not_motion_proof(self):
        self.assertFalse(motion_summary([])['motion_observed'])
        self.assertFalse(motion_summary([dict(pose=[0, 0, 0])]*10)['motion_observed'])

    def test_snapshot_audit_cli_keeps_failed_capture_visible(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            snapshot = dict(schema_version=1, grid=self.g.to_dict(),
                            source_grid_sha256=self.g.digest(), map_base_xy_yaw=[0, 0, 0],
                            input_observation_pass=False, map_stamp_ns=100, pose_stamp_ns=101)
            (path/'snapshot.json').write_text(json.dumps(snapshot))
            args = ['--snapshot', str(path/'snapshot.json'), '--profile',
                    str(ROOT/'config/mapping_fixture.json'), '--output', str(path/'review')]
            with redirect_stdout(io.StringIO()):
                self.assertEqual(mapping_audit.main(args), 0)
                self.assertEqual(mapping_audit.main(args), 1)  # no overwrite
            report = json.loads((path/'review/coverage.json').read_text())
            self.assertFalse(report['source_capture_input_observation_pass'])
            self.assertFalse(report['world_map_alignment_verified'])
            self.assertIsNone(report['selected_navigation_goal'])

    def test_snapshot_hash_mismatch_rejected(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path/'snapshot.json').write_text(json.dumps(dict(schema_version=1,
                grid=self.g.to_dict(), source_grid_sha256='wrong')))
            with redirect_stdout(io.StringIO()):
                result = mapping_audit.main(['--snapshot', str(path/'snapshot.json'),
                    '--profile', str(ROOT/'config/mapping_fixture.json'), '--output', str(path/'review')])
            self.assertEqual(result, 1)
            self.assertFalse((path/'review').exists())


if __name__ == '__main__':
    unittest.main()
