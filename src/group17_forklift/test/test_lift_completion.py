"""Offline action-completion regressions; no ROS/Gazebo runtime claim."""
import ast
import math
from pathlib import Path
import sys
import time
import types
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'tools'))
from lift_completion_core import LiftCompletion


class LiftCompletionTests(unittest.TestCase):
    def ready(self):
        gate = LiftCompletion()
        gate.docking('current-run', 'DONE', True)
        self.assertTrue(gate.command(.1, 10.0))
        return gate

    def finish(self, gate):
        for stamp in (10.1, 10.2, 10.31):
            gate.feedback(.1, stamp, stamp)

    def test_insertion_alone_does_not_mean_lifted(self):
        gate = LiftCompletion()
        gate.docking('r', 'DONE', True)
        self.finish(gate)
        self.assertFalse(gate.lifted)

    def test_lift_command_requires_completed_insertion(self):
        gate = LiftCompletion()
        gate.docking('r', 'ALIGN', False)
        self.assertFalse(gate.command(.1, 10.0))

    def test_lifted_needs_stable_joint_feedback_without_marker(self):
        gate = self.ready()
        self.assertFalse(gate.lifted)
        self.finish(gate)
        self.assertTrue(gate.lifted)
        self.assertEqual(gate.status()['state'], 'LIFTED')
        self.assertFalse(gate.status()['pallet_retention_verified'])

    def test_disabled_after_done_allows_manual_lift(self):
        gate = LiftCompletion()
        gate.docking('r', 'DONE', True)
        gate.docking('', 'DISABLED', False)
        self.assertTrue(gate.command(.1, 10.0))
        self.finish(gate)
        self.assertTrue(gate.lifted)

    def test_old_or_duplicate_feedback_cannot_complete(self):
        gate = self.ready()
        for _ in range(10):
            gate.feedback(.1, 9.9, 10.0)
        self.assertFalse(gate.lifted)

    def test_stale_future_nonfinite_and_off_target_do_not_complete(self):
        for position, stamp, now in ((.1, 10.1, 11.0), (.1, 11.0, 10.1),
                                     (math.nan, 10.1, 10.1), (.07, 10.1, 10.1)):
            gate = self.ready()
            gate.feedback(position, stamp, now)
            self.assertFalse(gate.lifted)
            self.assertIsNone(gate.at_target_since)

    def test_lowering_or_new_run_resets_lift_result(self):
        for reset in ('lower', 'new_run', 'failure', 'stale'):
            gate = self.ready()
            self.finish(gate)
            if reset == 'lower': gate.command(0.0, 11.0)
            elif reset == 'new_run': gate.docking('next-run', 'ALIGN', False)
            elif reset == 'failure': gate.docking('current-run', 'FAILED', False)
            else: gate.stale()
            self.assertFalse(gate.lifted)

    def test_default_launch_has_no_visual_pickup_gate(self):
        launch = (ROOT/'launch/vision.launch.py').read_text()
        self.assertIn("executable='lift_completion.py'", launch)
        self.assertNotIn("executable='pickup_verifier.py'", launch)
        node = (ROOT/'tools/lift_completion.py').read_text()
        self.assertIn("'/task/lifted'", node)
        self.assertNotIn("'/task/pickup_ok'", node)


class TaskManagerTests(unittest.TestCase):
    def setUp(self):
        # Execute the actual state-machine class with a clock double, without
        # importing ROS message libraries on the development Mac.
        source = ROOT.parent/'group17_task_manager/group17_task_manager/task_manager.py'
        tree = ast.parse(source.read_text())
        selected = [n for n in tree.body if isinstance(n, (ast.Assign, ast.ClassDef))]
        self.ns = {'Node': object, 'math': math, 'time': time}
        exec(compile(ast.Module(body=selected, type_ignores=[]), str(source), 'exec'), self.ns)
        self.node = object.__new__(self.ns['TaskManager'])
        self.now = 10.4
        self.node.get_clock = lambda: types.SimpleNamespace(now=lambda: types.SimpleNamespace(nanoseconds=int(self.now*1e9)))
        self.node.p = lambda key: {'lift_joint': 'fork_lift_joint', 'lift_height': .1,
                                   'lift_tolerance': .005, 'mock_fail_stage': ''}[key]
        self.node.state = 'LIFT'
        self.node.state_start = types.SimpleNamespace(nanoseconds=10_000_000_000)
        self.node.lift_position = self.node.lift_stamp = None
        self.node.lift_wall = -math.inf
        self.node.lift_at_target_since = None

    def feedback(self, stamp, position=.1):
        self.now = stamp
        msg = types.SimpleNamespace(name=['fork_lift_joint'], position=[position],
              header=types.SimpleNamespace(stamp=types.SimpleNamespace(
                  sec=int(stamp), nanosec=int((stamp%1)*1e9))))
        self.node.on_joint_states(msg)

    def test_default_sequence_finishes_at_lifted_without_pickup_ok(self):
        self.assertEqual(self.ns['SEQUENCE'][-1], 'LIFT')
        self.assertNotIn('/task/pickup_ok', self.ns['INPUT_TOPICS'].values())
        self.assertEqual(self.ns['LIFTED'], 'LIFTED')

    def test_joint_feedback_must_follow_command_and_remain_fresh(self):
        self.feedback(9.9)
        self.assertFalse(self.node.stage_complete(0.0))
        for stamp in (10.1, 10.2, 10.32): self.feedback(stamp)
        self.assertTrue(self.node.stage_complete(.4))
        self.now = 12.0
        self.assertFalse(self.node.stage_complete(2.0))


if __name__ == '__main__':
    unittest.main()
