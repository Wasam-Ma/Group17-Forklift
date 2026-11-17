import unittest
from group17_task_manager.pickup_handoff_core import PickupHandoff


class HandoffTests(unittest.TestCase):
    def docking(self):
        c = PickupHandoff()
        self.assertTrue(c.start('old'))
        c.acknowledged('release_navigation', True)
        c.acknowledged('enable_docking', True)
        return c

    def done(self):
        c = self.docking()
        c.docking(dict(run_id='new', state='ALIGN'))
        c.docking(dict(run_id='new', state='DONE', inserted=True))
        return c

    def lifting(self):
        c = self.done()
        c.acknowledged('disable_docking', True)
        c.commanded(10.0)
        return c

    def test_requires_release_ack(self):
        c = PickupHandoff(); c.start()
        c.acknowledged('enable_docking', True)
        self.assertEqual(c.state, 'RELEASING_NAVIGATION')
        c.acknowledged('release_navigation', False)
        self.assertEqual(c.state, 'FAILED')

    def test_old_and_unwitnessed_done_ignored(self):
        c = self.docking()
        for run in ('old', 'new'):
            c.docking(dict(run_id=run, state='DONE', inserted=True))
        self.assertEqual(c.state, 'DOCKING')
        self.assertFalse(c.request()['inserted'])

    def test_done_requires_inserted_and_healthy(self):
        c = self.docking()
        c.docking(dict(run_id='new', state='ALIGN'))
        c.docking(dict(run_id='new', state='DONE', inserted=False))
        self.assertEqual(c.state, 'DOCKING')
        c.docking(dict(run_id='new', state='DONE', inserted=True, fusion_health_problem='fault'))
        self.assertEqual(c.state, 'FAILED')

    def test_disable_ack_before_lift(self):
        c = self.done(); c.commanded(10)
        self.assertEqual(c.state, 'STOPPING_DOCKING')
        c.acknowledged('disable_docking', False)
        self.assertEqual(c.state, 'FAILED')

    def test_real_postcommand_settled_feedback(self):
        c = self.lifting()
        c.feedback(.1, 9.9, 10.0)
        c.feedback(.1, 10.1, 10.1)
        self.assertEqual(c.state, 'LIFTING')
        c.feedback(.1, 10.35, 10.35)
        self.assertTrue(c.request()['ready'])
        self.assertFalse(c.request()['pallet_retention_verified'])
        self.assertIsNone(c.request()['goal_pose'])
        self.assertFalse(c.request()['navigation_started'])

    def test_out_of_order_resets_settle(self):
        c = self.lifting()
        c.feedback(.1, 10.1, 10.1)
        c.feedback(.1, 10.0, 10.2)
        c.feedback(.1, 10.3, 10.3)
        self.assertEqual(c.state, 'LIFTING')

    def test_wrong_height_no_success(self):
        c = self.lifting()
        for stamp in (10.1, 10.4, 10.7):
            c.feedback(.05, stamp, stamp)
        self.assertFalse(c.request()['ready'])

    def test_cancel_late_response_never_restarts(self):
        c = self.docking(); c.fail('cancelled')
        c.acknowledged('enable_docking', True)
        c.docking(dict(run_id='new', state='DONE', inserted=True))
        self.assertEqual(c.state, 'FAILED')
        self.assertFalse(c.start())

    def test_run_change_fails(self):
        c = self.docking(); c.docking(dict(run_id='a', state='ALIGN'))
        c.docking(dict(run_id='b', state='ALIGN'))
        self.assertEqual(c.state, 'FAILED')

    def test_dropped_lift_revokes_request(self):
        c = self.lifting()
        c.feedback(.1, 10.1, 10.1); c.feedback(.1, 10.4, 10.4)
        c.feedback(.02, 10.5, 10.5)
        self.assertFalse(c.request()['ready'])

    def test_invalid_height(self):
        for h in (0, .5, float('nan')):
            with self.assertRaises(ValueError): PickupHandoff(h)


if __name__ == '__main__':
    unittest.main()
