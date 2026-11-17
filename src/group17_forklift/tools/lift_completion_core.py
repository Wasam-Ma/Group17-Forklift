"""Insertion + commanded lift completion; no claim about pallet retention."""
import math


class LiftCompletion:
    def __init__(self, tolerance=0.005, settle_time=0.2):
        self.tolerance, self.settle_time = tolerance, settle_time
        self.run_id = ''
        self.inserted = False
        self.target = None
        self.lifted = False
        self.command_stamp = None
        self.last_stamp = None
        self.at_target_since = None
        self.last_position = None

    def docking(self, run_id, state, inserted):
        # DISABLED after a completed run releases driving control. It does not
        # erase insertion, because the operator may then issue the lift command.
        if run_id and run_id != self.run_id:
            self.__init__(self.tolerance, self.settle_time)
            self.run_id = run_id
        if state == 'FAILED':
            self.inserted = self.lifted = False
            self.target = None
        elif run_id and state == 'DONE' and inserted is True:
            self.inserted = True

    def command(self, target, stamp):
        if not all(math.isfinite(x) for x in (target, stamp)):
            return False
        if target <= 0.02:  # lowering resets this lift result
            self.target = None
            self.lifted = False
            self.at_target_since = None
            return False
        if not self.inserted or not 0.02 < target <= 0.40:
            return False
        self.target, self.command_stamp = target, stamp
        self.at_target_since, self.lifted = None, False
        return True

    def feedback(self, position, stamp, now):
        if not all(math.isfinite(x) for x in (position, stamp, now)):
            self.at_target_since = None
            return
        # Ignore out-of-order/duplicate or old/future samples. Require feedback
        # generated after the command, not a cached joint position.
        if (stamp <= 0 or not -0.05 <= now - stamp <= 0.5
                or (self.last_stamp is not None and stamp <= self.last_stamp)):
            self.at_target_since = None
            return
        self.last_position, self.last_stamp = position, stamp
        if position <= 0.02 and self.lifted:
            self.lifted, self.target = False, None
        if self.target is None or stamp <= self.command_stamp:
            return
        if abs(position - self.target) > self.tolerance:
            self.at_target_since = None
            self.lifted = False
            return
        if self.at_target_since is None:
            self.at_target_since = stamp
        if stamp - self.at_target_since >= self.settle_time:
            self.lifted = True

    def stale(self):
        self.at_target_since = None
        self.lifted = False

    def status(self):
        return {'run_id': self.run_id,
                'state': 'LIFTED' if self.lifted else
                         'LIFTING' if self.target is not None else
                         'INSERTED' if self.inserted else 'WAITING_FOR_INSERTION',
                'inserted': self.inserted, 'lifted': self.lifted,
                'target_m': self.target, 'joint_position_m': self.last_position,
                'scope': 'insertion_and_lift_action_completion',
                'pallet_retention_verified': False}
