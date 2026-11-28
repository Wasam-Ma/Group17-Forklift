"""One explicitly started docking -> lift -> transport-request transaction."""
import math


class PickupHandoff:
    def __init__(self, height=0.10):
        if not math.isfinite(height) or not 0.02 < height <= 0.4:
            raise ValueError('lift height must be in (0.02, 0.4] m')
        self.height = height
        self.state = 'IDLE'
        self.run_id = ''
        self.previous_run = ''
        self.inserted = False
        self.pickup_complete = False
        self.inserted_pallet_in_base = None
        self.reason = ''
        self.command_stamp = None
        self.last_stamp = None
        self.settled_since = None
        self.position = None

    def start(self, previous_run=''):
        if self.state != 'IDLE':
            return False
        self.previous_run = previous_run
        self.state = 'RELEASING_NAVIGATION'
        return True

    def fail(self, reason):
        self.state, self.reason = 'FAILED', reason

    def acknowledged(self, operation, success):
        transitions = {
            'release_navigation': ('RELEASING_NAVIGATION', 'ENABLING_DOCKING'),
            'enable_docking': ('ENABLING_DOCKING', 'DOCKING'),
            'disable_docking': ('STOPPING_DOCKING', 'COMMAND_LIFT'),
        }
        before, after = transitions[operation]
        if self.state != before:
            return
        if not success:
            self.fail(operation + '_rejected')
        else:
            self.state = after

    def docking(self, value):
        if self.state != 'DOCKING':
            return
        run = value.get('run_id')
        if not isinstance(run, str) or not run or run == self.previous_run:
            return
        if not self.run_id:
            # Must witness this new run active; a cached DONE cannot trigger lift.
            if value.get('state') not in ('ALIGN', 'INSERT'):
                return
            self.run_id = run
        if run != self.run_id:
            self.fail('docking_run_changed')
        elif value.get('state') == 'FAILED':
            self.fail('docking_failed: ' + str(value.get('reason', '')))
        elif value.get('state') == 'DONE' and value.get('inserted') is True:
            if value.get('fusion_health_problem') or value.get('odometry_fault'):
                self.fail('unhealthy_insertion_feedback')
            else:
                control = value.get('control')
                estimate = control.get('inserted_pallet_in_base') if isinstance(control, dict) else None
                if (isinstance(estimate, (tuple, list)) and len(estimate) == 3
                        and all(isinstance(v, (int, float)) and math.isfinite(v) for v in estimate)):
                    self.inserted_pallet_in_base = tuple(estimate)
                self.inserted = True
                self.state = 'STOPPING_DOCKING'

    def commanded(self, stamp):
        if self.state == 'COMMAND_LIFT':
            self.command_stamp = stamp
            self.state = 'LIFTING'

    def feedback(self, position, stamp, now):
        if self.state not in ('LIFTING', 'TRANSPORT_REQUESTED'):
            return
        if (not all(math.isfinite(x) for x in (position, stamp, now))
                or stamp <= 0 or not -0.05 <= now-stamp <= 0.5
                or (self.last_stamp is not None and stamp <= self.last_stamp)):
            self.settled_since = None
            return
        self.last_stamp, self.position = stamp, position
        if stamp <= self.command_stamp or abs(position-self.height) > 0.005:
            self.settled_since = None
            if self.state == 'TRANSPORT_REQUESTED':
                self.fail('lift_left_target_before_transport_acceptance')
            return
        if self.settled_since is None:
            self.settled_since = stamp
        if stamp-self.settled_since >= 0.2:
            self.pickup_complete = True
            self.state = 'TRANSPORT_REQUESTED'

    def transport_status(self, value):
        if not self.run_id or value.get('run_id') != self.run_id:
            return
        if self.state == 'LOWERED_WAITING_WITHDRAWAL' and value.get('state') == 'COMPLETE':
            self.state = 'COMPLETE'
            return
        if self.state not in ('TRANSPORT_REQUESTED', 'AT_B_RELEASED', 'LOWERING', 'LOWERED_WAITING_WITHDRAWAL'):
            return
        if value.get('state') == 'FAILED':
            self.fail('transport_failed: ' + str(value.get('reason', '')))
        elif self.state == 'TRANSPORT_REQUESTED' and value.get('state') == 'ARRIVED_RELEASED' and value.get('arrived_and_released') is True:
            self.state = 'AT_B_RELEASED'

    def lower_commanded(self, stamp):
        if self.state == 'AT_B_RELEASED':
            self.command_stamp, self.settled_since = stamp, None
            self.state = 'LOWERING'

    def lower_feedback(self, position, stamp, now):
        if self.state != 'LOWERING':
            return
        if (not all(math.isfinite(x) for x in (position, stamp, now))
                or stamp <= self.command_stamp or not -0.05 <= now-stamp <= 0.5
                or (self.last_stamp is not None and stamp <= self.last_stamp)):
            return
        if self.last_stamp is not None and stamp - self.last_stamp > 0.5:
            self.settled_since = None
        self.last_stamp, self.position = stamp, position
        if abs(position) > 0.005:
            self.settled_since = None
            return
        if self.settled_since is None:
            self.settled_since = stamp
        if stamp - self.settled_since >= 0.2:
            self.state = 'LOWERED_WAITING_WITHDRAWAL'

    def request(self):
        return dict(run_id=self.run_id, ready=self.state == 'TRANSPORT_REQUESTED',
                    state=self.state, reason=self.reason, inserted=self.inserted,
                    pickup_complete=self.pickup_complete,
                    carried_pallet_in_base=self.inserted_pallet_in_base if self.pickup_complete else None,
                    lifted=self.state == 'TRANSPORT_REQUESTED',
                    lift_target_m=self.height, joint_position_m=self.position,
                    required_footprint_profile='loaded', destination='B',
                    goal_pose=None, frame_id=None,
                    scope='insertion_and_lift_action_completion',
                    pallet_retention_verified=False,
                    navigation_started=False)
