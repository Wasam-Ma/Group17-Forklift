"""Group 17 task manager - first runnable version (W7).

Sequence:
    NAVIGATE -> DOCK -> CONFIRM_INSERTION -> LIFT -> LIFTED

If any stage exceeds its timeout the node enters TIMEOUT: it publishes zero
velocity on /drive_controller/cmd_vel (forklift stops), reports the failure
on /task/failure and aborts the mission.

REAL interfaces (names from docs/INTERFACES.md):
    /lift_controller/joint_trajectory  trajectory_msgs/JointTrajectory  publish
    /joint_states                      sensor_msgs/JointState           subscribe (lift feedback)
    /drive_controller/cmd_vel          geometry_msgs/TwistStamped       publish (stop command)

MOCKED inputs (std_msgs/Bool, true = stage finished). With mock_inputs:=true
the node generates them itself after mock_delay seconds and logs "[MOCK]".
A real module can publish the same topic at any time instead.
    /task/navigation_done   [MOCK] until the MDP planner + path follower (PR #1)
    /task/docking_done      [MOCK] until the docking controller
    /task/insertion_ok      [MOCK] until docking/vision insertion check

Outputs:
    /task/state    std_msgs/String  current state, published on every change
    /task/failure  std_msgs/String  reason, published on timeout
"""

import math
import time
import rclpy
from builtin_interfaces.msg import Duration as DurationMsg
from geometry_msgs.msg import TwistStamped
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

IDLE = 'IDLE'
NAVIGATE = 'NAVIGATE'
DOCK = 'DOCK'
CONFIRM_INSERTION = 'CONFIRM_INSERTION'
LIFT = 'LIFT'
LIFTED = 'LIFTED'
TIMEOUT = 'TIMEOUT'

SEQUENCE = [NAVIGATE, DOCK, CONFIRM_INSERTION, LIFT]

# Stages that wait for a Bool input topic (LIFT uses real /joint_states feedback).
INPUT_TOPICS = {
    NAVIGATE: '/task/navigation_done',
    DOCK: '/task/docking_done',
    CONFIRM_INSERTION: '/task/insertion_ok',
}

# Seconds allowed per stage before TIMEOUT.
DEFAULT_TIMEOUTS = {
    NAVIGATE: 120.0,
    DOCK: 60.0,
    CONFIRM_INSERTION: 10.0,
    LIFT: 15.0,
}


class TaskManager(Node):

    def __init__(self):
        super().__init__('task_manager')

        self.declare_parameter('mock_inputs', False)
        self.declare_parameter('mock_delay', 2.0)
        # Stage whose mocked input is never sent, to demonstrate a timeout
        # (e.g. DOCK). Empty string = no forced failure.
        self.declare_parameter('mock_fail_stage', '')
        self.declare_parameter('lift_joint', 'fork_lift_joint')
        self.declare_parameter('lift_height', 0.10)      # m above lowest position
        self.declare_parameter('lift_move_time', 3.0)    # s for the trajectory
        self.declare_parameter('lift_tolerance', 0.01)   # m
        self.declare_parameter('base_frame', 'base_footprint')
        for stage, seconds in DEFAULT_TIMEOUTS.items():
            self.declare_parameter('timeout_' + stage.lower(), seconds)

        self.state = IDLE
        self.state_start = None
        self.inputs = {stage: False for stage in INPUT_TOPICS}
        self.lift_position = None
        self.lift_stamp = None
        self.lift_wall = -math.inf
        self.lift_at_target_since = None

        self.state_pub = self.create_publisher(String, '/task/state', 10)
        self.failure_pub = self.create_publisher(String, '/task/failure', 10)
        self.cmd_pub = self.create_publisher(
            TwistStamped, '/drive_controller/cmd_vel', 10)
        self.lift_pub = self.create_publisher(
            JointTrajectory, '/lift_controller/joint_trajectory', 10)

        self.create_subscription(JointState, '/joint_states', self.on_joint_states, 10)
        for stage, topic in INPUT_TOPICS.items():
            self.create_subscription(
                Bool, topic, lambda msg, s=stage: self.on_input(s, msg), 10)

        if self.p('mock_inputs'):
            fail = self.p('mock_fail_stage') or 'none'
            self.get_logger().warning(
                f'[MOCK] mock_inputs=true: navigation, docking and insertion '
                f'inputs are simulated; lift feedback remains real. Forced failure stage: {fail}')

        self.timer = self.create_timer(0.1, self.step)

    # ------------------------------------------------------------------ helpers
    def p(self, name):
        return self.get_parameter(name).value

    def elapsed(self):
        return (self.get_clock().now() - self.state_start).nanoseconds / 1e9

    # ---------------------------------------------------------------- callbacks
    def on_input(self, stage, msg):
        if msg.data and self.state == stage:
            self.inputs[stage] = True

    def on_joint_states(self, msg):
        joint = self.p('lift_joint')
        if joint in msg.name:
            idx = msg.name.index(joint)
            if idx < len(msg.position):
                position = float(msg.position[idx])
                stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
                now = self.get_clock().now().nanoseconds / 1e9
                if (not math.isfinite(position) or stamp <= 0
                        or not -0.05 <= now-stamp <= 0.5
                        or (self.lift_stamp is not None and stamp <= self.lift_stamp)):
                    self.lift_at_target_since = None
                    return
                self.lift_position, self.lift_stamp = position, stamp
                self.lift_wall = time.monotonic()
                if self.state == LIFT and stamp > self.state_start.nanoseconds / 1e9:
                    if abs(position-self.p('lift_height')) <= self.p('lift_tolerance'):
                        if self.lift_at_target_since is None:
                            self.lift_at_target_since = stamp
                    else:
                        self.lift_at_target_since = None

    # ------------------------------------------------------------ state machine
    def step(self):
        if self.get_clock().now().nanoseconds == 0:
            return  # waiting for /clock when use_sim_time is true

        if self.state == IDLE:
            self.enter(SEQUENCE[0])
            return
        if self.state == LIFTED:
            return
        if self.state == TIMEOUT:
            self.publish_stop()  # keep holding the forklift still
            return

        elapsed = self.elapsed()
        if self.stage_complete(elapsed):
            idx = SEQUENCE.index(self.state)
            self.enter(SEQUENCE[idx + 1] if idx + 1 < len(SEQUENCE) else LIFTED)
        elif elapsed > self.p('timeout_' + self.state.lower()):
            self.on_timeout(elapsed)

    def stage_complete(self, elapsed):
        if self.state == LIFT:
            if self.p('mock_fail_stage') == LIFT:
                return False  # [MOCK] forced lift timeout
            now = self.get_clock().now().nanoseconds / 1e9
            if (self.lift_position is None or self.lift_stamp is None
                    or time.monotonic()-self.lift_wall > 0.75
                    or not -0.05 <= now-self.lift_stamp <= 0.5):
                self.lift_at_target_since = None
                return False
            return (self.lift_at_target_since is not None
                    and self.lift_stamp-self.lift_at_target_since >= 0.2
                    and abs(self.lift_position-self.p('lift_height')) <= self.p('lift_tolerance'))

        if (self.p('mock_inputs') and elapsed >= self.p('mock_delay')
                and self.state != self.p('mock_fail_stage')
                and not self.inputs[self.state]):
            self.get_logger().info(f'[MOCK] {INPUT_TOPICS[self.state]} = true')
            self.inputs[self.state] = True

        return self.inputs[self.state]

    def enter(self, new_state):
        old = self.state
        self.state = new_state
        self.state_start = self.get_clock().now()
        if new_state in self.inputs:
            self.inputs[new_state] = False  # ignore stale inputs

        self.state_pub.publish(String(data=new_state))
        self.get_logger().info(f'STATE {old} -> {new_state}')

        if new_state == LIFT:
            self.lift_at_target_since = None
            self.send_lift_command()
        elif new_state == LIFTED:
            self.publish_stop()
            self.get_logger().info('LIFTED: insertion completed and lift joint reached target; pallet retention not independently verified')

    def on_timeout(self, elapsed):
        stage = self.state
        reason = f'timeout in {stage} after {elapsed:.1f} s'
        self.get_logger().error(f'{reason} -> stopping forklift, mission aborted')
        self.failure_pub.publish(String(data=reason))
        self.enter(TIMEOUT)
        self.publish_stop()

    # ----------------------------------------------------------------- outputs
    def send_lift_command(self):
        height = float(self.p('lift_height'))
        move_time = float(self.p('lift_move_time'))
        point = JointTrajectoryPoint()
        point.positions = [height]
        point.time_from_start = DurationMsg(
            sec=int(move_time), nanosec=int((move_time % 1.0) * 1e9))
        traj = JointTrajectory()
        traj.joint_names = [self.p('lift_joint')]
        traj.points = [point]
        self.lift_pub.publish(traj)
        self.get_logger().info(f'Lift command sent: {height:.3f} m in {move_time:.1f} s')

    def publish_stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.p('base_frame')
        self.cmd_pub.publish(msg)  # all velocities default to zero


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

