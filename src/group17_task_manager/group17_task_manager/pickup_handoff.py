"""Explicit docking/lift sequencer. Emits a request, never an unreviewed B goal."""
import json
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import SetBool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from .pickup_handoff_core import PickupHandoff


class PickupHandoffNode(Node):
    def __init__(self):
        super().__init__('pickup_handoff')
        for name, value in dict(lift_height=0.10, docking_timeout=120.0,
                                lift_timeout=20.0, service_timeout=10.0).items():
            self.declare_parameter(name, value)
        self.core = PickupHandoff(self.get_parameter('lift_height').value)
        for name in ('docking_timeout', 'lift_timeout', 'service_timeout'):
            value = self.get_parameter(name).value
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be positive')
        self.docking_status = None
        self.docking_wall = -math.inf
        self.joint_wall = -math.inf
        self.clock_wall = time.monotonic()
        self.last_clock = 0.0
        self.state_wall = time.monotonic()
        self.observed_state = 'IDLE'
        self.pending = None
        self.failure_sent = False
        self.cleanup = []
        self.cleanup_wall = -math.inf
        self.nav = self.create_client(SetBool, '/mdp/follower/set_control')
        self.dock = self.create_client(SetBool, '/docking/set_enabled')
        self.status_pub = self.create_publisher(String, '/task/pickup_handoff_status', 10)
        self.state_pub = self.create_publisher(String, '/task/state', 10)
        self.request_pub = self.create_publisher(String, '/task/transport_request', 10)
        self.lift_pub = self.create_publisher(JointTrajectory, '/lift_controller/joint_trajectory', 10)
        self.stop_pub = self.create_publisher(TwistStamped, '/drive_controller/cmd_vel', 10)
        self.create_service(SetBool, '/task/pickup_handoff/set_enabled', self.enable)
        self.create_subscription(String, '/docking/status', self.docking, 10)
        self.create_subscription(JointState, '/joint_states', self.feedback, qos_profile_sensor_data)
        self.create_timer(0.05, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now(self):
        return self.get_clock().now().nanoseconds/1e9

    def enable(self, request, response):
        if not request.data:
            self.core.fail('operator_cancelled')
            response.success, response.message = True, 'Cancelled; releasing controllers; no automatic retry'
            return response
        value = self.docking_status
        if (self.now() <= 0 or time.monotonic()-self.clock_wall > 0.75
                or time.monotonic()-self.docking_wall > 0.75 or value is None
                or value.get('state') != 'DISABLED'
                or value.get('fusion_health_problem') or value.get('odometry_fault')):
            response.success = False
            response.message = 'Need advancing clock and fresh, healthy DISABLED docking status'
        else:
            response.success = self.core.start(value.get('run_id', ''))
            response.message = 'Started' if response.success else 'Already used; restart this node for a new run'
        return response

    def docking(self, msg):
        try:
            value = json.loads(msg.data)
            if not isinstance(value, dict):
                return
        except (ValueError, TypeError):
            return
        self.docking_status, self.docking_wall = value, time.monotonic()
        self.core.docking(value)

    def feedback(self, msg):
        if 'fork_lift_joint' not in msg.name:
            return
        i = msg.name.index('fork_lift_joint')
        if i < len(msg.position):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec/1e9
            self.core.feedback(float(msg.position[i]), stamp, self.now())
            # Wall freshness alone cannot make an old measurement valid.
            self.joint_wall = time.monotonic()

    def call(self, client, operation, enabled):
        if self.pending is not None or not client.service_is_ready():
            return
        future = client.call_async(SetBool.Request(data=enabled))
        self.pending = (future, operation, time.monotonic())

    def stop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        self.stop_pub.publish(msg)

    def tick(self):
        now, wall = self.now(), time.monotonic()
        active = self.core.state not in ('IDLE', 'FAILED')
        if now < self.last_clock and active:
            self.core.fail('clock_reset')
        if now != self.last_clock:
            self.clock_wall = wall
        self.last_clock = now
        if active and (now <= 0 or wall-self.clock_wall > 0.75):
            self.core.fail('clock_stalled')
        if self.pending:
            future, operation, sent = self.pending
            if future.done():
                self.pending = None
                try:
                    self.core.acknowledged(operation, future.result().success)
                except Exception:
                    self.core.fail(operation + '_service_error')
            elif wall-sent > self.get_parameter('service_timeout').value:
                self.core.fail(operation + '_service_timeout')
        state = self.core.state
        if state != self.observed_state:
            self.observed_state, self.state_wall = state, wall
            self.get_logger().info('Pickup handoff: ' + state)
        budget = (self.get_parameter('docking_timeout').value if state == 'DOCKING'
                  else self.get_parameter('lift_timeout').value if state == 'LIFTING'
                  else self.get_parameter('service_timeout').value)
        if state not in ('IDLE', 'FAILED', 'TRANSPORT_REQUESTED') and wall-self.state_wall > budget:
            self.core.fail(state.lower() + '_timeout')
        if state == 'DOCKING' and wall-self.docking_wall > 0.75:
            self.core.fail('docking_status_stale')
        if state in ('LIFTING', 'TRANSPORT_REQUESTED'):
            stamp = self.core.last_stamp
            if ((wall-self.state_wall > 0.75 and wall-self.joint_wall > 0.75)
                    or (stamp is not None and not -0.05 <= now-stamp <= 0.5)):
                self.core.fail('lift_feedback_stale')
        state = self.core.state
        if state == 'RELEASING_NAVIGATION':
            self.call(self.nav, 'release_navigation', False)
        elif state == 'ENABLING_DOCKING':
            self.call(self.dock, 'enable_docking', True)
        elif state == 'STOPPING_DOCKING':
            self.call(self.dock, 'disable_docking', False)
        elif state == 'COMMAND_LIFT':
            if self.lift_pub.get_subscription_count():
                trajectory = JointTrajectory()
                trajectory.joint_names = ['fork_lift_joint']
                point = JointTrajectoryPoint()
                point.positions = [self.core.height]
                point.time_from_start.sec = 3
                trajectory.points = [point]
                self.core.commanded(now)
                self.lift_pub.publish(trajectory)
        if state == 'FAILED':
            self.stop()
            # Independent cleanup futures cover pending/late activation replies.
            self.cleanup = [f for f in self.cleanup if not f.done()]
            if not self.cleanup and wall-self.cleanup_wall >= 0.5:
                self.cleanup_wall = wall
                for client in (self.nav, self.dock):
                    if client.service_is_ready():
                        self.cleanup.append(client.call_async(SetBool.Request(data=False)))
            if not self.failure_sent:
                self.get_logger().error(self.core.reason)
                self.failure_sent = True
        # Existing follower treats every non-NAVIGATE state as a release request.
        # No other task manager may run concurrently.
        if self.core.state != 'IDLE':
            self.state_pub.publish(String(data='DOCK' if self.core.state == 'DOCKING'
                                          else 'LIFT' if self.core.state == 'LIFTING'
                                          else 'TIMEOUT' if self.core.state == 'FAILED'
                                          else self.core.state))
        value = self.core.request()
        self.status_pub.publish(String(data=json.dumps(value)))
        self.request_pub.publish(String(data=json.dumps(value)))


def main(args=None):
    rclpy.init(args=args)
    node = PickupHandoffNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.core.fail('node_shutdown')
        node.stop()
        for client in (node.nav, node.dock):
            if client.service_is_ready():
                future = client.call_async(SetBool.Request(data=False))
                rclpy.spin_until_future_complete(node, future, timeout_sec=1.0)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
