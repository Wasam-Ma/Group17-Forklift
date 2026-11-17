#!/usr/bin/env python3
"""Report LIFTED from existing joint feedback after insertion and a lift command."""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String
from trajectory_msgs.msg import JointTrajectory
from lift_completion_core import LiftCompletion


class LiftCompletionNode(Node):
    def __init__(self):
        super().__init__('lift_completion')
        self.core = LiftCompletion()
        self.joint_wall = -math.inf
        self.last_clock = 0.0
        self.clock_seen = time.monotonic()
        self.result = self.create_publisher(Bool, '/task/lifted', 10)
        self.status_pub = self.create_publisher(String, '/lift/status', 10)
        self.create_subscription(String, '/docking/status', self.docking, 10)
        self.create_subscription(JointTrajectory, '/lift_controller/joint_trajectory', self.command, 10)
        self.create_subscription(JointState, '/joint_states', self.feedback, qos_profile_sensor_data)
        self.create_timer(0.1, self.tick)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def docking(self, msg):
        try:
            value = json.loads(msg.data)
            self.core.docking(value['run_id'], value['state'], value['inserted'])
        except (ValueError, KeyError, TypeError):
            return

    def command(self, msg):
        if 'fork_lift_joint' not in msg.joint_names or not msg.points:
            return
        i = msg.joint_names.index('fork_lift_joint')
        point = msg.points[-1]
        if i < len(point.positions):
            self.core.command(float(point.positions[i]), self.now())

    def feedback(self, msg):
        if 'fork_lift_joint' not in msg.name:
            return
        i = msg.name.index('fork_lift_joint')
        if i < len(msg.position):
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
            self.core.feedback(float(msg.position[i]), stamp, self.now())
            self.joint_wall = time.monotonic()

    def tick(self):
        now, wall = self.now(), time.monotonic()
        if now < self.last_clock:
            self.core = LiftCompletion()
        if now != self.last_clock:
            self.clock_seen = wall
        self.last_clock = now
        if (wall - self.joint_wall > 0.75 or wall - self.clock_seen > 0.75
                or now <= 0 or self.core.last_stamp is None
                or not -0.05 <= now - self.core.last_stamp <= 0.5):
            self.core.stale()
        self.result.publish(Bool(data=bool(self.core.lifted)))
        self.status_pub.publish(String(data=json.dumps(self.core.status())))


def main(args=None):
    rclpy.init(args=args)
    node = LiftCompletionNode()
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
