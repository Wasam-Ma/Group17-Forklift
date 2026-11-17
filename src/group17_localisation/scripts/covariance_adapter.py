#!/usr/bin/env python3
"""Validate sensor inputs and gate the local wheel/IMU estimate for docking.

The EKF prediction is not a sensor-health heartbeat. After READY, losing any
input locks the guarded output until this pipeline is restarted while stopped.
Valid sensor inputs keep feeding the EKF even while the guarded output is locked.
This node never publishes TF or velocity commands.
"""
import copy
import json
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from fusion_checks import FusionGate, SensorInputGuard, checked_covariance, ClockArrivalQueue


def finite(values):
    return all(math.isfinite(value) for value in values)


def pose_values(message):
    p = message.pose.pose.position
    q = message.pose.pose.orientation
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    if not finite(values) or sum(v*v for v in values[3:]) < 1e-12:
        raise ValueError('invalid_pose_or_quaternion')


def twist_values(message):
    linear, angular = message.twist.twist.linear, message.twist.twist.angular
    if not finite((linear.x, linear.y, linear.z, angular.x, angular.y, angular.z)):
        raise ValueError('nonfinite_twist')


def require_covariance(values, indices):
    # No invented covariance on EKF output. Relevant state variances must exist.
    if (len(values) != 36 or not finite(values)
            or any(values[i] < 0 for i in (0, 7, 14, 21, 28, 35))
            or any(values[i] <= 0 for i in indices)):
        raise ValueError('invalid_filter_covariance')


class CovarianceAdapter(Node):
    def __init__(self):
        super().__init__('covariance_adapter')
        defaults = {
            'wheel_topic': '/drive_controller/odom',
            'imu_topic': '/imu',
            'input_timeout': 0.35,
            'wall_timeout': 0.35,
            'warmup': 0.5,
            'assumed_wheel_velocity_variance': 0.0025,
            'assumed_imu_yaw_rate_variance': 0.0004,
        }
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.gate = FusionGate(timeout=self.p('input_timeout'), warmup=self.p('warmup'),
                               wall_timeout=self.p('wall_timeout'))
        self.input_guard = SensorInputGuard(timeout=self.p('input_timeout'))
        self.previous_status = None
        self.clock_queue = ClockArrivalQueue()
        self.clock_queue_fault = None
        self.odom_pub = self.create_publisher(Odometry, '/localisation/odom', 10)
        self.imu_pub = self.create_publisher(Imu, '/localisation/imu', qos_profile_sensor_data)
        self.filtered_pub = self.create_publisher(Odometry, '/localisation/odometry/filtered', 10)
        self.status_pub = self.create_publisher(String, '/localisation/fusion_status', 10)
        self.create_subscription(Odometry, self.p('wheel_topic'), self.odom_callback, qos_profile_sensor_data)
        self.create_subscription(Imu, self.p('imu_topic'), self.imu_callback, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/localisation/ekf_prediction', self.filtered_callback, qos_profile_sensor_data)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=self.steady)

    def p(self, name):
        return self.get_parameter(name).value

    def observe(self, source, message):
        stamp = message.header.stamp
        return self.gate.observe(source, stamp.sec*10**9+stamp.nanosec,
                                 time.monotonic(), self.get_clock().now().nanoseconds)

    def accept_sensor_input(self, source, message):
        stamp = message.header.stamp
        stamp_ns = stamp.sec*10**9 + stamp.nanosec
        wall, ros_ns = time.monotonic(), self.get_clock().now().nanoseconds
        # The output gate may latch here because any source timed out. That
        # must not suppress this valid measurement on its way into the EKF.
        self.gate.observe(source, stamp_ns, wall, ros_ns)
        return self.input_guard.accept(source, stamp_ns, wall, ros_ns)

    def defer_for_clock(self, source, message):
        stamp = message.header.stamp.sec*10**9+message.header.stamp.nanosec
        ros = self.get_clock().now().nanoseconds
        result = self.clock_queue.offer(source,message,stamp,ros,time.monotonic())
        if result not in ('direct','queued'):
            self.clock_queue_fault = dict(source=source,stamp_ns=stamp,observed_ros_ns=ros,reason=result)
            self.gate.reject(source,result)
        return result != 'direct'

    def odom_callback(self, message):
        if self.defer_for_clock('wheel',message):return
        try:
            if message.header.frame_id != 'odom' or message.child_frame_id != 'base_footprint':
                raise ValueError('wheel_frame_mismatch')
            pose_values(message)
            twist_values(message)
            covariance = checked_covariance(message.twist.covariance, 36, 0,
                                              self.p('assumed_wheel_velocity_variance'))
        except (ValueError, TypeError) as error:
            self.gate.reject('wheel', str(error))
            return
        if self.accept_sensor_input('wheel', message):
            corrected = copy.deepcopy(message)
            corrected.twist.covariance = covariance
            self.odom_pub.publish(corrected)

    def imu_callback(self, message):
        if self.defer_for_clock('imu',message):return
        try:
            if message.header.frame_id != 'imu_link':
                raise ValueError('imu_frame_mismatch')
            angular = message.angular_velocity
            if not finite((angular.x, angular.y, angular.z)):
                raise ValueError('nonfinite_gyro')
            covariance = checked_covariance(message.angular_velocity_covariance, 9, 8,
                                              self.p('assumed_imu_yaw_rate_variance'))
        except (ValueError, TypeError) as error:
            self.gate.reject('imu', str(error))
            return
        if self.accept_sensor_input('imu', message):
            corrected = copy.deepcopy(message)
            corrected.angular_velocity_covariance = covariance
            self.imu_pub.publish(corrected)

    def filtered_callback(self, message):
        if self.defer_for_clock('filter',message):return
        try:
            if message.header.frame_id != 'docking_odom' or message.child_frame_id != 'base_footprint':
                raise ValueError('filter_frame_mismatch')
            pose_values(message)
            twist_values(message)
            require_covariance(message.pose.covariance, (0, 7, 35))
            require_covariance(message.twist.covariance, (0, 35))
        except (ValueError, TypeError) as error:
            self.gate.reject('filter', str(error))
            return
        if self.observe('filter', message) and self.gate.ready(
                time.monotonic(), self.get_clock().now().nanoseconds):
            # Forward the EKF's original measurement timestamp. Never restamp a
            # cached pose just to keep the downstream watchdog alive.
            self.filtered_pub.publish(message)

    def tick(self):
        released,rejected = self.clock_queue.drain(self.get_clock().now().nanoseconds,time.monotonic())
        for source,stamp,reason in rejected:
            self.clock_queue_fault = dict(source=source,stamp_ns=stamp,
                observed_ros_ns=self.get_clock().now().nanoseconds,reason=reason)
            self.gate.reject(source,reason)
        callbacks = {'wheel':self.odom_callback,'imu':self.imu_callback,'filter':self.filtered_callback}
        for source,message in released:callbacks[source](message)
        ready = self.gate.ready(time.monotonic(), self.get_clock().now().nanoseconds)
        status = {
            'state': self.gate.state, 'reason': self.gate.reason, 'ready': ready,
            'topic': '/localisation/odometry/filtered', 'frame_id': 'docking_odom',
            'stamp_ns': self.get_clock().now().nanoseconds,
            'tf_publisher': False, 'scope': 'local_relative_docking_only',
            'first_fault': self.gate.first_fault,
            'clock_queue_pending':len(self.clock_queue.items),
            'clock_queue_fault':self.clock_queue_fault,
        }
        self.status_pub.publish(String(data=json.dumps(status)))
        key = (self.gate.state, self.gate.reason)
        if key != self.previous_status:
            self.get_logger().info('Fusion ' + self.gate.state + ': ' + self.gate.reason)
            if self.gate.first_fault is not None:
                self.get_logger().info('Fusion first fault timing: ' +
                                       json.dumps(self.gate.first_fault))
            self.previous_status = key


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CovarianceAdapter()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
