#!/usr/bin/env python3

import copy

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class CovarianceAdapter(Node):
    def __init__(self):
        super().__init__('covariance_adapter')

        self.odom_pub = self.create_publisher(
            Odometry, '/localisation/odom', 10
        )

        self.imu_pub = self.create_publisher(
            Imu, '/localisation/imu', qos_profile_sensor_data
        )

        self.create_subscription(
            Odometry,
            '/drive_controller/odom',
            self.odom_callback,
            qos_profile_sensor_data
        )

        self.create_subscription(
            Imu,
            '/imu',
            self.imu_callback,
            qos_profile_sensor_data
        )

        self.get_logger().info('Covariance adapter started')

    def odom_callback(self, msg):
        corrected = copy.deepcopy(msg)

        # Provisional forward-velocity variance: (0.05 m/s)^2
        corrected.twist.covariance[0] = 0.0025

        self.odom_pub.publish(corrected)

    def imu_callback(self, msg):
        corrected = copy.deepcopy(msg)

        # Provisional yaw-rate variance: (0.02 rad/s)^2
        corrected.angular_velocity_covariance[8] = 0.0004

        self.imu_pub.publish(corrected)


def main(args=None):
    rclpy.init(args=args)
    node = CovarianceAdapter()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
