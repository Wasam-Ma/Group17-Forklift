#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from std_msgs.msg import Bool

class AlignmentTest(Node):
    def __init__(self):
        super().__init__('alignment_test')
        self.publisher_ = self.create_publisher(TwistStamped, '/drive_controller/cmd_vel', 10)
        self.subscription = self.create_subscription(
            Bool, '/aruco/visible', self.visibility_callback, 10)
        
        self.marker_visible = False
        self.timer = self.create_timer(0.1, self.control_loop)
        self.get_logger().info("Alignment test node started. Waiting for marker visibility...")

    def visibility_callback(self, msg):
        self.marker_visible = msg.data

    def control_loop(self):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        
        if self.marker_visible:
            msg.twist.linear.x = 0.05
            msg.twist.angular.z = 0.0
            self.get_logger().info("Marker visible: driving slowly forward.", throttle_duration_sec=1.0)
        else:
            msg.twist.linear.x = 0.0
            msg.twist.angular.z = 0.0
            self.get_logger().warn("Marker LOST! Stopping forklift.", throttle_duration_sec=1.0)
        self.publisher_.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = AlignmentTest()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()