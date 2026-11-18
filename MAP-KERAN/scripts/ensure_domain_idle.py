#!/usr/bin/env python3
"""Refuse to start a second simulator on an already populated ROS domain."""
import time
import rclpy

rclpy.init()
node=rclpy.create_node('keran_acceptance_domain_probe')
try:
    deadline=time.monotonic()+1.5
    while time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.1)
    found=sorted(set(name for name in node.get_node_names()
                     if name not in ('keran_acceptance_domain_probe','keran_map_stationary_smoke')
                     and not name.startswith('_ros2cli')))
    if found:
        raise SystemExit('Selected ROS domain already has nodes: '+', '.join(found)+
                         '. Stop that scene or choose a separate --domain before launching.')
finally:
    node.destroy_node();rclpy.shutdown()
