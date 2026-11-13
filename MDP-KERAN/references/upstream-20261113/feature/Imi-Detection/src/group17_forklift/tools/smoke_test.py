#!/usr/bin/env python3
"""Read-only check of simulation data. This script never commands movement."""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from sensor_msgs.msg import JointState, Imu, LaserScan, Image, CameraInfo
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--sensors', action='store_true', help='Also require LiDAR and both cameras.')
    parser.add_argument('--timeout', type=float, default=25.0)
    args = parser.parse_args()
    if not math.isfinite(args.timeout) or args.timeout <= 0:
        parser.error('timeout must be positive and finite')
    rclpy.init()
    node = Node('forklift_data_check')
    latest, counts, frames = {}, {}, set()

    def collect(key):
        def callback(message):
            latest[key] = message
            counts[key] = counts.get(key, 0) + 1
        return callback

    def collect_tf(message):
        frames.update(t.child_frame_id for t in message.transforms)

    subscriptions = []
    topics = [('/clock', Clock), ('/joint_states', JointState),
              ('/drive_controller/odom', Odometry), ('/imu', Imu)]
    if args.sensors:
        topics += [('/scan', LaserScan)]
        for number in (1, 2):
            topics += [(f'/camera{number}/image_raw', Image),
                       (f'/camera{number}/camera_info', CameraInfo)]
    for name, message_type in topics:
        subscriptions.append(node.create_subscription(message_type, name, collect(name), qos_profile_sensor_data))
    static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    subscriptions.append(node.create_subscription(TFMessage, '/tf_static', collect_tf, static_qos))
    subscriptions.append(node.create_subscription(TFMessage, '/tf', collect_tf, qos_profile_sensor_data))
    first_clock = None
    advanced = False
    deadline = time.monotonic() + args.timeout
    while rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)
        if '/clock' in latest:
            stamp = latest['/clock'].clock
            value = stamp.sec * 1_000_000_000 + stamp.nanosec
            if first_clock is None:
                first_clock = value
            advanced = value > first_clock
        if advanced and all(counts.get(name, 0) >= 2 for name, _ in topics) and len(frames) >= 10:
            break

    checks = []
    def check(name, condition):
        checks.append(bool(condition))
        print(('PASS  ' if condition else 'FAIL  ') + name)

    check('Simulation clock advances (world is running)', advanced)
    for name, _ in topics:
        check(f'{name}: messages received', counts.get(name, 0) >= 2)
    state = latest.get('/joint_states')
    expected = {'left_wheel_joint', 'right_wheel_joint', 'caster_swivel_joint',
                'caster_wheel_joint', 'fork_lift_joint'}
    positions = dict(zip(state.name, state.position)) if state else {}
    check('All five joint positions are finite', expected <= positions.keys()
          and all(math.isfinite(positions[k]) for k in expected))
    check('Lift position is within 0..0.40 m (5 mm tolerance)',
          -.005 <= positions.get('fork_lift_joint', -10) <= .405)
    odom = latest.get('/drive_controller/odom')
    check('Odometry uses odom -> base_footprint', odom is not None
          and odom.header.frame_id == 'odom' and odom.child_frame_id == 'base_footprint')
    required_frames = {'base_link', 'lidar_link', 'imu_link', 'fork_carriage_link',
                       'camera1_optical_frame', 'camera2_optical_frame'}
    check('TF contains chassis, lift and sensor frames', required_frames <= frames)
    imu = latest.get('/imu')
    check('IMU frame is imu_link', imu is not None and imu.header.frame_id == 'imu_link')
    if args.sensors:
        scan = latest.get('/scan')
        finite = [] if scan is None else [r for r in scan.ranges if math.isfinite(r)]
        check('LiDAR frame and range limits are valid', scan is not None and scan.header.frame_id == 'lidar_link'
              and len(scan.ranges) >= 180 and scan.range_max > scan.range_min > 0)
        check('LiDAR sees at least one wall/obstacle', bool(finite)
              and all(scan.range_min-.001 <= r <= scan.range_max+.001 for r in finite))
        for number in (1, 2):
            image = latest.get(f'/camera{number}/image_raw')
            info = latest.get(f'/camera{number}/camera_info')
            frame = f'camera{number}_optical_frame'
            check(f'Camera {number}: image size and optical frame', image is not None
                  and image.width > 0 and image.height > 0 and len(image.data) > 0
                  and image.header.frame_id == frame)
            check(f'Camera {number}: matching camera_info', image is not None and info is not None
                  and info.width == image.width and info.height == image.height
                  and info.header.frame_id == frame and info.k[0] > 0)
    node.destroy_node()
    rclpy.shutdown()
    print('This checks data flow only; inspect motion, camera views and pickup separately.')
    raise SystemExit(0 if all(checks) else 1)


if __name__ == '__main__':
    main()
