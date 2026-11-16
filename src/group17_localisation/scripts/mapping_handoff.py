#!/usr/bin/env python3
"""Observe live mapping inputs and save a reproducible, read-only handoff.

Never publishes velocity, a navigation goal, a map or a TF transform. Run while
stopped for a snapshot, or alongside the sole authorised driver for a motion
observation. No simulator ground-truth access is used automatically.
"""
import argparse
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import platform
import sys
import time

from mapping_checks import (Grid, finite, frame_from_base_pair, motion_summary,
                            planar_quaternion, save_map, summary)


def stamp_ns(stamp):
    return int(stamp.sec)*1_000_000_000+int(stamp.nanosec)


def gid_hex(value):
    """Lyrical MessageInfo uses a nested dict; graph endpoints use byte lists."""
    if isinstance(value, dict):
        value = value.get('data')
    if value is None:
        return None
    try:
        raw = bytes(value)
    except (TypeError, ValueError):
        return None
    return raw.hex() if raw and any(raw) else None


def xy_yaw(transform):
    t, q = transform.transform.translation, transform.transform.rotation
    x, y, z = finite([t.x, t.y, t.z], 3)
    if abs(z) > 0.03:
        raise ValueError('Expected planar ground-level base/map transform')
    return [x, y, planar_quaternion([q.x, q.y, q.z, q.w])]


def capture_type(args):
    """Build the ROS wrapper; imported lazily so pure checks remain ROS-free."""
    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from rclpy.time import Time
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage
    from tf2_ros import Buffer, TransformListener, TransformException

    class Capture(Node):
        def __init__(self):
            super().__init__('mapping_handoff')
            self.set_parameters([Parameter('use_sim_time', value=True)])
            self.streams, self.rejected, self.tf_sources = {}, {}, {}
            self.samples, self.tf_errors = [], []
            self.grid, self.grid_stamp = None, None
            self.health = None
            self.clock_start = self.clock_end = None
            self.buffer = Buffer(cache_time=Duration(seconds=30.0), node=self)
            self.listener = TransformListener(self.buffer, self)
            sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
            latched_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.subscriptions_kept = [
                self.create_subscription(OccupancyGrid, '/map', self.on_map, latched_qos),
                # Also accepts a volatile map publisher; duplicate samples cannot
                # refresh the observation age or message count.
                self.create_subscription(OccupancyGrid, '/map', self.on_map, sensor_qos),
                self.create_subscription(Odometry, '/drive_controller/odom', self.on_wheel, sensor_qos),
                self.create_subscription(Imu, '/imu', self.on_imu, sensor_qos),
                self.create_subscription(LaserScan, '/scan', self.on_scan, sensor_qos),
                self.create_subscription(TFMessage, '/tf',
                                         lambda m, i: self.on_tf('/tf', m, i), sensor_qos),
                self.create_subscription(TFMessage, '/tf_static',
                                         lambda m, i: self.on_tf('/tf_static', m, i), latched_qos),
            ]
            if not args.mapping_only:
                self.subscriptions_kept.extend([
                    self.create_subscription(String, '/localisation/fusion_status',
                                             self.on_health, sensor_qos),
                    self.create_subscription(Odometry, '/localisation/odometry/filtered',
                                             self.on_filtered, sensor_qos),
                ])

        def reject(self, name, exc):
            row = self.rejected.setdefault(name, {'count': 0})
            row.update(count=row['count']+1, last_reason=str(exc))

        def note(self, name, stamp, frame, max_age=0.5):
            now = self.get_clock().now().nanoseconds
            if now <= 0:
                return False  # wait for /clock, not a malformed sensor sample
            if stamp <= 0 or not -0.25 <= (now-stamp)/1e9 <= max_age:
                raise ValueError('Invalid, future or stale measurement timestamp')
            previous = self.streams.get(name)
            if previous and stamp <= previous['stamp_ns']:
                if stamp < previous['stamp_ns']:
                    self.reject(name, 'Out-of-order timestamp or source restart')
                return False
            self.streams[name] = dict(stamp_ns=stamp, frame_id=frame,
                                      arrival=time.monotonic(), max_age=max_age,
                                      messages=1+(previous['messages'] if previous else 0))
            return True

        def on_map(self, msg):
            try:
                p, q = msg.info.origin.position, msg.info.origin.orientation
                if abs(p.z) > 0.03:
                    raise ValueError('Map origin is not planar')
                grid = Grid(int(msg.info.width), int(msg.info.height), msg.info.resolution,
                            [p.x, p.y, planar_quaternion([q.x, q.y, q.z, q.w])],
                            list(msg.data), msg.header.frame_id)
                if self.note('/map', stamp_ns(msg.header.stamp), msg.header.frame_id, 15.0):
                    self.grid, self.grid_stamp = grid, stamp_ns(msg.header.stamp)
            except (ValueError, TypeError) as exc:
                self.reject('/map', exc)

        def odom(self, msg, topic, frame):
            if msg.header.frame_id != frame or msg.child_frame_id != 'base_footprint':
                raise ValueError('Odometry frame or child frame mismatch')
            p, q, v, w = (msg.pose.pose.position, msg.pose.pose.orientation,
                           msg.twist.twist.linear, msg.twist.twist.angular)
            finite([p.x, p.y, p.z, v.x, v.y, v.z, w.x, w.y, w.z])
            planar_quaternion([q.x, q.y, q.z, q.w])
            self.note(topic, stamp_ns(msg.header.stamp), frame)

        def on_wheel(self, msg):
            try:
                self.odom(msg, '/drive_controller/odom', 'odom')
            except (ValueError, TypeError) as exc:
                self.reject('/drive_controller/odom', exc)

        def on_filtered(self, msg):
            try:
                self.odom(msg, '/localisation/odometry/filtered', 'docking_odom')
            except (ValueError, TypeError) as exc:
                self.reject('/localisation/odometry/filtered', exc)

        def on_imu(self, msg):
            try:
                if msg.header.frame_id != 'imu_link' or msg.angular_velocity_covariance[0] == -1:
                    raise ValueError('IMU frame/gyro unavailable')
                finite([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
                self.note('/imu', stamp_ns(msg.header.stamp), msg.header.frame_id)
            except (ValueError, TypeError, IndexError) as exc:
                self.reject('/imu', exc)

        def on_scan(self, msg):
            try:
                finite([msg.range_min, msg.range_max, msg.angle_min, msg.angle_max,
                        msg.angle_increment])
                if (msg.header.frame_id != 'lidar_link' or msg.range_min <= 0.0
                        or msg.range_max <= msg.range_min or msg.angle_increment <= 0.0
                        or not any(math.isfinite(v) and msg.range_min <= v <= msg.range_max
                                   for v in msg.ranges)):
                    raise ValueError('Invalid scan frame/limits or no finite returns')
                self.note('/scan', stamp_ns(msg.header.stamp), msg.header.frame_id)
            except (ValueError, TypeError) as exc:
                self.reject('/scan', exc)

        def on_health(self, msg):
            try:
                value = json.loads(msg.data)
                if (value.get('frame_id') != 'docking_odom'
                        or type(value.get('ready')) is not bool
                        or type(value.get('stamp_ns')) is not int):
                    raise ValueError('Invalid fusion health schema')
                if self.note('/localisation/fusion_status', value['stamp_ns'], 'docking_odom'):
                    self.health = value
            except (ValueError, TypeError, AttributeError) as exc:
                self.reject('/localisation/fusion_status', exc)

        def on_tf(self, topic, msg, info):
            publisher = (info.get('publisher_gid') if isinstance(info, dict)
                         else getattr(info, 'publisher_gid', None))
            gid = gid_hex(publisher) or 'unavailable'
            for t in msg.transforms:
                if t.child_frame_id in ('odom', 'base_footprint'):
                    key = (t.header.frame_id, t.child_frame_id, gid, topic)
                    self.tf_sources[key] = time.monotonic()

        def sample_tf(self):
            now = self.get_clock().now().nanoseconds
            if now <= 0:
                return
            self.clock_start = now if self.clock_start is None else self.clock_start
            self.clock_end = now
            try:
                mb = self.buffer.lookup_transform('map', 'base_footprint', Time())
                stamp = stamp_ns(mb.header.stamp)
                if not -0.25 <= (now-stamp)/1e9 <= 0.5 or stamp <= 0:
                    raise ValueError('Stale map/base TF')
                at = Time.from_msg(mb.header.stamp)
                mo = self.buffer.lookup_transform('map', 'odom', at)
                ob = self.buffer.lookup_transform('odom', 'base_footprint', at)
                pose = xy_yaw(mb)
                if not self.samples or stamp > self.samples[-1]['stamp_ns']:
                    self.samples.append(dict(stamp_ns=stamp, arrival=time.monotonic(), pose=pose,
                                             map_odom=xy_yaw(mo), odom_base=xy_yaw(ob)))
            except (TransformException, ValueError) as exc:
                if len(self.tf_errors) < 5:
                    self.tf_errors.append(str(exc))

        def result(self):
            wall, ros = time.monotonic(), self.get_clock().now().nanoseconds
            streams = {}
            for topic, row in self.streams.items():
                limit = 15.0 if topic == '/map' else 0.7
                age, since = (ros-row['stamp_ns'])/1e9, wall-row['arrival']
                streams[topic] = {k: v for k, v in row.items() if k != 'arrival'}
                streams[topic].update(message_age_s=age, wall_since_arrival_s=since,
                                      fresh=(-0.25 <= age <= row['max_age'] and since <= limit))
            needed = ['/map', '/scan', '/imu', '/drive_controller/odom']
            if not args.mapping_only:
                needed += ['/localisation/odometry/filtered', '/localisation/fusion_status']
            checks = {f'{topic} fresh': streams.get(topic, {}).get('fresh', False) for topic in needed}
            checks['clock advanced'] = bool(self.clock_start and self.clock_end > self.clock_start)
            checks['recent planar TF chain'] = bool(self.samples and wall-self.samples[-1]['arrival'] <= 0.7)
            checks['no malformed/out-of-order inputs'] = not self.rejected
            if not args.mapping_only:
                checks['fusion READY'] = bool(self.health and self.health.get('ready') is True
                                               and self.health.get('state') == 'READY')
            publishers, gids = {}, {}
            for topic in needed+['/tf', '/tf_static']:
                endpoints = self.get_publishers_info_by_topic(topic)
                publishers[topic] = []
                for p in endpoints:
                    name = p.node_namespace.rstrip('/')+'/'+p.node_name
                    gid = gid_hex(p.endpoint_gid)
                    if gid is not None:
                        gids[gid] = name
                    publishers[topic].append(dict(node=name, gid=gid))
                if topic in needed:
                    checks[f'{topic} one publisher'] = len(endpoints) == 1
            ownership = []
            for child, parent, role in [('odom', 'map', 'SLAM Toolbox'),
                                        ('base_footprint', 'odom', 'drive controller')]:
                rows = [dict(parent=p, child=c, gid=g, topic=t, node=gids.get(g))
                        for p, c, g, t in self.tf_sources if c == child]
                ownership.append(dict(child=child, expected_parent=parent, expected_role=role,
                                      observed=rows, scope='observed publishers during this window'))
                checks[f'{parent} -> {child} one observed authority'] = (
                    len(rows) == 1 and rows[0]['parent'] == parent
                    and rows[0]['topic'] == '/tf' and rows[0]['node'] is not None)
            motion = motion_summary([dict(pose=s['odom_base']) for s in self.samples])
            if args.require_motion:
                checks['motion observed'] = motion['motion_observed']
            transform = None
            if args.world_base:
                checks['stationary world/map pairing'] = bool(
                    motion['samples'] >= 5 and motion['max_translation_m'] <= 0.005
                    and motion['max_yaw_rad'] <= 0.01)
                if checks['stationary world/map pairing']:
                    transform = frame_from_base_pair(self.samples[-1]['pose'], args.world_base)
            stamp = self.samples[-1]['stamp_ns'] if self.samples else None
            public_samples = [{k: v for k, v in s.items() if k != 'arrival'} for s in self.samples]
            report = dict(schema_version=1, capture_utc=datetime.now(timezone.utc).isoformat(),
                          test_kind='read_only_mapping_observation_not_autonomous_mission',
                          input_observation_pass=all(checks.values()), checks=checks,
                          ros_distro=os.environ.get('ROS_DISTRO'), ros_domain_id=os.environ.get('ROS_DOMAIN_ID', '0'),
                          platform=platform.platform(), python=platform.python_version(),
                          mapping_only=args.mapping_only, streams=streams, rejected=self.rejected,
                          publishers=publishers, tf_ownership=ownership,
                          tf_startup_errors=self.tf_errors, pose_motion=motion,
                          map=summary(self.grid) if self.grid else None,
                          pose_samples=public_samples,
                          localisation_accuracy_measured=False,
                          route_and_pickup_verified=False)
            snapshot = None
            if self.grid and self.samples:
                snapshot = dict(schema_version=1, grid=self.grid.to_dict(),
                                source_grid_sha256=self.grid.digest(), map_stamp_ns=self.grid_stamp,
                                pose_stamp_ns=stamp, map_base_xy_yaw=self.samples[-1]['pose'],
                                map_odom_xy_yaw=self.samples[-1]['map_odom'],
                                odom_base_xy_yaw=self.samples[-1]['odom_base'],
                                operator_world_base_xy_yaw=args.world_base,
                                map_from_world_snapshot_xy_yaw=transform,
                                world_map_alignment_verified=False,
                                input_observation_pass=report['input_observation_pass'],
                                scope='Current snapshot only; map and poses sampled sequentially. '
                                      'Single manual world pairing is provisional; validate a second '
                                      'pose and refresh after SLAM corrections.')
            return report, snapshot

    return Capture


def run(args, ros_args):
    import rclpy
    Capture = capture_type(args)
    rclpy.init(args=ros_args)
    node = Capture()
    try:
        until, next_sample = time.monotonic()+args.seconds, 0.0
        while rclpy.ok() and time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=0.05)
            if time.monotonic() >= next_sample:
                node.sample_tf()
                next_sample = time.monotonic()+0.2
        report, snapshot = node.result()
        args.output.mkdir(parents=True, exist_ok=False)
        if node.grid:
            report['saved_files_sha256'] = save_map(node.grid, args.output)
        if snapshot:
            (args.output/'snapshot.json').write_text(json.dumps(snapshot, indent=2, allow_nan=False)+'\n')
        (args.output/'session.json').write_text(json.dumps(report, indent=2, allow_nan=False)+'\n')
        for label, passed in report['checks'].items():
            print(('PASS  ' if passed else 'CHECK ')+label)
        print(f'Saved: {args.output}')
        print('This records data/TF/coverage inputs. It does not approve a route or measure accuracy.')
        return 0 if report['input_observation_pass'] else 2
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main():
    from rclpy.utilities import remove_ros_args
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seconds', type=float, default=20.0)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--mapping-only', action='store_true', help='Skip local EKF guard checks explicitly')
    parser.add_argument('--require-motion', action='store_true')
    parser.add_argument('--world-base', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                        help='Operator-read current Gazebo base pose while stationary, never an old value')
    args = parser.parse_args(remove_ros_args(sys.argv)[1:])
    if not math.isfinite(args.seconds) or not 5.0 <= args.seconds <= 120.0:
        parser.error('--seconds must be between 5 and 120 wall seconds')
    if args.output.exists():
        parser.error('Output already exists; use a new directory to preserve evidence')
    if args.world_base:
        finite(args.world_base, 3)
        if args.require_motion:
            parser.error('World pairing requires a stationary capture, not --require-motion')
    try:
        return run(args, sys.argv)
    except KeyboardInterrupt:
        print('Capture interrupted; no completed acceptance claim.')
        return 130
    except (ValueError, OSError) as exc:
        print(f'Capture stopped: {exc}')
        return 1


if __name__ == '__main__':
    raise SystemExit(main())
