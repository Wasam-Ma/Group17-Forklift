"""Read-only Gazebo/TF collector. The operator moves/stops the vehicle separately."""
import argparse
import json
from pathlib import Path
from queue import SimpleQueue
import time

from .registration import StationarySamples
from .ros_utils import yaw


class RegistrationRecorder:
    """Attach to an existing ROS node; never creates a control publisher."""
    def __init__(self, node, session_id, model='forklift', world='forklift_world'):
        from gz.transport import Node as GzNode
        from gz.msgs.pose_v_pb2 import Pose_V
        from nav_msgs.msg import Odometry, OccupancyGrid
        from rclpy.duration import Duration
        from rclpy.qos import (QoSProfile, ReliabilityPolicy, DurabilityPolicy,
                              qos_profile_sensor_data)
        from tf2_ros import Buffer, TransformListener
        self.node, self.model = node, model
        self.samples = StationarySamples(session_id)
        self.queue, self.map_capture = SimpleQueue(), None
        self.buffer = Buffer(cache_time=Duration(seconds=30.))
        self.listener = TransformListener(self.buffer, node)
        self.gz = GzNode()
        self.gz_topics = []
        for topic in ('dynamic_pose/info', 'pose/info'):
            path = f'/world/{world}/{topic}'
            if not self.gz.subscribe(Pose_V, path, self._world):
                for subscribed in self.gz_topics:
                    self.gz.unsubscribe(subscribed)
                raise RuntimeError('Cannot subscribe to Gazebo world poses')
            self.gz_topics.append(path)
        self.subscriptions = [node.create_subscription(Odometry, '/drive_controller/odom',
                              self._odom, qos_profile_sensor_data)]
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscriptions.append(node.create_subscription(OccupancyGrid, '/map', self._map, qos))
        self.timer = node.create_timer(.05, self.drain)

    def _world(self, message):
        for pose in message.pose:
            if pose.name == self.model:
                q = pose.orientation
                angle = math_yaw(q)
                self.queue.put((message.header.stamp.sec*10**9+message.header.stamp.nsec,
                                (pose.position.x, pose.position.y, angle), time.monotonic()))

    def _odom(self, message):
        v = message.twist.twist
        self.samples.observe_odom(message.header.stamp.sec*10**9+message.header.stamp.nanosec,
                                  v.linear.x, v.linear.y, v.angular.z, time.monotonic())

    def _map(self, message):
        self.map_capture = dict(frame_id=message.header.frame_id,
            stamp_ns=message.header.stamp.sec*10**9+message.header.stamp.nanosec,
            width=message.info.width, height=message.info.height, resolution=message.info.resolution,
            origin=[message.info.origin.position.x, message.info.origin.position.y,
                    yaw(message.info.origin.orientation)], data=list(message.data))

    def drain(self):
        while not self.queue.empty():
            self.samples.observe_world(*self.queue.get())

    def sample(self, refresh=False):
        from rclpy.time import Time
        self.drain()
        now = time.monotonic()
        for stamp, world, _ in reversed(self.samples.world):
            if not self.samples.stationary(stamp, now):
                continue
            target = Time(nanoseconds=stamp)
            if not self.buffer.can_transform('map', 'base_footprint', target):
                continue
            tf = self.buffer.lookup_transform('map', 'base_footprint', target)
            mapped = (tf.transform.translation.x, tf.transform.translation.y, yaw(tf.transform.rotation))
            tf_stamp = tf.header.stamp.sec*10**9+tf.header.stamp.nanosec
            return self.samples.add(stamp, world, mapped, tf_stamp, now, refresh)
        raise ValueError('Awaiting fresh stationary exact-time TF/world/odom')

    def save(self, directory):
        bundle = self.samples.bundle(self.map_capture)
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        for name, value in (('capture.json', bundle['map_capture']),
                            ('registration.json', bundle['registration']),
                            ('registration_bundle.json', bundle)):
            temporary = directory/(name+'.tmp')
            temporary.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')
            temporary.replace(directory/name)
        return bundle


def math_yaw(q):
    import math
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def main(args=None):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session-id', required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=300.)
    options, ros_args = parser.parse_known_args(args)
    rclpy.init(args=ros_args)
    node = Node('mdp_record_registration', parameter_overrides=[Parameter('use_sim_time', value=True)])
    recorder = RegistrationRecorder(node, options.session_id)
    deadline = time.monotonic()+options.timeout
    try:
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if recorder.samples.invalid:
                raise RuntimeError('Clock reset; restart with a new session identifier')
            try:
                if len(recorder.samples.pairs) < 3:
                    pair = recorder.sample()
                    print(json.dumps(dict(sample=len(recorder.samples.pairs), pair=pair)), flush=True)
                if len(recorder.samples.pairs) >= 3 and recorder.map_capture:
                    recorder.sample(refresh=True)
                    result = recorder.save(options.output)
                    print(json.dumps(result['registration']['calibration']), flush=True)
                    return
            except ValueError:
                continue
        raise RuntimeError('Timed out; no complete registration was written')
    finally:
        try:
            for topic in recorder.gz_topics:
                recorder.gz.unsubscribe(topic)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
