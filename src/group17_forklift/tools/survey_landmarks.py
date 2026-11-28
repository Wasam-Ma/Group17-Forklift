#!/usr/bin/env python3
"""Convert timestamped visual landmark measurements to the current SLAM map."""
from collections import deque
from functools import partial
import json
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener
from vision_core import quat_matrix, transform_pose


def paired_board_pose(first, second, first_yaw, second_yaw, half_width, center):
    """Recover the board pose from the baseline between two observed face centers."""
    radius = half_width - .002
    offsets = [(center[0]-radius*math.cos(angle), center[1]-radius*math.sin(angle))
               for angle in (first_yaw, second_yaw)]
    dx, dy = offsets[1][0]-offsets[0][0], offsets[1][1]-offsets[0][1]
    mx, my = second[0]-first[0], second[1]-first[1]
    if abs(math.hypot(mx, my)-math.hypot(dx, dy)) > .18 or math.hypot(mx, my) < .40:
        return None
    heading = math.atan2(my, mx)-math.atan2(dy, dx)
    c, s = math.cos(heading), math.sin(heading)
    centers = [(x-c*ox+s*oy, y-s*ox-c*oy) for (x, y), (ox, oy) in zip((first, second), offsets)]
    return ((centers[0][0]+centers[1][0])/2, (centers[0][1]+centers[1][1])/2, heading)


class Landmarks(Node):
    def __init__(self):
        super().__init__('survey_landmarks')
        self.declare_parameter('dropoff_marker_json', '{}')
        marker = json.loads(self.get_parameter('dropoff_marker_json').value)
        self.marker_faces = {face['id']: face['yaw_rad'] for face in marker.get('faces', [])}
        self.column_center = marker.get('column_center_m', [0., 0., 0.])
        self.half_width = marker.get('half_width_m', 0.)
        self.face_samples = {}
        self.paired_pose = None
        self.last_time_ns = 0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.inputs = deque(maxlen=20)
        self.outputs = {}
        for key in ('pallet_entry', 'dropoff_b'):
            self.outputs[key] = self.create_publisher(PoseStamped, f'/survey/{key}_map', 10)
        self.face_outputs = {
            face_id: self.create_publisher(PoseStamped, f'/survey/b/face_{face_id}/map', 10)
            for face_id in self.marker_faces
        }
        self.create_subscription(PoseStamped, '/aruco/entry_pose',
                                 lambda msg: self.inputs.append((None, msg)), 10)
        for face_id in self.marker_faces:
            self.create_subscription(PoseStamped, f'/survey/b/face_{face_id}/entry_pose',
                                     partial(self.observe_face, face_id), 10)
        self.create_timer(0.05, self.resolve)

    def observe_face(self, face_id, msg):
        self.inputs.append((face_id, msg))

    def resolve(self):
        now = self.get_clock().now().nanoseconds
        if now < self.last_time_ns:
            self.face_samples.clear()
            self.paired_pose = None
        self.last_time_ns = now
        if self.paired_pose and now-self.paired_pose[0] > 5_000_000_000:
            self.paired_pose = None
        for _ in range(len(self.inputs)):
            face_id, msg = self.inputs.popleft()
            stamp = Time.from_msg(msg.header.stamp)
            age = (self.get_clock().now().nanoseconds - stamp.nanoseconds) / 1e9
            if stamp.nanoseconds <= 0 or not -.05 <= age <= 0.75:
                continue
            try:
                tf = self.tf.lookup_transform('map', msg.header.frame_id, stamp).transform
            except TransformException:
                self.inputs.append((face_id, msg))
                continue
            p, q = msg.pose.position, msg.pose.orientation
            t, r = tf.translation, tf.rotation
            xyz, rotation = transform_pose(
                [t.x, t.y, t.z], [r.x, r.y, r.z, r.w],
                [p.x, p.y, p.z], quat_matrix([q.x, q.y, q.z, q.w]),
            )
            yaw = math.atan2(rotation[1][0], rotation[0][0])
            if not all(math.isfinite(v) for v in (*xyz, yaw)):
                continue
            x, y = xyz[:2]
            key = 'pallet_entry' if face_id is None else 'dropoff_b'
            if face_id is not None:
                face_yaw = self.marker_faces[face_id]
                self.face_samples[face_id] = (stamp.nanoseconds, (x, y))
                other_faces = sorted(self.face_samples.items(), key=lambda item: -item[1][0])
                for other_id, (other_stamp, other_xy) in other_faces:
                    if other_id == face_id or abs(stamp.nanoseconds-other_stamp) > 1_000_000_000:
                        continue
                    separation = self.marker_faces[other_id]-face_yaw
                    if abs(math.cos(separation)) > .1:
                        continue
                    pair = paired_board_pose((x, y), other_xy, face_yaw, self.marker_faces[other_id],
                                             self.half_width, self.column_center)
                    if pair is not None:
                        self.paired_pose = stamp.nanoseconds, pair
                        break
                if self.paired_pose is not None:
                    paired_stamp, (px, py, ph) = self.paired_pose
                    cx, cy = self.column_center[:2]
                    c, s = math.cos(ph), math.sin(ph)
                    inward = ph+face_yaw
                    radius = self.half_width-.002
                    predicted = (px+c*cx-s*cy-radius*math.cos(inward),
                                 py+s*cx+c*cy-radius*math.sin(inward))
                    if abs(stamp.nanoseconds-paired_stamp) <= 5_000_000_000 and math.dist((x, y), predicted) <= .12:
                        x, y, yaw = px, py, ph
                    else:
                        continue
                else:
                    inward = yaw
                    yaw -= face_yaw
                    # Entry pose is 2 mm past the printed face.
                    x += (self.half_width-.002)*math.cos(inward)
                    y += (self.half_width-.002)*math.sin(inward)
                    cx, cy = self.column_center[:2]
                    x -= cx*math.cos(yaw) - cy*math.sin(yaw)
                    y -= cx*math.sin(yaw) + cy*math.cos(yaw)
            output = PoseStamped()
            output.header.stamp = msg.header.stamp
            output.header.frame_id = 'map'
            output.pose.position.x, output.pose.position.y = float(x), float(y)
            output.pose.orientation.z = math.sin(yaw/2)
            output.pose.orientation.w = math.cos(yaw/2)
            self.outputs[key].publish(output)
            if face_id is not None:
                self.face_outputs[face_id].publish(output)


def main():
    rclpy.init()
    node = Landmarks()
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
