"""Planar pose conversion with explicit frame handling."""
import math
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from tf2_geometry_msgs import do_transform_pose_stamped


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def in_frame(buffer, pose, target):
    if not pose.header.frame_id or not target:
        raise ValueError('Missing coordinate frame')
    if pose.header.frame_id == target:
        return pose
    transform = buffer.lookup_transform(target, pose.header.frame_id, Time())
    return do_transform_pose_stamped(pose, transform)


def odom_pose(msg):
    pose = PoseStamped()
    pose.header = msg.header
    pose.pose = msg.pose.pose
    return pose
