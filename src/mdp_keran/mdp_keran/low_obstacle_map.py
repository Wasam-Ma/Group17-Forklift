"""Project observed low obstacles into a separate planning occupancy grid."""
from collections import deque
from copy import deepcopy
from functools import partial
import json
import math
from pathlib import Path
import time

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py.point_cloud2 import read_points
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener

from .ros_utils import yaw


# Covers the unloaded planning clearance plus pooled-cell alignment margin.
SPAWN_CLEAR_RADIUS_M = 1.75


def mark_spawn_clearance(msg, spawn_xy):
    """Fill only unobserved cells inside the known-clear simulation spawn area."""
    info = msg.info
    origin = info.origin.position
    angle = yaw(info.origin.orientation)
    c, s = math.cos(angle), math.sin(angle)
    dx, dy = spawn_xy[0] - origin.x, spawn_xy[1] - origin.y
    sx, sy = c*dx + s*dy, -s*dx + c*dy
    r = info.resolution
    radius = SPAWN_CLEAR_RADIUS_M
    for y in range(max(0, math.floor((sy-radius)/r)),
                   min(info.height, math.ceil((sy+radius)/r))):
        for x in range(max(0, math.floor((sx-radius)/r)),
                       min(info.width, math.ceil((sx+radius)/r))):
            index = y*info.width + x
            if msg.data[index] == -1 and math.hypot((x+.5)*r-sx, (y+.5)*r-sy) <= radius:
                msg.data[index] = 0


def no_return_cells(msg, scan, laser_pose):
    """Project nearby simulated no-return beams into the collision grid."""
    info = msg.info
    r = info.resolution
    origin = info.origin.position
    angle = yaw(info.origin.orientation)
    c, s = math.cos(angle), math.sin(angle)
    dx, dy = laser_pose[0]-origin.x, laser_pose[1]-origin.y
    sx, sy = c*dx+s*dy, -s*dx+c*dy
    steps = range(math.ceil(scan.range_min/(r/2)),
                  math.ceil(min(3.0, scan.range_max)/(r/2)))
    cells = set()
    for beam, distance in enumerate(scan.ranges):
        if distance != math.inf:
            continue
        direction = laser_pose[2] - angle + scan.angle_min + beam*scan.angle_increment
        vx, vy = math.cos(direction)*r/2, math.sin(direction)*r/2
        for step in steps:
            x, y = math.floor((sx+step*vx)/r), math.floor((sy+step*vy)/r)
            if not (0 <= x < info.width and 0 <= y < info.height):
                break
            index = y*info.width+x
            if msg.data[index] > 0:
                break
            cells.add(index)
    return cells


def rotation_rows(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return ((1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)),
            (2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)),
            (2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)))


def has_marker_sized_return(points, marker_size):
    """Find a compact upright cluster; vision still decides marker identity."""
    columns = {}
    for x, y, z in points:
        if not .40 <= x <= 4.5 or abs(math.atan2(y, x)) > math.radians(47.5) or z < .52:
            continue
        column = round(math.degrees(math.atan2(y, x)))
        columns.setdefault(column, []).append((x, y, z))
    clusters = []
    previous = None
    for column, samples in sorted(columns.items()):
        nearest = min(samples, key=lambda p: math.hypot(*p[:2]))
        if previous is None or column-last_column > 2 or math.dist(previous[:2], nearest[:2]) > .20:
            clusters.append([])
        clusters[-1].extend(point for point in samples if math.dist(point[:2], nearest[:2]) <= .12)
        previous, last_column = nearest, column
    for cluster in clusters:
        if len(cluster) < 8:
            continue
        first = min(cluster, key=lambda p: math.atan2(p[1], p[0]))
        last = max(cluster, key=lambda p: math.atan2(p[1], p[0]))
        width = math.dist(first[:2], last[:2])
        heights = [point[2] for point in cluster]
        if not .60*marker_size <= width <= 1.70*marker_size:
            continue
        if .25*marker_size <= max(heights)-min(heights) <= 1.50*marker_size and max(heights) > .90:
            return True
    return False


class LowObstacleMap(Node):
    def __init__(self):
        super().__init__('low_obstacle_map')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(OccupancyGrid, '/mapping/collision_map', durable)
        self.create_subscription(OccupancyGrid, '/map', self.map_callback, durable)
        self.create_subscription(PointCloud2, '/lidar_3d/points', self.cloud_callback, qos_profile_sensor_data)
        self.declare_parameter('use_sim_no_return_rays', False)
        self.scan = None
        self.scan_stamp = -1
        self.scan_geometry = None
        self.no_return_history = deque(maxlen=3)
        self.remembered_free = set()
        if self.get_parameter('use_sim_no_return_rays').value:
            self.create_subscription(LaserScan, '/scan', self.scan_callback, qos_profile_sensor_data)
        self.create_timer(.2, self.update)
        self.map = None
        self.collision_source = None
        self.collision_hits = frozenset()
        self.collision_base = None
        self.collision_output = None
        self.collision_faces = {}
        self.clouds = deque(maxlen=4)
        self.hits = set()
        self.hit_streak = {}
        self.free_streak = {}
        self.last_stamp = 0
        self.last_cloud_wall = -math.inf
        self.spawn_xy = None
        self.time_epoch = 0
        config = Path(get_package_share_directory('group17_forklift')) / 'config/robot_parameters.json'
        self.marker = json.loads(config.read_text())['dropoff_marker']
        self.marker_hint = self.create_publisher(Bool, '/survey/b_lidar_hint', 10)
        self.b_candidates = {}
        self.confirmed_b_faces = {}
        self.pending_b_confirmations = {}
        self.face_yaws = {face["id"]: face["yaw_rad"] for face in self.marker["faces"]}
        self.b_confirmed_pub = self.create_publisher(PoseStamped, '/survey/dropoff_b_confirmed', 10)
        self.b_face_publishers = {}
        for face in self.marker['faces']:
            face_id = face['id']
            topic = f'/survey/b/face_{face_id}'
            self.b_face_publishers[face_id] = self.create_publisher(PoseStamped, f'{topic}/confirmed_map', 10)
            self.create_subscription(PoseStamped, f'{topic}/map', partial(self.observe_b, face_id), 10)

    def observe_b(self, face_id, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        now = self.get_clock().now().nanoseconds
        pose = msg.pose
        sample = (pose.position.x, pose.position.y, yaw(pose.orientation))
        if (msg.header.frame_id != 'map' or stamp <= 0 or not -.05 <= (now-stamp)/1e9 <= 1.0
                or not all(math.isfinite(v) for v in sample)):
            return
        candidate = self.b_candidates.get(face_id)
        if candidate is None:
            self.b_candidates[face_id] = (stamp, sample)
            return
        previous_stamp, previous = candidate
        if stamp <= previous_stamp:
            return
        error = sample[2]-previous[2]
        agrees = (math.dist(sample[:2], previous[:2]) <= .12
                  and abs(math.atan2(math.sin(error), math.cos(error))) <= .10)
        if not agrees or stamp-previous_stamp > 3_000_000_000:
            if not agrees:
                self.confirmed_b_faces.pop(face_id, None)
                self.pending_b_confirmations.pop(face_id, None)
            self.b_candidates[face_id] = (stamp, sample)
        elif stamp-previous_stamp >= 300_000_000:
            board = ((previous[0]+sample[0])/2, (previous[1]+sample[1])/2,
                                previous[2]+math.atan2(math.sin(error), math.cos(error))/2)
            self.b_candidates[face_id] = (stamp, sample)
            confirmed = PoseStamped()
            confirmed.header = msg.header
            self.confirmed_b_faces[face_id] = board
            x, y, heading = board
            confirmed.pose.position.x = x
            confirmed.pose.position.y = y
            confirmed.pose.orientation.z = math.sin(heading/2)
            confirmed.pose.orientation.w = math.cos(heading/2)
            if face_id not in self.pending_b_confirmations:
                self.pending_b_confirmations[face_id] = (self.last_stamp, stamp, confirmed, 0)

    def remove_marker_returns(self, msg):
        if not self.confirmed_b_faces:
            return
        cx, cy = self.marker['column_center_m'][:2]
        half = self.marker['half_width_m']
        faces = []
        for face_id, (bx, by, heading) in self.confirmed_b_faces.items():
            c, s = math.cos(heading), math.sin(heading)
            inward = heading + self.face_yaws[face_id]
            fc, fs = math.cos(inward), math.sin(inward)
            faces.append((bx + c*cx - s*cy - half*fc,
                          by + s*cx + c*cy - half*fs, fc, fs))
        info = msg.info
        origin = info.origin.position
        angle = yaw(info.origin.orientation)
        oc, os = math.cos(angle), math.sin(angle)
        r = info.resolution
        cell_pad = r / math.sqrt(2)
        # Include the white border around the 80 cm marker encoding.
        depth = 1.07
        half_width = depth / 2
        for i, value in enumerate(msg.data):
            if value < 65:
                continue
            gx, gy = ((i%info.width+.5)*r, (i//info.width+.5)*r)
            wx, wy = origin.x+oc*gx-os*gy, origin.y+os*gx+oc*gy
            for fx, fy, fc, fs in faces:
                dx, dy = wx-fx, wy-fy
                inward = fc*dx + fs*dy
                sideways = -fs*dx + fc*dy
                if -cell_pad <= inward <= depth + cell_pad and abs(sideways) <= half_width + cell_pad:
                    msg.data[i] = 0
                    break

    def map_callback(self, msg):
        if self.map and msg.header.frame_id != self.map.header.frame_id:
            self.b_candidates.clear()
            self.confirmed_b_faces.clear()
            self.pending_b_confirmations.clear()
            self.hits.clear()
            self.hit_streak.clear()
            self.free_streak.clear()
            self.clouds.clear()
            self.spawn_xy = None
            self.scan = None
            self.remembered_free.clear()
            self.collision_source = None
            self.scan_stamp = -1
            self.no_return_history.clear()
            self.last_stamp = 0
            self.last_cloud_wall = -math.inf
        self.map = msg

    def cloud_callback(self, msg):
        self.clouds.append(msg)

    def scan_callback(self, msg):
        self.scan = msg

    def remember_no_return_rays(self, msg, now):
        if self.scan is None:
            return
        stamp = Time.from_msg(self.scan.header.stamp)
        if not 0 <= now-stamp.nanoseconds <= 750_000_000:
            self.no_return_history.clear()
            return
        info = msg.info
        geometry = (info.width, info.height, info.resolution, str(info.origin))
        if geometry != self.scan_geometry:
            self.scan_geometry = geometry
            self.no_return_history.clear()
            self.scan_stamp = -1
        if stamp.nanoseconds <= self.scan_stamp:
            return
        try:
            tf = self.buffer.lookup_transform('map', self.scan.header.frame_id, stamp).transform
        except TransformException:
            return
        pose = (tf.translation.x, tf.translation.y, yaw(tf.rotation))
        self.no_return_history.append(no_return_cells(msg, self.scan, pose))
        self.scan_stamp = stamp.nanoseconds
        if len(self.no_return_history) == 3:
            origin = info.origin.position
            angle = yaw(info.origin.orientation)
            c, s = math.cos(angle), math.sin(angle)
            for index in set.intersection(*self.no_return_history):
                x = (index % info.width + .5)*info.resolution
                y = (index // info.width + .5)*info.resolution
                self.remembered_free.add((round(origin.x+c*x-s*y, 3), round(origin.y+s*x+c*y, 3)))

    def apply_remembered_free(self, msg, c, s):
        info = msg.info
        origin = info.origin.position
        invalidated = set()
        for point in self.remembered_free:
            x, y = point[0]-origin.x, point[1]-origin.y
            ix = math.floor((c*x+s*y)/info.resolution)
            iy = math.floor((-s*x+c*y)/info.resolution)
            if not (0 <= ix < info.width and 0 <= iy < info.height):
                continue
            index = iy*info.width+ix
            if msg.data[index] > 0:
                invalidated.add(point)
            elif msg.data[index] == -1:
                msg.data[index] = 0
        self.remembered_free.difference_update(invalidated)

    def update(self):
        now = self.get_clock().now().nanoseconds
        if now < self.time_epoch:
            self.b_candidates.clear()
            self.confirmed_b_faces.clear()
            self.pending_b_confirmations.clear()
            self.hits.clear()
            self.hit_streak.clear()
            self.free_streak.clear()
            self.clouds.clear()
            self.spawn_xy = None
            self.scan = None
            self.remembered_free.clear()
            self.collision_source = None
            self.scan_stamp = -1
            self.no_return_history.clear()
            self.last_stamp = 0
            self.last_cloud_wall = -math.inf
        self.time_epoch = now
        if (self.map is None or self.map.header.frame_id != 'map'
                or not 0 <= now-Time.from_msg(self.map.header.stamp).nanoseconds <= 15_000_000_000):
            return
        for _ in range(len(self.clouds)):
            cloud = self.clouds.popleft()
            stamp = Time.from_msg(cloud.header.stamp)
            if stamp.nanoseconds <= self.last_stamp or now-stamp.nanoseconds > 750_000_000:
                continue
            try:
                tf = self.buffer.lookup_transform('map', cloud.header.frame_id, stamp).transform
                base = self.buffer.lookup_transform('base_footprint', cloud.header.frame_id, stamp).transform
                if self.spawn_xy is None:
                    spawn = self.buffer.lookup_transform('map', 'base_footprint', stamp).transform.translation
                    self.spawn_xy = (spawn.x, spawn.y)
            except TransformException:
                self.clouds.append(cloud)
                continue
            rows = rotation_rows(tf.rotation)
            base_rows = rotation_rows(base.rotation)
            cells = set()
            marker_points = []
            traversed = set()
            tracked = self.hits
            for x, y, z in read_points(cloud, field_names=('x','y','z'), skip_nans=True):
                if not all(math.isfinite(v) for v in (x,y,z)):
                    continue
                bz = sum(v*p for v,p in zip(base_rows[2], (x,y,z))) + base.translation.z
                if not (.07 <= bz <= .40 or bz >= .52):
                    continue
                bx = sum(v*p for v,p in zip(base_rows[0], (x,y,z))) + base.translation.x
                by = sum(v*p for v,p in zip(base_rows[1], (x,y,z))) + base.translation.y
                if bz >= .52:
                    marker_points.append((bx, by, bz))
                    continue
                if -.6 <= bx <= 1.0 and abs(by) <= .55:
                    continue
                mx = sum(v*p for v,p in zip(rows[0], (x,y,z))) + tf.translation.x
                my = sum(v*p for v,p in zip(rows[1], (x,y,z))) + tf.translation.y
                cells.add((math.floor(mx/.05), math.floor(my/.05)))
                if not tracked:
                    continue
                # Use only the portion of the ray inside the low obstacle band.
                dx, dy = mx-tf.translation.x, my-tf.translation.y
                length = math.hypot(dx, dy)
                if length <= .10:
                    continue
                steps = math.ceil(length/.025)
                for step in range(1, steps):
                    fraction = step/steps
                    if (1-fraction)*length < .075:
                        break
                    height = base.translation.z + fraction*(bz-base.translation.z)
                    if .07 <= height <= .40:
                        cell = (math.floor((tf.translation.x+fraction*dx)/.05),
                                math.floor((tf.translation.y+fraction*dy)/.05))
                        if cell in tracked:
                            traversed.add(cell)
            self.marker_hint.publish(Bool(data=has_marker_sized_return(marker_points, self.marker['length_m'])))
            self.free_streak = {cell: self.free_streak.get(cell, 0)+1
                                for cell in traversed - cells}
            cleared = {cell for cell, count in self.free_streak.items() if count >= 3}
            self.hits.difference_update(cleared)
            self.hit_streak = {cell: min(10, self.hit_streak.get(cell, 0)+1) for cell in cells}
            self.hits.update(cell for cell, count in self.hit_streak.items() if count == 10)
            self.last_stamp = stamp.nanoseconds
            self.last_cloud_wall = time.monotonic()
            for face_id, (previous, observed, pose, count) in list(
                    self.pending_b_confirmations.items()):
                if self.last_stamp > max(previous, observed):
                    self.pending_b_confirmations[face_id] = (previous, observed, pose, count+1)
        if time.monotonic()-self.last_cloud_wall > 1.0:
            return

        base_changed = (self.collision_source is not self.map
                        or self.collision_hits != self.hits)
        if base_changed:
            self.collision_source = self.map
            self.collision_hits = frozenset(self.hits)
            self.collision_base = deepcopy(self.map)
            mark_spawn_clearance(self.collision_base, self.spawn_xy)
            info = self.collision_base.info
            origin = info.origin.position
            angle = yaw(info.origin.orientation)
            c, s = math.cos(angle), math.sin(angle)
            for x, y in self.hits:
                px, py = (x+.5)*.05-origin.x, (y+.5)*.05-origin.y
                ix = math.floor((c*px+s*py)/info.resolution)
                iy = math.floor((-s*px+c*py)/info.resolution)
                if 0 <= ix < info.width and 0 <= iy < info.height:
                    self.collision_base.data[iy*info.width+ix] = 100

        remembered = len(self.remembered_free)
        self.remember_no_return_rays(self.collision_base, now)
        if (base_changed or remembered != len(self.remembered_free)
                or self.collision_faces != self.confirmed_b_faces):
            msg = deepcopy(self.collision_base)
            angle = yaw(msg.info.origin.orientation)
            self.apply_remembered_free(msg, math.cos(angle), math.sin(angle))
            self.remove_marker_returns(msg)
            self.collision_output = msg
            self.collision_faces = self.confirmed_b_faces.copy()
        msg = self.collision_output
        # Both inputs are current. Use the stamp of the transformed cloud.
        msg.header.stamp = Time(nanoseconds=self.last_stamp).to_msg()
        self.publisher.publish(msg)
        # Share the collision-map stamp so consumers can wait for this exact
        # filtering update even when ROS delivers the two topics out of order.
        for face_id, (_, observation_stamp, confirmed, scans) in list(
                self.pending_b_confirmations.items()):
            if now - observation_stamp > 1_000_000_000:
                del self.pending_b_confirmations[face_id]
            elif scans >= 3:
                confirmed.header.stamp = msg.header.stamp
                self.b_confirmed_pub.publish(confirmed)
                self.b_face_publishers[face_id].publish(confirmed)
                del self.pending_b_confirmations[face_id]


def main():
    rclpy.init()
    node = LowObstacleMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
