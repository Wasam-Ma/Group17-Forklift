"""Run frontier observations before releasing the pickup interlock."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace
from functools import partial
import json
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
import rclpy
from tf2_ros import TransformException
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as NavigationPath
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from tf2_geometry_msgs import do_transform_pose_stamped
from sensor_msgs.msg import CameraInfo, LaserScan
from slam_toolbox.srv import SerializePoseGraph
from std_msgs.msg import Bool, String
from std_srvs.srv import SetBool

from .astar import create_planner
from .tracking import PLACEMENT_LATERAL_LIMIT, B_APPROACH_TOPIC, straight_run_waypoints
from .core import Config
from .exploration import CoverageSession, select_exploration_goal
from .exploration_node import ExplorationNode
from .map_adapter import LIVE_PLANNING_MAX_RESOLUTION, prepare_grid
from .ros_utils import yaw
from .b_region import camera_view_cells, covered_dead_end, enclosed_region, record_visible_cells, region_cell_key, still_enclosed, travel_cell
from .spatial_review import sweep_clearance, rectangle, polygon_at, convex_hull, point_segment_distance, recheck_circular_route, same_route_cells
from .geometry import compose, inverse, transport_targets


PLACEMENT_HEADING_LIMIT = .04
FACTORY_GUIDANCE_TURNS = {32: -1, 33: 1, 34: -1, 35: 1}
FACTORY_GUIDE_TURN_DISTANCE_M = 4.0


class StartupMapping(ExplorationNode):
    def __init__(self):
        super().__init__()
        self.declare_parameter('survey_targets_json', '{}')
        self.declare_parameter('survey_output', '')
        self.get_logger().info(f"Autonomous route planner: {self.p('algorithm')}")
        self.declare_parameter('loaded_radius', 1.23)
        self.declare_parameter('auto_pickup', False)
        self.declare_parameter('factory_guidance', False)
        self.declare_parameter('allow_unknown_b_search', False)
        self.declare_parameter('b_frontier_first', False)
        self.declare_parameter('b_observation_limit', 50)
        self.targets = self.parse_targets(self.p('survey_targets_json'))
        self.add_on_set_parameters_callback(self.validate_parameters)
        if not self.p('survey_output') or not math.isfinite(self.p('loaded_radius')) or self.p('loaded_radius') < 1.23:
            raise ValueError('Supply an output directory and a loaded radius of at least 1.23 m')
        self.output = Path(self.p('survey_output')).expanduser().resolve()
        self.output.mkdir(parents=True, exist_ok=False)
        self.ready = self.create_publisher(Bool, '/mapping/startup_ready', 10)
        self.goal = self.create_publisher(PoseStamped, '/mapping/startup_goal', 10)
        self.control = self.create_client(SetBool, '/mdp/follower/set_control')
        self.pickup = self.create_client(SetBool, '/task/pickup_handoff/set_enabled')
        self.pickup_status = {}
        self.pickup_status_at = -math.inf
        self.b_observation = None
        self.b_face_id = None
        self.confirmed_b_faces = {}
        self.blocked_b_faces = set()
        self.b_retry_samples = {}
        self.b_retry_map_key = None
        self.b_search_anchor = None
        self.b_view_route = None
        self.b_view_future = None
        self.b_route_retry_at = 0.0
        self.b_straight_retry_at = 0.0
        self.b_no_route_since = None
        self.b_no_route_attempts = 0
        self.b_view_worker = ThreadPoolExecutor(max_workers=1)
        self.route_check_worker = ThreadPoolExecutor(max_workers=1)
        self.delivery_plan_worker = ThreadPoolExecutor(max_workers=1)
        self.delivery_plan_job = None
        self.dropoff_clearance_job = None
        self.route_check_future = None
        self.route_check_result = None
        self.b_view_request = None
        self.b_first_stamp = 0
        self.b_sighting_stops = set()
        self.b_stopped_observations = {}
        self.b_planning_faces = {}
        self.b_still_since_ns = None
        self.b_motion_stamp_ns = 0
        self.create_subscription(Odometry, '/drive_controller/odom',
                                 self.observe_b_motion, qos_profile_sensor_data)
        self.b_candidate_pose = None
        self.b_candidate_face_id = None
        self.b_visited = []
        self.b_travelled_cells = set()
        self.b_camera_status = {}
        self.b_lidar_status = (False, -math.inf)
        self.b_viewed_cells = set()
        self.b_camera_coverage = set()
        self.b_searched_regions = {}
        self.b_region_map_key = None
        self.b_region = None
        self.b_region_check_at = 0.0
        self.b_region_sequence = 0
        if self.p('allow_unknown_b_search'):
            self.create_subscription(Bool, '/survey/b_lidar_hint', self.observe_b_lidar_hint, 10)
        self.b_search = 'waiting_for_lift'
        self.b_steps = 0
        self.b_reason = ''
        self.b_future = None
        self.b_route_deadline_ns = 0
        self.b_report = self.create_publisher(String, '/survey/b_search_status', 10)
        self.delivery_preview = self.create_publisher(
            String, '/survey/delivery_preview', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.last_delivery_key = None
        self.spawn_pose = None
        self.outbound_track = []
        self.return_plan_job = None
        self.return_replans = 0
        self.return_with_load = False
        self.delivery_state = 'planning'
        self.delivery_route = None
        self.delivery_future = None
        self.delivery_deadline = 0.0
        self.delivery_run = None
        self.verification_start_ns = 0
        self.verification_sample = None
        self.verification_entry = None
        self.create_subscription(PoseStamped, '/survey/pallet_verification/entry_pose',
                                 self.observe_verification_entry, 10)
        self.placement_measurement = None
        self.transport_status = self.create_publisher(String, '/task/transport_status', 10)
        profile_path = Path(get_package_share_directory('mdp_keran')) / 'config/footprint_profiles.json'
        self.empty_profile = json.loads(profile_path.read_text())['profiles']['unloaded']
        self.create_subscription(String, '/task/pickup_handoff_status', self.observe_pickup, 10)
        self.pallet_entry = None
        self.carried_run = None
        self.carried_pose = None
        self.carried_candidate = None
        self.carried_pose_source = None
        marker_config = Path(get_package_share_directory('group17_forklift')) / 'config/robot_parameters.json'
        marker = json.loads(marker_config.read_text())['dropoff_marker']
        self.dropoff_zone_size = marker['zone_size_m']
        self.dropoff_marker_half_width = marker['half_width_m']
        self.b_face_yaws = {face['id']: face['yaw_rad'] for face in marker['faces']}
        for face_id in self.b_face_yaws:
            if self.p('allow_unknown_b_search'):
                self.create_subscription(String, f'/survey/b/face_{face_id}/status',
                                         partial(self.observe_b_camera_status, face_id), 10)
            self.create_subscription(PoseStamped, f'/survey/b/face_{face_id}/map',
                                     partial(self.observe_b_candidate, face_id), 10)
            self.create_subscription(PoseStamped, f'/survey/b/face_{face_id}/confirmed_map',
                                     partial(self.observe_b, face_id), 10)
        self.lift_window_start = 0
        self.pose_wait_until = None
        self.create_subscription(PoseStamped, '/aruco/entry_pose', self.observe_carried_entry, 10)
        self.create_subscription(PoseStamped, '/survey/pallet_entry_map', self.observe_pallet, 10)
        self.serialize = self.create_client(SerializePoseGraph, '/slam_toolbox/serialize_map')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/mdp/follower_status', self.follower_status, qos)
        self.follow_path = self.create_publisher(NavigationPath, '/mapping/startup_path', qos)
        self.b_approach_path = self.create_publisher(NavigationPath, B_APPROACH_TOPIC, qos)
        self.placement_path = self.create_publisher(NavigationPath, '/mapping/delivery_placement_path', qos)
        self.reverse_path = self.create_publisher(NavigationPath, '/mapping/delivery_reverse_path', qos)
        self.survey_path = self.create_publisher(NavigationPath, '/mapping/survey_path', qos)
        self.create_subscription(NavigationPath, '/mdp/path', self.planner_path, qos)
        self.initial_inputs_ready = False
        self.clock_sample_ns = 0
        self.clock_advanced_at = -math.inf
        self.scan_header = None
        self.planner_start_status = ''
        self.create_subscription(LaserScan, '/scan', self.observe_start_scan, qos_profile_sensor_data)
        self.guide_log_at = {}
        self.guidance_frame = None
        self.guidance_hint = None
        self.guide_calibration = None
        self.guide_parallel_goal = None
        self.guide_turn_finished = False
        self.used_guidance_ids = set()
        if self.p('factory_guidance'):
            self.create_subscription(String, '/camera1/aruco_detections',
                                     self.observe_guidance, qos_profile_sensor_data)
            self.create_subscription(CameraInfo, '/camera1/camera_info',
                                     self.observe_guide_camera_info, qos_profile_sensor_data)
        self.create_subscription(String, '/mdp/status', self.observe_start_planner, qos)
        self.phase = 'survey'
        self.create_timer(.2, self.search_for_b, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.pending = None
        self.coverage_key = None
        self.step = None
        self.deadline = 0.0

    @staticmethod
    def parse_targets(value):
        targets = json.loads(value)
        if targets == {}:
            return targets
        if not isinstance(targets, dict) or set(targets) != {'pickup_approach', 'b_vehicle_stop'}:
            raise ValueError('Supply pickup_approach and b_vehicle_stop as [x,y] in map')
        for point in targets.values():
            if (not isinstance(point, list) or len(point) != 2 or
                    not all(type(v) in (int, float) and math.isfinite(v) for v in point)):
                raise ValueError('Target coordinates must be finite numbers')
        return targets

    def validate_parameters(self, parameters):
        for parameter in parameters:
            if parameter.name != 'survey_targets_json':
                continue
            if self.phase in ('covered', 'saving', 'ready', 'failed'):
                return SetParametersResult(successful=False, reason='Survey is already finalizing or stopped')
            try:
                self.parse_targets(parameter.value)
            except (ValueError, TypeError, OverflowError) as error:
                return SetParametersResult(successful=False, reason=str(error))
        return SetParametersResult(successful=True)

    def observe_pickup(self, msg):
        try:
            status = json.loads(msg.data)
        except ValueError:
            return
        if isinstance(status, dict):
            self.pickup_status = status
            self.pickup_status_at = time.monotonic()
            run = status.get('run_id')
            if run != self.carried_run or status.get('state') == 'FAILED':
                self.carried_run = run
                self.carried_candidate = self.carried_pose = self.carried_pose_source = None
                self.lift_window_start = 0
                self.pose_wait_until = None
            estimate = status.get('carried_pallet_in_base')
            if (self.carried_pose is None and run and status.get('pickup_complete') is True
                    and status.get('state') == 'TRANSPORT_REQUESTED'
                    and isinstance(estimate, (tuple, list)) and len(estimate) == 3
                    and all(isinstance(v, (int, float)) and math.isfinite(v) for v in estimate)):
                self.carried_pose = tuple(estimate)
                self.carried_pose_source = 'preinsertion_camera_and_insertion_odometry'
                self.get_logger().info(f'Recorded estimated lifted pallet pose for {run}: {self.carried_pose}')
            height = status.get('joint_position_m')
            target = status.get('lift_target_m')
            settled_height = (isinstance(height, (int, float)) and isinstance(target, (int, float))
                              and abs(height-target) <= .005)
            if (run and status.get('inserted') is True and settled_height
                    and status.get('state') in ('LIFTING', 'TRANSPORT_REQUESTED')):
                if not self.lift_window_start:
                    self.lift_window_start = self.get_clock().now().nanoseconds
            else:
                self.lift_window_start = 0
                self.carried_candidate = None

    def observe_carried_entry(self, msg):
        if not self.lift_window_start or self.carried_pose is not None:
            return
        if msg.header.frame_id != 'base_footprint' or time.monotonic()-self.pickup_status_at > 1.0:
            return
        stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        if stamp < self.lift_window_start or not self.stamp_ok(stamp, .75):
            return
        try:
            p = msg.pose.position
            sample = compose((p.x, p.y, yaw(msg.pose.orientation)), (.30, 0., 0.))
        except ValueError:
            return
        previous = self.carried_candidate
        if previous is not None and stamp <= previous[0]:
            return
        if previous is not None:
            old = previous[1]
            angle = sample[2]-old[2]
            delta = math.atan2(math.sin(angle), math.cos(angle))
            if math.dist(sample[:2], old[:2]) <= .025 and abs(delta) <= .08:
                self.carried_pose = ((sample[0]+old[0])/2, (sample[1]+old[1])/2, old[2]+delta/2)
                self.carried_pose_source = 'two_post_lift_base_frame_observations'
                self.get_logger().info(f'Recorded lifted pallet pose for {self.carried_run}: {self.carried_pose}')
                return
        self.carried_candidate = stamp, sample

    def observe_b(self, face_id, msg):
        if (msg.header.frame_id != 'map' or self.delivery_run is not None
                or face_id in self.blocked_b_faces):
            return
        stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        if not self.stamp_ok(stamp, 1.0):
            return
        self.confirmed_b_faces[face_id] = msg
        if self.b_search not in ('B_FOUND', 'releasing') and face_id not in self.blocked_b_faces:
            self.b_observation = msg
            self.b_face_id = face_id

    def observe_b_candidate(self, face_id, msg):
        if face_id in self.blocked_b_faces:
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if msg.header.frame_id == 'map' and self.stamp_ok(stamp, 1.0):
            if (self.b_search == 'confirming_stopped_b' and self.b_still_since_ns is not None
                    and stamp >= self.b_still_since_ns + 300_000_000):
                samples = self.b_stopped_observations.setdefault(face_id, [])
                samples.append((stamp, msg.pose))
                del samples[:-12]
            position = msg.pose.position
            key = region_cell_key((position.x, position.y))
            for region_id, (cells, _) in list(self.b_searched_regions.items()):
                if key in cells:
                    del self.b_searched_regions[region_id]
                    self.b_viewed_cells.difference_update(cells)
                    self.get_logger().info(f'B search: new sighting reopened region {region_id}')
            if stamp > self.b_first_stamp:
                self.b_first_stamp = stamp
                self.b_candidate_pose = msg.pose.position
                self.b_candidate_face_id = face_id

    def observe_b_motion(self, msg):
        stamp = msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec
        if stamp <= self.b_motion_stamp_ns or not self.stamp_ok(stamp, .5):
            return
        twist = msg.twist.twist
        speed = math.hypot(twist.linear.x, twist.linear.y)
        if not (speed <= .02 and abs(twist.angular.z) <= .03):
            self.b_still_since_ns = None
            self.b_stopped_observations.clear()
        elif self.b_still_since_ns is None:
            self.b_still_since_ns = stamp
        self.b_motion_stamp_ns = stamp

    def stop_b_search(self, outcome, reason=''):
        self.guide_parallel_goal = None
        self.guide_turn_finished = False
        self.b_reason = reason
        if reason:
            self.get_logger().warning(f'B search: {reason}')
        self.survey_path.publish(NavigationPath())
        self.b_outcome = outcome
        if self.control.service_is_ready():
            self.b_future = self.control.call_async(SetBool.Request(data=False))
            self.b_deadline = time.monotonic() + 5
            self.b_search = 'releasing'
        else:
            self.b_search = 'release_service_unavailable'

    def b_search_clearance(self, pose, waypoints, radius):
        return sweep_clearance(
            self.grid, [pose, *waypoints], [(0., 0.)], radius,
            ignore_unknown=self.p('allow_unknown_b_search'), contacts_only=True)

    def moving_route_clearance(self, mode, pose, poses, radius, ignore_unknown=False):
        """Refresh a rolling route check without blocking ROS pose callbacks."""
        route = tuple(poses)
        key = (mode, self.map_key, route, radius, ignore_unknown)
        if self.route_check_future is not None:
            future, request_key, checked_grid, requested_at = self.route_check_future
            if future.done():
                self.route_check_future = None
                try:
                    start, check = future.result()
                except Exception as error:
                    self.get_logger().warning(f'Route clearance check failed: {error}')
                else:
                    self.route_check_result = request_key, start, requested_at, check, checked_grid

        previous = None
        if self.route_check_result is not None:
            checked_key, start, _, check, checked_grid = self.route_check_result
            if checked_key == key and not check['clear'] and math.dist(start[:2], pose[:2]) <= .08:
                return check
            same_route = checked_key[0] == mode and checked_key[2:] == key[2:]
            if check['clear'] and same_route:
                points = (start, *route)
                if any(point_segment_distance(pose[:2], a[:2], b[:2]) <= .08
                       for a, b in zip(points, points[1:])):
                    previous = checked_grid, start, check
                    if checked_key == key:
                        return check
                    if same_route_cells(
                            checked_grid, self.grid, points, radius+.08,
                            ignore_unknown=ignore_unknown):
                        self.route_check_result = key, start, time.monotonic(), check, self.grid
                        return check

        if self.route_check_future is None:
            future = self.route_check_worker.submit(
                recheck_circular_route, self.grid, pose, route, radius+.08,
                ignore_unknown, previous)
            self.route_check_future = future, key, self.grid, time.monotonic()
        publisher = {'b_search': self.survey_path, 'approach': self.b_approach_path}.get(mode, self.follow_path)
        publisher.publish(NavigationPath())
        return None

    def observe_b_camera_status(self, face_id, msg):
        self.b_camera_status[face_id] = msg.data, time.monotonic()

    def observe_b_lidar_hint(self, msg):
        self.b_lidar_status = msg.data, time.monotonic()

    def queue_b_frontier(self, pose, radius, *, preselected=False):
        board = self.b_search_anchor[1] if self.b_search_anchor is not None else None
        self.b_view_request = self.b_search_anchor, pose[:2], preselected
        self.b_view_future = self.b_view_worker.submit(
            self.route_to_b_frontier, self.grid, pose, radius, self.config,
            board, tuple(self.b_visited),
            frozenset().union(*(cells for cells, _ in self.b_searched_regions.values())),
            self.p('allow_unknown_b_search'), self.p('algorithm'))

    def update_b_searched_regions(self, pose, now):
        if not self.p('allow_unknown_b_search') or now < self.b_region_check_at:
            return
        self.b_region_check_at = now + 1.0
        if self.b_region_map_key != self.map_key:
            self.b_region_map_key = self.map_key
            self.b_region = None
            for region_id, (_, walls) in list(self.b_searched_regions.items()):
                if not still_enclosed(self.grid, walls):
                    del self.b_searched_regions[region_id]
                    self.b_viewed_cells.clear()
                    self.get_logger().info(f'B search: reopened region {region_id}')
        hint, at = self.b_lidar_status
        if hint or now-at > .75 or any(
                self.b_camera_status.get(face, ('', -math.inf))[0] != 'marker_not_uniquely_visible'
                or now-self.b_camera_status[face][1] > .75 for face in self.b_face_yaws):
            return
        try:
            camera = self.buffer.lookup_transform('map', 'camera1_optical_frame', Time()).transform
        except TransformException:
            return
        q = camera.rotation
        heading = math.atan2(2*(q.y*q.z-q.w*q.x), 2*(q.x*q.z+q.w*q.y))
        self.b_camera_coverage.update(camera_view_cells(
            self.grid, (camera.translation.x, camera.translation.y), heading))
        try:
            cell = self.grid.world_to_cell(*pose[:2])
        except ValueError:
            return
        if self.b_region is None or cell not in self.b_region[0]:
            self.b_region = enclosed_region(self.grid, cell)
        if self.b_region is None:
            return
        interior, boundary = self.b_region
        centers = {region_cell_key(self.grid.cell_to_world(c)): self.grid.cell_to_world(c)
                   for c in interior}
        if any(centers.keys() == cells for cells, _ in self.b_searched_regions.values()):
            return
        record_visible_cells(self.grid, camera, centers, self.b_viewed_cells)
        if centers.keys() <= self.b_viewed_cells:
            self.b_region_sequence += 1
            self.b_searched_regions[self.b_region_sequence] = (
                set(centers), tuple(self.grid.cell_to_world(c) for c in boundary))
            self.get_logger().info(
                f'B search: sealed region {self.b_region_sequence} searched ({len(centers)} cells)')

    def b_view_heading(self, goal, heading):
        if not self.p('allow_unknown_b_search') or not self.b_camera_coverage:
            return heading
        def gain(angle):
            return len(camera_view_cells(self.grid, goal, angle) - self.b_camera_coverage)
        forward = gain(heading)
        side = max((heading+math.pi/2, heading-math.pi/2), key=gain)
        return side if gain(side) >= max(12, forward+8) else heading

    def b_viewpoint_used(self, x, y):
        return (any(region_cell_key((x, y)) in cells for cells, _ in self.b_searched_regions.values())
                or any(math.dist((x, y), point) < .45 for point in self.b_visited))

    def skip_covered_dead_end(self, goal, heading):
        if (not self.p('allow_unknown_b_search') or self.stamp_ok(self.b_first_stamp, 1.0)
                or not covered_dead_end(self.grid, goal, heading, self.b_camera_coverage)):
            return False
        self.get_logger().info(
            f'B search: skipping covered dead end at ({goal[0]:.2f}, {goal[1]:.2f})',
            throttle_duration_sec=2.0)
        return True

    def observe_guide_camera_info(self, msg):
        fx, cx, fy = msg.k[0], msg.k[2], msg.k[4]
        if msg.width and msg.height and all(math.isfinite(v) and v > 0 for v in (fx, cx, fy)):
            self.guide_calibration = fx/msg.width, cx/msg.width, fy/msg.height

    def observe_guidance(self, msg):
        try:
            frame = json.loads(msg.data)
            stamp = int(frame['sec'])*1_000_000_000 + int(frame['nanosec'])
            frame_width = float(frame['width'])
            if frame_width <= 0:
                return
            fresh = self.stamp_ok(stamp, .75)
            searching = self.b_search in ('between_turns', 'moving', 'turning')
            candidates = []
            for marker_id, corners in frame['markers']:
                if marker_id not in FACTORY_GUIDANCE_TURNS:
                    continue
                size = min(math.dist(corners[i], corners[(i+1)%4]) for i in range(4))
                center = sum(point[0] for point in corners)/4
                offset = abs(center/frame_width-.5)
                minimum = max(12., .025*frame_width)
                if not searching:
                    decision = f'inactive_search_phase:{self.b_search}'
                elif not fresh:
                    decision = 'stale_camera_frame'
                elif marker_id in self.used_guidance_ids:
                    decision = 'already_used'
                elif size < minimum:
                    decision = 'too_small'
                elif offset > .35:
                    decision = 'off_center'
                else:
                    decision = 'eligible_frame'
                    height = (math.dist(corners[0], corners[3])+
                              math.dist(corners[1], corners[2]))/2
                    candidates.append((size, marker_id, height, center))
                self.log_guide_detection(marker_id, decision, size, minimum, offset)
            if not candidates:
                return
            size, marker_id, height_px, center_px = max(candidates)
            previous = self.guidance_frame
            self.guidance_frame = (marker_id, stamp)
            if previous is None or previous[0] != marker_id or not 0 < stamp-previous[1] <= 750_000_000:
                self.log_guide_detection(marker_id, 'awaiting_second_frame', size)
                return
            try:
                observed_x, observed_y, heading = self.current_pose()
            except (ValueError, TransformException):
                self.log_guide_detection(marker_id, 'vehicle_pose_unavailable', size)
                return
        except (KeyError, TypeError, ValueError, IndexError):
            return
        # Each sign's normal faces the incoming aisle. Compute the turn
        # from its approach direction, independent of steering corrections.
        incoming = math.pi/2 if FACTORY_GUIDANCE_TURNS[marker_id] < 0 else 0.0
        if abs(math.remainder(heading-incoming, 2*math.pi)) > .45:
            self.log_guide_detection(marker_id, 'wrong_approach_heading', size)
            return
        if self.guide_calibration is None or height_px <= 0 or not frame.get('height'):
            self.log_guide_detection(marker_id, 'camera_calibration_unavailable', size)
            return
        fx, cx, fy = self.guide_calibration
        depth = .8*fy*float(frame['height'])/height_px
        camera_left = depth*(cx-center_px/frame_width)/fx
        sign_x = observed_x + depth*math.cos(heading) - camera_left*math.sin(heading)
        sign_y = observed_y + depth*math.sin(heading) + camera_left*math.cos(heading)
        self.guidance_hint = marker_id, stamp, incoming, sign_x, sign_y
        self.log_guide_detection(marker_id, 'confirmed', size, distance=depth)

    def log_guide_detection(self, marker_id, decision, size, minimum=None, offset=None, *, distance=None):
        key = marker_id, decision
        now = time.monotonic()
        if now-self.guide_log_at.get(key, -math.inf) < 2.0:
            return
        self.guide_log_at[key] = now
        detail = f' min_px={minimum:.1f} center_offset={offset:.3f}' if minimum is not None else ''
        if distance is not None:
            detail += f' distance_m={distance:.2f}'
        self.get_logger().info(
            f'Factory guide {marker_id}: {decision} size_px={size:.1f}{detail}')

    def guided_b_viewpoint(self, pose, radius):
        if self.guide_parallel_goal is not None:
            if not self.guide_turn_finished:
                return None
            marker_id, goal = self.guide_parallel_goal
            self.guide_parallel_goal = None
            self.guide_turn_finished = False
            if self.b_search_clearance(pose, [goal], radius+.08)['clear']:
                self.get_logger().info(f'Factory guide {marker_id}: advancing parallel to wall')
                return goal
            self.get_logger().warning(f'Factory guide {marker_id}: parallel route blocked after turning')
            return None
        if self.guidance_hint is None or self.b_search_anchor is not None:
            return None
        marker_id, stamp, heading, sign_x, sign_y = self.guidance_hint
        heading_change = abs(math.remainder(pose[2]-heading, 2*math.pi))
        if not self.stamp_ok(stamp, 6.) or heading_change > .45:
            self.guidance_hint = None
            return None
        c, s = math.cos(heading), math.sin(heading)
        dx, dy = sign_x-pose[0], sign_y-pose[1]
        remaining = dx*c+dy*s
        if not FACTORY_GUIDE_TURN_DISTANCE_M-.15 <= remaining <= FACTORY_GUIDE_TURN_DISTANCE_M+5.:
            return None
        turn_x = sign_x-FACTORY_GUIDE_TURN_DISTANCE_M*c
        turn_y = sign_y-FACTORY_GUIDE_TURN_DISTANCE_M*s
        side = FACTORY_GUIDANCE_TURNS[marker_id]
        direction = heading+side*math.pi/2
        turn = (turn_x, turn_y, direction)
        for length in (4., 2.5, 1.5):
            goal = (turn_x+length*math.cos(direction), turn_y+length*math.sin(direction), direction)
            if (not self.b_viewpoint_used(*goal[:2])
                    and self.b_search_clearance(pose, [turn, goal], radius+.08)['clear']):
                self.used_guidance_ids.add(marker_id)
                self.guidance_hint = None
                self.guide_parallel_goal = marker_id, goal
                self.get_logger().info(
                    f'Factory guide {marker_id}: aligning to sign and turning at {FACTORY_GUIDE_TURN_DISTANCE_M:.1f} m')
                return turn
        self.get_logger().info(f'Factory guide {marker_id}: no clear approach and parallel route',
                               throttle_duration_sec=3.0)
        return None

    def next_b_viewpoint(self, pose, radius):
        guided = self.guided_b_viewpoint(pose, radius)
        if guided is not None:
            return guided
        x, y, heading = pose
        candidate = self.b_candidate_pose
        aim = heading if candidate is None else math.atan2(candidate.y-y, candidate.x-x)
        long_straight = self.p('allow_unknown_b_search') and not self.p('b_frontier_first')
        distances = (12., 8., 5., 1., .60) if self.p('allow_unknown_b_search') else (1., .60)
        offsets = (.55, -.55, 1.1, -1.1, math.pi/2, -math.pi/2)
        choices = [(d, o) for d in distances for o in (0., *offsets)]
        if long_straight:
            choices = [(d, 0.) for d in distances[:3]]
            choices.extend((d, o) for d in distances[:3] for o in offsets)
            choices.extend((d, o) for d in distances[3:] for o in (0., *offsets))
        for distance, offset in choices:
            direction = aim + offset
            gx, gy = x+distance*math.cos(direction), y+distance*math.sin(direction)
            if self.b_viewpoint_used(gx, gy) or self.skip_covered_dead_end((gx, gy), direction):
                continue
            look = direction
            if candidate is not None:
                look = math.atan2(candidate.y-gy, candidate.x-gx)
            elif not long_straight:
                look = self.b_view_heading((gx, gy), direction)
            goal = (gx, gy, look)
            if (long_straight and not self.stamp_ok(self.b_first_stamp, 1.0)
                    and not self.has_unsearched_stretch(pose, goal)):
                continue
            planning_radius = radius + .08 if long_straight else radius
            if self.b_search_clearance(pose, [goal], planning_radius)['clear']:
                return goal
        return None

    def has_unsearched_stretch(self, start, goal):
        steps = math.ceil(math.dist(start[:2], goal[:2]))
        sample = [travel_cell(tuple(a+(b-a)*i/steps for a,b in zip(start[:2], goal[:2])))
                  for i in range(1, steps+1)]
        return bool(sample) and sum(cell not in self.b_travelled_cells for cell in sample)*2 >= len(sample)

    def extend_b_straight(self, pose, radius, now):
        if now < self.b_straight_retry_at:
            return
        x, y, heading = self.b_turn_pose
        c, s = math.cos(heading), math.sin(heading)
        dx, dy = x-pose[0], y-pose[1]
        if not .25 <= c*dx+s*dy <= 6.0 or abs(-s*dx+c*dy) > .08:
            return
        if abs(math.remainder(pose[2]-heading, 2*math.pi)) > .15:
            return
        self.b_straight_retry_at = now + 1.0
        for length in (12., 8., 5., 2.):
            next_goal = (x+length*c, y+length*s, heading)
            if (self.b_viewpoint_used(*next_goal[:2])
                    or self.skip_covered_dead_end(next_goal[:2], heading)
                    or not self.has_unsearched_stretch(self.b_turn_pose, next_goal)):
                continue
            check = self.b_search_clearance(pose, [next_goal], radius+.08)
            if check['clear']:
                key = ('b_search', self.map_key, (next_goal,), radius, True)
                self.route_check_result = key, pose, time.monotonic(), check, self.grid
                self.b_steps += 1
                self.b_visited.append(next_goal[:2])
                self.b_turn_pose = next_goal
                self.b_route_deadline_ns = self.get_clock().now().nanoseconds + 60_000_000_000
                return

    @staticmethod
    def route_to_b_frontier(source, pose, radius, config, board, visited, searched, broad_scan=False, algorithm='astar'):
        broad_scan = broad_scan and board is None
        if broad_scan:
            config = replace(config, minimum_travel=2.0, minimum_gain_area=.08, exclusion_radius=1.0)
        focus_areas = (None,)
        if board is not None:
            x, y, _ = board
            focus_areas = ((x-4., y-4., x+4., y+4.), None)
        for focus in focus_areas:
            report = select_exploration_goal(
                source, pose, radius, config, algorithm=algorithm,
                excluded=visited, focus_bounds=focus,
                exclude_goal=lambda point: region_cell_key(point) in searched,
                travel_cost_weight=.25 if broad_scan else 1.0, coarse_frontiers=broad_scan)
            if report['status'] == 'success':
                goal = report['selected_pose']
                route = [(*point, goal[2]) for point in report['path_map'][1:-1]] + [goal]
                return straight_run_waypoints(pose, route), focus is not None, report['predicted_boundary_area_m2']
        return None

    def b_retry_clearance_samples(self, face):
        samples = []
        for forward in range(-14, 1):
            for sideways in range(-5, 6):
                x, y, _ = compose(face, (.25*forward, .25*sideways, 0.))
                try:
                    col, row = self.grid.world_to_cell(x, y)
                except ValueError:
                    continue
                if self.grid.rows[row][col] != 0:
                    samples.append((x, y))
        return samples

    def reconsider_b_faces(self):
        if self.grid is None or self.map_key == self.b_retry_map_key:
            return
        self.b_retry_map_key = self.map_key
        for face_id, samples in list(self.b_retry_samples.items()):
            cleared = 0
            for x, y in samples:
                try:
                    col, row = self.grid.world_to_cell(x, y)
                except ValueError:
                    continue
                cleared += self.grid.rows[row][col] == 0
            if cleared >= 4:
                self.blocked_b_faces.discard(face_id)
                self.b_sighting_stops.discard(face_id)
                self.confirmed_b_faces.pop(face_id, None)
                del self.b_retry_samples[face_id]
                self.get_logger().info(
                    f'B face {face_id}: new free space near the approach; requesting a fresh observation')

    def log_b_rescan_failure(self, stopped, now):
        sim_now = self.get_clock().now().nanoseconds
        self.get_logger().warning(
            f'B search: {self.b_reason}; stopped={stopped}, '
            f'motion_age_s={(sim_now-self.b_motion_stamp_ns)/1e9:.3f}')
        for face in sorted(self.b_face_yaws):
            status, updated = self.b_camera_status.get(face, ('missing', now))
            samples = self.b_stopped_observations.get(face, ())
            observation = self.confirmed_b_faces.get(face)
            reasons = []
            if face in self.blocked_b_faces:
                reasons.append('face_blocked')
            if not samples:
                reasons.append('no_stopped_camera_sample')
            if observation is None:
                reasons.append('no_confirmed_map_pose')
            else:
                stamp = Time.from_msg(observation.header.stamp).nanoseconds
                if self.map_stamp_ns < stamp:
                    reasons.append(f'map_behind_pose_s={(stamp-self.map_stamp_ns)/1e9:.3f}')
                if not self.stamp_ok(stamp, 1.0):
                    reasons.append(f'map_pose_age_s={(sim_now-stamp)/1e9:.3f}')
                for sample_stamp, sample in list(samples)[-3:]:
                    dt = (stamp-sample_stamp)/1e9
                    point = observation.pose.position
                    distance = math.hypot(point.x-sample.position.x, point.y-sample.position.y)
                    delta = yaw(sample.orientation)-yaw(observation.pose.orientation)
                    angle = abs(math.atan2(math.sin(delta), math.cos(delta)))
                    failed = [name for name, reject in (
                        ('time', not 0 <= dt <= .75), ('position', distance > .12),
                        ('yaw', angle > .10)) if reject]
                    reasons.append(f'dt_s={dt:.3f} offset_m={distance:.3f} '
                                   f'yaw_deg={math.degrees(angle):.2f} failed={failed}')
            self.get_logger().warning(
                f'B rescan face {face}: camera={status} camera_age_s={now-updated:.3f} '
                f'stopped_samples={len(samples)} details={reasons}')

    def search_for_b(self):
        if self.phase != 'pickup_started':
            return
        now = time.monotonic()
        if (self.spawn_pose is not None and self.frame == 'map'
                and self.delivery_state not in ('planning_return', 'complete', 'failed')
                and getattr(self, 'delivery_leg', None) not in ('reverse', 'return_home')):
            try:
                pose = self.current_pose()
            except (ValueError, TransformException):
                pass
            else:
                previous = self.outbound_track[-1] if self.outbound_track else self.spawn_pose
                if math.dist(previous[:2], pose[:2]) >= .50:
                    self.outbound_track.append(pose)
        status = self.pickup_status
        # Transport uses the last confirmed state for this run until it changes.
        lifted = (bool(status.get('run_id'))
                  and status.get('state') == 'TRANSPORT_REQUESTED'
                  and status.get('inserted') is True and status.get('lifted') is True)
        self.b_report.publish(String(data=json.dumps(dict(
            state=self.b_search, b_face_id=self.b_face_id, delivery_state=self.delivery_state,
            delivery_leg=getattr(self, 'delivery_leg', None),
            b_side=self.delivery_route.get('b_side') if self.delivery_route else None, pallet_inside_b=(self.placement_measurement or {}).get('pallet_inside_b'),
            fork_clearance_m=(self.placement_measurement or {}).get('fork_clearance_m'),
            pallet_lateral_offset_m=(self.placement_measurement or {}).get('pallet_lateral_offset_m'), lifted=lifted, run_id=status.get('run_id'), observation_steps=self.b_steps, reason=self.b_reason))))
        if self.b_search == 'B_FOUND':
            self.execute_delivery(lifted, status.get('run_id'), now)
            return
        if self.b_search == 'B_NOT_FOUND':
            if self.delivery_state == 'planning':
                if not lifted:
                    return
                self.return_with_load = True
                self.delivery_route = {}
                self.delivery_run = status['run_id']
                self.delivery_state = 'planning_return'
                self.delivery_deadline = now + 15
                self.get_logger().info(f'No usable B face ({self.b_reason}); returning to spawn with pallet')
            self.execute_delivery(lifted, status.get('run_id'), now)
            return
        if self.b_search in ('release_service_unavailable',
                             'release_failed', 'lift_feedback_lost', 'turn_failed'):
            return
        if self.b_search == 'releasing':
            if self.b_future.done():
                try:
                    self.b_search = self.b_outcome if self.b_future.result().success else 'release_failed'
                    if self.b_search == 'confirming_stopped_b':
                        self.b_still_since_ns = None
                        self.b_stopped_observations.clear()
                        self.b_planning_faces.clear()
                        self.b_deadline = now + 6.0
                except Exception:
                    self.b_search = 'release_failed'
            elif now >= self.b_deadline:
                self.b_search = 'release_failed'
            return
        if not lifted:
            if self.b_search in ('acquiring', 'turning', 'between_turns'):
                self.stop_b_search('lift_feedback_lost')
            return
        if self.b_search in ('waiting_for_lift', 'waiting_for_carried_pose'):
            if self.pose_wait_until is None:
                self.pose_wait_until = now + 4.0
            if self.carried_pose is None and now < self.pose_wait_until:
                self.b_search = 'waiting_for_carried_pose'
                return
        if self.b_retry_samples:
            self.reconsider_b_faces()
        for face_id, observation in self.confirmed_b_faces.items():
            if face_id not in self.blocked_b_faces:
                stamp = observation.header.stamp.sec*1_000_000_000 + observation.header.stamp.nanosec
                if self.stamp_ok(stamp, 1.0):
                    self.b_face_id, self.b_observation = face_id, observation
                    break
        msg = self.b_observation
        confirmed = msg is not None and self.stamp_ok(
            msg.header.stamp.sec*1_000_000_000 + msg.header.stamp.nanosec, 1.0)
        if self.b_search == 'confirming_stopped_b':
            stopped = (self.b_still_since_ns is not None
                       and self.b_motion_stamp_ns-self.b_still_since_ns >= 300_000_000
                       and self.stamp_ok(self.b_motion_stamp_ns, .5))
            ready_faces = {}
            if stopped:
                for face_id, observation in self.confirmed_b_faces.items():
                    map_stamp = Time.from_msg(observation.header.stamp).nanoseconds
                    if (face_id in self.blocked_b_faces or self.map_stamp_ns < map_stamp
                            or not self.stamp_ok(map_stamp, 1.0)):
                        continue
                    point = observation.pose.position
                    heading = yaw(observation.pose.orientation)
                    for stamp, pose in self.b_stopped_observations.get(face_id, ()):
                        angle = yaw(pose.orientation)-heading
                        if (stamp <= map_stamp and map_stamp-stamp <= 750_000_000
                                and math.hypot(point.x-pose.position.x, point.y-pose.position.y) <= .12
                                and abs(math.atan2(math.sin(angle), math.cos(angle))) <= .10):
                            ready_faces[face_id] = observation
                            break
            if ready_faces:
                self.b_planning_faces = ready_faces
                if self.b_face_id not in ready_faces:
                    self.b_face_id = next(iter(ready_faces))
                self.b_observation = ready_faces[self.b_face_id]
                self.b_search = 'B_FOUND'
                self.get_logger().info(f'Stopped rescan accepted for B faces {list(ready_faces)}')
            elif now >= self.b_deadline:
                self.b_search = 'between_turns' if stopped else 'turn_failed'
                self.b_reason = 'b_stopped_rescan_timeout' if stopped else 'b_stop_unverified'
                self.log_b_rescan_failure(stopped, now)
            return
        sighted = (self.b_candidate_face_id is not None
                   and self.b_candidate_face_id not in self.b_sighting_stops
                   and self.stamp_ok(self.b_first_stamp, 1.0))
        if confirmed or sighted:
            if self.b_candidate_face_id is not None:
                self.b_sighting_stops.add(self.b_candidate_face_id)
            self.get_logger().info('B sighted; stopping before approach planning')
            self.stop_b_search('confirming_stopped_b')
            return
        try:
            pose = self.current_pose()
        except (ValueError, TransformException) as error:
            if self.b_search in ('acquiring', 'turning'):
                self.stop_b_search('between_turns', str(error))
            return
        self.update_b_searched_regions(pose, now)
        if self.p('allow_unknown_b_search'):
            self.b_travelled_cells.add(travel_cell(pose[:2]))
        radius = self.p('loaded_radius') + .12
        if self.carried_pose is not None:
            pallet = polygon_at(rectangle(-.30,-.40,.60,.80), self.carried_pose)
            radius = max(radius, max(math.hypot(*p) for p in pallet) + .22)
        if self.frame != 'map':
            self.stop_b_search('turn_failed', 'map_frame_unavailable')
            return
        if self.b_search == 'acquiring':
            if self.b_future.done():
                try:
                    if self.b_future.result().success:
                        self.b_search = 'turning'
                        travel_budget = 180 if self.b_view_route else 30
                        self.b_route_deadline_ns = self.get_clock().now().nanoseconds + travel_budget*1_000_000_000
                    else:
                        self.stop_b_search('turn_failed')
                except Exception:
                    self.stop_b_search('turn_failed')
            elif now >= self.b_deadline:
                self.stop_b_search('turn_failed', 'follower_acquire_timeout')
            return
        if self.b_search == 'turning':
            if self.get_clock().now().nanoseconds >= self.b_route_deadline_ns:
                self.stop_b_search('between_turns' if self.b_view_route else 'turn_failed',
                                   'observation_route_timeout')
                return
            route = self.b_view_route
            if route:
                while len(route) > 1 and math.dist(pose[:2], route[0][:2]) <= .08:
                    route.pop(0)
            clearance = self.moving_route_clearance(
                'b_search', pose, route or [self.b_turn_pose], radius,
                self.p('allow_unknown_b_search'))
            if clearance is None:
                return
            if not clearance['clear']:
                blockers = {}
                for contact in clearance['blocked_cells']:
                    category = contact['category']
                    cell = tuple(contact['cell'])
                    point = self.grid.cell_to_world(cell)
                    distance = math.dist(pose[:2], point)
                    detail = blockers.setdefault(category, {'count': 0, 'nearest_m': math.inf})
                    detail['count'] += 1
                    if distance < detail['nearest_m']:
                        detail.update(nearest_m=distance, cell=cell, position_map=point)
                if clearance['outside_map']:
                    blockers['map_boundary'] = {
                        'clearance_m': clearance['clearance_lower_bounds_m']['boundary']}
                self.stop_b_search('between_turns', 'observation_route_blocked')
                self.get_logger().warning(
                    f'Observation route blockers (nearest to vehicle, radius={radius:.3f}m): {blockers}')
                return
            # Check fresh hints while approaching a junction, before passing the sign.
            if self.guidance_hint is not None and len(self.b_visited) < self.p('b_observation_limit'):
                guided = self.guided_b_viewpoint(pose, radius)
                if guided is not None:
                    self.b_view_route = route = None
                    self.b_steps += 1
                    self.b_visited.append(guided[:2])
                    self.b_turn_pose = guided
                    self.b_route_deadline_ns = self.get_clock().now().nanoseconds + 60_000_000_000
            if (self.p('b_frontier_first') and self.b_view_future is None
                    and len(self.b_visited) < self.p('b_observation_limit')
                    and (not route or len(route) == 1)
                    and .12 <= math.dist(pose[:2], self.b_turn_pose[:2]) <= 2.0):
                self.queue_b_frontier(self.b_turn_pose, radius, preselected=True)
                self.get_logger().info('Preselecting the next B observation from the final route leg')
            if not route and self.guide_parallel_goal is None and len(self.b_visited) < self.p('b_observation_limit'):
                if self.p('allow_unknown_b_search') and not self.p('b_frontier_first'):
                    self.extend_b_straight(pose, radius, now)
                elif (not self.p('b_frontier_first')
                      and math.dist(pose[:2], self.b_turn_pose[:2]) <= .30):
                    next_view = self.next_b_viewpoint(pose, radius)
                    if next_view is not None:
                        self.b_steps += 1
                        self.b_visited.append(next_view[:2])
                        self.b_turn_pose = next_view
                        self.b_route_deadline_ns = self.get_clock().now().nanoseconds + 30_000_000_000
            path = NavigationPath()
            path.header.frame_id = 'map'
            path.header.stamp = self.get_clock().now().to_msg()
            for x, y, heading in route or [self.b_turn_pose]:
                target = PoseStamped()
                target.header = path.header
                target.pose.position.x, target.pose.position.y = float(x), float(y)
                target.pose.orientation.z = math.sin(heading/2)
                target.pose.orientation.w = math.cos(heading/2)
                path.poses.append(target)
            self.survey_path.publish(path)
            return
        if len(self.b_visited) >= self.p('b_observation_limit'):
            self.stop_b_search('B_NOT_FOUND', 'observation_limit_reached')
        elif self.control.service_is_ready():
            self.b_view_route = None
            goal = self.guided_b_viewpoint(pose, radius) if self.guide_turn_finished else None
            if (goal is None and not self.p('b_frontier_first') and self.b_search_anchor is None
                    and self.b_view_future is None
                    and now >= self.b_route_retry_at):
                goal = self.next_b_viewpoint(pose, radius)
            if goal is None:
                if self.b_view_future is None:
                    if now < self.b_route_retry_at:
                        return
                    self.queue_b_frontier(pose, radius)
                    self.get_logger().info('Searching for a reachable B observation route')
                    return
                if not self.b_view_future.done():
                    return
                try:
                    result = self.b_view_future.result()
                except ValueError as error:
                    self.get_logger().warning(f'B observation planning failed: {error}')
                    result = None
                finally:
                    self.b_view_future = None
                anchor, start, preselected = self.b_view_request
                if anchor != self.b_search_anchor or math.dist(start, pose[:2]) > .15:
                    return
                if result is not None:
                    waypoints, near_b, gain = result
                    if not self.b_search_clearance(pose, waypoints, radius)['clear']:
                        result = None
                if result is None and preselected:
                    return
                if result is None and self.p('b_frontier_first') and anchor is None:
                    goal = self.next_b_viewpoint(pose, radius)
                    if goal is not None:
                        self.get_logger().info('No reachable frontier; using a direct B observation point')
                if result is None and goal is None:
                    if self.b_no_route_since is None:
                        self.b_no_route_since = now
                    self.b_no_route_attempts += 1
                    if self.b_no_route_attempts >= 3 and now-self.b_no_route_since >= 30.0:
                        self.stop_b_search('B_NOT_FOUND', 'b_observation_routes_exhausted')
                    else:
                        self.b_search = 'between_turns'
                        self.b_reason = 'waiting_to_retry_b_observation_route'
                        self.b_route_retry_at = now + 3.0
                        self.get_logger().warning('No clear B observation route; waiting for new scans and retrying')
                    return
                if result is not None:
                    goal = waypoints[-1]
                    if self.b_search_anchor is None:
                        heading = goal[2]
                        if self.p('b_frontier_first'):
                            previous = waypoints[-2] if len(waypoints) > 1 else pose
                            heading = math.atan2(goal[1]-previous[1], goal[0]-previous[0])
                        goal = (*goal[:2], self.b_view_heading(goal[:2], heading))
                        waypoints[-1] = goal
                    self.b_view_route = waypoints
                    self.get_logger().info(
                        f'Exploring {"near B" if near_b else "a reachable frontier"}; '
                        f'predicted new boundary area={gain:.3f}m²')
            self.b_route_retry_at = 0.0
            self.b_no_route_since = None
            self.b_no_route_attempts = 0
            self.b_reason = ''
            self.b_visited.append(goal[:2])
            self.b_turn_pose = goal
            self.b_future = self.control.call_async(SetBool.Request(data=True))
            self.b_deadline = now + 5
            self.b_search = 'acquiring'

    def dropoff_sweep_clear(self, check, b):
        if check['outside_map']:
            return False
        b_inverse = inverse(b)
        for contact in check['blocked_cells']:
            x, y = self.grid.cell_to_world(contact['cell'])
            bx, by, _ = compose(b_inverse, (x, y, 0.))
            if contact['category'] != 'unknown' or max(abs(bx), abs(by)) > .75:
                return False
        return True

    def report_transport(self, state, reason=''):
        self.transport_status.publish(String(data=json.dumps(dict(
            run_id=self.delivery_run, state=state, reason=reason,
            arrived_and_released=state == 'ARRIVED_RELEASED'))))

    def fail_delivery(self, reason):
        self.get_logger().error(f'Delivery stopped: {reason}')
        self.follow_path.publish(NavigationPath())
        self.reverse_path.publish(NavigationPath())
        self.placement_path.publish(NavigationPath())
        self.b_approach_path.publish(NavigationPath())
        if self.control.service_is_ready():
            self.control.call_async(SetBool.Request(data=False))
        self.delivery_state = 'failed'
        self.b_reason = reason
        self.report_transport('FAILED', reason)

    def acquire_delivery(self, leg):
        if not self.control.service_is_ready():
            self.fail_delivery('follower_service_unavailable')
            return
        self.delivery_leg = leg
        self.get_logger().info(f'B face {self.b_face_id}: starting {leg}')
        self.delivery_future = self.control.call_async(SetBool.Request(data=True))
        self.delivery_deadline = time.monotonic() + 5
        self.delivery_state = 'acquiring'

    def observe_verification_entry(self, msg):
        if self.delivery_state == 'verifying_placement' and msg.header.frame_id == 'base_footprint':
            self.verification_entry = msg

    def verify_sensor_placement(self):
        msg = self.verification_entry
        if msg is None:
            return
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds <= self.verification_start_ns or not self.stamp_ok(stamp.nanoseconds, .75):
            return
        try:
            transform = self.buffer.lookup_transform('map', msg.header.frame_id, stamp)
            entry_map = do_transform_pose_stamped(msg, transform).pose
            pallet_map = compose((entry_map.position.x, entry_map.position.y,
                                  yaw(entry_map.orientation)), (.30, 0., 0.))
            entry_base = msg.pose
            pallet_base = compose((entry_base.position.x, entry_base.position.y,
                                   yaw(entry_base.orientation)), (.30, 0., 0.))
        except (ValueError, TransformException):
            return
        self.verification_entry = None
        footprint = rectangle(-.30, -.40, .60, .80)
        zone_pose = compose(inverse(self.delivery_route['destination_map']), pallet_map)
        corners = polygon_at(footprint, zone_pose)
        half_zone = self.dropoff_zone_size / 2
        lateral_tolerance = .10
        forward_overhang = max(0., max(abs(x) for x, _ in corners) - half_zone)
        lateral_overhang = max(0., max(abs(y) for _, y in corners) - half_zone)
        excess = max(forward_overhang, lateral_overhang - lateral_tolerance)
        clearance = min(x for x, _ in polygon_at(footprint, pallet_base)) - max(
            x for x, _ in self.empty_profile['hull_xy_m'])
        self.placement_measurement = dict(
            pallet_lateral_offset_m=zone_pose[1], fork_clearance_m=clearance,
            pallet_inside_b=excess <= 1e-6)
        self.get_logger().info(
            f'Camera 1 verification at B: offset=({zone_pose[0]:.3f}, {zone_pose[1]:.3f})m, '
            f'forward overhang={forward_overhang:.3f}m, lateral overhang={lateral_overhang:.3f}m '
            f'(lateral tolerance={lateral_tolerance:.2f}m), fork clearance={clearance:.3f}m',
            throttle_duration_sec=1.0)
        previous = self.verification_sample
        if previous is not None and stamp.nanoseconds <= previous[0]:
            return
        if previous is None or math.dist(previous[1][:2], zone_pose[:2]) > .02 or abs(math.atan2(
                math.sin(previous[1][2]-zone_pose[2]), math.cos(previous[1][2]-zone_pose[2]))) > .04:
            self.verification_sample = stamp.nanoseconds, zone_pose, clearance, excess
            return
        if stamp.nanoseconds-previous[0] < 300_000_000:
            return
        if min(clearance, previous[2]) < .25:
            self.fail_delivery('fork_clearance_below_25cm')
        elif max(excess, previous[3]) > 1e-6:
            self.fail_delivery('pallet_outside_b_by_camera1')
        else:
            self.delivery_state = 'planning_return'
            self.delivery_deadline = time.monotonic() + 15
            self.get_logger().info('Drop-off verified; planning return to spawn')

    def plan_return_to_spawn(self, current, snapshot, track):
        goal = self.spawn_pose
        if goal is None:
            return None
        hull = [tuple(point) for point in self.empty_profile['hull_xy_m']]
        allowance = self.empty_profile['engineering_allowance_m']
        if self.return_with_load:
            if self.carried_pose is None:
                return None
            hull.extend(polygon_at(rectangle(-.30, -.40, .60, .80), self.carried_pose))
        radius = max(math.hypot(*point) for point in hull) + allowance
        if self.return_with_load:
            radius = max(radius, self.p('loaded_radius'))
        ignore_unknown = self.p('allow_unknown_b_search')
        planning_radius = radius + .08

        def clear(poses):
            return sweep_clearance(snapshot, poses, [(0., 0.)], planning_radius,
                                   ignore_unknown=ignore_unknown, contacts_only=True)['clear']

        # Find the longest continuous, clear section attached to home.
        trail = [goal]
        for point in track:
            if not clear([trail[-1], point]):
                break
            trail.append(point)
        if len(trail) > 1:
            for index in range(len(trail)-1, 0, -1):
                if math.dist(current[:2], trail[index][:2]) > 3.:
                    continue
                if clear([current, trail[index]]):
                    route = list(reversed(trail[:index+1]))
                    return self.simplify_return_trail(current, route, clear), radius, 'outbound trail'

        def detour(target):
            nonlocal engine
            if engine is None:
                grid, _ = prepare_grid(
                    snapshot, occupied_threshold=1 if ignore_unknown else 65,
                    allow_unknown=ignore_unknown, max_resolution=LIVE_PLANNING_MAX_RESOLUTION)
                engine = create_planner(grid, self.p('algorithm'), Config(robot_radius=planning_radius))
            start = engine.grid.world_to_cell(*current[:2])
            finish = engine.grid.world_to_cell(*target[:2])
            result = engine.plan(start, finish)
            if result.status != 'success':
                return None
            points = straight_run_waypoints(
                current, [(*xy, target[2]) for xy in result.waypoints[1:-1]] + [target])
            return points if clear([current, *points]) else None

        engine = None
        # Rejoin at one of the last few safe segments before falling back to home.
        for index in range(len(trail)-1, max(0, len(trail)-9), -3):
            if math.dist(current[:2], trail[index][:2]) > 10.:
                continue
            join = detour(trail[index])
            if join is not None:
                route = join + list(reversed(trail[:index]))
                return self.simplify_return_trail(current, route, clear), radius, 'detour to outbound trail'
        if clear([current, goal]):
            return [goal], radius, 'direct home'
        route = detour(goal)
        return (route, radius, 'new route home') if route is not None else None

    @staticmethod
    def simplify_return_trail(current, route, clear):
        retained = []
        segment_start = current
        for index in range(1, len(route)):
            end = route[index]
            gap = route[index-1]
            if (point_segment_distance(gap[:2], segment_start[:2], end[:2]) > .12
                    or math.dist(segment_start[:2], end[:2]) > 6.
                    or not clear([segment_start, end])):
                retained.append(gap)
                segment_start = gap
        return retained + [route[-1]]

    def moving_dropoff_clearance(self, leg, pose, poses, hull, margin):
        pending = self.dropoff_clearance_job
        if pending is not None:
            future, checked_leg, checked_pose, snapshot, checked_poses = pending
            if not future.done():
                return None
            self.dropoff_clearance_job = None
            check = future.result()
            radius = max(math.hypot(*point) for point in hull) + margin
            if (checked_leg == leg
                    and math.dist(checked_pose[:2], pose[:2]) <= .04
                    and abs(math.remainder(checked_pose[2]-pose[2], 2*math.pi)) <= .03
                    and (snapshot is self.grid or same_route_cells(
                        snapshot, self.grid, (checked_pose, *checked_poses), radius+.08))):
                return check
        snapshot = self.grid
        future = self.route_check_worker.submit(
            sweep_clearance, snapshot, [pose, *poses], hull, margin, contacts_only=True)
        self.dropoff_clearance_job = future, leg, pose, snapshot, tuple(poses)
        return None

    def execute_delivery(self, lifted, run_id, now):
        state = self.delivery_state
        if state in ('complete', 'failed'):
            return
        if self.delivery_run is not None and (self.delivery_run != run_id
                or self.pickup_status.get('state') == 'FAILED'):
            self.fail_delivery('pickup_feedback_lost')
            return
        if state == 'planning':
            if not lifted or self.b_observation is None or self.carried_pose is None or run_id != self.carried_run:
                return
            try:
                current = self.current_pose()
                order = [self.b_face_id] + [face_id for face_id in self.b_planning_faces
                                           if face_id != self.b_face_id]
                choices = []
                for face_id in order:
                    if face_id in self.blocked_b_faces:
                        continue
                    observation = self.b_planning_faces[face_id]
                    required_map_stamp = (observation.header.stamp.sec*1_000_000_000
                                          + observation.header.stamp.nanosec)
                    if self.map_stamp_ns < required_map_stamp:
                        return
                    destination = observation.pose
                    b = (destination.position.x, destination.position.y,
                         yaw(destination.orientation) + self.b_face_yaws[face_id])
                    choices.append((face_id, b))
                key = (run_id, self.map_key, tuple(round(v, 2) for v in current),
                       tuple((face_id, tuple(round(v, 2) for v in b)) for face_id, b in choices))
                if not choices or key == self.last_delivery_key:
                    return
                if self.delivery_plan_job is None:
                    snapshot = self.grid
                    job = self.delivery_plan_worker.submit(
                        self.plan_delivery_choices, current, self.carried_pose, tuple(choices), snapshot)
                    self.delivery_plan_job = job, run_id, current, tuple(choices), snapshot
                    return
                job, planned_run, planned_pose, planned_choices, snapshot = self.delivery_plan_job
                if not job.done():
                    return
                self.delivery_plan_job = None
                planned_reports, elapsed = job.result()
                self.get_logger().info(f'B approach planning completed in {elapsed:.2f}s')
                if (planned_run != run_id or planned_choices != tuple(choices)
                        or math.dist(planned_pose[:2], current[:2]) > .08
                        or abs(math.remainder(planned_pose[2]-current[2], 2*math.pi)) > .10):
                    return
                for face_id, b, report in planned_reports:
                    if report['state'] == 'preview_clear' and not self.delivery_snapshot_matches(
                            snapshot, planned_pose, current, report):
                        self.get_logger().info('B approach replanning: route map or start changed')
                        return
                    report.update(run_id=run_id, frame_id='map', b_face_id=face_id,
                                  carried_pose_source=self.carried_pose_source)
                    self.delivery_preview.publish(String(data=json.dumps(report, allow_nan=False)))
                    if report['state'] == 'preview_clear':
                        break
                    self.save_rejected_approach(report)
                    self.blocked_b_faces.add(face_id)
                    self.b_retry_samples[face_id] = self.b_retry_clearance_samples(b)
                    self.b_search_anchor = face_id, compose(b, (0., 0., -self.b_face_yaws[face_id]))
                    if self.b_candidate_face_id == face_id:
                        self.b_candidate_pose = self.b_candidate_face_id = None
                        self.b_first_stamp = 0
                    self.b_reason = f'no_clear_b_approach: face {face_id}, {report["state"]}'
                    self.get_logger().warning(f'{self.b_reason}; attempts: {report["staging_attempts"]}',
                                              throttle_duration_sec=5.0)
                self.last_delivery_key = key
                if report['state'] != 'preview_clear':
                    if len(self.b_visited) < self.p('b_observation_limit'):
                        self.b_observation = self.b_face_id = None
                        self.b_search = 'between_turns'
                    else:
                        self.stop_b_search('B_NOT_FOUND', 'observation_limit_reached')
                    return
                self.b_face_id = face_id
                self.b_reason = ''
                self.delivery_route = report
                self.delivery_run = run_id
                self.acquire_delivery('approach')
            except (ValueError, TransformException) as error:
                self.get_logger().warning(f'Delivery inputs unavailable: {error}', throttle_duration_sec=5.0)
            return
        if now >= self.delivery_deadline:
            self.fail_delivery(f'{state}_timeout')
            return
        if state == 'verifying_placement':
            self.verify_sensor_placement()
            return
        if state == 'planning_return':
            try:
                current = self.current_pose()
                if self.return_plan_job is None:
                    snapshot = self.grid
                    future = self.delivery_plan_worker.submit(
                        self.plan_return_to_spawn, current, snapshot, tuple(self.outbound_track))
                    self.return_plan_job = future, current, snapshot
                    return
                future, start, snapshot = self.return_plan_job
                if not future.done():
                    return
                self.return_plan_job = None
                route = future.result()
            except (ValueError, TransformException):
                route = None
            if route is None:
                self.get_logger().warning('Waiting for a clear return route to spawn',
                                          throttle_duration_sec=2.0)
                return
            poses, radius, mode = route
            if (math.dist(start[:2], current[:2]) > .08 or not same_route_cells(
                    snapshot, self.grid, (start, *poses), radius+.08,
                    ignore_unknown=self.p('allow_unknown_b_search'))):
                return
            self.delivery_route['return_waypoints'], self.delivery_route['return_radius_m'] = poses, radius
            self.get_logger().info(f'Return route: {mode}')
            self.acquire_delivery('return_home')
            return
        if state == 'acquiring':
            if self.delivery_future.done():
                try:
                    accepted = self.delivery_future.result().success
                except Exception:
                    accepted = False
                if not accepted:
                    self.fail_delivery('follower_acquisition_failed')
                    return
                self.delivery_state = 'moving'
                factory_return = self.delivery_leg == 'return_home' and self.p('allow_unknown_b_search')
                self.delivery_deadline = now + (280 if factory_return else 180)
            return
        if state == 'lowering':
            if self.pickup_status.get('state') == 'LOWERED_WAITING_WITHDRAWAL':
                self.acquire_delivery('reverse')
            else:
                self.report_transport('ARRIVED_RELEASED')
            return
        route = self.delivery_route
        try:
            current = self.current_pose()
            if self.frame != 'map':
                raise ValueError('delivery_frame_changed')
        except (ValueError, TransformException) as error:
            self.fail_delivery(str(error))
            return
        if state != 'moving':
            return
        leg = self.delivery_leg
        if leg == 'return_home':
            if self.return_with_load and not lifted:
                self.fail_delivery('loaded_return_feedback_lost')
                return
            if not self.return_with_load and self.pickup_status.get('state') != 'LOWERED_WAITING_WITHDRAWAL':
                self.fail_delivery('return_requires_lowered_forks')
                return
        if leg not in ('reverse', 'return_home') and not lifted:
            self.fail_delivery('lift_feedback_lost')
            return
        if leg == 'approach':
            # Discard passed waypoints, preserving the checked corridor to the goal.
            remaining = route['remaining_waypoints']
            while len(remaining) > 1 and math.dist(current[:2], remaining[0][:2]) <= .08:
                remaining.pop(0)
            poses = remaining
            hull, margin = [(0., 0.)], route['loaded_radius_m']
        elif leg == 'return_home':
            remaining = route['return_waypoints']
            while len(remaining) > 1 and math.dist(current[:2], remaining[0][:2]) <= .08:
                remaining.pop(0)
            poses = remaining
            hull, margin = [(0., 0.)], route['return_radius_m']
        elif leg in ('alignment', 'correction'):
            poses = [route['alignment_pose']]
            hull, margin = [(0., 0.)], route['loaded_radius_m']
        elif leg == 'placement':
            poses = [route['placement_map']]
            hull, margin = route['loaded_hull'], route['margin_m']
        else:
            poses = [route['reverse_exit_map']]
            hull, margin = self.empty_profile['hull_xy_m'], route['margin_m']
        checked_poses = poses
        if leg == 'placement':
            distance = math.dist(current[:2], poses[0][:2])
            if distance > .50:
                fraction = .50 / distance
                checked_poses = [(current[0] + fraction*(poses[0][0]-current[0]),
                                  current[1] + fraction*(poses[0][1]-current[1]), poses[0][2])]
        if leg in ('approach', 'alignment', 'correction', 'return_home'):
            ignore_unknown = leg == 'return_home' and self.p('allow_unknown_b_search')
            check = self.moving_route_clearance(leg, current, checked_poses, margin, ignore_unknown)
            if check is None:
                return
        else:
            try:
                check = self.moving_dropoff_clearance(leg, current, checked_poses, hull, margin)
            except (ValueError, RuntimeError) as error:
                self.fail_delivery(f'{leg}_clearance_check_failed: {error}')
                return
            if check is None:
                return
        clear = (check['clear'] if leg in ('approach', 'alignment', 'correction', 'return_home')
                 else self.dropoff_sweep_clear(check, route['destination_map']))
        if not clear:
            if leg == 'return_home' and self.return_replans < 3:
                self.follow_path.publish(NavigationPath())
                self.return_replans += 1
                self.delivery_state = 'planning_return'
                self.delivery_deadline = now + 30
                self.get_logger().warning(f'Return route blocked; replanning ({self.return_replans}/3)')
                return
            self.fail_delivery(f'{leg}_route_blocked')
            return
        path = NavigationPath()
        path.header.frame_id = 'map'
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y, heading in poses:
            target = PoseStamped()
            target.header = path.header
            target.pose.position.x, target.pose.position.y = float(x), float(y)
            target.pose.orientation.z = math.sin(heading/2)
            target.pose.orientation.w = math.cos(heading/2)
            path.poses.append(target)
        publisher = {'reverse': self.reverse_path, 'placement': self.placement_path,
                     'approach': self.b_approach_path}.get(leg, self.follow_path)
        publisher.publish(path)

    def save_rejected_approach(self, report):
        snapshot = dict(
            report=report, map_stamp_ns=self.map_stamp_ns, map_frame=self.frame,
            map=dict(resolution=self.grid.resolution, origin=self.grid.origin,
                     origin_yaw=self.grid.origin_yaw, rows=self.grid.rows))
        name = f'b_face_{report["b_face_id"]}_{self.map_stamp_ns}'
        target = self.output / f'{name}.json'
        temporary = self.output / f'{name}.tmp'
        try:
            temporary.write_text(json.dumps(snapshot, allow_nan=False) + '\n')
            temporary.replace(target)
            self.get_logger().info(f'Saved rejected B approach snapshot: {target}')
        except OSError as error:
            self.get_logger().warning(f'Could not save B approach snapshot: {error}')

    def goal_clearance_details(self, grid, factor, cell, radius):
        x, y = cell
        resolution = grid.resolution
        border = min(x+.5, y+.5, grid.width-x-.5, grid.height-y-.5)*resolution
        blockers = {}
        for row, values in enumerate(grid.rows):
            for col, value in enumerate(values):
                if value < 65:
                    continue
                distance = math.hypot(max(abs(x-col)-.5, 0), max(abs(y-row)-.5, 0))*resolution
                if distance > radius:
                    continue
                raw = [self.grid.rows[j][i]
                       for j in range(row*factor, min((row+1)*factor, self.grid.height))
                       for i in range(col*factor, min((col+1)*factor, self.grid.width))]
                kinds = []
                if any(value >= 65 for value in raw):
                    kinds.append('occupied')
                if -1 in raw:
                    kinds.append('unknown')
                if len(raw) < factor*factor:
                    kinds.append('map_boundary')
                for kind in kinds:
                    if kind not in blockers or distance < blockers[kind]['distance_m']:
                        blockers[kind] = dict(distance_m=distance, position_map=grid.cell_to_world((col, row)),
                                              coarse_cell=(col, row))
        return dict(stage='coarse_map', goal_cell=cell, radius_m=radius, border_distance_m=border,
                    border_blocks=border <= radius, blockers=blockers)

    def plan_delivery_choices(self, current, cargo, choices, snapshot):
        started = time.monotonic()
        reports = []
        for face_id, b in choices:
            report = self.check_delivery_route(current, cargo, b, snapshot)
            reports.append((face_id, b, report))
            if report['state'] == 'preview_clear':
                break
        return reports, time.monotonic()-started

    def delivery_snapshot_matches(self, snapshot, planned_pose, current, report):
        approach = report['preplacement_map']
        placement = report['placement_map']
        reverse = report['reverse_exit_map']
        if not same_route_cells(snapshot, self.grid,
                (planned_pose, *report['remaining_waypoints'], approach, placement, reverse),
                report['loaded_radius_m']):
            return False
        # Validate the short join from the fresh vehicle pose to the planned path.
        return sweep_clearance(
            self.grid, [current, report['remaining_waypoints'][0]],
            [(0., 0.)], report['loaded_radius_m'], contacts_only=True)['clear']

    def check_delivery_route(self, current, cargo, b, source=None):
        source = self.grid if source is None else source
        # The pallet is 60 cm long. Leave 1 cm at the near edge of the 80 cm zone.
        setback = max(0., (self.dropoff_zone_size - .60)/2 - .01)
        pallet_goal = compose(b, (-setback, 0., 0.))
        # Keep the drive axle on the selected face's center normal. The measured
        # cargo pose still defines the loaded footprint used for clearance.
        targets = transport_targets(pallet_goal, (cargo[0], 0., 0.),
                                    approach_distance=.30, withdrawal_distance=1.0)['world']
        placement = targets['placement_base']
        reverse = targets['after_reverse_withdrawal_base']
        hull = [tuple(p) for p in self.empty_profile['hull_xy_m']]
        allowance = self.empty_profile['engineering_allowance_m']
        pallet_hull = polygon_at(rectangle(-.30, -.40, .60, .80), cargo)
        loaded_hull = convex_hull(hull + list(pallet_hull))
        radius = max(self.p('loaded_radius'), max(math.hypot(*p) for p in loaded_hull)+allowance)
        grid, factor = prepare_grid(
            source, max_resolution=LIVE_PLANNING_MAX_RESOLUTION)
        planning_radius = max(1.30, radius)
        engine = create_planner(grid, self.p('algorithm'), Config(robot_radius=planning_radius))
        start_cell = grid.world_to_cell(*current[:2])
        marker_face = compose(b, (-self.dropoff_marker_half_width, 0., 0.))
        report = dict(state='invalid_goal', destination_map=b, marker_face_map=marker_face, carried_in_base=cargo,
                      placement_map=placement, reverse_exit_map=reverse, loaded_radius_m=radius, planning_radius_m=planning_radius,
                      path_map=[], insertion_clear=False, reverse_clear=False, staging_attempts=[])
        for distance in (1.55, 1.30, 1.05, .80, .55, .30):
            approach = compose(marker_face, (-distance, 0., 0.))
            if compose(inverse(placement), approach)[0] >= 0.:
                report['staging_attempts'].append(dict(
                    distance_m=distance, state='approach_not_before_placement', pose_map=approach))
                continue
            try:
                goal_cell = grid.world_to_cell(*approach[:2])
            except ValueError:
                report['staging_attempts'].append(dict(
                    distance_m=distance, state='goal_outside_map', pose_map=approach))
                continue
            direct = sweep_clearance(source, [current, approach], [(0., 0.)], radius)['clear']
            if direct:
                path_xy = [approach[:2]]
                state = 'success'
            else:
                result = engine.plan(start_cell, goal_cell)
                path_xy = result.waypoints
                state = result.status
            collision = None
            if state == 'success':
                incoming = next((point for point in reversed(path_xy)
                                 if math.dist(point, approach[:2]) > .10), current[:2])
                if math.dist(incoming, approach[:2]) > .02:
                    arrival_yaw = math.atan2(approach[1]-incoming[1], approach[0]-incoming[0])
                else:
                    arrival_yaw = current[2]
                arrival = (*approach[:2], arrival_yaw)
                waypoints = [(*point, arrival_yaw) for point in path_xy
                             if math.dist(point, approach[:2]) > .08] + [arrival]
                if not (collision := sweep_clearance(
                        source, [current, *waypoints], [(0., 0.)], radius))['clear']:
                    state = 'loaded_route_blocked'
                elif not self.dropoff_sweep_clear(collision := sweep_clearance(
                        source, [approach, placement], loaded_hull, allowance), b):
                    state = 'placement_blocked'
                elif not self.dropoff_sweep_clear(collision := sweep_clearance(
                        source, [placement, reverse], hull, allowance), b):
                    state = 'reverse_blocked'
                else:
                    report.update(state='preview_clear', preplacement_map=approach, path_map=path_xy,
                                  remaining_waypoints=waypoints, loaded_hull=loaded_hull,
                                  margin_m=allowance, insertion_clear=True, reverse_clear=True)
                    return report
            attempt = dict(distance_m=distance, state=state, pose_map=approach)
            if state == 'invalid_goal':
                attempt['clearance'] = self.goal_clearance_details(grid, factor, goal_cell, planning_radius)
            if collision is not None:
                attempt['stage'] = 'original_map'
                cells = collision['blocked_cells']
                attempt['collision'] = dict(
                    outside_map=collision['outside_map'], blocked_cell_count=len(cells),
                    samples=[dict(category=cell['category'],
                                  position_map=source.cell_to_world(cell['cell'])) for cell in cells[:8]])
            report['staging_attempts'].append(attempt)
            report['state'] = state
            if state in ('invalid_start', 'reverse_blocked'):
                break
        return report

    def observe_pallet(self, msg):
        if msg.header.frame_id == 'map':
            self.pallet_entry = msg

    def pallet_approach(self):
        msg = self.pallet_entry
        if msg is None:
            return None
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if not self.stamp_ok(stamp, 0.75):
            return None
        pose = msg.pose
        heading = yaw(pose.orientation)
        x, y = pose.position.x, pose.position.y
        if not all(math.isfinite(v) for v in (x, y, heading)):
            return None
        return x - 1.50 * math.cos(heading), y - 1.50 * math.sin(heading), heading

    def docking_corridor_clear(self, current, approach):
        heading = approach[2]
        c, s = math.cos(heading), math.sin(heading)
        ex, ey = approach[0] + 1.50*c, approach[1] + 1.50*s
        dx, dy = ex-current[0], ey-current[1]
        heading_error = heading-current[2]
        if (not .95 <= c*dx+s*dy <= 1.65
                or abs(-s*dx+c*dy) > .08
                or abs(math.atan2(math.sin(heading_error), math.cos(heading_error))) > .12):
            return False
        # Check the whole insertion corridor, keeping the ordinary map intact.
        # Only occupied cells belonging to the observed pallet are expected here.
        finish = (ex-.72*c, ey-.72*s, heading)
        check = sweep_clearance(self.grid, [current, finish], [(0.,0.)], self.p('robot_radius'))
        if check['outside_map']:
            return False
        cell_pad = self.grid.resolution / math.sqrt(2)
        for contact in check['blocked_cells']:
            x, y = self.grid.cell_to_world(contact['cell'])
            dx, dy = x-ex, y-ey
            forward, lateral = c*dx+s*dy, -s*dx+c*dy
            if (contact['category'] != 'occupied'
                    or not -.06-cell_pad <= forward <= .66+cell_pad
                    or abs(lateral) > .40+cell_pad):
                return False
        return True

    def arm_pickup(self, now):
        self.phase = 'pickup_ready'
        self.pickup_ready_at = now + .5
        self.pickup_verified_at = None
        self.deadline = now + 8

    def send_goal(self, pose):
        msg = PoseStamped()
        msg.header.frame_id = self.frame
        stamp = self.get_clock().now()
        self.goal_stamp_ns = stamp.nanoseconds
        msg.header.stamp = stamp.to_msg()
        msg.pose.position.x, msg.pose.position.y = map(float, pose[:2])
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(pose[2]/2), math.cos(pose[2]/2)
        self.phase = 'waiting_for_path'
        self.deadline = time.monotonic() + 15
        self.goal.publish(msg)

    def step_path_publisher(self):
        return self.follow_path if self.step[0] is None else self.survey_path

    def planner_path(self, msg):
        if self.phase not in ('waiting_for_path', 'moving'):
            return
        if not msg.poses or msg.header.frame_id != self.frame:
            self.step_path_publisher().publish(NavigationPath())
            return
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        pose = msg.poses[-1].pose
        error = yaw(pose.orientation) - self.step[1][2]
        if (stamp >= self.goal_stamp_ns
                and math.dist((pose.position.x, pose.position.y), self.step[1][:2]) <= .03
                and abs(math.atan2(math.sin(error), math.cos(error))) <= .05):
            if self.phase == 'moving':
                if self.step[0] is None or self.session.phase == 'navigating':
                    self.step_path_publisher().publish(msg)
                return
            if not self.control.service_is_ready():
                return
            self.phase = 'acquiring'
            self.pending = self.control.call_async(SetBool.Request(data=True))
            self.deadline = time.monotonic() + 5

    def follower_status(self, msg):
        if (self.delivery_state == 'moving'
                and msg.data in ('placement_line_lost', 'delivery_turn_odometry_drift')):
            self.fail_delivery(msg.data)
            return
        if (self.b_search in ('B_FOUND', 'B_NOT_FOUND') and self.delivery_state == 'moving'
                and msg.data == 'docking_ready'):
            now = time.monotonic()
            if self.delivery_leg in ('approach', 'correction', 'alignment'):
                leg = self.delivery_leg
                publisher = self.b_approach_path if leg == 'approach' else self.follow_path
                publisher.publish(NavigationPath())
                try:
                    current = self.current_pose()
                except (ValueError, TransformException) as error:
                    self.fail_delivery(str(error))
                    return
                placement = self.delivery_route['placement_map']
                along, lateral, error = compose(inverse(placement), current)
                error = math.atan2(math.sin(error), math.cos(error))
                self.get_logger().info(
                    f'B face {self.b_face_id}: {leg} stopped, '
                    f'line offset={lateral:.3f}m, yaw error={math.degrees(error):.2f}deg')
                if along >= 0:
                    self.fail_delivery('placement_alignment_out_of_bounds')
                    return
                if abs(lateral) > PLACEMENT_LATERAL_LIMIT:
                    attempts = self.delivery_route.get('line_corrections', 0)
                    if attempts >= 2:
                        self.fail_delivery('placement_line_correction_failed')
                        return
                    line_x, line_y, face_heading = compose(placement, (along, 0., 0.))
                    travel_heading = face_heading - math.copysign(math.pi/2, lateral)
                    self.delivery_route.update(line_corrections=attempts+1,
                                               alignment_pose=(line_x, line_y, travel_heading))
                    self.acquire_delivery('correction')
                    return
                if leg != 'alignment' or abs(error) > PLACEMENT_HEADING_LIMIT:
                    attempts = self.delivery_route.get('face_turn_attempts', 0)
                    if attempts >= 3:
                        self.fail_delivery('placement_heading_correction_failed')
                        return
                    self.delivery_route.update(face_turn_attempts=attempts+1,
                                               alignment_pose=(*current[:2], placement[2]))
                    self.acquire_delivery('alignment')
                    return
                self.acquire_delivery('placement')
            elif self.delivery_leg == 'placement':
                self.placement_path.publish(NavigationPath())
                try:
                    current = self.current_pose()
                except (ValueError, TransformException) as error:
                    self.fail_delivery(str(error))
                    return
                along, lateral, error = compose(inverse(self.delivery_route['placement_map']), current)
                error = math.atan2(math.sin(error), math.cos(error))
                self.get_logger().info(
                    f'B before lowering: along={along:.3f}m, lateral={lateral:.3f}m, '
                    f'yaw={math.degrees(error):.2f}deg')
                if abs(lateral) > PLACEMENT_LATERAL_LIMIT or abs(error) > PLACEMENT_HEADING_LIMIT:
                    self.fail_delivery('placement_pose_out_of_bounds')
                    return
                self.delivery_state = 'lowering'
                self.delivery_deadline = now + 25
                self.report_transport('ARRIVED_RELEASED')
            elif self.delivery_leg == 'return_home':
                self.follow_path.publish(NavigationPath())
                self.get_logger().info('Returned to spawn and stopped')
                if self.return_with_load:
                    self.delivery_state = 'failed'
                    self.report_transport('FAILED', f'B_NOT_FOUND; returned_to_spawn: {self.b_reason}')
                else:
                    self.delivery_state = 'complete'
                    self.report_transport('COMPLETE')
            else:
                self.reverse_path.publish(NavigationPath())
                self.carried_pose = self.carried_pose_source = None
                self.verification_start_ns = self.get_clock().now().nanoseconds
                self.verification_sample = None
                self.verification_entry = None
                self.delivery_state = 'verifying_placement'
                self.delivery_deadline = now + 10
            return
        if (self.phase == 'pickup_started' and self.b_search == 'turning'
                and msg.data == 'search_turn_position_drift'):
            self.stop_b_search('turn_failed', msg.data)
            return
        if self.phase == 'pickup_started' and self.b_search == 'turning' and msg.data == 'docking_ready':
            self.survey_path.publish(NavigationPath())
            self.b_steps += 1
            self.guide_turn_finished = self.guide_parallel_goal is not None
            self.b_search = 'between_turns'
        if self.phase == 'moving' and msg.data == 'docking_ready':
            self.end_step('arrived')

    def end_step(self, event):
        self.step_path_publisher().publish(NavigationPath())
        if not self.control.service_is_ready():
            self.fail('Follower service disappeared before release acknowledgement')
        else:
            self.pending = self.control.call_async(SetBool.Request(data=False))
            self.phase = 'releasing'
            self.release_event = event
            self.deadline = time.monotonic() + 5

    def coverage_ready(self):
        targets = self.parse_targets(self.p('survey_targets_json'))
        if targets != self.targets:
            self.targets = targets
            self.coverage_key = None
        if not self.targets or self.frame != 'map' or self.coverage_key == self.map_key:
            return False
        self.coverage_key = self.map_key
        grid, _ = prepare_grid(
            self.grid, max_resolution=LIVE_PLANNING_MAX_RESOLUTION)
        radius = self.p('loaded_radius') + grid.resolution / math.sqrt(2)
        engine = create_planner(grid, self.p('algorithm'), Config(robot_radius=radius))
        try:
            start = grid.world_to_cell(*self.targets['pickup_approach'])
            goal = grid.world_to_cell(*self.targets['b_vehicle_stop'])
        except ValueError:
            return False
        return engine.plan(start, goal).status == 'success'

    def save_survey(self):
        graph = self.output / 'survey'
        request = SerializePoseGraph.Request(filename=str(graph))
        self.saved_map = dict(frame_id=self.frame, stamp_ns=self.map_stamp_ns,
                              width=self.grid.width, height=self.grid.height, resolution=self.grid.resolution,
                              origin=(*self.grid.origin, self.grid.origin_yaw),
                              data=[value for row in self.grid.rows for value in row],
                              targets=self.targets, loaded_radius=self.p('loaded_radius'))
        self.pending = self.serialize.call_async(request)
        self.deadline = time.monotonic() + 30
        self.phase = 'saving'

    def replan_after_map_resize(self):
        # Cell indexes from the old grid are invalid after an origin/size change.
        self.session = CoverageSession(self.config)
        self.selection_key = self.coverage_key = None
        self.last_report = None
        self.step = None
        self.phase = 'survey'
        self.get_logger().info('Map grid changed; selecting a new route from the stopped pose')

    def fail(self, reason):
        self.phase = 'failed'
        self.get_logger().error(reason)

    def observe_start_scan(self, msg):
        if not self.initial_inputs_ready:
            self.scan_header = msg.header

    def observe_start_planner(self, msg):
        self.planner_start_status = msg.data

    def exploration_start_blocker(self, wall):
        ns = self.get_clock().now().nanoseconds
        if ns > self.clock_sample_ns > 0:
            self.clock_advanced_at = wall
        elif ns < self.clock_sample_ns:
            self.clock_advanced_at = -math.inf
        self.clock_sample_ns = ns
        if wall-self.clock_advanced_at > .75:
            return 'waiting_for_advancing_sim_clock'
        if self.grid is None or not self.stamp_ok(self.map_stamp_ns, self.p('map_timeout')):
            return 'waiting_for_valid_map'
        if self.scan_header is None:
            return 'waiting_for_lidar_scan'
        stamp = Time.from_msg(self.scan_header.stamp)
        if not self.scan_header.frame_id or not self.stamp_ok(stamp.nanoseconds, 1.0):
            return 'waiting_for_fresh_lidar_scan'
        if not self.buffer.can_transform(self.frame, self.scan_header.frame_id, stamp):
            return 'waiting_for_lidar_tf_at_scan_time'
        if self.planner_start_status not in ('waiting_for_goal', 'waiting_for_approach_target'):
            return f'waiting_for_planner_map ({self.planner_start_status or "no status"})'
        return ''

    def pickup_start_blocker(self, now):
        if not self.pickup.service_is_ready():
            return 'waiting_for_pickup_service'
        if now-self.pickup_status_at > .75 or 'start_blocker' not in self.pickup_status:
            return 'waiting_for_fresh_pickup_readiness'
        return self.pickup_status['start_blocker']

    def tick(self):
        if self.phase != 'pickup_ready':
            self.ready.publish(Bool(data=self.phase in ('ready', 'starting_pickup')))
        if self.phase in ('failed', 'ready', 'pickup_started'):
            return
        now = time.monotonic()
        if not self.initial_inputs_ready:
            blocker = self.exploration_start_blocker(now)
            if blocker:
                self.get_logger().info(f'Exploration startup: {blocker}', throttle_duration_sec=2.0)
                return
            try:
                if self.frame != 'map':
                    raise ValueError('waiting_for_map_frame')
                self.spawn_pose = self.current_pose()
            except (ValueError, TransformException) as error:
                self.get_logger().info(f'Waiting to record spawn pose: {error}', throttle_duration_sec=2.0)
                return
            self.get_logger().info(f'Recorded spawn pose in map: {self.spawn_pose}')
            self.initial_inputs_ready = True
            self.get_logger().info('Exploration startup ready: clock, scan TF and planner map confirmed')
        super().tick()
        if self.phase == 'survey':
            if self.session.phase.startswith('paused_'):
                if (self.session.phase == 'paused_map_geometry_changed'
                        and not self.session.execution_open and self.frame == 'map'):
                    self.replan_after_map_resize()
                else:
                    self.fail(self.session.phase)
                return
            try:
                current = self.current_pose()
            except (ValueError, TransformException):
                return
            approach = self.pallet_approach() if self.p('auto_pickup') and self.frame == 'map' else None
            if approach is not None and self.control.service_is_ready() and self.pickup.service_is_ready():
                self.step = None, approach
                if self.docking_corridor_clear(current, approach):
                    self.get_logger().info('Already aligned with pallet; requesting stationary docking handoff')
                    self.end_step('arrived')
                else:
                    self.send_goal(approach)
            elif self.coverage_ready():
                self.phase = 'covered'
                self.deadline = now + 30
            elif self.last_payload and self.last_payload.get('valid') and self.control.service_is_ready():
                pose = self.session.proposal['selected_pose']
                self.step = self.session.proposal_id, pose
                self.session.event(self.step[0], 'started', now, self.map_stamp_ns)
                self.send_goal(pose)
            elif (self.last_payload and self.last_payload['phase'] == 'ready'
                  and self.last_report and self.last_report['status'] != 'success'):
                self.get_logger().warning(
                    f"Exploration cannot select a route: {self.last_report['status']}",
                    throttle_duration_sec=10.0)
        elif self.phase == 'pickup_ready':
            blocker = self.pickup_start_blocker(now)
            if now > self.deadline:
                self.fail(f'Pickup readiness timed out: {blocker or "no fresh verified pallet approach"}')
            elif blocker:
                self.get_logger().info(f'Pickup handoff: {blocker}', throttle_duration_sec=1.0)
            elif now >= self.pickup_ready_at:
                approach = self.pallet_approach()
                try:
                    current = self.current_pose()
                except (ValueError, TransformException):
                    current = None
                if (approach is not None and current is not None
                        and self.docking_corridor_clear(current, approach)):
                    self.ready.publish(Bool(data=True))
                    if self.pickup_verified_at is None:
                        self.pickup_verified_at = now
                    elif now - self.pickup_verified_at >= .5:
                        self.pending = self.pickup.call_async(SetBool.Request(data=True))
                        self.phase = 'starting_pickup'
                        self.deadline = now + 5
                    return
            self.pickup_verified_at = None
            self.ready.publish(Bool(data=False))
        elif self.phase == 'covered':
            if self.serialize.service_is_ready():
                self.save_survey()
            elif now > self.deadline:
                self.fail('SLAM serialize_map service unavailable')
        elif self.phase in ('waiting_for_path', 'moving'):
            if now > self.deadline or self.frame != 'map' or self.last_payload.get('requires_consumer_stop'):
                self.end_step('failed')
        elif self.pending is not None and self.pending.done():
            try:
                result = self.pending.result()
                self.pending = None
                if self.phase == 'acquiring' and result.success:
                    self.phase = 'moving'
                    self.deadline = min(self.session.deadline, now + 120)
                elif self.phase == 'starting_pickup' and result.success:
                    self.phase = 'pickup_started'
                    self.get_logger().info('Verified approach reached; pickup handoff started')
                elif self.phase == 'releasing' and result.success:
                    if self.step[0] is None:
                        if self.release_event != 'arrived':
                            self.fail('Could not safely reach the pallet approach')
                            return
                        self.arm_pickup(now)
                        return
                    if self.session.phase == 'paused_map_geometry_changed' and self.frame == 'map':
                        self.replan_after_map_resize()
                        return
                    self.event_cb(String(data=json.dumps(dict(event=self.release_event,
                        proposal_id=self.step[0], stopped_and_released=True))))
                    self.phase = 'survey'
                elif self.phase == 'saving' and result.result == 0 and all(
                    (self.output / name).stat().st_size for name in ('survey.posegraph', 'survey.data')
                ):
                    target = self.output / 'capture.json'
                    temporary = target.with_suffix('.tmp')
                    temporary.write_text(json.dumps(self.saved_map) + '\n')
                    temporary.replace(target)
                    self.phase = 'ready'
                    self.get_logger().info(f'Survey saved to {self.output}. Pickup may now be enabled.')
                else:
                    self.fail(f"{self.phase} was rejected: {getattr(result, 'message', '') or 'no response reason'}")
            except Exception as error:
                self.fail(str(error))
        elif now > self.deadline:
            if self.phase == 'acquiring':
                self.end_step('failed')
            else:
                self.fail(f'{self.phase} timed out')


def main(args=None):
    import logging
    logger = logging.getLogger("mdp_policy")
    logger.addHandler(logging.StreamHandler())
    logger.setLevel(logging.INFO)
    rclpy.init(args=args)
    node = StartupMapping()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.b_view_worker.shutdown(wait=False, cancel_futures=True)
        node.route_check_worker.shutdown(wait=False, cancel_futures=True)
        node.delivery_plan_worker.shutdown(wait=False, cancel_futures=True)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
