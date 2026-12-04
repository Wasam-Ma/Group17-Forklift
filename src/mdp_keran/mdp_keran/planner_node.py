"""ROS occupancy map and pose inputs to a latched, versioned waypoint path."""
import math
import json
from dataclasses import replace
import time
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from .core import GridMap, Config
from .map_adapter import LIVE_PLANNING_MAX_RESOLUTION, prepare_grid
from .astar import create_planner
from .ros_utils import yaw, in_frame, odom_pose
from .candidate_selection import ApproachConfig, select_approach
from .spatial_review import point_segment_distance, sweep_clearance


class PlannerNode(Node):
    def __init__(self, parameter_overrides=None):
        super().__init__('mdp_planner', parameter_overrides=parameter_overrides)
        defaults = dict(algorithm='mdp', map_topic='/map', odom_topic='/drive_controller/odom',
                        pose_topic='/mdp/pose', goal_topic='/goal_pose', path_topic='/mdp/path',
                        robot_radius=1.03, allow_unknown=False, occupied_threshold=65, discount=0.95,
                        intended_probability=0.8, unknown_cost=4.0, proximity_cost=3.0,
                        proximity_radius=1.0, tolerance=1e-4, max_iterations=2000,
                        max_cells=2500, pose_timeout=1.0, map_timeout=0.0,
                        retain_clear_route_on_map_update=False,
                        replan_period=0.5, pose_source='odom', goal_mode='explicit',
                        approach_target_topic='/mdp/approach_target',
                        approach_pallet_length=.60, approach_pallet_width=.80,
                        approach_fork_tip_forward=.90, approach_minimum_tip_gap=.20,
                        approach_preferred_tip_gap=.30, approach_extra_clearance=.05,
                        approach_candidate_tip_gaps=[.20, .25, .30, .35, .40, .50, .60, .70, .80, 1.00])
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        if self.p('pose_source') not in ('odom', 'pose'):
            raise ValueError('pose_source must be odom or pose')
        if self.p('goal_mode') not in ('explicit', 'approach'):
            raise ValueError('goal_mode must be explicit or approach')
        if self.p('goal_mode') == 'approach' and self.p('allow_unknown'):
            raise ValueError('Approach selection requires unknown cells to remain blocked')
        self.approach_config = ApproachConfig(**{
            key: self.p('approach_'+key) for key in (
                'pallet_length', 'pallet_width', 'fork_tip_forward', 'minimum_tip_gap',
                'preferred_tip_gap', 'extra_clearance', 'candidate_tip_gaps')})
        self.cfg = Config(**{k:self.p(k) for k in ('robot_radius','occupied_threshold','discount',
                          'intended_probability','unknown_cost','proximity_cost','proximity_radius',
                          'tolerance','max_iterations')})
        if self.p('algorithm') not in ('mdp', 'astar') or self.p('replan_period') <= 0:
            raise ValueError('Invalid algorithm or replan period')
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, self.p('path_topic'), durable)
        self.status_pub = self.create_publisher(String, '/mdp/status', durable)
        self.create_subscription(OccupancyGrid, self.p('map_topic'), self.map_cb, durable)
        self.candidate_status_pub = self.create_publisher(String, '/mdp/candidate_status', durable)
        self.selected_goal_pub = self.create_publisher(PoseStamped, self.p('goal_topic'), 10)
        if self.p('goal_mode') == 'explicit':
            self.create_subscription(PoseStamped, self.p('goal_topic'), self.goal_cb, 10)
        else:
            self.create_subscription(PoseStamped, self.p('approach_target_topic'), self.approach_cb, 10)
        if self.p('pose_source') == 'odom':
            self.create_subscription(Odometry, self.p('odom_topic'), lambda m:self.pose_cb(odom_pose(m)), qos_profile_sensor_data)
        else:
            self.create_subscription(PoseStamped, self.p('pose_topic'), self.pose_cb, qos_profile_sensor_data)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.grid = self.pose = self.goal = self.result = self.engine = None
        self.source_grid = self.approach_target = self.candidate_report = None
        self.selected_signature = None
        self.selection_start_cell = None
        self.map_revision = 0
        self.map_stamp_ns = 0
        self.frame = ''
        self.signature = None
        self.map_error = None
        self.pose_received = self.map_received = 0.0
        self.dirty = True
        self.active_path = None
        self.retained_route = False
        self.last_status = None
        self.create_timer(self.p('replan_period'), self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def status(self, text):
        self.status_pub.publish(String(data=text))
        if text != self.last_status:
            self.get_logger().info(text)
            self.last_status = text

    def invalidate(self, reason):
        self.active_path = None
        self.retained_route = False
        self.result = None
        self.dirty = True
        msg = Path()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(msg)
        self.status(reason)

    def route_still_clear(self, grid, frame):
        if (not self.p('retain_clear_route_on_map_update') or self.p('goal_mode') != 'explicit'
                or self.active_path is None or self.active_path.header.frame_id != frame
                or self.pose is None or time.monotonic()-self.pose_received > self.p('pose_timeout')):
            return False
        pose = in_frame(self.buffer, self.pose, frame).pose.position
        start = (pose.x, pose.y)
        points = [(p.pose.position.x, p.pose.position.y) for p in self.active_path.poses]
        # Use the earliest nearby segment so crossings cannot skip an unchecked
        # branch. Include its start because the follower may still target it.
        tolerance = .12
        if len(points) == 1:
            if math.dist(start, points[0]) > tolerance:
                return False
            remaining = points
        else:
            index = next((i for i, (a,b) in enumerate(zip(points, points[1:]))
                          if point_segment_distance(start, a, b) <= tolerance), None)
            if index is None:
                return False
            remaining = points[index:]
        margin = self.cfg.robot_radius + tolerance
        return sweep_clearance(grid, [(*p, 0.) for p in [start]+remaining],
                               [(0., 0.)], margin)['clear']

    def map_cb(self, msg):
        self.map_received = time.monotonic()
        signature = (msg.header.frame_id, msg.info.width, msg.info.height, msg.info.resolution,
                     str(msg.info.origin), tuple(msg.data))
        if signature == self.signature and self.engine is not None:
            return
        self.map_error = None
        try:
            if not msg.header.frame_id:
                raise ValueError('Missing map frame')
            q = msg.info.origin.orientation
            if abs(q.x)>1e-6 or abs(q.y)>1e-6:
                raise ValueError('Only planar map origins are supported')
            source_grid = GridMap.from_flat(msg.data, msg.info.width, msg.info.height,
                       resolution=msg.info.resolution,
                       origin=(msg.info.origin.position.x,msg.info.origin.position.y), origin_yaw=yaw(q))
            try:
                keep_route = self.route_still_clear(source_grid, msg.header.frame_id)
            except Exception:
                keep_route = False
            if not keep_route:
                self.invalidate('planning: map changed')
            self.signature = None
            self.source_grid = source_grid
            self.grid, factor = prepare_grid(source_grid, self.p('max_cells'),
                                             self.cfg.occupied_threshold, self.p('allow_unknown'),
                                             max_resolution=LIVE_PLANNING_MAX_RESOLUTION)
            self.frame = msg.header.frame_id
            # Cover the continuous segment between grid centers, not only its endpoints.
            effective_radius = self.cfg.robot_radius + self.grid.resolution / math.sqrt(2)
            if self.p('goal_mode') == 'approach':
                effective_radius += self.approach_config.extra_clearance
            self.engine = create_planner(self.grid, self.p('algorithm'),
                                         replace(self.cfg, robot_radius=effective_radius))
            self.get_logger().info(
                f'Map {source_grid.width}x{source_grid.height} -> '
                f'{self.grid.width}x{self.grid.height}, factor={factor}, '
                f'resolution={self.grid.resolution:.3f}m, inflation={effective_radius:.3f}m')
            self.signature = signature
            self.map_revision += 1
            self.map_stamp_ns = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
            self.retained_route = keep_route
            if keep_route:
                self.status('route_clear_after_map_update')
        except (ValueError, TypeError) as error:
            self.engine = self.grid = self.source_grid = None
            self.signature = None
            self.map_error = 'invalid_map: '+str(error)
            self.invalidate(self.map_error)

    def pose_cb(self, msg):
        self.pose, self.pose_received = msg, time.monotonic()

    def goal_cb(self, msg):
        self.goal = msg
        self.invalidate('planning: goal changed')

    def approach_cb(self, msg):
        self.approach_target = msg
        self.goal = None
        self.selected_signature = None
        self.invalidate('planning: approach target changed')

    def tick(self):
        if self.engine is None:
            self.status(self.map_error or 'waiting_for_map')
            return
        if self.pose is None or time.monotonic()-self.pose_received > self.p('pose_timeout'):
            self.invalidate('stale_pose')
            return
        if self.p('map_timeout')>0 and time.monotonic()-self.map_received>self.p('map_timeout'):
            self.invalidate('stale_map')
            return
        approach = self.p('goal_mode') == 'approach'
        if (self.approach_target if approach else self.goal) is None:
            self.status('waiting_for_approach_target' if approach else 'waiting_for_goal')
            return
        try:
            pose = in_frame(self.buffer, self.pose, self.frame)
            start_cell = self.grid.world_to_cell(pose.pose.position.x, pose.pose.position.y)
            if approach:
                if self.approach_target.header.frame_id != self.frame:
                    raise ValueError('Approach target must be expressed in the current map frame')
                target = in_frame(self.buffer, self.approach_target, self.frame)
            else:
                goal = in_frame(self.buffer, self.goal, self.frame)
                goal_cell = self.grid.world_to_cell(goal.pose.position.x, goal.pose.position.y)
        except Exception as error:
            self.invalidate('input_or_tf_error: '+str(error))
            return
        if self.retained_route:
            self.active_path.header.stamp = self.get_clock().now().to_msg()
            self.path_pub.publish(self.active_path)
            return
        if self.result is not None and start_cell not in self.result.path:
            self.invalidate('planning: off path')
        if approach and self.result is None and self.selection_start_cell != start_cell:
            self.dirty = True
        if self.dirty:
            if approach:
                start = (pose.pose.position.x, pose.pose.position.y, yaw(pose.pose.orientation))
                anchor = (target.pose.position.x, target.pose.position.y, yaw(target.pose.orientation))
                selection_started = time.monotonic()
                try:
                    self.candidate_report, self.result = select_approach(
                        self.source_grid, self.engine, start, anchor, self.cfg.robot_radius, self.approach_config)
                except ValueError as error:
                    self.invalidate('candidate_input_error: '+str(error))
                    return
                self.selection_start_cell = start_cell
                self.candidate_report.update(frame_id=self.frame, map_revision=self.map_revision,
                                             map_stamp_ns=self.map_stamp_ns,
                                             solve_seconds=time.monotonic()-selection_started)
                if time.monotonic()-self.pose_received > self.p('pose_timeout'):
                    self.candidate_report.update(status='stale_pose_after_planning', selected_pose=None)
                    for candidate in self.candidate_report['candidates']:
                        candidate['selected'] = False
                    self.candidate_status_pub.publish(String(data=json.dumps(self.candidate_report, allow_nan=False)))
                    self.invalidate('stale_pose_after_planning')
                    return
                self.candidate_status_pub.publish(String(data=json.dumps(self.candidate_report, allow_nan=False)))
                selected = self.candidate_report['selected_pose']
                if selected is None:
                    self.goal = None
                else:
                    goal = PoseStamped()
                    goal.header.frame_id = self.frame
                    goal.header.stamp = self.get_clock().now().to_msg()
                    goal.pose.position.x, goal.pose.position.y = selected[:2]
                    goal.pose.orientation.z, goal.pose.orientation.w = math.sin(selected[2]/2), math.cos(selected[2]/2)
                    self.goal = goal
                    signature = (self.frame, tuple(selected))
                    if signature != self.selected_signature:
                        self.selected_goal_pub.publish(goal)
                        self.selected_signature = signature
            else:
                self.result = self.engine.plan(start_cell, goal_cell)
            self.dirty = False
        if self.result is None:
            self.status('no_safe_candidate')
            return
        if self.result.status != 'success':
            status = 'blocked_route' if self.result.status == 'unreachable' else self.result.status
            self.status(status)
            return
        if approach:
            goal = self.goal
        path = Path()
        path.header.frame_id, path.header.stamp = self.frame, self.get_clock().now().to_msg()
        waypoints=list(self.result.waypoints)
        exact_goal=(goal.pose.position.x,goal.pose.position.y)
        if math.dist(waypoints[-1],exact_goal)>1e-9:
            # Extra half-cell-diagonal inflation covers this within-cell segment.
            waypoints.append(exact_goal)
        for i, (x,y) in enumerate(waypoints):
            point = PoseStamped()
            point.header = path.header
            point.pose.position.x, point.pose.position.y = x,y
            if i+1 < len(waypoints):
                nx,ny = waypoints[i+1]
                angle = math.atan2(ny-y,nx-x)
            else:
                angle = yaw(goal.pose.orientation)
            point.pose.orientation.z, point.pose.orientation.w = math.sin(angle/2),math.cos(angle/2)
            path.poses.append(point)
        self.active_path = path
        self.path_pub.publish(path)
        self.status('success')


def main(args=None):
    import logging
    logger = logging.getLogger("mdp_policy")
    logger.addHandler(logging.StreamHandler())
    logger.setLevel(logging.INFO)
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
