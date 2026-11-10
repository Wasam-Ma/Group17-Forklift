"""ROS occupancy map and pose inputs to a latched, versioned waypoint path."""
import math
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
from .map_adapter import prepare_grid
from .astar import create_planner
from .ros_utils import yaw, in_frame, odom_pose


class PlannerNode(Node):
    def __init__(self):
        super().__init__('mdp_planner')
        defaults = dict(algorithm='mdp', map_topic='/map', odom_topic='/drive_controller/odom',
                        pose_topic='/mdp/pose', goal_topic='/goal_pose', path_topic='/mdp/path',
                        robot_radius=1.03, allow_unknown=False, occupied_threshold=65, discount=0.95,
                        intended_probability=0.8, unknown_cost=4.0, proximity_cost=3.0,
                        proximity_radius=1.0, tolerance=1e-4, max_iterations=2000,
                        max_cells=2500, pose_timeout=1.0, map_timeout=0.0,
                        replan_period=0.5, pose_source='odom')
        for name, value in defaults.items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        if self.p('pose_source') not in ('odom', 'pose'):
            raise ValueError('pose_source must be odom or pose')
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
        self.create_subscription(PoseStamped, self.p('goal_topic'), self.goal_cb, 10)
        if self.p('pose_source') == 'odom':
            self.create_subscription(Odometry, self.p('odom_topic'), lambda m:self.pose_cb(odom_pose(m)), qos_profile_sensor_data)
        else:
            self.create_subscription(PoseStamped, self.p('pose_topic'), self.pose_cb, qos_profile_sensor_data)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.grid = self.pose = self.goal = self.result = self.engine = None
        self.frame = ''
        self.signature = None
        self.map_error = None
        self.pose_received = self.map_received = 0.0
        self.dirty = True
        self.last_status = None
        self.create_timer(self.p('replan_period'), self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def status(self, text):
        self.status_pub.publish(String(data=text))
        if text != self.last_status:
            self.get_logger().info(text)
            self.last_status = text

    def invalidate(self, reason):
        self.result = None
        self.dirty = True
        msg = Path()
        msg.header.frame_id = self.frame
        msg.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(msg)
        self.status(reason)

    def map_cb(self, msg):
        self.map_received = time.monotonic()
        signature = (msg.header.frame_id, msg.info.width, msg.info.height, msg.info.resolution,
                     str(msg.info.origin), tuple(msg.data))
        if signature == self.signature and self.engine is not None:
            return
        self.invalidate('planning: map changed')
        self.grid = self.engine = None
        self.signature = None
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
            self.grid, factor = prepare_grid(source_grid, self.p('max_cells'),
                                             self.cfg.occupied_threshold, self.p('allow_unknown'))
            self.frame = msg.header.frame_id
            # Cover the continuous segment between grid centers, not only its endpoints.
            effective_radius = self.cfg.robot_radius + self.grid.resolution / math.sqrt(2)
            self.engine = create_planner(self.grid, self.p('algorithm'),
                                         replace(self.cfg, robot_radius=effective_radius))
            self.get_logger().info(
                f'Map {source_grid.width}x{source_grid.height} -> '
                f'{self.grid.width}x{self.grid.height}, factor={factor}, '
                f'resolution={self.grid.resolution:.3f}m, inflation={effective_radius:.3f}m')
            self.signature = signature
        except (ValueError, TypeError) as error:
            self.map_error = 'invalid_map: '+str(error)
            self.status(self.map_error)

    def pose_cb(self, msg):
        self.pose, self.pose_received = msg, time.monotonic()

    def goal_cb(self, msg):
        self.goal = msg
        self.invalidate('planning: goal changed')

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
        if self.goal is None:
            self.status('waiting_for_goal')
            return
        try:
            pose = in_frame(self.buffer, self.pose, self.frame)
            goal = in_frame(self.buffer, self.goal, self.frame)
            start_cell = self.grid.world_to_cell(pose.pose.position.x, pose.pose.position.y)
            goal_cell = self.grid.world_to_cell(goal.pose.position.x, goal.pose.position.y)
        except Exception as error:
            self.invalidate('input_or_tf_error: '+str(error))
            return
        if self.result is not None and start_cell not in self.result.path:
            self.invalidate('planning: off path')
        if self.dirty:
            self.result = self.engine.plan(start_cell, goal_cell)
            self.dirty = False
        if self.result.status != 'success':
            status = 'blocked_route' if self.result.status == 'unreachable' else self.result.status
            self.status(status)
            return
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
        self.path_pub.publish(path)
        self.status('success')


def main(args=None):
    rclpy.init(args=args)
    node = PlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
