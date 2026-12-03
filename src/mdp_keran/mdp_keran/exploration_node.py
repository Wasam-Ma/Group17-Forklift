"""Publish observation proposals only; execution remains with the task manager."""
from concurrent.futures import ThreadPoolExecutor
from dataclasses import fields
import json
import math
import time
import uuid
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from .core import GridMap, Config
from .exploration import ExplorationConfig, CoverageSession, grid_key, select_exploration_goal, validate_focus
from .ros_utils import yaw, in_frame, odom_pose


def solve_exploration(*args):
    began = time.monotonic()
    report = select_exploration_goal(*args)
    report['solve_seconds'] = time.monotonic() - began
    return report


class ExplorationNode(Node):
    def __init__(self):
        super().__init__('mdp_exploration')
        defaults = dict(map_topic='/map', odom_topic='/drive_controller/odom', pose_topic='/mdp/pose',
                        pose_source='odom', robot_radius=1.03, algorithm='astar', pose_timeout=1.0,
                        map_timeout=15.0, proposal_ttl=5.0, update_period=1.0,
                        focus_bounds_json='[]', focus_frame='map')
        defaults.update({f.name: getattr(ExplorationConfig(), f.name) for f in fields(ExplorationConfig)})
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.p = lambda key: self.get_parameter(key).value
        if self.p('pose_source') not in ('odom', 'pose') or self.p('algorithm') not in ('astar', 'mdp'):
            raise ValueError('Invalid pose_source or algorithm')
        for key in ('robot_radius', 'pose_timeout', 'map_timeout', 'proposal_ttl', 'update_period'):
            if not math.isfinite(self.p(key)) or self.p(key) <= 0:
                raise ValueError(key+' must be positive and finite')
        self.config = ExplorationConfig(**{f.name: self.p(f.name) for f in fields(ExplorationConfig)})
        self.focus_bounds = validate_focus(json.loads(self.p('focus_bounds_json')))
        self.session = CoverageSession(self.config)
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.proposal_pub = self.create_publisher(String, '/mdp/exploration/proposal', durable)
        self.goal_pub = self.create_publisher(PoseStamped, '/mdp/exploration/goal', durable)
        self.path_pub = self.create_publisher(Path, '/mdp/exploration/path', durable)
        self.create_subscription(OccupancyGrid, self.p('map_topic'), self.map_cb, durable)
        if self.p('pose_source') == 'odom':
            self.create_subscription(Odometry, self.p('odom_topic'), lambda m: self.pose_cb(odom_pose(m)), qos_profile_sensor_data)
        else:
            self.create_subscription(PoseStamped, self.p('pose_topic'), self.pose_cb, qos_profile_sensor_data)
        # Events are deliberately volatile; retained events must not start a step.
        self.create_subscription(String, '/mdp/exploration/event', self.event_cb, 10)
        self.create_subscription(String, '/task/state', self.task_cb, 10)
        self.create_service(Trigger, '/mdp/exploration/reset', self.reset_cb)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.grid = self.pose = None
        self.latest_map_snapshot = None
        self.frame = self.map_key = ''
        self.map_stamp_ns = self.pose_stamp_ns = 0
        self.map_time = self.pose_time = self.offered_at = 0.0
        self.offer_stamp_ns = 0
        self.task_state = None
        self.boot_id = uuid.uuid4().hex
        self.sequence = 0
        self.last_payload = None
        self.last_report = None
        self.offer_start = None
        self.selection_key = None
        self.selection_worker = ThreadPoolExecutor(max_workers=1)
        self.pending_selection = None
        self.create_timer(self.p('update_period'), self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def destroy_node(self):
        self.selection_worker.shutdown(wait=False, cancel_futures=True)
        return super().destroy_node()

    def stamp_ok(self, stamp_ns, timeout):
        age = (self.get_clock().now().nanoseconds-stamp_ns)/1e9
        return stamp_ns > 0 and -.05 <= age <= timeout

    def map_cb(self, msg):
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if stamp <= self.map_stamp_ns or not self.stamp_ok(stamp, self.p('map_timeout')):
            return
        info = msg.info
        snapshot = (msg.header.frame_id, info.width, info.height, info.resolution,
                    str(info.origin), bytes(memoryview(msg.data)))
        if self.grid is not None and self.latest_map_snapshot == snapshot:
            self.map_stamp_ns, self.map_time = stamp, time.monotonic()
            return
        try:
            q = msg.info.origin.orientation
            if not msg.header.frame_id or abs(q.x) > 1e-6 or abs(q.y) > 1e-6:
                raise ValueError('Missing map frame or nonplanar map')
            previous = self.latest_map_snapshot
            if self.grid is not None and previous is not None and previous[:-1] == snapshot[:-1]:
                grid = self.grid.with_updated_occupancy(previous[-1], snapshot[-1])
            else:
                grid = GridMap.from_flat(msg.data, info.width, info.height,
                                         resolution=info.resolution,
                                         origin=(info.origin.position.x, info.origin.position.y),
                                         origin_yaw=yaw(q))
        except (ValueError, TypeError):
            self.grid = None
            self.session.withdraw()
            if self.session.execution_open:
                self.session.phase = 'paused_invalid_map'
            self.publish('invalid_map')
            return
        key = grid_key(grid, snapshot[-1])
        changed = key != self.map_key or msg.header.frame_id != self.frame
        if self.frame and msg.header.frame_id != self.frame and self.session.proposal_id:
            self.session.phase = 'paused_map_frame_changed'
        elif key != self.map_key:
            self.session.update(grid, stamp, time.monotonic())
            self.session.withdraw()
        self.latest_map_snapshot = snapshot
        self.grid, self.frame, self.map_key = grid, msg.header.frame_id, key
        self.map_stamp_ns, self.map_time = stamp, time.monotonic()
        if changed:
            self.publish('map_changed')

    def pose_cb(self, msg):
        stamp = msg.header.stamp.sec*1_000_000_000+msg.header.stamp.nanosec
        if stamp <= self.pose_stamp_ns or not self.stamp_ok(stamp, self.p('pose_timeout')):
            return
        self.pose, self.pose_stamp_ns, self.pose_time = msg, stamp, time.monotonic()

    def current_pose(self):
        if self.grid is None:
            raise ValueError('waiting_for_map')
        if self.pose is None:
            raise ValueError('waiting_for_vehicle_pose')
        if (time.monotonic()-self.map_time > self.p('map_timeout') or
                not self.stamp_ok(self.map_stamp_ns, self.p('map_timeout'))):
            raise ValueError('stale_map')
        if (time.monotonic()-self.pose_time > self.p('pose_timeout') or
                not self.stamp_ok(self.pose_stamp_ns, self.p('pose_timeout'))):
            raise ValueError('stale_pose')
        msg = in_frame(self.buffer, self.pose, self.frame)
        if self.focus_bounds and self.p('focus_frame') != self.frame:
            raise ValueError('Focus bounds must already be in the current map frame')
        return (msg.pose.position.x, msg.pose.position.y, yaw(msg.pose.orientation))

    def task_cb(self, msg):
        self.task_state = msg.data
        if msg.data != 'NAVIGATE':
            if self.session.execution_open:
                self.session.phase = 'paused_task_state'
            else:
                self.session.withdraw()
            self.publish('task_not_navigating')

    def event_cb(self, msg):
        try:
            event = json.loads(msg.data)
            if not isinstance(event, dict):
                raise ValueError('Event must be a JSON object')
            kind = event.get('event')
            if kind in ('started', 'arrived'):
                pose = self.current_pose()
                if self.task_state not in (None, 'NAVIGATE'):
                    raise ValueError('Task state is not NAVIGATE')
                if kind == 'started' and not self.offer_valid():
                    raise ValueError('Proposal expired or invalidated')
                if kind == 'arrived':
                    goal = self.session.proposal['selected_pose'] if self.session.proposal else None
                    if goal is None or math.dist(pose[:2], goal[:2]) > .05+1e-10 or abs(math.atan2(
                            math.sin(pose[2]-goal[2]), math.cos(pose[2]-goal[2]))) > .10+1e-10:
                        raise ValueError('Arrival pose is outside navigation tolerances')
            observation_cutoff = self.get_clock().now().nanoseconds if kind == 'arrived' else self.map_stamp_ns
            self.session.event(event.get('proposal_id'), kind, time.monotonic(), observation_cutoff,
                               event.get('stopped_and_released', False))
            self.publish()
        except (ValueError, TypeError, AttributeError) as error:
            # Bad/stale events do not replace a live proposal or advance coverage.
            self.publish(event_error=str(error))

    def reset_cb(self, request, response):
        if self.session.execution_open:
            response.success = False
            response.message = 'Confirm stopped_and_released with the current ID and a failed event before reset'
        else:
            self.session = CoverageSession(self.config)
            self.last_report = None
            self.selection_key = None
            self.grid = self.pose = None
            self.latest_map_snapshot = None
            self.frame = self.map_key = ''
            self.map_stamp_ns = self.pose_stamp_ns = 0
            self.map_time = self.pose_time = 0.0
            response.success = True
            response.message = 'Coverage reset; waiting for new map/pose; this does not enable navigation'
            self.publish()
        return response

    def offer_valid(self):
        try:
            pose = self.current_pose()
        except Exception:
            return False
        return (self.session.phase == 'proposed' and self.session.proposal is not None
                and self.task_state in (None, 'NAVIGATE') and self.offer_start is not None
                and math.dist(pose[:2], self.offer_start[:2]) <= .025
                and self.session.proposal['map_key'] == self.map_key
                and time.monotonic()-self.offered_at < self.p('proposal_ttl'))

    def publish(self, reason=None, event_error=None):
        valid = self.offer_valid() and reason is None
        payload = dict(schema_version=1, phase=self.session.phase, valid=valid,
                       proposal_id=self.session.proposal_id, frame_id=self.frame,
                       map_key=self.map_key, map_stamp_ns=self.map_stamp_ns,
                       issued_stamp_ns=self.offer_stamp_ns, valid_for_seconds=self.p('proposal_ttl'),
                       failed_steps=self.session.failed_steps, resolved_cells=self.session.resolved_cells,
                       arrival_stamp_ns=self.session.arrival_stamp_ns,
                       execution_open=self.session.execution_open, provider_controls_motion=False,
                       requires_consumer_stop=self.session.execution_open and self.session.phase.startswith('paused_'),
                       reason=reason, event_error=event_error, report=self.last_report)
        self.last_payload = payload
        self.proposal_pub.publish(String(data=json.dumps(payload, allow_nan=False)))
        path = Path()
        path.header.frame_id = self.frame
        path.header.stamp = self.get_clock().now().to_msg()
        if valid:
            goal = PoseStamped()
            goal.header = path.header
            x, y, heading = self.session.proposal['selected_pose']
            goal.pose.position.x, goal.pose.position.y = x, y
            goal.pose.orientation.z, goal.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
            # Pose and path are previews; only the ID-bearing JSON grants validity.
            self.goal_pub.publish(goal)
            points = self.session.proposal['path_map']
            for i, (x, y) in enumerate(points):
                p = PoseStamped()
                p.header = path.header
                p.pose.position.x, p.pose.position.y = float(x), float(y)
                angle = heading if i == len(points)-1 else math.atan2(points[i+1][1]-y, points[i+1][0]-x)
                p.pose.orientation.z, p.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
                path.poses.append(p)
        self.path_pub.publish(path)

    def tick(self):
        if self.grid is not None:
            self.session.update(self.grid, self.map_stamp_ns, time.monotonic())
        try:
            start = self.current_pose()
        except Exception as error:
            self.session.withdraw()
            if self.session.execution_open:
                self.session.phase = 'paused_stale_input'
            self.publish(str(error))
            return
        if self.task_state not in (None, 'NAVIGATE'):
            self.session.withdraw()
            self.publish('task_not_navigating')
            return
        if self.session.phase == 'proposed' and not self.offer_valid():
            self.session.withdraw()
        if self.session.phase == 'ready':
            key = (self.map_key, tuple(round(v, 3) for v in start), tuple(self.session.excluded))
            if key == self.selection_key and self.last_report and self.last_report['status'] != 'success':
                self.publish(self.last_report['status'])
                return
            if self.pending_selection is None:
                future = self.selection_worker.submit(
                    solve_exploration, self.grid, start, self.p('robot_radius'),
                    self.config, Config(), self.p('algorithm'),
                    tuple(self.session.excluded), self.focus_bounds)
                self.pending_selection = (future, self.session, self.frame, key, start)
                self.publish('selecting_goal')
                return

            future, session, frame, request_key, request_start = self.pending_selection
            if not future.done():
                self.publish('selecting_goal')
                return
            self.pending_selection = None
            heading_delta = start[2] - request_start[2]
            # Use the fresh pose above and require the same collision map snapshot.
            if (session is not self.session or frame != self.frame
                    or key[0] != request_key[0] or key[2] != request_key[2]
                    or math.dist(start[:2], request_start[:2]) > .025
                    or abs(math.atan2(math.sin(heading_delta), math.cos(heading_delta))) > .10):
                self.publish('inputs_changed_during_selection')
                return
            try:
                self.last_report = future.result()
            except Exception as error:
                self.get_logger().error(f'Exploration selection failed: {error}')
                self.publish('selection_failed')
                return
            self.selection_key = key
            if self.last_report['status'] == 'success':
                self.sequence += 1
                self.session.offer(self.last_report, f'{self.boot_id}:{self.sequence}', self.grid)
                self.offered_at, self.offer_start = time.monotonic(), start
                self.offer_stamp_ns = self.get_clock().now().nanoseconds
            else:
                self.publish(self.last_report['status'])
                return
        self.publish()


def main(args=None):
    rclpy.init(args=args)
    node = ExplorationNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
