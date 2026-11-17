"""Consume the team's transport request without publishing task states or velocity."""
import json
import math
import time

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import JointState
from std_msgs.msg import String, Bool
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformListener

from .ros_utils import in_frame, odom_pose, yaw
from .navigation_contract import startup_only_parameters
from .scene_goal_delivery import source_map_digest
from .transport import (TRANSPORT_STATES, load_plan, ready_request, confirmation_matches,
                        captured_grid, overlay_polygons, obstacle_polygons, route_preview)


ACTIVE = ('RELEASING', 'PLANNING', 'ACQUIRING', 'RUNNING', 'RELEASING_ARRIVAL')


class TransportNode(Node):
    def __init__(self, parameter_overrides=None):
        super().__init__('mdp_transport', parameter_overrides=parameter_overrides)
        for name, value in dict(plan_file='', request_timeout=1., sensor_timeout=.75,
                                service_timeout=10., phase_timeout=20., mission_timeout=180.).items():
            self.declare_parameter(name, value)
        self.p = lambda name: self.get_parameter(name).value
        for name in ('request_timeout', 'sensor_timeout', 'service_timeout', 'phase_timeout', 'mission_timeout'):
            if not math.isfinite(self.p(name)) or self.p(name) <= 0:
                raise ValueError(name+' must be positive and finite')
        self.add_on_set_parameters_callback(startup_only_parameters(
            ('plan_file','request_timeout','sensor_timeout','service_timeout','phase_timeout','mission_timeout')))
        self.inputs = self.plan = None
        if self.p('plan_file'):
            self.inputs, self.plan = load_plan(self.p('plan_file'))
        durable = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/task/transport_status', durable)
        self.done_pub = self.create_publisher(Bool, '/task/transport_done', 10)
        self.goal_pub = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.map_pub = self.create_publisher(OccupancyGrid, '/mdp/transport/map', durable)
        self.lease_pub = self.create_publisher(String, '/mdp/transport/lease', 10)
        self.nav = self.create_client(SetBool, '/mdp/follower/set_control')
        self.create_service(Trigger, '/mdp/transport/cancel', self.cancel)
        self.create_subscription(String, '/task/transport_request', self.request_cb, 10)
        self.create_subscription(String, '/mdp/transport/confirmation', self.confirmation_cb, 10)
        self.create_subscription(String, '/task/state', self.state_cb, 10)
        self.create_subscription(String, '/docking/status', self.docking_cb, 10)
        self.create_subscription(String, '/mdp/planning_context', self.context_cb, durable)
        self.create_subscription(String, '/mdp/follower_status', self.follower_cb, durable)
        self.create_subscription(Path, '/mdp/path', self.path_cb, durable)
        self.create_subscription(OccupancyGrid, '/map', self.map_cb, durable)
        self.create_subscription(Odometry, '/drive_controller/odom', self.odom_cb, qos_profile_sensor_data)
        self.create_subscription(JointState, '/joint_states', self.joint_cb, qos_profile_sensor_data)
        self.buffer = Buffer(); self.listener = TransformListener(self.buffer, self)
        self.state = 'WAITING_REQUEST'; self.reason = ''
        self.request = self.docking = self.planning_context = self.task_state = self.pose = None
        self.request_wall = self.docking_wall = self.context_wall = self.state_wall = -math.inf
        self.map_wall = self.pose_wall = self.joint_wall = -math.inf
        self.pose_stamp = self.joint_stamp = 0; self.joint_position = None
        self.stationary_since = None; self.collision_grid = None
        self.path_matches = False; self.path_wall = -math.inf; self.seen_tracking = False
        self.ready_seen = False
        self.pending = None; self.cleanup = []; self.cleanup_wall = -math.inf
        self.phase_wall = time.monotonic(); self.mission_wall = -math.inf
        self.last_clock = 0; self.last_goal_wall = -math.inf
        self.create_timer(.1, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def now_ns(self):
        return self.get_clock().now().nanoseconds

    def go(self, state, reason=''):
        self.state, self.reason, self.phase_wall = state, reason, time.monotonic()

    def fail(self, reason):
        self.go('FAILED', reason)

    def cancel(self, request, response):
        if self.state != 'ARRIVED_RELEASED':
            self.fail('operator_cancelled')
        response.success = True
        response.message = 'Navigation lease revoked; controller release requested; no automatic retry'
        return response

    @staticmethod
    def decode(msg):
        value = json.loads(msg.data)
        if not isinstance(value, dict):
            raise ValueError('JSON object required')
        return value

    def request_cb(self, msg):
        try:
            value = self.decode(msg)
        except (ValueError, TypeError):
            if self.state in ACTIVE: self.fail('invalid_transport_request')
            return
        self.request, self.request_wall = value, time.monotonic()
        if self.state in ACTIVE and not ready_request(value, self.plan['run_id']):
            self.fail('transport_request_revoked_or_run_changed')
        elif self.state.startswith('WAITING'):
            state=('WAITING_CONFIRMATION' if self.plan and ready_request(value,self.plan['run_id'])
                   else 'WAITING_REQUEST' if self.plan else 'WAITING_PLAN')
            if self.state!=state:self.go(state)

    def state_cb(self, msg):
        self.task_state, self.state_wall = msg.data, time.monotonic()
        if self.state in ACTIVE and msg.data not in TRANSPORT_STATES:
            self.fail('upstream_task_state_'+msg.data)

    def docking_cb(self, msg):
        try: self.docking, self.docking_wall = self.decode(msg), time.monotonic()
        except (ValueError, TypeError): self.docking = None

    def context_cb(self, msg):
        try: self.planning_context, self.context_wall = self.decode(msg), time.monotonic()
        except (ValueError, TypeError): self.planning_context = None

    def map_cb(self, msg):
        if not self.plan: return
        try:
            record = dict(frame_id=msg.header.frame_id,
                          stamp_ns=msg.header.stamp.sec*10**9+msg.header.stamp.nanosec,
                          width=msg.info.width, height=msg.info.height, resolution=msg.info.resolution,
                          origin=[msg.info.origin.position.x, msg.info.origin.position.y, yaw(msg.info.origin.orientation)],
                          data=list(msg.data))
            source = captured_grid(record)
            age = (self.now_ns()-record['stamp_ns'])/1e9
            if not 0 <= age <= 15. or source_map_digest(source) != self.plan['source_map_sha256']:
                raise ValueError('Source map changed, is stale, or belongs to another capture')
            combined = overlay_polygons(source, obstacle_polygons(
                self.inputs['scene'], self.plan['calibration']['map_from_world']))
        except (ValueError, KeyError, TypeError) as error:
            self.collision_grid = None
            if self.state in ACTIVE: self.fail('map_revalidation_required: '+str(error))
            return
        self.collision_grid, self.map_wall = combined, time.monotonic()
        result = OccupancyGrid(); result.header = msg.header; result.info = msg.info
        result.data = [v for row in combined.rows for v in row]
        self.map_pub.publish(result)

    def odom_cb(self, msg):
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        values = (msg.twist.twist.linear.x, msg.twist.twist.linear.y, msg.twist.twist.angular.z)
        try:
            if (stamp <= self.pose_stamp or stamp <= 0 or not 0 <= (self.now_ns()-stamp)/1e9 <= .7
                    or not all(math.isfinite(v) for v in values)):
                raise ValueError('Invalid/replayed odometry')
            p = in_frame(self.buffer, odom_pose(msg), 'map').pose
            self.pose = (p.position.x, p.position.y, yaw(p.orientation))
        except Exception:
            self.pose = None; self.stationary_since = None
            return
        if time.monotonic()-self.pose_wall > self.p('sensor_timeout'):
            self.stationary_since = None
        self.pose_stamp, self.pose_wall = stamp, time.monotonic()
        if math.hypot(values[0], values[1]) <= .02 and abs(values[2]) <= .03:
            if self.stationary_since is None: self.stationary_since = stamp
        else: self.stationary_since = None

    def joint_cb(self, msg):
        if 'fork_lift_joint' not in msg.name: return
        i = msg.name.index('fork_lift_joint')
        stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
        if (i >= len(msg.position) or not math.isfinite(msg.position[i]) or stamp <= self.joint_stamp
                or stamp <= 0 or not 0 <= (self.now_ns()-stamp)/1e9 <= .5):
            self.joint_position = None; return
        self.joint_stamp, self.joint_wall = stamp, time.monotonic()
        self.joint_position = msg.position[i]

    def prerequisites(self):
        wall = time.monotonic()
        if not self.plan: return 'missing_current_session_plan'
        if not ready_request(self.request, self.plan['run_id']): return 'request_not_ready_for_plan_run'
        if wall-self.request_wall > self.p('request_timeout'): return 'transport_request_stale'
        if self.task_state not in TRANSPORT_STATES or wall-self.state_wall > self.p('request_timeout'):
            return 'current_transport_task_state_required'
        if (not self.docking or self.docking.get('state') != 'DISABLED'
                or wall-self.docking_wall > self.p('sensor_timeout')
                or self.docking.get('fusion_health_problem') or self.docking.get('odometry_fault')):
            return 'fresh_disabled_healthy_docking_required'
        if (self.joint_position is None or wall-self.joint_wall > self.p('sensor_timeout')
                or not 0 <= (self.now_ns()-self.joint_stamp)/1e9 <= .5
                or abs(self.joint_position-self.request['lift_target_m']) > .005):
            return 'fresh_lift_at_transport_height_required'
        if self.pose is None or wall-self.pose_wall > self.p('sensor_timeout'):
            return 'fresh_map_frame_odometry_required'
        if self.collision_grid is None or wall-self.map_wall > 15.:
            return 'matching_current_collision_map_required'
        return ''

    def confirmation_cb(self, msg):
        if not self.plan or not self.state.startswith('WAITING'): return
        try: value = self.decode(msg)
        except (ValueError, TypeError): return
        if not confirmation_matches(value, self.plan['run_id'], self.plan['plan_id'], self.now_ns()):
            self.reason = 'confirmation_rejected: run_id, plan_id, load confirmation and fresh ROS stamp required'
            return
        problem = self.prerequisites()
        age = (self.now_ns()-self.plan['map_stamp_ns'])/1e9
        if not 0 <= age <= 120.: problem = 'recapture_registration_before_start'
        if problem:
            self.reason = problem; return
        if any(self.count_publishers(topic)>1 for topic in ('/mdp/planning_context','/mdp/follower_status','/mdp/path')):
            self.reason = 'duplicate_navigation_instances'; return
        route = route_preview(self.collision_grid, self.pose, self.plan['vehicle_goal_map'],
                              self.plan['loaded_geometry']['required_robot_radius_m'], 'astar')
        if not route['clear']:
            self.reason = 'blocked_loaded_route: '+route['status']; return
        self.mission_wall = time.monotonic()
        self.path_matches = self.seen_tracking = self.ready_seen = False
        self.go('RELEASING')

    def goal(self):
        msg = PoseStamped(); msg.header.frame_id = 'map'
        msg.header.stamp = self.get_clock().now().to_msg()
        x, y, angle = self.plan['vehicle_goal_map']
        msg.pose.position.x, msg.pose.position.y = x, y
        msg.pose.orientation.z, msg.pose.orientation.w = math.sin(angle/2), math.cos(angle/2)
        self.goal_pub.publish(msg); self.last_goal_wall = time.monotonic()

    def path_cb(self, msg):
        if self.state not in ACTIVE or not self.plan: return
        try:
            p = msg.poses[-1].pose; goal = self.plan['vehicle_goal_map']
            error = math.atan2(math.sin(yaw(p.orientation)-goal[2]), math.cos(yaw(p.orientation)-goal[2]))
            stamp = msg.header.stamp.sec*10**9+msg.header.stamp.nanosec
            self.path_matches = (msg.header.frame_id == 'map' and
                                 math.hypot(p.position.x-goal[0], p.position.y-goal[1]) < 1e-5
                                 and abs(error) < 1e-5 and 0 <= (self.now_ns()-stamp)/1e9 <= 2.)
        except (IndexError, ValueError): self.path_matches = False
        self.path_wall = time.monotonic()

    def follower_cb(self, msg):
        if self.state not in ('ACQUIRING', 'RUNNING') or not self.path_matches: return
        if msg.data in ('tracking', 'aligning_goal', 'arrival_stopping'):
            self.seen_tracking = True
        if msg.data == 'docking_ready' and self.seen_tracking:
            self.ready_seen = True

    def arrival_ready(self):
        if not self.ready_seen or self.pose is None or not self.path_matches: return False
        goal = self.plan['vehicle_goal_map']
        error = math.atan2(math.sin(self.pose[2]-goal[2]), math.cos(self.pose[2]-goal[2]))
        return (self.stationary_since is not None and self.pose_stamp-self.stationary_since >= 500_000_000
                and math.dist(self.pose[:2], goal[:2]) <= .05 and abs(error) <= .10
                and not self.prerequisites())

    def call(self, operation, enabled):
        if self.pending is None and self.nav.service_is_ready():
            self.pending = (self.nav.call_async(SetBool.Request(data=enabled)), operation, time.monotonic())

    def poll(self):
        if self.pending is None: return
        future, operation, sent = self.pending
        if not future.done():
            if time.monotonic()-sent > self.p('service_timeout'): self.fail(operation+'_service_timeout')
            return
        self.pending = None
        try: result = future.result()
        except Exception:
            self.fail(operation+'_service_error'); return
        if self.state == 'FAILED': return
        if not result.success:
            if operation == 'acquire' and ('stationary' in result.message or 'lease' in result.message): return
            self.fail(operation+'_service_rejected'); return
        if operation == 'release' and self.state == 'RELEASING': self.go('PLANNING'); self.goal()
        elif operation == 'acquire' and self.state == 'ACQUIRING': self.go('RUNNING')
        elif operation == 'arrival_release' and self.state == 'RELEASING_ARRIVAL': self.go('ARRIVED_RELEASED')

    def planner_ready(self):
        context=self.planning_context or {}
        radius=context.get('robot_radius_m')
        return (self.plan is not None and self.path_matches
                and time.monotonic()-self.path_wall<=2. and time.monotonic()-self.context_wall<=2.
                and context.get('route_ready') is True and context.get('footprint_profile')=='loaded'
                and context.get('goal_mode')=='explicit' and context.get('frame_id')=='map'
                and context.get('source_map_sha256')==self.plan['collision_map_sha256']
                and isinstance(radius,(int,float)) and not isinstance(radius,bool)
                and math.isfinite(radius) and radius>=self.plan['loaded_geometry']['required_robot_radius_m'])

    def tick(self):
        wall, now = time.monotonic(), self.now_ns()
        if self.state in ACTIVE:
            problem = self.prerequisites()
            if now < self.last_clock: problem = 'clock_reset'
            if wall-self.mission_wall > self.p('mission_timeout'): problem = 'mission_timeout'
            if self.state != 'RUNNING' and wall-self.phase_wall > self.p('phase_timeout'): problem = 'phase_timeout'
            if self.state=='RUNNING' and not self.planner_ready(): problem='planning_feedback_invalid_or_stale'
            if problem: self.fail(problem)
        self.last_clock = now
        self.poll()
        self.lease_pub.publish(String(data=json.dumps(dict(stamp_ns=now,
            enabled=self.state in ACTIVE and self.state != 'RELEASING_ARRIVAL',
            run_id=self.plan['run_id'] if self.plan else ''))))
        if self.state == 'RELEASING': self.call('release', False)
        elif self.state in ('PLANNING', 'ACQUIRING'):
            if wall-self.last_goal_wall >= .5 and not self.path_matches: self.goal()
            if self.planner_ready():
                if self.state == 'PLANNING': self.go('ACQUIRING')
                self.call('acquire', True)
        elif self.state == 'RUNNING' and self.arrival_ready(): self.go('RELEASING_ARRIVAL')
        elif self.state == 'RELEASING_ARRIVAL': self.call('arrival_release', False)
        elif self.state == 'FAILED':
            self.cleanup = [future for future in self.cleanup if not future.done()]
            if not self.cleanup and wall-self.cleanup_wall >= .5 and self.nav.service_is_ready():
                self.cleanup_wall = wall
                self.cleanup.append(self.nav.call_async(SetBool.Request(data=False)))
        self.done_pub.publish(Bool(data=self.state == 'ARRIVED_RELEASED'))
        self.status_pub.publish(String(data=json.dumps(dict(
            state=self.state, reason=self.reason, run_id=self.plan['run_id'] if self.plan else None,
            request_run_id=(self.request or {}).get('run_id'),
            plan_id=self.plan['plan_id'] if self.plan else None,
            vehicle_goal_map=self.plan['vehicle_goal_map'] if self.plan else None,
            arrived_and_released=self.state == 'ARRIVED_RELEASED',
            placement_completed=False, parking_execution_enabled=False,
            requires_operator_load_confirmation=True))))

    def close(self):
        if self.state not in ACTIVE and self.pending is None: return
        self.fail('adapter_shutdown')
        self.lease_pub.publish(String(data=json.dumps(dict(stamp_ns=self.now_ns(), enabled=False))))
        if self.nav.service_is_ready():
            future = self.nav.call_async(SetBool.Request(data=False))
            rclpy.spin_until_future_complete(self, future, timeout_sec=1.)


def main(args=None):
    rclpy.init(args=args); node = TransportNode()
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.close(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
