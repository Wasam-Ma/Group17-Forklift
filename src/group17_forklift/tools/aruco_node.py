#!/usr/bin/env python3
import math
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo, JointState
from geometry_msgs.msg import TransformStamped, Twist
from std_msgs.msg import Bool
from cv_bridge import CvBridge
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
from scipy.spatial.transform import Rotation

class State:
    ALIGNING = 1
    INSERTING = 2
    LIFTING = 3
    VERIFIED = 4
    ABORTED = 5

class ArUcoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')
        
        # Publishers & Subscriptions
        self.pickup_ok_pub = self.create_publisher(Bool, '/task/pickup_ok', 10)
        self.status_pub = self.create_publisher(Bool, '/aruco/visible', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        self.create_subscription(CameraInfo, '/camera2/camera_info', self.camera_info_callback, sensor_qos)
        self.create_subscription(Image, '/camera2/image_raw', self.image_callback, sensor_qos)
        self.create_subscription(JointState, '/joint_states', self.joint_state_callback, sensor_qos)

        # State & Parameters
        self.state = State.ALIGNING
        self.marker_size = 0.10  # Confirmed 0.10 m marker size
        self.target_id = 17
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()
        self.bridge = CvBridge()
        
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        self.camera_matrix = None
        self.dist_coeffs = None
        self.current_lift_height = 0.0
    
        self.last_frame_time = time.time()
        self.last_marker_time = time.time()
        self.insertion_start_time = None
        
        self.stale_timeout = 1.0 
        self.target_lift_height = 0.18 
        self.blind_insertion_duration = 2.0

        self.get_logger().info('Advanced ArUco Docking & Verification Node initialized.')

    def camera_info_callback(self, msg: CameraInfo):
        self.camera_matrix = np.array(msg.k, dtype=np.float32).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float32)

    def joint_state_callback(self, msg: JointState):
        try:
            idx = msg.name.index('fork_lift_joint')
            self.current_lift_height = msg.position[idx]
        except ValueError:
            pass

    def image_callback(self, msg: Image):
        current_time = time.time()
        self.last_frame_time = current_time
        
        status_msg = Bool()
        
        if (current_time - self.last_frame_time) > self.stale_timeout:
            self.get_logger().error('Camera data became stale! Aborting docking state.')
            self.state = State.ABORTED
            self.publish_abort()
            return

        if self.camera_matrix is None:
            status_msg.data = False
            self.status_pub.publish(status_msg)
            return
            
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)
        
        marker_found = False
        tvec, rvec = None, None
        
        if ids is not None and len(ids) > 0:
            obj_points = np.array([
                [-self.marker_size / 2, self.marker_size / 2, 0],
                [self.marker_size / 2, self.marker_size / 2, 0],
                [self.marker_size / 2, -self.marker_size / 2, 0],
                [-self.marker_size / 2, -self.marker_size / 2, 0]
            ], dtype=np.float32)
            
            for i, marker_id in enumerate(ids.flatten()):
                if marker_id == self.target_id:
                    success, r, t = cv2.solvePnP(
                        obj_points, corners[i][0], self.camera_matrix, self.dist_coeffs
                    )
                    if success:
                        marker_found = True
                        self.last_marker_time = current_time
                        rvec, tvec = r.flatten(), t.flatten()
                        
                        t_stamped = TransformStamped()
                        t_stamped.header.stamp = self.get_clock().now().to_msg()
                        t_stamped.header.frame_id = 'camera2_optical_frame'
                        t_stamped.child_frame_id = f'aruco_marker_{marker_id}'
                        t_stamped.transform.translation.x = float(tvec[0])
                        t_stamped.transform.translation.y = float(tvec[1])
                        t_stamped.transform.translation.z = float(tvec[2])
                        
                        rot = Rotation.from_rotvec(rvec)
                        quat = rot.as_quat()
                        t_stamped.transform.rotation.x = float(quat[0])
                        t_stamped.transform.rotation.y = float(quat[1])
                        t_stamped.transform.rotation.z = float(quat[2])
                        t_stamped.transform.rotation.w = float(quat[3])
                        
                        try:
                            self.tf_buffer.lookup_transform(
                                'fork_carriage_link',
                                'camera2_optical_frame',
                                rclpy.time.Time(),
                                timeout=rclpy.duration.Duration(seconds=0.1)
                            )
                            self.tf_broadcaster.sendTransform(t_stamped)
                        except Exception:
                            self.tf_broadcaster.sendTransform(t_stamped)

            cv2.aruco.drawDetectedMarkers(cv_image, corners, ids)

        if self.state == State.ALIGNING:
            if marker_found:
                distance = tvec[2]
                lateral_error = tvec[0]
                self.get_logger().info(f'Aligning: Distance={distance:.2f}m, LateralError={lateral_error:.2f}m', throttle_duration_sec=1.0)
                
                if distance < 0.80:
                    self.get_logger().info('Alignment locked. Transitioning to Controlled Insertion.')
                    self.state = State.INSERTING
                    self.insertion_start_time = time.time()
            else:
                if (current_time - self.last_marker_time) > 1.5:
                    self.get_logger().warn('Marker lost during alignment stage! Stopping.')
                    self.publish_stop()

        elif self.state == State.INSERTING:
            elapsed = time.time() - self.insertion_start_time
            if elapsed < self.blind_insertion_duration:
                self.get_logger().info(f'Inserting... elapsed {elapsed:.1f}s', throttle_duration_sec=0.5)
                self.publish_twist(linear=0.1, angular=0.0)
            else:
                self.get_logger().info('Insertion travel complete. Transitioning to Lift Verification.')
                self.publish_stop()
                self.state = State.LIFTING

        elif self.state == State.LIFTING:
            self.get_logger().info(f'Current lift height: {self.current_lift_height:.3f}m / Target: {self.target_lift_height}m', throttle_duration_sec=1.0)
            if self.current_lift_height >= self.target_lift_height:
                self.get_logger().info('Genuine lift confirmed via joint states! Verifying pickup.')
                self.state = State.VERIFIED
                
                pickup_msg = Bool()
                pickup_msg.data = True
                self.pickup_ok_pub.publish(pickup_msg)

        elif self.state == State.VERIFIED:
            pass

        elif self.state == State.ABORTED:
            self.publish_stop()

        status_msg.data = marker_found
        self.status_pub.publish(status_msg)
        
        try:
            cv2.imshow('ArUco Docking Feed - Marker 17', cv_image)
            cv2.waitKey(1)
        except cv2.error:
            pass

    def publish_twist(self, linear, angular):
        twist = Twist()
        twist.linear.x = float(linear)
        twist.angular.z = float(angular)
        self.cmd_vel_pub.publish(twist)

    def publish_stop(self):
        self.publish_twist(0.0, 0.0)

    def publish_abort(self):
        self.publish_stop()
        pickup_msg = Bool()
        pickup_msg.data = False
        self.pickup_ok_pub.publish(pickup_msg)

def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArUcoNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        try:
            cv2.destroyAllWindows()
        except cv2.error:
            pass
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()