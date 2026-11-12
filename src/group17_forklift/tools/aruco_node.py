#!/usr/init/env python3

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Bool
from cv_bridge import CvBridge
import cv2
import numpy as np
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
from scipy.spatial.transform import Rotation

class ArUcoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')
        self.pickup_ok_pub = self.create_publisher(Bool, '/task/pickup_ok', 10)
        self.pickup_verified = False
        
        self.docking_start_distance = 1.50
        self.completion_threshold = 0.05
        
        self.declare_parameter('marker_size', 0.1)
        self.marker_size = self.get_parameter('marker_size').value
        self.target_id = 17
        self.aruco_dict = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.aruco_params = cv2.aruco.DetectorParameters_create() if hasattr(cv2.aruco, 'DetectorParameters_create') else cv2.aruco.DetectorParameters()
        self.bridge = CvBridge()
        self.tf_broadcaster = TransformBroadcaster(self)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.camera_matrix = None
        self.dist_coeffs = None
        
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5
        )

        self.create_subscription(CameraInfo, '/camera2/camera_info', self.camera_info_callback, sensor_qos)
        self.create_subscription(Image, '/camera2/image_raw', self.image_callback, sensor_qos)
        self.status_pub = self.create_publisher(Bool, '/aruco/visible', 10)
        self.get_logger().info('ArUco Node initialized for Camera 2, listening with Best Effort QoS...')

    def camera_info_callback(self, msg: CameraInfo):
        self.camera_matrix = np.array(msg.k, dtype=np.float32).reshape(3, 3)
        self.dist_coeffs = np.array(msg.d, dtype=np.float32)

    def image_callback(self, msg: Image):
        status_msg = Bool()
        if self.camera_matrix is None:
            self.get_logger().warning('Waiting for camera calibration info...')
            status_msg.data = False
            self.status_pub.publish(status_msg)
            return
            
        cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        gray = cv2.cvtColor(cv_image, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.aruco_dict, parameters=self.aruco_params)
        marker_found = False
        
        if ids is not None and len(ids) > 0:
            obj_points = np.array([
                [-self.marker_size / 2, self.marker_size / 2, 0],
                [self.marker_size / 2, self.marker_size / 2, 0],
                [self.marker_size / 2, -self.marker_size / 2, 0],
                [-self.marker_size / 2, -self.marker_size / 2, 0]
            ], dtype=np.float32)
            
            for i, marker_id in enumerate(ids.flatten()):
                if marker_id == self.target_id:
                    success, rvec, tvec = cv2.solvePnP(
                        obj_points, corners[i][0], self.camera_matrix, self.dist_coeffs
                    )
                    if success:
                        marker_found = True
                        rvec, tvec = rvec.flatten(), tvec.flatten()
                        
                        if not self.pickup_verified:
                            self.pickup_verified = True
                            pickup_msg = Bool()
                            pickup_msg.data = True
                            self.pickup_ok_pub.publish(pickup_msg)
                            self.get_logger().info("Pickup verified! Published True to /task/pickup_ok")
                        
                        t = TransformStamped()
                        t.header.stamp = self.get_clock().now().to_msg()
                        t.header.frame_id = 'camera2_optical_frame'
                        t.child_frame_id = f'aruco_marker_{marker_id}'
                        
                        t.transform.translation.x = float(tvec[0])
                        t.transform.translation.y = float(tvec[1])
                        t.transform.translation.z = float(tvec[2])
                        
                        rot = Rotation.from_rotvec(rvec)
                        quat = rot.as_quat()
                        t.transform.rotation.x = float(quat[0])
                        t.transform.rotation.y = float(quat[1])
                        t.transform.rotation.z = float(quat[2])
                        t.transform.rotation.w = float(quat[3])
                        
                        try:
                            t_trans = self.tf_buffer.lookup_transform(
                                'fork_carriage_link',
                                'camera2_optical_frame',
                                rclpy.time.Time(),
                                timeout=rclpy.duration.Duration(seconds=0.1)
                            )
                            self.tf_broadcaster.sendTransform(t)
                        except Exception as e:
                            self.tf_broadcaster.sendTransform(t)

            cv2.aruco.drawDetectedMarkers(cv_image, corners, ids)
            
        status_msg.data = marker_found
        self.status_pub.publish(status_msg)
        
        cv2.imshow('ArUco Feed - Marker 17', cv_image)
        cv2.waitKey(1)

def main(args=None):
    rclpy.init(args=args)
    node = ArUcoNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        cv2.destroyAllWindows()
        rclpy.shutdown()

if __name__ == '__main__':
    main()