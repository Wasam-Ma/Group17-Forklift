#!/usr/bin/env python3
"""Camera2 marker poses and freshness only; this node never declares pickup."""
import math
import time
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.clock import Clock, ClockType
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo
from geometry_msgs.msg import PoseStamped, TransformStamped
from std_msgs.msg import Bool, String
from cv_bridge import CvBridge, CvBridgeError
from tf2_ros import TransformBroadcaster, Buffer, TransformListener
from vision_core import quat_matrix, matrix_quat, transform_pose, entry_from_marker


def xyz(v):
    return [float(v.x),float(v.y),float(v.z)]


def quat(v):
    return [float(v.x),float(v.y),float(v.z),float(v.w)]


class ArUcoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')
        defaults = {'marker_size':0.1,'marker_id':17,'image_topic':'/camera2/image_raw',
                    'camera_info_topic':'/camera2/camera_info','show_debug':False,
                    'image_timeout':0.5,'max_image_age':0.5,'max_reprojection_error':2.0}
        for key,value in defaults.items():self.declare_parameter(key,value)
        self.size = float(self.p('marker_size'))
        if not math.isfinite(self.size) or self.size <= 0:raise ValueError('marker_size must be positive')
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.settings = (cv2.aruco.DetectorParameters() if hasattr(cv2.aruco,'DetectorParameters')
                         else cv2.aruco.DetectorParameters_create())
        if hasattr(cv2.aruco,'CORNER_REFINE_SUBPIX'):
            self.settings.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        self.detector = (cv2.aruco.ArucoDetector(self.dictionary,self.settings)
                         if hasattr(cv2.aruco,'ArucoDetector') else None)
        self.bridge = CvBridge()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self)
        self.broadcaster = TransformBroadcaster(self)
        self.info = None
        self.pending = None
        self.last_image,self.last_valid = -math.inf,-math.inf
        self.last_published_stamp = None
        self.status = ''
        self.visible_pub = self.create_publisher(Bool,'/aruco/visible',10)
        self.status_pub = self.create_publisher(String,'/aruco/status',10)
        self.camera_pub = self.create_publisher(PoseStamped,'/aruco/marker_pose',10)
        self.base_pub = self.create_publisher(PoseStamped,'/aruco/marker_pose_base',10)
        self.fork_pub = self.create_publisher(PoseStamped,'/aruco/marker_pose_fork',10)
        self.entry_pub = self.create_publisher(PoseStamped,'/aruco/entry_pose',10)
        self.image_pub = self.create_publisher(Image,'/aruco/image',qos_profile_sensor_data)
        self.create_subscription(CameraInfo,self.p('camera_info_topic'),self.on_info,qos_profile_sensor_data)
        self.create_subscription(Image,self.p('image_topic'),self.on_image,qos_profile_sensor_data)
        self.steady = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05,self.watchdog,clock=self.steady)
        self.set_status('waiting_for_calibration')

    def p(self,key):return self.get_parameter(key).value

    def set_status(self,status):
        self.status_pub.publish(String(data=status))
        if status != self.status:
            self.get_logger().info(status)
            self.status = status

    def invalidate(self,reason):
        self.pending = None
        self.last_valid = -math.inf
        self.visible_pub.publish(Bool(data=False))
        self.set_status(reason)

    def on_info(self,msg):
        k = np.asarray(msg.k,dtype=np.float64).reshape(3,3)
        d = np.asarray(msg.d,dtype=np.float64)
        if msg.width and msg.height and np.isfinite(k).all() and np.isfinite(d).all() and k[0,0]>0 and k[1,1]>0:
            self.info = (msg,k,d)
        else:
            self.info = None
            self.invalidate('invalid_calibration')

    def on_image(self,msg):
        self.last_image = time.monotonic()
        stamp = msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
        now = self.get_clock().now().nanoseconds/1e9
        if stamp <= 0 or now <= 0 or not -0.05 <= now-stamp <= self.p('max_image_age'):
            return self.invalidate('stale_or_invalid_image_stamp')
        if self.info is None:return self.invalidate('waiting_for_calibration')
        info,k,d = self.info
        if (msg.width,msg.height)!=(info.width,info.height) or not msg.header.frame_id or info.header.frame_id!=msg.header.frame_id:
            return self.invalidate('image_calibration_frame_or_size_mismatch')
        try:
            frame = self.bridge.imgmsg_to_cv2(msg,desired_encoding='bgr8')
            gray = cv2.cvtColor(frame,cv2.COLOR_BGR2GRAY)
            if self.detector:corners,ids,_ = self.detector.detectMarkers(gray)
            else:corners,ids,_ = cv2.aruco.detectMarkers(gray,self.dictionary,parameters=self.settings)
            target = [] if ids is None else [i for i,n in enumerate(ids.flatten()) if int(n)==self.p('marker_id')]
            if len(target)!=1:return self.invalidate('marker_not_uniquely_visible')
            image_points = np.asarray(corners[target[0]][0],dtype=np.float64)
            h = self.size/2
            points = np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],dtype=np.float64)
            ok,rvec,tvec = cv2.solvePnP(points,image_points,k,d,flags=cv2.SOLVEPNP_ITERATIVE)
            if not ok or not np.isfinite(rvec).all() or not np.isfinite(tvec).all():
                return self.invalidate('invalid_pnp_solution')
            position = tvec.reshape(3).tolist()
            rotation = cv2.Rodrigues(rvec)[0].tolist()
            projected,_ = cv2.projectPoints(points,rvec,tvec,k,d)
            error = float(np.sqrt(np.mean(np.sum((projected.reshape(4,2)-image_points)**2,axis=1))))
            if not 0.02 < position[2] < 3.0 or rotation[2][2] > -0.3 or error > self.p('max_reprojection_error'):
                return self.invalidate('pose_quality_rejected')
            self.pending = (position,rotation,msg.header,time.monotonic())
            cv2.aruco.drawDetectedMarkers(frame,corners,ids)
            debug = self.bridge.cv2_to_imgmsg(frame,encoding='bgr8');debug.header=msg.header
            self.image_pub.publish(debug)
            if self.p('show_debug'):
                cv2.imshow('Camera 2 - ArUco poses',frame);cv2.waitKey(1)
            self.publish_pending()
        except (cv2.error,CvBridgeError,ValueError,TypeError) as exc:
            self.invalidate('vision_error: '+str(exc)[:160])

    def make_pose(self,header,frame,point,rotation):
        pose = PoseStamped();pose.header.stamp=header.stamp;pose.header.frame_id=frame
        pose.pose.position.x,pose.pose.position.y,pose.pose.position.z = map(float,point)
        q = matrix_quat(rotation)
        pose.pose.orientation.x,pose.pose.orientation.y,pose.pose.orientation.z,pose.pose.orientation.w = map(float,q)
        return pose

    def publish_pending(self):
        if self.pending is None:return
        point,rotation,header,received = self.pending
        key = (header.stamp.sec,header.stamp.nanosec)
        if key == self.last_published_stamp:return
        if time.monotonic()-received > self.p('image_timeout'):
            return self.invalidate('transform_or_image_timeout')
        try:
            converted = {}
            for target in ('base_footprint','fork_carriage_link'):
                tf = self.buffer.lookup_transform(target,header.frame_id,Time.from_msg(header.stamp))
                converted[target] = transform_pose(xyz(tf.transform.translation),quat(tf.transform.rotation),point,rotation)
        except Exception:
            # Retry on the steady timer after TF callbacks catch up with this image.
            self.visible_pub.publish(Bool(data=False));self.set_status('waiting_for_image_time_tf')
            return
        bp,br = converted['base_footprint']
        try:ex,ey,yaw = entry_from_marker(bp,br)
        except ValueError:return self.invalidate('invalid_pallet_normal')
        self.camera_pub.publish(self.make_pose(header,header.frame_id,point,rotation))
        self.base_pub.publish(self.make_pose(header,'base_footprint',bp,br))
        self.fork_pub.publish(self.make_pose(header,'fork_carriage_link',*converted['fork_carriage_link']))
        entry = PoseStamped();entry.header.stamp=header.stamp;entry.header.frame_id='base_footprint'
        entry.pose.position.x,entry.pose.position.y,entry.pose.position.z = float(ex),float(ey),float(bp[2])
        entry.pose.orientation.z,entry.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
        self.entry_pub.publish(entry)
        t = TransformStamped();t.header=header;t.child_frame_id='aruco_marker_'+str(self.p('marker_id'))
        pose = self.make_pose(header,header.frame_id,point,rotation).pose
        t.transform.translation.x,t.transform.translation.y,t.transform.translation.z = xyz(pose.position)
        t.transform.rotation=pose.orientation;self.broadcaster.sendTransform(t)
        self.last_valid,self.last_published_stamp = time.monotonic(),key
        self.visible_pub.publish(Bool(data=True));self.set_status('valid')

    def watchdog(self):
        self.publish_pending()
        fresh = time.monotonic()-self.last_valid <= self.p('image_timeout') and time.monotonic()-self.last_image <= self.p('image_timeout')
        self.visible_pub.publish(Bool(data=bool(fresh)))
        if not fresh and time.monotonic()-self.last_image > self.p('image_timeout'):
            self.set_status('image_stream_stale')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArUcoNode();rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if node is not None:node.destroy_node()
        try:cv2.destroyAllWindows()
        except cv2.error:pass
        if rclpy.ok():rclpy.shutdown()


if __name__ == '__main__':main()

