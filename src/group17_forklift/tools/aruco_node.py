#!/usr/bin/env python3
"""Camera2 marker poses and freshness only; this node never declares pickup."""
import math
import time
import json
from collections import deque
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
from vision_core import matrix_quat, transform_pose, entry_from_marker, select_marker_candidate, PoseContinuity, quat_matrix

from upright_marker import fit_upright, upright_rotation, HeadingPrior


def xyz(v):
    return [float(v.x),float(v.y),float(v.z)]


def quat(v):
    return [float(v.x),float(v.y),float(v.z),float(v.w)]


class ArUcoNode(Node):
    def __init__(self):
        super().__init__('aruco_node')
        defaults = {'marker_size':0.1,'marker_id':17,'image_topic':'/camera2/image_raw',
                    'camera_info_topic':'/camera2/camera_info','show_debug':False,
                    'publish_fork_pose':True,'publish_marker_tf':True,'survey_marker':False,
                    'image_timeout':0.5,'max_image_age':0.5,'max_reprojection_error':2.0,
                    'min_marker_side_px':40.0,'ambiguity_error_px':0.15,
                    'max_normal_spread_rad':0.04}
        for key,value in defaults.items():self.declare_parameter(key,value)
        self.size = float(self.p('marker_size'))
        if not math.isfinite(self.size) or self.size <= 0:raise ValueError('marker_size must be positive')
        self.dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
        self.settings = (cv2.aruco.DetectorParameters() if hasattr(cv2.aruco,'DetectorParameters')
                         else cv2.aruco.DetectorParameters_create())
        # AprilTag boundary refinement avoids a small corner window being
        # pulled toward the nearby payload. Keep the same ArUco dictionary.
        if hasattr(cv2.aruco,'CORNER_REFINE_APRILTAG'):
            self.settings.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
            self.settings.aprilTagQuadDecimate = 1.0
            self.settings.aprilTagQuadSigma = 0.0
        elif hasattr(cv2.aruco,'CORNER_REFINE_SUBPIX'):
            self.settings.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
            self.settings.cornerRefinementWinSize = 2
        self.detector = (cv2.aruco.ArucoDetector(self.dictionary,self.settings)
                         if hasattr(cv2.aruco,'ArucoDetector') else None)
        self.bridge = CvBridge()
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer,self)
        self.broadcaster = TransformBroadcaster(self)
        self.info = None
        self.pending = deque(maxlen=8)
        self.last_image,self.last_valid = -math.inf,-math.inf
        self.last_published_stamp = None
        self.last_valid_ros_stamp = -math.inf
        self.status = ''
        self.continuity = PoseContinuity()
        self.heading_prior = HeadingPrior()
        self.visible_pub = self.create_publisher(Bool,'/aruco/visible',10)
        self.status_pub = self.create_publisher(String,'/aruco/status',10)
        self.quality_pub = self.create_publisher(String,'/aruco/quality',10)
        self.camera_pub = self.create_publisher(PoseStamped,'/aruco/marker_pose',10)
        self.base_pub = self.create_publisher(PoseStamped,'/aruco/marker_pose_base',10)
        self.fork_pub = (self.create_publisher(PoseStamped,'/aruco/marker_pose_fork',10)
                         if self.p('publish_fork_pose') else None)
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
        self.pending.clear()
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
            # Debug the actual observation even when its pose is rejected.
            if ids is not None:cv2.aruco.drawDetectedMarkers(frame,corners,ids)
            debug = self.bridge.cv2_to_imgmsg(frame,encoding='bgr8');debug.header=msg.header
            self.image_pub.publish(debug)
            if self.p('show_debug'):
                cv2.imshow('Camera 2 - ArUco poses',frame);cv2.waitKey(1)
            if len(target)!=1:return self.invalidate('marker_not_uniquely_visible')
            image_points = np.asarray(corners[target[0]][0],dtype=np.float64)
            side=float(min(np.linalg.norm(image_points[(i+1)%4]-image_points[i]) for i in range(4)))
            self.quality_pub.publish(String(data=json.dumps({'stamp':stamp,'min_side_px':side})))
            if side<self.p('min_marker_side_px'):
                return self.invalidate('marker_too_small_for_heading')
            h = self.size/2
            points = np.array([[-h,h,0],[h,h,0],[h,-h,0],[-h,-h,0]],dtype=np.float64)
            result=cv2.solvePnPGeneric(points,image_points,k,d,flags=cv2.SOLVEPNP_IPPE_SQUARE)
            candidates=[]
            for rvec,tvec in zip(result[1],result[2]):
                if not np.isfinite(rvec).all() or not np.isfinite(tvec).all():continue
                rotation=cv2.Rodrigues(rvec)[0]
                if np.any((points@rotation.T+tvec.reshape(3))[:,2]<=0):continue
                projected,_=cv2.projectPoints(points,rvec,tvec,k,d)
                error=float(np.sqrt(np.mean(np.sum((projected.reshape(4,2)-image_points)**2,axis=1))))
                candidates.append({'point':tvec.reshape(3).tolist(),'rotation':rotation.tolist(),'error':error})
            usable=[c for c in candidates if c['point'][2]>.02 and c['rotation'][2][2]<-.3
                    and c['error']<=self.p('max_reprojection_error')]
            if not usable:return self.invalidate('pose_quality_rejected')
            # Resolve pitch/roll using the physical upright-pallet constraint
            # at image time. Do not use an expected world yaw or Gazebo pose.
            self.pending.append((usable,image_points,k.copy(),d.copy(),msg.header,time.monotonic(),side))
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
        # Preserve older waiting images while TF catches up, rather than
        # overwriting them with every new frame. Never use latest-TF fallback.
        while self.pending:
            candidates,corners,k,d,header,received,side=self.pending[0]
            key=(header.stamp.sec,header.stamp.nanosec)
            age=self.get_clock().now().nanoseconds/1e9-(key[0]+key[1]/1e9)
            if (key<=self.last_published_stamp if self.last_published_stamp else False) or not -0.05<=age<=self.p('max_image_age') or time.monotonic()-received>self.p('image_timeout'):
                self.pending.popleft();continue
            break
        if not self.pending:return
        try:
            tf_target = 'base_footprint'
            camera_tf = self.buffer.lookup_transform('base_footprint',header.frame_id,Time.from_msg(header.stamp))
            camera_r = np.asarray(quat_matrix(quat(camera_tf.transform.rotation)))
            camera_t = np.asarray(xyz(camera_tf.transform.translation))
            survey = self.p('survey_marker')
            if survey:
                solutions = []
                for candidate in candidates:
                    bp, br = transform_pose(camera_t, quat(camera_tf.transform.rotation),
                                            candidate['point'], candidate['rotation'])
                    try:
                        _, _, angle = entry_from_marker(bp, br)
                    except ValueError:
                        continue
                    solutions.append((candidate, bp, br, angle))
                if not solutions:
                    raise ValueError('invalid_survey_marker_normal')
                solutions.sort(key=lambda item: item[0]['error'])
                seed, bp, br, angle = solutions[0]
                for other, _, _, other_angle in solutions[1:]:
                    delta = other_angle-angle
                    if (other['error']-seed['error'] <= .15
                            and abs(math.atan2(math.sin(delta), math.cos(delta))) > .10):
                        raise ValueError('ambiguous_survey_marker_normal')
                point, rotation, error = seed['point'], seed['rotation'], seed['error']
                fit_details = dict(heading_source='ippe_square',
                                   candidate_yaws_rad=[float(item[3]) for item in solutions])
            else:
                if abs(camera_r[2,1]) < .98:
                    return self.invalidate('upright_solver_requires_level_camera_mount')
                seed = min(candidates,key=lambda c:c['error'])
                bp,br=transform_pose(camera_t,quat(camera_tf.transform.rotation),seed['point'],seed['rotation'])
                _,_,seed_yaw=entry_from_marker(bp,br)
                seeds=[[*bp,y] for y in (seed_yaw,-seed_yaw,0.)]
                tf_target = 'odom'
                odom_tf=self.buffer.lookup_transform('odom',header.frame_id,Time.from_msg(header.stamp))
                odom_camera_r=np.asarray(quat_matrix(quat(odom_tf.transform.rotation)))
                odom_base_r=odom_camera_r@camera_r.T
                odom_base_t=np.asarray(xyz(odom_tf.transform.translation))-odom_base_r@camera_t
                base_in_odom=(float(odom_base_t[0]),float(odom_base_t[1]),
                              math.atan2(odom_base_r[1,0],odom_base_r[0,0]))
                image_stamp=key[0]+key[1]/1e9
                prior=self.heading_prior.at(base_in_odom,image_stamp)
                state,error,fit_details=fit_upright(corners,self.size,k,d,camera_r,camera_t,seeds,
                                                   yaw_prior=prior,return_details=True)
                bp,br=state[:3],upright_rotation(state[3])
                point=(bp-camera_t)@camera_r
                rotation=camera_r.T@br
            converted={'base_footprint':(bp,br)}
            if self.fork_pub is not None:
                tf_target = 'fork_carriage_link'
                tf=self.buffer.lookup_transform('fork_carriage_link',header.frame_id,Time.from_msg(header.stamp))
                converted['fork_carriage_link']=transform_pose(xyz(tf.transform.translation),quat(tf.transform.rotation),point,rotation)
        except ValueError as exc:
            if hasattr(exc, 'fit_error_px'):
                self.get_logger().warning(
                    f'upright fit: stamp={key} free={exc.fit_error_px:.4f}px '
                    f'straight={exc.straight_fit_error_px!r}px lateral={exc.straight_lateral_m!r}m',
                    throttle_duration_sec=1.0)
            self.quality_pub.publish(String(data=json.dumps({'stamp':key[0]+key[1]/1e9,
                'valid':False,'reason':str(exc),'min_side_px':side,
                'free_fit_error_px':getattr(exc,'fit_error_px',None),
                'straight_fit_error_px':getattr(exc,'straight_fit_error_px',None),
                'straight_lateral_m':getattr(exc,'straight_lateral_m',None)})))
            return self.invalidate(str(exc))
        except Exception as exc:
            self.get_logger().warning(
                f'image pose: stamp={key} target={tf_target} source={header.frame_id}: {exc}',
                throttle_duration_sec=1.0)
            if not self.pose_fresh():
                self.visible_pub.publish(Bool(data=False));self.set_status('waiting_for_image_time_tf')
            return
        self.pending.popleft()
        bp,br = converted['base_footprint']
        try:ex,ey,yaw = entry_from_marker(bp,br)
        except ValueError:return self.invalidate('invalid_pallet_normal')
        if not survey:
            # Compare in odom, so legitimate chassis rotation does not look like
            # marker motion. This is an outlier gate, not ground-truth correction.
            try:
                op,orr = transform_pose(xyz(odom_tf.transform.translation),quat(odom_tf.transform.rotation),point,rotation)
                ox,oy,oyaw = entry_from_marker(op,orr)
            except Exception:
                return self.invalidate('waiting_for_continuity_tf')
            if not self.continuity.accept((ox,oy,oyaw),key[0]+key[1]/1e9):
                return self.invalidate('pose_unstable_or_warming')
            if fit_details['heading_source']=='image':
                self.heading_prior.observe(oyaw,base_in_odom,image_stamp)
        self.quality_pub.publish(String(data=json.dumps({'stamp':key[0]+key[1]/1e9,
            'valid':True,'solver':'ippe_square' if survey else 'upright_pallet_image_fit','min_side_px':side,
            'reprojection_error_px':error,'entry_yaw_rad':yaw,
            'heading_source':fit_details['heading_source'],
            'candidate_yaws_rad':fit_details['candidate_yaws_rad'],
            'heading_prior_age_s':None if survey or self.heading_prior.anchor is None else image_stamp-self.heading_prior.anchor[2]})))
        self.camera_pub.publish(self.make_pose(header,header.frame_id,point,rotation))
        self.base_pub.publish(self.make_pose(header,'base_footprint',bp,br))
        if self.fork_pub is not None:
            self.fork_pub.publish(self.make_pose(header,'fork_carriage_link',*converted['fork_carriage_link']))
        entry = PoseStamped();entry.header.stamp=header.stamp;entry.header.frame_id='base_footprint'
        entry.pose.position.x,entry.pose.position.y,entry.pose.position.z = float(ex),float(ey),float(bp[2])
        entry.pose.orientation.z,entry.pose.orientation.w = math.sin(yaw/2),math.cos(yaw/2)
        self.entry_pub.publish(entry)
        if self.p('publish_marker_tf'):
            t = TransformStamped();t.header=header;t.child_frame_id='aruco_marker_'+str(self.p('marker_id'))
            pose = self.make_pose(header,header.frame_id,point,rotation).pose
            t.transform.translation.x,t.transform.translation.y,t.transform.translation.z = xyz(pose.position)
            t.transform.rotation=pose.orientation;self.broadcaster.sendTransform(t)
        self.last_valid,self.last_published_stamp = time.monotonic(),key
        self.last_valid_ros_stamp=key[0]+key[1]/1e9
        self.visible_pub.publish(Bool(data=True));self.set_status('valid')

    def pose_fresh(self):
        age=self.get_clock().now().nanoseconds/1e9-self.last_valid_ros_stamp
        return (time.monotonic()-self.last_valid<=self.p('image_timeout')
                and time.monotonic()-self.last_image<=self.p('image_timeout')
                and -0.05<=age<=self.p('max_image_age'))

    def watchdog(self):
        self.publish_pending()
        fresh = self.pose_fresh()
        self.visible_pub.publish(Bool(data=bool(fresh)))
        if not fresh and time.monotonic()-self.last_image > self.p('image_timeout'):
            self.set_status('image_stream_stale')
        elif not fresh and self.status=='valid':
            self.set_status('pose_or_transform_stale')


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

