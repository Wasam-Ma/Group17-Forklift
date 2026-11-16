import math
import rclpy
from tf2_ros import Buffer
from geometry_msgs.msg import PoseStamped,TransformStamped
from mdp_keran.ros_utils import in_frame


def test_nonidentity_transform():
    rclpy.init()
    try:
        buffer=Buffer()
        transform=TransformStamped()
        transform.header.frame_id='map';transform.child_frame_id='odom'
        transform.transform.translation.x=2.0
        transform.transform.translation.y=3.0
        transform.transform.rotation.z=math.sin(math.pi/4)
        transform.transform.rotation.w=math.cos(math.pi/4)
        buffer.set_transform_static(transform,'unit_test')
        pose=PoseStamped();pose.header.frame_id='odom'
        pose.pose.position.x=1.0;pose.pose.orientation.w=1.0
        result=in_frame(buffer,pose,'map')
        assert abs(result.pose.position.x-2.0)<1e-9
        assert abs(result.pose.position.y-4.0)<1e-9
    finally:rclpy.shutdown()
