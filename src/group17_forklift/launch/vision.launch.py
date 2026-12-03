"""Vision/docking nodes only. Docking remains disabled until its service is called."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config = Path(get_package_share_directory('group17_forklift')) / 'config/robot_parameters.json'
    marker = json.loads(config.read_text())['dropoff_marker']
    values={'use_sim_time':('true',bool),'show_debug':('false',bool),
            'require_navigation_release':('true',bool),'marker_size':('0.1',float),
            'insertion_depth':('0.50',float),'range_uncertainty':('0.04',float),
            'odom_topic':('/localisation/odometry/filtered',str),
            'odom_frame':('docking_odom',str),'require_fusion_health':('true',bool),
            'fusion_wall_timeout':('0.35',float)}
    declared=[DeclareLaunchArgument(k,default_value=v[0]) for k,v in values.items()]
    def p(k):return ParameterValue(LaunchConfiguration(k),value_type=values[k][1])
    return LaunchDescription(declared+[
        Node(package='group17_forklift', executable='aruco_node.py', name='aruco_node',
             output='screen', parameters=[{'use_sim_time': p('use_sim_time'),
                 'show_debug': p('show_debug'), 'marker_size': p('marker_size'),
                 'pause_after_pickup': True}]),
        Node(package='group17_forklift', executable='aruco_node.py', name='aruco_pallet_verification',
             output='screen', parameters=[{'use_sim_time': p('use_sim_time'), 'marker_id': 17,
                 'marker_size': p('marker_size'), 'min_marker_side_px': 15.0,
                 'publish_fork_pose': False, 'publish_marker_tf': False, 'survey_marker': True,
                 'image_topic': '/camera1/image_raw', 'camera_info_topic': '/camera1/camera_info',
                 'shared_detection_topic': '/camera1/aruco_detections', 'publish_shared_detections': True}],
             remappings=[(f'/aruco/{name}', f'/survey/pallet_verification/{name}') for name in (
                 'visible', 'status', 'quality', 'marker_pose', 'marker_pose_base',
                 'marker_pose_fork', 'entry_pose', 'image')]),
        *[Node(package='group17_forklift', executable='aruco_node.py',
               name=f"aruco_dropoff_b_{face['id']}", output='screen',
               parameters=[{'use_sim_time': p('use_sim_time'), 'marker_id': face['id'],
                   'marker_size': marker['length_m'], 'min_marker_side_px': 25.0,
                   'publish_fork_pose': False, 'survey_marker': True,
                   'image_topic': '/camera1/image_raw', 'camera_info_topic': '/camera1/camera_info',
                   'shared_detection_topic': '/camera1/aruco_detections'}],
               remappings=[(f'/aruco/{name}', f"/survey/b/face_{face['id']}/{name}") for name in (
                   'visible', 'status', 'quality', 'marker_pose', 'marker_pose_base',
                   'marker_pose_fork', 'entry_pose', 'image')]) for face in marker['faces']],
        Node(package='group17_forklift', executable='survey_landmarks.py', name='survey_landmarks',
             output='screen', parameters=[{'use_sim_time': p('use_sim_time'),
                                          'dropoff_marker_json': json.dumps(marker)}]),
        Node(package='group17_forklift',executable='alignment_test.py',name='visual_docking',output='screen',
             parameters=[{'use_sim_time':p('use_sim_time'),'require_navigation_release':p('require_navigation_release'),
                          'insertion_depth':p('insertion_depth'),'range_uncertainty':p('range_uncertainty'),
                          'max_speed':0.075, 'approach_speed_multiplier':5.0,
                          'odom_topic':p('odom_topic'),'odom_frame':p('odom_frame'),
                          'require_fusion_health':p('require_fusion_health'),
                          'fusion_wall_timeout':p('fusion_wall_timeout')}]),
        Node(package='group17_forklift',executable='lift_completion.py',name='lift_completion',output='screen',
             parameters=[{'use_sim_time':p('use_sim_time')}]),
    ])
