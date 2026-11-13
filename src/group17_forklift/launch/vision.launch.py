"""Vision/docking nodes only. Docking remains disabled until its service is called."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    values={'use_sim_time':('true',bool),'show_debug':('false',bool),
            'require_navigation_release':('true',bool),'marker_size':('0.1',float),
            'insertion_depth':('0.50',float),'range_uncertainty':('0.04',float),
            'odom_topic':('/localisation/odometry/filtered',str),
            'odom_frame':('docking_odom',str),'require_fusion_health':('true',bool),
            'fusion_wall_timeout':('0.35',float)}
    declared=[DeclareLaunchArgument(k,default_value=v[0]) for k,v in values.items()]
    def p(k):return ParameterValue(LaunchConfiguration(k),value_type=values[k][1])
    return LaunchDescription(declared+[
        Node(package='group17_forklift',executable='aruco_node.py',name='aruco_node',output='screen',
             parameters=[{'use_sim_time':p('use_sim_time'),'show_debug':p('show_debug'),'marker_size':p('marker_size')}]),
        Node(package='group17_forklift',executable='alignment_test.py',name='visual_docking',output='screen',
             parameters=[{'use_sim_time':p('use_sim_time'),'require_navigation_release':p('require_navigation_release'),
                          'insertion_depth':p('insertion_depth'),'range_uncertainty':p('range_uncertainty'),
                          'odom_topic':p('odom_topic'),'odom_frame':p('odom_frame'),
                          'require_fusion_health':p('require_fusion_health'),
                          'fusion_wall_timeout':p('fusion_wall_timeout')}]),
        Node(package='group17_forklift',executable='pickup_verifier.py',name='pickup_verifier',output='screen',
             parameters=[{'use_sim_time':p('use_sim_time'),'odom_topic':p('odom_topic'),
                          'odom_frame':p('odom_frame'),'require_fusion_health':p('require_fusion_health'),
                          'fusion_wall_timeout':p('fusion_wall_timeout')}]),
    ])
