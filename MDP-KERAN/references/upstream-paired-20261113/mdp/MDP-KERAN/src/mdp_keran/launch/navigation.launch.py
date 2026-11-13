"""Production inputs only: no synthetic map, robot, or map-to-odom transform."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    config=str(Path(get_package_share_directory('mdp_keran'))/'config/planner.yaml')
    common={'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time',default_value='true'),
        DeclareLaunchArgument('algorithm',default_value='mdp'),
        DeclareLaunchArgument('robot_radius',default_value='1.03'),
        DeclareLaunchArgument('allow_unknown',default_value='false'),
        DeclareLaunchArgument('enabled',default_value='true'),
        Node(package='mdp_keran',executable='planner',name='mdp_planner',output='screen',
             parameters=[config,common,{'algorithm':LaunchConfiguration('algorithm'),
                          'allow_unknown':ParameterValue(LaunchConfiguration('allow_unknown'),value_type=bool),
                          'robot_radius':ParameterValue(LaunchConfiguration('robot_radius'),value_type=float)}]),
        Node(package='mdp_keran',executable='follower',name='mdp_follower',output='screen',
             parameters=[config,common,{'enabled':ParameterValue(LaunchConfiguration('enabled'),value_type=bool)}])])
