"""Optional bridges only; the team detector and task manager run separately."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    common={'use_sim_time':ParameterValue(LaunchConfiguration('use_sim_time'),value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time',default_value='true'),
        DeclareLaunchArgument('target_frame',default_value='fork_carriage_link'),
        Node(package='mdp_keran',executable='task_bridge',parameters=[common],output='screen'),
        Node(package='mdp_keran',executable='docking_abort',parameters=[common],output='screen'),
        Node(package='mdp_keran',executable='vision_guard',parameters=[common,{'target_frame':LaunchConfiguration('target_frame')}],output='screen')])
