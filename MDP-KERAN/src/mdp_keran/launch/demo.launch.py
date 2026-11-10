"""Standalone synthetic-map demonstration; never launch with a real odom publisher."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scenario',default_value='open'),
        DeclareLaunchArgument('algorithm',default_value='mdp'),
        Node(package='mdp_keran',executable='fixture',output='screen',parameters=[{'scenario':LaunchConfiguration('scenario')}]),
        Node(package='mdp_keran',executable='planner',output='screen',parameters=[{'robot_radius':0.2,'algorithm':LaunchConfiguration('algorithm')}]),
        Node(package='mdp_keran',executable='follower',output='screen',parameters=[{'max_speed':0.35,'max_angular':0.7}])])
