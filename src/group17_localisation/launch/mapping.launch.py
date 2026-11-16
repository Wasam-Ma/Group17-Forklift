"""Mapping only; use when EKF is already running or testing mapping separately."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    local = get_package_share_directory('group17_localisation')
    slam = get_package_share_directory('slam_toolbox')
    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(slam, 'launch', 'online_async_launch.py')),
            launch_arguments={'slam_params_file': os.path.join(local, 'config', 'slam.yaml'),
                              'use_sim_time': 'true'}.items())
    ])
