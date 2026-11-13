import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    localisation_dir = get_package_share_directory(
        'group17_localisation'
    )

    slam_dir = get_package_share_directory(
        'slam_toolbox'
    )

    ekf_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                localisation_dir,
                'launch',
                'ekf.launch.py'
            )
        ),
        launch_arguments={'fusion_wall_timeout': LaunchConfiguration('fusion_wall_timeout')}.items()
    )

    slam_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                slam_dir,
                'launch',
                'online_async_launch.py'
            )
        ),
        launch_arguments={
            'slam_params_file': os.path.join(
                localisation_dir,
                'config',
                'slam.yaml'
            ),
            'use_sim_time': 'true'
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('fusion_wall_timeout', default_value='0.35'),
        ekf_launch,
        slam_launch
    ])
