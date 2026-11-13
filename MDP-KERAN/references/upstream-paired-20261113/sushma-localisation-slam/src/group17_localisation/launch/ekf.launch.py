from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os


def generate_launch_description():
    package_dir = get_package_share_directory(
        'group17_localisation'
    )

    ekf_config = os.path.join(
        package_dir, 'config', 'ekf.yaml'
    )

    covariance_adapter = Node(
        package='group17_localisation',
        executable='covariance_adapter.py',
        name='covariance_adapter',
        output='screen',
        parameters=[{'use_sim_time': True,
                     'wall_timeout': ParameterValue(LaunchConfiguration('fusion_wall_timeout'), value_type=float)}]
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_config,
            {'use_sim_time': True}
        ],
        remappings=[('odometry/filtered', '/localisation/ekf_prediction')]
    )

    return LaunchDescription([
        DeclareLaunchArgument('fusion_wall_timeout', default_value='0.35',
                              description='Monotonic arrival timeout; ROS timestamp age remains 0.35 s'),
        covariance_adapter,
        ekf_node
    ])

