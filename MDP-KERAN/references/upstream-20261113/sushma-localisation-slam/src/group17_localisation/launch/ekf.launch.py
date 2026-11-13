from launch import LaunchDescription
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
        parameters=[{'use_sim_time': True}]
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
        covariance_adapter,
        ekf_node
    ])

