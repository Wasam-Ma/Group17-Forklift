"""Start idle. Enable via /task/pickup_handoff/set_enabled after navigation arrival."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = {'use_sim_time': ('true', bool), 'lift_height': ('0.10', float),
            'require_startup_mapping': ('false', bool), 'docking_timeout': ('120.0', float), 'lift_timeout': ('20.0', float)}
    return LaunchDescription([
        *[DeclareLaunchArgument(k, default_value=v[0]) for k, v in args.items()],
        Node(package='group17_task_manager', executable='pickup_handoff', output='screen',
             parameters=[{k: ParameterValue(LaunchConfiguration(k), value_type=v[1])
                          for k, v in args.items()}])])
