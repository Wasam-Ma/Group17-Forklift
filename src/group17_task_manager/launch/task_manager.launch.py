"""Launch the task manager.

Success demo:  ros2 launch group17_task_manager task_manager.launch.py mock_inputs:=true
Timeout demo:  ros2 launch group17_task_manager task_manager.launch.py mock_inputs:=true mock_fail_stage:=DOCK
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    args = {
        'use_sim_time': ('true', bool),
        'mock_inputs': ('false', bool),
        'mock_delay': ('2.0', float),
        'mock_fail_stage': ('', str),
        'lift_height': ('0.10', float),
        'timeout_dock': ('60.0', float),
    }
    declared = [DeclareLaunchArgument(name, default_value=default)
                for name, (default, _) in args.items()]
    params = {name: ParameterValue(LaunchConfiguration(name), value_type=t)
              for name, (_, t) in args.items()}

    return LaunchDescription(declared + [
        Node(
            package='group17_task_manager',
            executable='task_manager',
            name='task_manager',
            output='screen',
            parameters=[params],
        ),
    ])

