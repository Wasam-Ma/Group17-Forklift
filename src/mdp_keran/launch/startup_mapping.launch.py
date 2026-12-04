"""Launch the pre-pickup frontier survey and its pickup interlock."""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = Path(get_package_share_directory('mdp_keran'))
    return LaunchDescription([
        DeclareLaunchArgument('survey_targets_json', default_value='{}'),
        DeclareLaunchArgument('survey_output'),
        DeclareLaunchArgument('autonomous_planner', default_value='astar', choices=['astar', 'mdp']),
        DeclareLaunchArgument('auto_pickup', default_value='false'),
        DeclareLaunchArgument('factory_guidance', default_value='false'),
        DeclareLaunchArgument('allow_unknown_b_search', default_value='false'),
        DeclareLaunchArgument('cruise_speed_multiplier', default_value='1.0'),
        DeclareLaunchArgument('b_frontier_first', default_value='false'),
        DeclareLaunchArgument('b_observation_limit', default_value='50'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share / 'launch/navigation.launch.py')),
            launch_arguments={'enabled': 'false', 'algorithm': LaunchConfiguration('autonomous_planner'),
                              'follower_path_topic': '/mapping/startup_path',
                              'survey_path_topic': '/mapping/survey_path',
                              'reverse_path_topic': '/mapping/delivery_reverse_path',
                              'placement_path_topic': '/mapping/delivery_placement_path',
                              'cruise_speed_multiplier': LaunchConfiguration('cruise_speed_multiplier'),
                              'goal_topic': '/mapping/startup_goal',
                              'map_topic': '/mapping/collision_map',
                              'retain_clear_route_on_map_update': 'true',
                              'allow_pickup_search': LaunchConfiguration('auto_pickup'), 'max_speed': '1.0', 'survey_max_speed': '2.0', 'map_timeout': '2.0'}.items()),
        Node(package='mdp_keran', executable='low_obstacle_map', output='screen',
             parameters=[{'use_sim_time': True, 'use_sim_no_return_rays': True}]),
        Node(package='mdp_keran', executable='startup_mapping', name='mdp_exploration',
             output='screen', parameters=[str(share / 'config/exploration.yaml'), {
                 'use_sim_time': True,
                 'algorithm': LaunchConfiguration('autonomous_planner'),
                 'map_topic': '/mapping/collision_map',
                 'map_timeout': 20.0,
                 'b_observation_limit': ParameterValue(
                     LaunchConfiguration('b_observation_limit'), value_type=int),
                 'factory_guidance': ParameterValue(
                     LaunchConfiguration('factory_guidance'), value_type=bool),
                 'b_frontier_first': ParameterValue(LaunchConfiguration('b_frontier_first'), value_type=bool),
                 'allow_unknown_b_search': ParameterValue(
                     LaunchConfiguration('allow_unknown_b_search'), value_type=bool),
                 'auto_pickup': ParameterValue(LaunchConfiguration('auto_pickup'), value_type=bool),
                 'survey_targets_json': ParameterValue(LaunchConfiguration('survey_targets_json'), value_type=str),
                 'survey_output': ParameterValue(LaunchConfiguration('survey_output'), value_type=str),
             }]),
        Node(package='group17_task_manager', executable='pickup_handoff', output='screen',
             parameters=[{'use_sim_time': True, 'require_startup_mapping': True,
                          'auto_lower_at_b': True}]),
    ])
