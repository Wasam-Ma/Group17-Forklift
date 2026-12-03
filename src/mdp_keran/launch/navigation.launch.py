"""Production inputs only: no synthetic map, robot, or map-to-odom transform."""
from pathlib import Path
import json
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from mdp_keran.geometry import select_radius


def launch_nodes(context):
    share = Path(get_package_share_directory('mdp_keran'))
    profiles = json.loads((share/'config/footprint_profiles.json').read_text())
    radius = select_radius(profiles, LaunchConfiguration('footprint_profile').perform(context),
                           LaunchConfiguration('robot_radius').perform(context))
    common = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return [
        Node(package='mdp_keran', executable='planner', name='mdp_planner', output='screen',
             parameters=[str(share/'config/planner.yaml'), common,
                         {'algorithm': LaunchConfiguration('algorithm'), 'robot_radius': radius,
                          'goal_mode': LaunchConfiguration('goal_mode'),
                          'goal_topic': LaunchConfiguration('goal_topic'),
                          'map_topic': LaunchConfiguration('map_topic'),
                          'retain_clear_route_on_map_update': ParameterValue(
                              LaunchConfiguration('retain_clear_route_on_map_update'), value_type=bool),
                          'map_timeout': ParameterValue(LaunchConfiguration('map_timeout'), value_type=float),
                          'allow_unknown': ParameterValue(LaunchConfiguration('allow_unknown'), value_type=bool)}]),
        Node(package='mdp_keran', executable='follower', name='mdp_follower', output='screen',
             parameters=[str(share/'config/planner.yaml'), common,
                         {'enabled': ParameterValue(LaunchConfiguration('enabled'), value_type=bool),
                          'path_topic': LaunchConfiguration('follower_path_topic'),
                          'survey_path_topic': LaunchConfiguration('survey_path_topic'),
                          'reverse_path_topic': LaunchConfiguration('reverse_path_topic'),
                          'placement_path_topic': LaunchConfiguration('placement_path_topic'),
                          'max_speed': ParameterValue(LaunchConfiguration('max_speed'), value_type=float),
                          'cruise_speed_multiplier': ParameterValue(
                              LaunchConfiguration('cruise_speed_multiplier'), value_type=float),
                          'survey_max_speed': ParameterValue(LaunchConfiguration('survey_max_speed'), value_type=float),
                          'allow_pickup_search': ParameterValue(
                              LaunchConfiguration('allow_pickup_search'), value_type=bool)}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time',default_value='true'),
        DeclareLaunchArgument('algorithm',default_value='mdp'),
        DeclareLaunchArgument('goal_mode',default_value='explicit',choices=['explicit','approach']),
        DeclareLaunchArgument('footprint_profile',default_value='unloaded',choices=['unloaded','loaded']),
        DeclareLaunchArgument('robot_radius',default_value='',description='Optional larger radius; profile minimum is enforced'),
        DeclareLaunchArgument('allow_unknown',default_value='false'),
        DeclareLaunchArgument('enabled',default_value='false'),
        DeclareLaunchArgument('follower_path_topic',default_value='/mdp/path'),
        DeclareLaunchArgument('placement_path_topic', default_value=''),
        DeclareLaunchArgument('reverse_path_topic', default_value=''),
        DeclareLaunchArgument('survey_path_topic', default_value=''),
        DeclareLaunchArgument('allow_pickup_search',default_value='false'),
        DeclareLaunchArgument('max_speed',default_value='0.12'),
        DeclareLaunchArgument('cruise_speed_multiplier',default_value='1.0'),
        DeclareLaunchArgument('survey_max_speed',default_value='0.4'),
        DeclareLaunchArgument('goal_topic',default_value='/goal_pose'),
        DeclareLaunchArgument('map_topic',default_value='/map'),
        DeclareLaunchArgument('retain_clear_route_on_map_update',default_value='false'),
        DeclareLaunchArgument('map_timeout',default_value='0.0'),
        OpaqueFunction(function=launch_nodes)])
