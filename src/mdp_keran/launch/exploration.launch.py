"""Observation goal provider only: no follower, task execution, or velocity output."""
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
    return [Node(package='mdp_keran', executable='exploration', name='mdp_exploration', output='screen',
                 parameters=[str(share/'config/exploration.yaml'),
                             {'robot_radius': radius, 'algorithm': LaunchConfiguration('algorithm'),
                              'focus_bounds_json': ParameterValue(LaunchConfiguration('focus_bounds_json'), value_type=str),
                              'focus_frame': LaunchConfiguration('focus_frame'),
                              'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('algorithm', default_value='astar', choices=['astar', 'mdp']),
        DeclareLaunchArgument('footprint_profile', default_value='unloaded', choices=['unloaded', 'loaded']),
        DeclareLaunchArgument('robot_radius', default_value='', description='Optional larger radius; profile floor enforced'),
        DeclareLaunchArgument('focus_bounds_json', default_value='[]', description='Optional current-map [xmin,ymin,xmax,ymax]'),
        DeclareLaunchArgument('focus_frame', default_value='map'),
        OpaqueFunction(function=launch_nodes)])
