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
                          'footprint_profile': LaunchConfiguration('footprint_profile'),
                          'goal_mode': LaunchConfiguration('goal_mode'),
                          'allow_unknown': ParameterValue(LaunchConfiguration('allow_unknown'), value_type=bool)}]),
        Node(package='mdp_keran', executable='follower', name='mdp_follower', output='screen',
             parameters=[str(share/'config/planner.yaml'), common,
                         {'enabled': ParameterValue(LaunchConfiguration('enabled'), value_type=bool),
                          'footprint_profile': LaunchConfiguration('footprint_profile'),
                          'require_task_state': True}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time',default_value='true'),
        DeclareLaunchArgument('algorithm',default_value='mdp'),
        DeclareLaunchArgument('goal_mode',default_value='explicit',choices=['explicit','approach']),
        DeclareLaunchArgument('footprint_profile',default_value='unloaded',choices=['unloaded','loaded']),
        DeclareLaunchArgument('robot_radius',default_value='',description='Optional larger radius; profile minimum is enforced'),
        DeclareLaunchArgument('allow_unknown',default_value='false'),
        DeclareLaunchArgument('enabled',default_value='false'),
        OpaqueFunction(function=launch_nodes)])
