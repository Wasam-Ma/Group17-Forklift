"""Loaded navigation only; no simulator, docking, lift or task manager is started."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from mdp_keran.geometry import select_radius
from mdp_keran.scene_goal_delivery import default_profiles
from mdp_keran.transport import load_plan


def nodes(context):
    path = LaunchConfiguration('plan_file').perform(context)
    required = load_plan(path)[1]['loaded_geometry']['required_robot_radius_m'] if path else 1.16
    override = LaunchConfiguration('robot_radius').perform(context)
    radius = select_radius(default_profiles(), 'loaded', override or required)
    if radius < required:
        raise ValueError('robot_radius does not enclose this measured carried-pallet pose')
    config = str(Path(get_package_share_directory('mdp_keran'))/'config/planner.yaml')
    common = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return [
        Node(package='mdp_keran', executable='planner', output='screen',
             parameters=[config, common, {'footprint_profile': 'loaded', 'robot_radius': radius,
                         'goal_mode': 'explicit', 'allow_unknown': False,
                         'map_topic': '/mdp/transport/map', 'algorithm': LaunchConfiguration('algorithm')}]),
        Node(package='mdp_keran', executable='follower', output='screen',
             parameters=[config, common, {'footprint_profile': 'loaded', 'enabled': False,
                         'goal_capture_ratio': 0.2,
                         'require_task_state': True, 'control_lease_topic': '/mdp/transport/lease'}]),
        Node(package='mdp_keran', executable='transport', output='screen',
             parameters=[common, {'plan_file': path,
                         'mission_timeout': ParameterValue(LaunchConfiguration('mission_timeout'),value_type=float)}])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('plan_file', default_value='', description='Current run and map-bound input JSON; empty remains inactive'),
        DeclareLaunchArgument('robot_radius', default_value=''),
        DeclareLaunchArgument('algorithm', default_value='mdp', choices=['mdp', 'astar']),
        DeclareLaunchArgument('mission_timeout', default_value='180.0', description='Wall-clock mission budget; choose from measured route and VM timing'),
        OpaqueFunction(function=nodes)])
