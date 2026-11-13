"""Optional team overlays; motion stays disabled unless explicitly enabled."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def include(package, filename, arguments=None):
    path = Path(get_package_share_directory(package))/'launch'/filename
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments=(arguments or {}).items())


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('enabled', default_value='false'),
        DeclareLaunchArgument('algorithm', default_value='mdp'),
        DeclareLaunchArgument('footprint_profile', default_value='unloaded', choices=['unloaded','loaded']),
        include('group17_forklift', 'sim.launch.py',
                {'gui':LaunchConfiguration('gui'), 'sensors':'true'}),
        include('group17_localisation', 'localisation.launch.py'),
        include('mdp_keran', 'navigation.launch.py',
                {'enabled':LaunchConfiguration('enabled'),
                 'footprint_profile':LaunchConfiguration('footprint_profile'),
                 'algorithm':LaunchConfiguration('algorithm'), 'use_sim_time':'true'})])
