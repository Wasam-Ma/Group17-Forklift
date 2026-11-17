"""10 m mission fixture. No autonomous mission or goals start automatically."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

def generate_launch_description():
    path=Path(get_package_share_directory('group17_forklift'))/'launch/integration.launch.py'
    return LaunchDescription([IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
        launch_arguments={'large_room':'true','closed_room':'true','gui':'true',
                          'rviz':'false','vision':'false','navigation':'false',
                          'fusion_wall_timeout':'0.75'}.items())])
