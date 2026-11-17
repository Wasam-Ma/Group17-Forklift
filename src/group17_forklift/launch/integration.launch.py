"""Combined engineering baseline; no autonomous task is started automatically."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def include(package, filename, args, condition=None):
    options={'launch_arguments': args.items()}
    if condition is not None: options['condition']=IfCondition(LaunchConfiguration(condition))
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(get_package_share_directory(package))/'launch'/filename)), **options)

def generate_launch_description():
    defaults={'gui':'true','rviz':'false','closed_room':'true',
              'large_room':'false','vision':'false','navigation':'false','fusion_wall_timeout':'0.35'}
    value=lambda name: LaunchConfiguration(name)
    return LaunchDescription([
        *[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],
        include('group17_forklift','sim.launch.py',
                {'sensors':'true','pallet':'true','pallet_marker':'true',
                 'large_room':value('large_room'),'closed_room':value('closed_room'),'gui':value('gui'),'rviz':value('rviz')}),
        include('group17_localisation','localisation.launch.py',
                {'fusion_wall_timeout':value('fusion_wall_timeout')}),
        include('group17_forklift','vision.launch.py',
                {'fusion_wall_timeout':value('fusion_wall_timeout')}, 'vision'),
        include('mdp_keran','navigation.launch.py',{'enabled':'false'}, 'navigation'),
    ])
