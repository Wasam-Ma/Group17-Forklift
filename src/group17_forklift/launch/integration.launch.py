"""Combined engineering baseline; no autonomous task is started automatically."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression

def include(package, filename, args, condition=None):
    options={'launch_arguments': args.items()}
    if condition is not None:
        options['condition']=IfCondition(LaunchConfiguration(condition) if isinstance(condition, str) else condition)
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(
        Path(get_package_share_directory(package))/'launch'/filename)), **options)

def generate_launch_description():
    defaults={'gui':'true','rviz':'false','closed_room':'true',
              'large_room':'false','map_layout':'','vision':'false','navigation':'false','fusion_wall_timeout':'0.35',
              'autonomous_planner':'astar','sensor_start_delay':'18.0','auto_pickup':'false','autonomous_mapping':'false','survey_targets_json':'{}','survey_output':''}
    value=lambda name: LaunchConfiguration(name)
    return LaunchDescription([
        *[DeclareLaunchArgument(k,default_value=v) for k,v in defaults.items()],
        include('group17_forklift','sim.launch.py',
                {'sensors':'true','pallet':'true','pallet_marker':'true',
                 'large_room':value('large_room'),'map_layout':value('map_layout'),'closed_room':value('closed_room'),'gui':value('gui'),'rviz':value('rviz')}),
        TimerAction(period=value('sensor_start_delay'), actions=[
            include('group17_localisation','localisation.launch.py',
                    {'fusion_wall_timeout':value('fusion_wall_timeout')}),
            include('group17_forklift','vision.launch.py',
                    {'fusion_wall_timeout':value('fusion_wall_timeout')}, 'vision'),
            include('mdp_keran','navigation.launch.py',{'enabled':'false'}, PythonExpression([
                "'", value('navigation'), "'.lower() == 'true' and '", value('autonomous_mapping'), "'.lower() != 'true'"])),
            include('mdp_keran','startup_mapping.launch.py',
                    {'autonomous_planner':value('autonomous_planner'),
                     'survey_targets_json':value('survey_targets_json'),'survey_output':value('survey_output'),
                     'auto_pickup':value('auto_pickup'),
                     'cruise_speed_multiplier': PythonExpression([
                         "3.0 if '", value('map_layout'), "' == 'factory_50m' else 1.0"]),
                     'b_observation_limit': PythonExpression([
                         "500 if '", value('map_layout'), "' == 'factory_50m' else 50"]),
                     'factory_guidance': PythonExpression([
                         "'", value('map_layout'), "' == 'factory_50m'"]),
                     'allow_unknown_b_search': PythonExpression([
                         "'", value('map_layout'), "' == 'factory_50m'"])}, 'autonomous_mapping'),
        ]),
    ])
