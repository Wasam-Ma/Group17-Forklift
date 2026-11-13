from pathlib import Path
import importlib.util
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    share=Path(get_package_share_directory('group17_forklift'))
    spec=importlib.util.spec_from_file_location('forklift_model',share/'tools/model.py')
    model=importlib.util.module_from_spec(spec);spec.loader.exec_module(model)
    description=model.robot_xml(share,model.load_parameters(share),control=False)
    gui=LaunchConfiguration('joint_gui').perform(context).lower()=='true'
    nodes=[Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':ParameterValue(description,value_type=str)}]),
           Node(package='joint_state_publisher_gui' if gui else 'joint_state_publisher',executable='joint_state_publisher_gui' if gui else 'joint_state_publisher')]
    if LaunchConfiguration('rviz').perform(context).lower()=='true':
        nodes.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'rviz/forklift.rviz')]))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('joint_gui',default_value='true'),DeclareLaunchArgument('rviz',default_value='true'),OpaqueFunction(function=setup)])
