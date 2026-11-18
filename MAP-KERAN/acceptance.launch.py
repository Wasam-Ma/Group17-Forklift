"""Standalone fixed acceptance world with the pinned ROS-controlled team robot.

No SLAM map, navigation, docking, task manager or actuator commands are started.
"""
import importlib.util
import json
import os
from pathlib import Path
import shlex
import uuid

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ROOT = Path(__file__).resolve().parent


def setup(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    suite = json.loads((ROOT/'acceptance_suite.json').read_text())
    scene = value('scene')
    if scene not in [s['id'] for s in suite['scenes']]:
        raise ValueError('Choose 01_open, 02_static_obstacles or 03_cluttered')
    seed = int(value('seed'))
    sensors, gui = value('sensors').lower() == 'true', value('gui').lower() == 'true'
    session = os.environ.get('MAP_SESSION_ID', uuid.uuid4().hex)
    runtime = ROOT/'runtime'/session
    runtime.mkdir(parents=True, exist_ok=True)
    share = ROOT/'vendor/group17_forklift'
    spec = importlib.util.spec_from_file_location('unchanged_team_model',share/'tools/model.py')
    model = importlib.util.module_from_spec(spec);spec.loader.exec_module(model)
    cfg = model.load_parameters(share)
    controllers = runtime/'controllers.yaml'
    controllers.write_text(model.controllers_yaml(cfg))
    description = model.robot_xml(share,cfg,sensors=sensors,controllers_path=controllers)
    urdf = runtime/'forklift.urdf';urdf.write_text(description)
    # IMU/scan/camera bridging uses the pinned topic/frame contract. Clock has one owner.
    bridge = runtime/'bridge.yaml'
    bridge.write_text(json.dumps(model.bridge_config(sensors,include_clock=False),indent=2)+'\n')
    (runtime/'session.json').write_text(json.dumps({
        'session_id': session,'scene':scene,'seed':seed,'robot_start_world':suite['robot_start_world'],
        'world':str(ROOT/'worlds'/(scene+'.sdf')),'ros_domain_id':os.environ.get('ROS_DOMAIN_ID'),
        'gz_partition':os.environ.get('GZ_PARTITION'),'navigation_autostart':False},indent=2)+'\n')
    gzshare = Path(get_package_share_directory('ros_gz_sim'))
    gz_args = ['-r','-v','3','--seed',str(seed)]
    if not gui:
        gz_args += ['-s','--headless-rendering']
    gz_args.append(str(ROOT/'worlds'/(scene+'.sdf')))
    gz = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gzshare/'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args':shlex.join(gz_args),'on_exit_shutdown':'true'}.items())
    start=suite['robot_start_world']
    spawn=Node(package='ros_gz_sim',executable='create',arguments=[
        '-world','forklift_world','-name','forklift','-file',str(urdf),
        '-x',str(start[0]),'-y',str(start[1]),'-z',str(suite['robot_spawn_z_m']),'-Y',str(start[2])],output='screen')
    def spawner(name):
        return Node(package='controller_manager',executable='spawner',arguments=[
            name,'--controller-manager','/controller_manager','--param-file',str(controllers),
            '--controller-manager-timeout','90','--service-call-timeout','60','--switch-timeout','60'],output='screen')
    jsb,drive,lift=(spawner(name) for name in ('joint_state_broadcaster','drive_controller','lift_controller'))
    def after(next_action):
        def callback(event, context):
            if event.returncode:
                return [LogInfo(msg='Acceptance robot setup failed; inspect logs.'),
                        EmitEvent(event=Shutdown(reason='Robot/controller setup failure'))]
            return [next_action]
        return callback
    resource=str(ROOT/'models')+os.pathsep+os.environ.get('GZ_SIM_RESOURCE_PATH','')
    return [SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH',resource),
        LogInfo(msg=f'Acceptance scene {scene}; runtime {runtime}; no automatic mission'),
        RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=after(jsb))),
        RegisterEventHandler(OnProcessExit(target_action=jsb,on_exit=after(drive))),
        RegisterEventHandler(OnProcessExit(target_action=drive,on_exit=after(lift))),gz,
        Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[
             {'robot_description':ParameterValue(description,value_type=str),'use_sim_time':True}],output='screen'),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='acceptance_clock_bridge',
             arguments=['/world/forklift_world/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
             remappings=[('/world/forklift_world/clock','/clock')],output='screen'),
        Node(package='ros_gz_bridge',executable='parameter_bridge',name='acceptance_sensor_bridge',
             parameters=[{'config_file':str(bridge),'use_sim_time':True}],output='screen'),spawn]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('scene',default_value='01_open'),
        DeclareLaunchArgument('gui',default_value='true'),
        DeclareLaunchArgument('sensors',default_value='true'),
        DeclareLaunchArgument('seed',default_value='17001'),
        OpaqueFunction(function=setup)])
