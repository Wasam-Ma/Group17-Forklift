from pathlib import Path
import importlib.util
import json
import shlex
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, RegisterEventHandler, LogInfo, LogError, EmitEvent
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def setup(context):
    share=Path(get_package_share_directory('group17_forklift'))
    spec=importlib.util.spec_from_file_location('forklift_model',share/'tools/model.py')
    model=importlib.util.module_from_spec(spec);spec.loader.exec_module(model)
    cfg=model.load_parameters(share)
    flag=lambda name:LaunchConfiguration(name).perform(context).lower()=='true'
    sensors=flag('sensors');gui=flag('gui')
    map_layout = LaunchConfiguration('map_layout').perform(context)
    large_room = flag('large_room') or bool(map_layout)
    spawn_x, spawn_y = model.FACTORY_SPAWN if map_layout == 'factory_50m' else ((-3., -3.) if large_room else (0., 0.))
    runtime=Path(tempfile.mkdtemp(prefix='group17_forklift_'))
    controllers = runtime/'controllers.yaml'
    controllers.write_text(model.controllers_yaml(
        cfg, max_linear_speed=9.0 if map_layout == 'factory_50m' else 3.0))
    description=model.robot_xml(share,cfg,sensors=sensors,controllers_path=controllers,
                                camera1_rate_hz=5.0 if map_layout == 'factory_50m' else None)
    urdf=runtime/'forklift.urdf';urdf.write_text(description)
    world=runtime/'world.sdf';world.write_text(model.world_xml(
        share,cfg,sensors=sensors,pallet=flag('pallet'),pallet_marker=flag('pallet_marker'),
        closed_room=flag('closed_room'),large_room=large_room,map_layout=map_layout))
    bridge=runtime/'bridge.yaml';bridge.write_text(json.dumps(model.bridge_config(sensors,include_clock=False),indent=2))
    gzshare=Path(get_package_share_directory('ros_gz_sim'))
    gz=IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gzshare/'launch/gz_sim.launch.py')),
        launch_arguments={'gz_args':('-r -v 3 '+('' if gui else '-s ')+shlex.quote(str(world))), 'on_exit_shutdown':'true'}.items())
    rsp=Node(package='robot_state_publisher',executable='robot_state_publisher',parameters=[{'robot_description':ParameterValue(description,value_type=str),'use_sim_time':True}],output='screen')
    spawn=Node(package='ros_gz_sim',executable='create',arguments=['-world','forklift_world','-name','forklift','-file',str(urdf),'-x',str(spawn_x),'-y',str(spawn_y),'-z','0.005'],output='screen')
    def spawner(name):
        return Node(package='controller_manager',executable='spawner',
            arguments=[name,'--controller-manager','/controller_manager',
                       '--param-file',str(controllers),
                       '--controller-manager-timeout','90',
                       '--service-call-timeout','60','--switch-timeout','60'],
            output='screen')
    jsb=spawner('joint_state_broadcaster');drive=spawner('drive_controller');lift=spawner('lift_controller')
    def after(next_action):
        def done(event,context):
            if event.returncode:
                return [LogError(msg='Robot/controller setup failed. Review the preceding error; no success is assumed.'),EmitEvent(event=Shutdown(reason='Robot/controller setup failure'))]
            return [next_action]
        return done
    events=[RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=after(jsb))),
            RegisterEventHandler(OnProcessExit(target_action=jsb,on_exit=after(drive))),
            RegisterEventHandler(OnProcessExit(target_action=drive,on_exit=after(lift)))]
    scene_name = 'closed_room (5.9 m clear interior)' if flag('closed_room') else 'original two-wall fixture'
    if map_layout == 'factory_50m':
        scene_name = 'factory_50m (50 x 50 m; fresh map required)'
    elif large_room:
        scene_name = f'{map_layout or "large_room"} (10 x 10 m clear interior; fresh map required)'
    nodes=[LogInfo(msg='Generated simulation files: '+str(runtime)+'; scene: '+scene_name),*events,gz,rsp,
           Node(package='ros_gz_bridge',executable='parameter_bridge',name='forklift_clock_bridge',
                arguments=['/world/forklift_world/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
                remappings=[('/world/forklift_world/clock','/clock')],output='screen'),
           Node(package='ros_gz_bridge',executable='parameter_bridge',name='forklift_sensor_bridge',
                parameters=[{'config_file':str(bridge),'use_sim_time':True}],output='screen'),spawn]
    if flag('rviz'):
        nodes.append(Node(package='rviz2',executable='rviz2',arguments=['-d',str(share/'rviz/forklift.rviz')],parameters=[{'use_sim_time':True}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('sensors',default_value='false'),DeclareLaunchArgument('gui',default_value='true'),
        DeclareLaunchArgument('rviz',default_value='false'),DeclareLaunchArgument('pallet',default_value='true'),
        DeclareLaunchArgument('large_room',default_value='false'),
        DeclareLaunchArgument('map_layout', default_value='',
                              choices=['', 'baseline', 'maze', 'maze_low_wall', 'factory_50m'],
                              description='Select a world from the simulation map pack'),
        DeclareLaunchArgument('closed_room',default_value='false',
                             description='Opt-in four-wall engineering room; no map is supplied to ROS'),
        DeclareLaunchArgument('pallet_marker',default_value='true'),OpaqueFunction(function=setup)])
