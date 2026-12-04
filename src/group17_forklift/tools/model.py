"""Generate URDF and SDF using standard Python only; all units are metres."""
import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET


def el(parent, tag, text=None, **attrs):
    node = ET.SubElement(parent, tag, {k: str(v) for k, v in attrs.items()})
    if text is not None:
        node.text = str(text)
    return node


def vec(values):
    return " ".join(f"{v:.10g}" for v in values)


def load_parameters(share):
    return json.loads((Path(share) / "config/robot_parameters.json").read_text())


def cad_to_ros(point_mm, base_mm):
    dx, dy, dz = [(p-b)/1000 for p, b in zip(point_mm, base_mm)]
    return [dy, -dx, dz]


def delta(a, b):
    return [x-y for x, y in zip(a, b)]


def origin(parent, xyz=(0, 0, 0), rpy=(0, 0, 0)):
    return el(parent, "origin", xyz=vec(xyz), rpy=vec(rpy))


def inertial(link, mass, size, com=(0, 0, 0), cylinder=False):
    node = el(link, "inertial")
    origin(node, com)
    el(node, "mass", value=mass)
    if cylinder:
        radius, width = size
        transverse = mass * (3*radius**2 + width**2)/12
        diag = [transverse, mass*radius**2/2, transverse]
    else:
        x, y, z = size
        diag = [mass*(y*y+z*z)/12, mass*(x*x+z*z)/12, mass*(x*x+y*y)/12]
    el(node, "inertia", ixx=diag[0], ixy=0, ixz=0,
       iyy=diag[1], iyz=0, izz=diag[2])


def visual(link, share, name, rgba):
    node = el(link, "visual", name=name+"_visual")
    origin(node)
    geometry = el(node, "geometry")
    el(geometry, "mesh", filename=(Path(share)/"meshes"/(name+".stl")).as_uri(), scale="1 1 1")
    material = el(node, "material", name=name+"_material")
    el(material, "color", rgba=rgba)


def box_collision(link, name, size, xyz, rpy=(0, 0, 0)):
    node = el(link, "collision", name=name)
    origin(node, xyz, rpy)
    el(el(node, "geometry"), "box", size=vec(size))


def wheel_collision(link, radius, width):
    node = el(link, "collision", name=link.attrib["name"]+"_collision")
    origin(node, rpy=(math.pi/2, 0, 0))
    el(el(node, "geometry"), "cylinder", radius=radius, length=width)


def joint(root, name, kind, parent, child, xyz, axis=None, limit=None, damping=None, rpy=(0,0,0)):
    node = el(root, "joint", name=name, type=kind)
    el(node, "parent", link=parent)
    el(node, "child", link=child)
    origin(node, xyz, rpy)
    if axis is not None:
        el(node, "axis", xyz=vec(axis))
    if limit is not None:
        el(node, "limit", **limit)
    if damping is not None:
        el(node, "dynamics", damping=damping, friction=0)
    return node


def fixed_frame(root, name, parent, xyz, rpy=(0,0,0)):
    el(root, "link", name=name)
    joint(root, name+"_joint", "fixed", parent, name, xyz, rpy=rpy)


def sensor(parent, name, kind, xyz, frame, rate, topic, rpy=(0,0,0)):
    node = el(parent, "sensor", name=name, type=kind)
    el(node, "pose", vec(list(xyz)+list(rpy)))
    el(node, "always_on", "true")
    el(node, "update_rate", rate)
    el(node, "topic", topic)
    el(node, "gz_frame_id", frame)
    el(node, "visualize", "false")
    return node


def robot_xml(share, cfg, sensors=False, control=True, controllers_path=None, *, camera1_rate_hz=None):
    share = Path(share).resolve()
    root = ET.Element("robot", name="group17_forklift")
    p = {k: cad_to_ros(v, cfg["cad_base_origin_mm"]) for k,v in cfg["cad_points_mm"].items()}
    mass = cfg["estimated_mass_kg"]
    el(root, "link", name="base_footprint")
    base = el(root, "link", name="base_link")
    joint(root, "base_height_joint", "fixed", "base_footprint", "base_link", [0,0,.2])
    visual(base, share, "chassis", "0.55 0.62 0.68 1")
    inertial(base, mass["chassis"], [.90,.60,.38], [-.28,0,.10])
    box_collision(base, "chassis_main", [.90,.60,.36], [-.30,0,.14])
    for side in (-1,1):
        box_collision(base, "mast_"+str(side), [.03,.055,.80], [.225,side*.2975,.30])
    box_collision(base, "mast_crossbeam", [.04,.65,.05], [.225,0,.675])
    # The guard is approximated by thin members, never by a solid roof-sized box.
    for side in (-1,1):
        box_collision(base, "guard_"+str(side), [.05,.035,.52], [-.10,side*.2975,.49], (0,.45,0))
    box_collision(base, "guard_top", [.08,.65,.04], [.10,0,.73])
    wheel_limit = {"effort":80,"velocity":6}
    for key in ("left_wheel", "right_wheel"):
        link = el(root, "link", name=key+"_link")
        visual(link, share, key, "0.12 0.13 0.14 1")
        inertial(link, mass["drive_wheel"], [cfg["wheel_radius_m"],cfg["wheel_width_m"]], cylinder=True)
        wheel_collision(link, cfg["wheel_radius_m"], cfg["wheel_width_m"])
        joint(root, key+"_joint", "continuous", "base_link", key+"_link", p[key], [0,1,0], wheel_limit,.02)
        gz = el(root, "gazebo", reference=key+"_link")
        el(gz,"mu1",1.0); el(gz,"mu2",1.0)
    caster = el(root, "link", name="caster_swivel_link")
    visual(caster, share, "caster_yoke", "0.45 0.47 0.50 1")
    visual(caster, share, "caster_plate", "0.45 0.47 0.50 1")
    inertial(caster, mass["caster_swivel"], [.12,.11,.17], [-.04,0,-.08])
    box_collision(caster,"caster_top",[.10,.11,.02],[0,0,-.01])
    for side in (-1,1):
        box_collision(caster,"caster_yoke_"+str(side),[.12,.015,.14],[-.04,side*.0475,-.08])
    joint(root,"caster_swivel_joint","continuous","base_link","caster_swivel_link",p["caster_swivel"],[0,0,1],{"effort":10,"velocity":20},.03)
    casterwheel=el(root,"link",name="caster_wheel_link")
    visual(casterwheel,share,"caster_wheel","0.13 0.14 0.15 1")
    inertial(casterwheel,mass["caster_wheel"],[cfg["caster_radius_m"],cfg["caster_width_m"]],cylinder=True)
    wheel_collision(casterwheel,cfg["caster_radius_m"],cfg["caster_width_m"])
    joint(root,"caster_wheel_joint","continuous","caster_swivel_link","caster_wheel_link",delta(p["caster_wheel"],p["caster_swivel"]),[0,1,0],{"effort":10,"velocity":20},.01)
    fork=el(root,"link",name="fork_carriage_link")
    visual(fork,share,"fork_carriage","0.70 0.72 0.75 1")
    inertial(fork,mass["fork_carriage"],[.65,.50,.30],[.12,0,.075])
    box_collision(fork,"carriage_plate",[.08,.50,.275],[-.06,0,.1625])
    for side in (-1,1):
        box_collision(fork,"fork_tine_"+str(side),[.55,.08,.025],[.275,side*.18,.0125])
    # Keep commanded endpoints inside the physical hard stops to test limit locking.
    # The ros2_control command interface below still enforces the exact 0..0.4 m stroke.
    margin=cfg.get("lift_limit_margin_m",0.002) if control else 0.0
    joint(root,"fork_lift_joint","prismatic","base_link","fork_carriage_link",p["fork_zero"],[0,0,1],{"lower":-margin,"upper":cfg["lift_max_m"]+margin,"effort":cfg["lift_effort_n"],"velocity":cfg["lift_velocity_m_s"]},5)
    fixed_frame(root,"lidar_link","base_link",p["lidar"])
    fixed_frame(root,"imu_link","base_link",p["imu"])
    for number in (1,2):
        parent="base_link" if number==1 else "fork_carriage_link"
        pos=p["camera1"] if number==1 else delta(p["camera2"],p["fork_zero"])
        fixed_frame(root,f"camera{number}_link",parent,pos,[0,cfg["camera_pitch_rad"],0])
        fixed_frame(root,f"camera{number}_optical_frame",f"camera{number}_link",[0,0,0],[-math.pi/2,0,-math.pi/2])
    # Sensors are attached directly to physical links; TF-only fixed frames may be lumped by SDFormat.
    if control:
        gz=el(root,"gazebo",reference="base_link")
        sensor(gz,"imu","imu",p["imu"],"imu_link",cfg["imu_rate_hz"],"/imu")
        if sensors:
            # Keep the horizontal LaserScan for SLAM. The second sensor supplies
            # downward returns as a point cloud in the same physical frame.
            for name, topic, samples, layers, low, high in (
                ("lidar", "/scan", cfg["lidar_samples"], 1, 0, 0),
                ("lidar_3d", "/lidar_3d", 360, 13, -math.pi / 4, math.pi / 8),
            ):
                lidar=sensor(gz,name,"gpu_lidar",p["lidar"],"lidar_link",cfg["lidar_rate_hz"],topic)
                ray=el(lidar,"lidar"); scan=el(ray,"scan"); horizontal=el(scan,"horizontal")
                el(horizontal,"samples",samples);el(horizontal,"resolution",1)
                el(horizontal,"min_angle",-math.pi);el(horizontal,"max_angle",math.pi)
                vertical=el(scan,"vertical");el(vertical,"samples",layers);el(vertical,"resolution",1)
                el(vertical,"min_angle",low);el(vertical,"max_angle",high)
                ranges=el(ray,"range");el(ranges,"min",cfg["lidar_min_m"]);el(ranges,"max",cfg["lidar_max_m"]);el(ranges,"resolution",.01)
                noise=el(ray,"noise",type="gaussian");el(noise,"mean",0);el(noise,"stddev",.005)
            for number in (1,2):
                container=gz if number==1 else el(root,"gazebo",reference="fork_carriage_link")
                pos=p["camera1"] if number==1 else delta(p["camera2"],p["fork_zero"])
                rgbd=number==1
                topic="/camera1" if rgbd else "/camera2/image_raw"
                kind="rgbd_camera" if rgbd else "camera"
                rate = camera1_rate_hz if number == 1 and camera1_rate_hz is not None else cfg["camera_rate_hz"]
                cam=sensor(container,f"camera{number}",kind,pos,f"camera{number}_optical_frame",
                           rate,topic,[0,cfg["camera_pitch_rad"],0])
                c=el(cam,"camera")
                fov = cfg["camera_horizontal_fov_rad"]
                if number == 1:
                    fov = cfg.get("camera1_horizontal_fov_rad", fov)
                el(c,"horizontal_fov",fov)
                el(c,"camera_info_topic",f"/camera{number}/camera_info")
                image=el(c,"image");el(image,"width",cfg["camera_width"]);el(image,"height",cfg["camera_height"]);el(image,"format","R8G8B8")
                clip=el(c,"clip");el(clip,"near",.02);el(clip,"far",15)
        rc=el(root,"ros2_control",name="GazeboSimSystem",type="system")
        el(el(rc,"hardware"),"plugin","gz_ros2_control/GazeboSimSystem")
        for name,cmd in [("left_wheel_joint","velocity"),("right_wheel_joint","velocity"),("fork_lift_joint","position"),("caster_swivel_joint",None),("caster_wheel_joint",None)]:
            j=el(rc,"joint",name=name)
            if cmd:
                ci=el(j,"command_interface",name=cmd)
                if name=="fork_lift_joint":
                    el(ci,"param",0,name="min");el(ci,"param",cfg["lift_max_m"],name="max")
            for state in ("position","velocity"):
                si=el(j,"state_interface",name=state)
                if state=="position":el(si,"param",0,name="initial_value")
        plugin=el(el(root,"gazebo"),"plugin",filename="libgz_ros2_control-system.so",name="gz_ros2_control::GazeboSimROS2ControlPlugin")
        el(plugin,"parameters",str(controllers_path or share/"config/controllers.yaml"))
        # Lyrical holds only actuated joints; state-only caster joints remain passive.
        el(plugin,"hold_joints","true")
    ET.indent(root,space="  ")
    return ET.tostring(root,encoding="unicode",xml_declaration=True)


def controllers_yaml(cfg, *, max_linear_speed=3.0):
    return f'''controller_manager:
  ros__parameters:
    update_rate: 100
    use_sim_time: true
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    drive_controller:
      type: diff_drive_controller/DiffDriveController
    lift_controller:
      type: joint_trajectory_controller/JointTrajectoryController

drive_controller:
  ros__parameters:
    left_wheel_names: [left_wheel_joint]
    right_wheel_names: [right_wheel_joint]
    wheel_separation: {cfg['wheel_separation_m']}
    wheel_radius: {cfg['wheel_radius_m']}
    base_frame_id: base_footprint
    odom_frame_id: odom
    enable_odom_tf: true
    position_feedback: true
    open_loop: false
    publish_rate: 30.0
    cmd_vel_timeout: 0.5
    linear.x.max_velocity: {max_linear_speed}
    linear.x.min_velocity: -0.4
    linear.x.max_acceleration: 0.3
    linear.x.max_deceleration: -0.3
    angular.z.max_velocity: 0.7
    angular.z.min_velocity: -0.7
    angular.z.max_acceleration: 0.5
    angular.z.max_deceleration: -0.5

lift_controller:
  ros__parameters:
    joints: [fork_lift_joint]
    command_interfaces: [position]
    state_interfaces: [position, velocity]
    state_publish_rate: 30.0
    action_monitor_rate: 10.0
    allow_partial_joints_goal: false
'''


def bridge_config(sensors=False, include_clock=True):
    topics=[('/imu','/imu','sensor_msgs/msg/Imu','gz.msgs.IMU','SENSOR_DATA')]
    if include_clock:
        topics.insert(0,('/clock','/world/forklift_world/clock','rosgraph_msgs/msg/Clock','gz.msgs.Clock','CLOCK'))
    if sensors:
        topics.append(('/scan','/scan','sensor_msgs/msg/LaserScan','gz.msgs.LaserScan','SENSOR_DATA'))
        topics.extend([
            ('/lidar_3d/points','/lidar_3d/points','sensor_msgs/msg/PointCloud2','gz.msgs.PointCloudPacked','SENSOR_DATA'),
            ('/camera1/depth/image_raw','/camera1/depth_image','sensor_msgs/msg/Image','gz.msgs.Image','SENSOR_DATA'),
        ])
        for n in (1,2):
            image_topic='/camera1/image' if n==1 else '/camera2/image_raw'
            topics.extend([(f'/camera{n}/image_raw',image_topic,'sensor_msgs/msg/Image','gz.msgs.Image','SENSOR_DATA'),
                           (f'/camera{n}/camera_info',f'/camera{n}/camera_info','sensor_msgs/msg/CameraInfo','gz.msgs.CameraInfo','SENSOR_DATA')])
    result=[]
    for r,g,rt,gt,q in topics:
        entry={'ros_topic_name':r,'gz_topic_name':g,'ros_type_name':rt,'gz_type_name':gt,'direction':'GZ_TO_ROS','qos_profile':q}
        if r=='/imu':entry['frame_id']='imu_link'
        elif r in ('/scan','/lidar_3d/points'):entry['frame_id']='lidar_link'
        if r in ('/lidar_3d/points','/camera1/depth/image_raw'):entry['lazy']=True
        if r.startswith('/camera'):entry['frame_id']=r.split('/')[1]+'_optical_frame'
        result.append(entry)
    return result


def add_pallet_marker(link, marker, *, rear=False, mount=None):
    """Place an upright ArUco label facing approaching vehicles."""
    face_x, center_y, center_z = marker["face_center_m"]
    length = marker["length_m"]
    bits = marker["bits"]
    # One black module around the payload and one white quiet-zone module.
    cell = length / (len(bits) + 2)
    thickness = 0.0004
    side_sign = -1 if rear else 1
    prefix = "pallet_marker_rear_" if rear else "pallet_marker_"

    if mount is not None:
        mx, my, mz, heading, prefix = mount
        c, s = math.cos(heading), math.sin(heading)
    else:
        mx = my = mz = heading = s = 0.0
        c = 1.0

    def plate(name, front_x, y, z, side, color):
        x = side_sign * (front_x + thickness / 2)
        y *= side_sign
        visual = el(link, "visual", name=prefix + name)
        el(visual, "pose", vec([mx+c*x-s*y, my+s*x+c*y, mz+z, 0, 0, heading]))
        el(visual, "cast_shadows", "false")
        box = el(el(visual, "geometry"), "box")
        el(box, "size", vec([thickness, side, side]))
        material = el(visual, "material")
        for channel in ("ambient", "diffuse", "emissive"):
            el(material, channel, color)

    white = "1 1 1 1"
    plate("quiet_zone", face_x + 0.001, center_y, center_z, length + 2 * cell, white)
    plate("black_square", face_x, center_y, center_z, length, "0 0 0 1")
    # The camera looks along +X. Image right is -Y and image down is -Z.
    middle = (len(bits) - 1) / 2
    for row, values in enumerate(bits):
        for col, bit in enumerate(values):
            if bit == "1":
                plate(f"bit_{row}_{col}", face_x - 0.0002,
                      center_y + (middle - col) * cell,
                      center_z + (middle - row) * cell, cell, white)


# Internal wall rectangles in world coordinates (xmin, xmax, ymin, ymax).
MAP_PACK = {
    "baseline": (),
    "maze": (
        ("maze_divider", -1.15, -1.05, -1.2, 5.1),
        ("maze_return", 3.2, 5.1, .35, .45),
    ),
    "maze_low_wall": (),
    "factory_50m": (
        ("production_partition", -25., -5.5, 11.5, 11.9),
        ("production_return", -5.9, -5.5, 11.5, 21.7),
        ("production_north_partition", -5.9, 1.9, 21.3, 21.7),
        ("receiving_partition", -25., -14.6, -5.7, -5.3),
        ("receiving_return", -15., -14.6, -5.7, 4.4),
        ("assembly_north_partition", 11.2, 25., 9.0, 9.4),
        ("assembly_south_partition", 6.9, 25., -8.8, -8.4),
        ("assembly_return", 6.9, 7.3, -8.8, -1.6),
        ("north_partition", 6.1, 6.5, 16.2, 25.),
        ("north_partition_return", 6.1, 12.8, 16.2, 16.6),
        ("loading_bay_west", 15.8, 16.2, 14.2, 24.),
        ("loading_bay_east", 23.8, 24.2, 14.2, 24.),
        ("loading_bay_back", 15.8, 24.2, 23.6, 24.),
        ("blind_aisle_partition", 14.5, 14.9, -25., -19.0),
        ("blind_aisle_end", 14.5, 20.5, -19.4, -19.0),
    ),
}


FACTORY_SPAWN = (-22., -21.)
FACTORY_EQUIPMENT = (
    ("production_machine_1", -23., -16.5, 15.4, 20.5, 1.5),
    ("production_machine_2", -13.2, -7.5, 15.4, 20.5, 1.5),
    ("receiving_machine", -23.2, -16.7, -.4, 8.2, 1.2),
    ("assembly_machine_1", 11.5, 22., 2.8, 6.4, 1.3),
    ("assembly_machine_2", 13., 22., -5.0, -1.5, 1.3),
    ("upright_rack_1", -12.9, -10.8, -3.7, 7.3, 2.4),
    ("upright_rack_2", -7.5, -5.4, -3.7, 7.3, 2.4),
    ("upright_rack_3", -2.6, -.7, -4.3, 5.6, 2.4),
    ("receiving_rack_1", -12.6, -2.1, -16.3, -14.4, 1.8),
    ("receiving_rack_2", -12.6, -2.1, -20.0, -18.1, 1.8),
    ("staging_rack_1", 4.1, 11.3, -17.4, -15.3, 1.8),
    ("staging_rack_2", 4.1, 11.3, -21.6, -19.6, 1.8),
)


# Guide signs attach to existing vertical surfaces, with no extra collision.
FACTORY_GUIDE_SIGNS = {
    'receiving_partition': (32, (-17.0, -5.704, 1.15, -math.pi/2), ('1001', '1110', '1100', '1111')),
    'assembly_return': (33, (6.896, -6.7, 1.15, math.pi), ('1111', '0000', '1100', '1011')),
    'north_partition_return': (34, (7.0, 16.196, 1.15, -math.pi/2), ('0000', '1000', '1010', '1110')),
    'loading_bay_east': (35, (23.796, 14.8, 1.15, math.pi), ('0000', '1001', '0010', '1001')),
}


def add_factory_guide(link, surface, center, size):
    sign = FACTORY_GUIDE_SIGNS.get(surface)
    if sign is None:
        return
    tag, (x, y, z, heading), bits = sign
    nx, ny = round(math.cos(heading)), round(math.sin(heading))
    # Derive depth from the collision box so the backing contacts the wall.
    if nx:
        x = center[0] + nx*size[0]/2
    else:
        y = center[1] + ny*size[1]/2

    def plate(name, depth, thickness, width, side, up, color):
        visual = el(link, "visual", name=f"factory_guide_{tag}_{name}")
        el(visual, "pose", vec([
            x+nx*depth-ny*side, y+ny*depth+nx*side, z+up, 0, 0, heading]))
        el(visual, "cast_shadows", "false")
        box = el(el(visual, "geometry"), "box")
        el(box, "size", vec([thickness, width, width]))
        material = el(visual, "material")
        for channel in ("ambient", "diffuse", "emissive"):
            el(material, channel, color)

    cell = .8/6
    plate("backing", .005, .014, 8*cell, 0., 0., "1 1 1 1")
    plate("black_square", .013, .001, .8, 0., 0., "0 0 0 1")
    for row, values in enumerate(bits):
        for column, bit in enumerate(values):
            if bit == "1":
                plate(f"bit_{row}_{column}", .015, .001, cell,
                      (column-1.5)*cell, (1.5-row)*cell, "1 1 1 1")


def world_xml(share, cfg, sensors=False, pallet=True, pallet_marker=True, closed_room=False, large_room=False,
              map_layout=""):
    if map_layout and map_layout not in MAP_PACK:
        raise ValueError(f"Unknown map layout {map_layout!r}; choose from {', '.join(MAP_PACK)}")
    large_room = large_room or bool(map_layout)
    factory = map_layout == "factory_50m"
    room_half = 25. if factory else 5.
    floor_size = 54. if factory else 20.
    sdf=ET.Element("sdf",version="1.12");world=el(sdf,"world",name="forklift_world")
    physics=el(world,"physics",name="physics",type="ignored")
    el(physics,"max_step_size",.001);el(physics,"real_time_factor",1)
    for filename,name in [("gz-sim-physics-system","Physics"),("gz-sim-user-commands-system","UserCommands"),("gz-sim-scene-broadcaster-system","SceneBroadcaster"),("gz-sim-imu-system","Imu")]:
        el(world,"plugin",filename=filename,name="gz::sim::systems::"+name)
    if sensors:el(el(world,"plugin",filename="gz-sim-sensors-system",name="gz::sim::systems::Sensors"),"render_engine","ogre2")
    scene=el(world,"scene");el(scene,"ambient","0.6 0.6 0.6 1");el(scene,"background","0.8 0.85 0.9 1")
    light=el(world,"light",name="sun",type="directional");el(light,"pose","0 0 10 0 0 0");el(light,"diffuse","0.9 0.9 0.9 1");el(light,"direction","-0.4 0.2 -0.9");el(light,"cast_shadows","true")
    def sdf_box(parent,name,size,xyz,rgba):
        for tag in ("collision","visual"):
            item=el(parent,tag,name=name+"_"+tag);el(item,"pose",vec(list(xyz)+[0,0,0]));el(el(el(item,"geometry"),"box"),"size",vec(size))
            if tag=="visual":
                mat=el(item,"material");el(mat,"ambient",rgba);el(mat,"diffuse",rgba)
    ground=el(world,"model",name="ground");el(ground,"static","true");sdf_box(el(ground,"link",name="ground_link"),"ground",[floor_size,floor_size,.1],[0,0,-.05],"0.65 0.68 0.70 1")
    # Opt-in engineering fixture: four walls at +/-3 m, clear interior 5.9 m.
    # Extend both original walls to overlap the corners instead of leaving
    # openings. The default two-wall fixture remains byte-for-byte unchanged.
    walls = [("front_wall",[3,0,1.1],[.1,5,2.2]),
             ("side_wall",[0,3,1.1],[6,.1,2.2])]
    if closed_room:
        walls = [("front_wall",[3,0,1.1],[.1,6.1,2.2]),
                 ("side_wall",[0,3,1.1],[6.1,.1,2.2]),
                 ("rear_wall",[-3,0,1.1],[.1,6.1,2.2]),
                 ("back_wall",[0,-3,1.1],[6.1,.1,2.2])]
    if large_room:
        wall_center = room_half + .05
        wall_span = 2*room_half + .2
        walls = [("front_wall",[wall_center,0,1.1],[.1,wall_span,2.2]),
                 ("side_wall",[0,wall_center,1.1],[wall_span,.1,2.2]),
                 ("rear_wall",[-wall_center,0,1.1],[.1,wall_span,2.2]),
                 ("back_wall",[0,-wall_center,1.1],[wall_span,.1,2.2])]
        zone=el(world,"model",name="dropoff_B_zone");el(zone,"static","true")
        el(zone,"pose","19.8 19 0.002 0 0 0" if factory else "3 3 0.002 0 0 0")
        visual=el(el(zone,"link",name="visual_only_zone"),"visual",name="target")
        zone_size = cfg["dropoff_marker"]["zone_size_m"]
        el(el(el(visual,"geometry"),"box"),"size",vec([zone_size, zone_size, .002]))
        mat=el(visual,"material");el(mat,"ambient","0.1 0.8 0.25 1");el(mat,"diffuse","0.1 0.8 0.25 1")
        marker = cfg["dropoff_marker"]
        for face in marker["faces"]:
            spec = {"face_center_m": [-marker["half_width_m"], 0, 0],
                    "length_m": marker["length_m"], "bits": face["bits"]}
            add_pallet_marker(zone.find("link"), spec, mount=(
                *marker["column_center_m"], face["yaw_rad"], f"dropoff_marker_{face['id']}_"))
    layout_walls = MAP_PACK['maze'] if map_layout == 'maze_low_wall' else MAP_PACK.get(map_layout, ())
    for name, xmin, xmax, ymin, ymax in layout_walls:
        walls.append((name, [(xmin+xmax)/2, (ymin+ymax)/2, 1.1],
                      [xmax-xmin, ymax-ymin, 2.2]))
    if map_layout == 'maze_low_wall':
        # The 38 cm walls leave the elevated markers visible and sit in the
        # low-obstacle height band. Overlap the corners to close the enclosure.
        walls.extend([
            ('b_low_wall_west', [1.85, 3., .19], [.12, 2.42, .38]),
            ('b_low_wall_east', [4.15, 3., .19], [.12, 2.42, .38]),
            ('b_low_wall_south', [3., 1.85, .19], [2.42, .12, .38]),
            ('b_low_wall_north', [3., 4.15, .19], [2.42, .12, .38]),
        ])
    obstacles = [] if large_room else [("low_box", [2, 1, .15], [.3, .3, .3])]
    for name,xyz,size in walls + obstacles:
        m = el(world, "model", name=name)
        el(m, "static", "true")
        link = el(m, "link", name=name+"_link")
        sdf_box(link, name, size, xyz, "0.55 0.62 0.68 1")
        if factory:
            add_factory_guide(link, name, xyz, size)
    if factory:
        for name, xmin, xmax, ymin, ymax, height in FACTORY_EQUIPMENT:
            item = el(world, "model", name=name)
            el(item, "static", "true")
            color = "0.82 0.50 0.21 1" if "machine" in name else "0.23 0.44 0.60 1"
            link = el(item, "link", name=name+"_link")
            sdf_box(link, name, [xmax-xmin, ymax-ymin, height],
                    [(xmin+xmax)/2, (ymin+ymax)/2, height/2], color)
    if pallet:
        spawn_x, spawn_y = FACTORY_SPAWN if factory else (-3., -3.) if large_room else (0., 0.)
        m=el(world,"model",name="pallet")
        el(m,"pose",vec((spawn_x+1.55,spawn_y,.003,0,0,0)))
        el(m,"static","false")
        link=el(m,"link",name="pallet_link");inertial(link,cfg["estimated_mass_kg"]["pallet"],[.6,.8,.14],[0,0,.07])
        # URDF and SDF use different inertia-origin syntax.
        iner=link.find("inertial");org=iner.find("origin");iner.remove(org);el(iner,"pose","0 0 0.07 0 0 0")
        mn=iner.find("mass");mn.text=mn.attrib.pop("value")
        ins=iner.find("inertia")
        for k,v in list(ins.attrib.items()):el(ins,k,v)
        ins.attrib.clear()
        v=el(link,"visual",name="pallet_visual");mesh=el(el(v,"geometry"),"mesh");el(mesh,"uri",(Path(share)/"meshes/pallet.stl").resolve().as_uri())
        mat=el(v,"material");el(mat,"ambient","0.55 0.36 0.18 1");el(mat,"diffuse","0.55 0.36 0.18 1")
        # Actual STL openings: CAD x=130..310 and 490..670 mm; z=20..110 mm.
        def collision_box(name,size,xyz):
            c=el(link,"collision",name=name);el(c,"pose",vec(list(xyz)+[0,0,0]));el(el(el(c,"geometry"),"box"),"size",vec(size))
        collision_box("top_deck",[.6,.8,.03],[0,0,.125])
        collision_box("bottom_deck",[.6,.8,.02],[0,0,.01])
        for idx,(y,w) in enumerate([(.335,.13),(0,.18),(-.335,.13)]):collision_box("support_"+str(idx),[.6,w,.09],[0,y,.065])
        if pallet_marker and "pallet_marker" in cfg:
            add_pallet_marker(link, cfg["pallet_marker"])
            add_pallet_marker(link, cfg["pallet_marker"], rear=True)
    ET.indent(sdf,space="  ")
    return ET.tostring(sdf,encoding="unicode",xml_declaration=True)


if __name__=="__main__":
    import argparse
    ap=argparse.ArgumentParser();ap.add_argument("--share",type=Path,default=Path(__file__).resolve().parents[1]);ap.add_argument("--sensors",action="store_true");ap.add_argument("--output",type=Path)
    args=ap.parse_args();cfg=load_parameters(args.share)
    xml=robot_xml(args.share,cfg,args.sensors)
    if args.output:args.output.write_text(xml)
    else:print(xml)
