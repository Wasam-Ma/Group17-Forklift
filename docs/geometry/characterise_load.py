#!/usr/bin/env python3
"""Manual reference-VM geometry characterisation; not a production docking controller.

Run with exactly one Gazebo world, forklift_world, and all other velocity publishers stopped.
insert: perform a slow, aligned straight insertion using odometry feedback, then check world poses.
measure: require a lifted pallet, measure its relative pose/footprint and derive snapshot B goals.
ROS imports are deferred so the geometry and CLI parser can also be checked offline.
"""
import argparse
import itertools
import json
import math
from pathlib import Path
import re
import subprocess
import sys
import time


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def rotate(a, xy):
    c, s = math.cos(a), math.sin(a)
    return [c*xy[0]-s*xy[1], s*xy[0]+c*xy[1]]


def rotation(rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
            [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr],
            [-sp, cp*sr, cp*cr]]


def matvec(a, x):
    return [sum(a[i][j]*x[j] for j in range(3)) for i in range(3)]


def relative_pose(base, load):
    rb, rp = rotation(base[3:]), rotation(load[3:])
    rt = [list(x) for x in zip(*rb)]
    delta = matvec(rt, [load[i]-base[i] for i in range(3)])
    rr = [[sum(rt[i][k]*rp[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    return delta, rr, math.atan2(rr[1][0], rr[0][0])


def parse_model_pose(text):
    match = re.search(r"Pose[^\n]*\n\s*\[([^\]]+)\]\s*\n\s*\[([^\]]+)\]", text)
    if match is None:
        raise ValueError("No model pose in Gazebo CLI output: " + text[-600:])
    xyz = [float(v) for v in match.group(1).split()]
    rpy = [float(v) for v in match.group(2).split()]
    if len(xyz) != 3 or len(rpy) != 3 or not all(math.isfinite(v) for v in xyz+rpy):
        raise ValueError("Invalid model pose")
    return xyz+rpy


def model_pose(name):
    # A live query may temporarily omit an existing model. Requery rather than
    # substituting its initial SDF pose or a previous measurement.
    last_error = ""
    for attempt in range(1, 4):
        try:
            result = subprocess.run(["gz", "model", "-m", name, "-p"],
                                    capture_output=True, text=True, timeout=15)
            if result.returncode != 0:
                last_error = "CLI exit " + str(result.returncode) + ": " + (result.stderr+result.stdout)[-900:]
            else:
                try:
                    return parse_model_pose(result.stdout)
                except ValueError as exc:
                    last_error = str(exc)
        except subprocess.TimeoutExpired:
            last_error = "CLI query timed out after 15 seconds"
        if attempt < 3:
            print("Gazebo pose query for " + repr(name) + " failed (attempt "
                  + str(attempt) + "/3); retrying.", file=sys.stderr, flush=True)
            time.sleep(0.35)
    raise RuntimeError("Cannot read a fresh Gazebo pose for " + repr(name)
                       + " after 3 attempts: " + last_error)


def hull(points):
    p = sorted(set((float(x[0]), float(x[1])) for x in points))
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    low, high = [], []
    for seq, out in ((p, low), (reversed(p), high)):
        for x in seq:
            while len(out) > 1 and cross(out[-2], out[-1], x) <= 0:
                out.pop()
            out.append(x)
    return low[:-1]+high[:-1]


def loaded_geometry(base, pallet, unloaded_hull):
    delta, rr, yaw = relative_pose(base, pallet)
    corners = []
    for p in itertools.product((-0.3, 0.3), (-0.4, 0.4), (0.0, 0.14)):
        q = matvec(rr, p)
        corners.append([q[i]+delta[i] for i in range(3)])
    polygon = hull(list(unloaded_hull)+[p[:2] for p in corners])
    bounds = {"x": [min(p[0] for p in polygon), max(p[0] for p in polygon)],
              "y": [min(p[1] for p in polygon), max(p[1] for p in polygon)]}
    return {"pallet_origin_xyz_in_base_m": delta, "pallet_yaw_in_base_rad": yaw,
            "footprint_polygon_xy_m": polygon, "bounds_xy_m": bounds,
            "circle_radius_before_planning_margins_m": max(math.hypot(*p) for p in polygon)}


def derive_goals(base, map_base, relative):
    # Planar goals only: lowering changes the pallet's vertical offset, not the base Z.
    offset = relative["pallet_origin_xyz_in_base_m"][:2]
    yaw = wrap(-relative["pallet_yaw_in_base_rad"])
    shift = rotate(yaw, offset)
    place = [-shift[0], -1.0-shift[1], yaw]
    back = rotate(yaw, [-1.0, 0.0])
    approach = [place[0]+0.30*back[0], place[1]+0.30*back[1], yaw]
    withdraw = [place[0]+0.70*back[0], place[1]+0.70*back[1], yaw]
    map_yaw = wrap(map_base[2]-base[5])
    mapped_base = rotate(map_yaw, base[:2])
    translation = [map_base[0]-mapped_base[0], map_base[1]-mapped_base[1]]
    def to_map(p):
        q = rotate(map_yaw, p[:2])
        return [q[0]+translation[0], q[1]+translation[1], wrap(p[2]+map_yaw)]
    return {"pallet_target_world_xy_yaw": [0.0, -1.0, 0.0],
            "world": {"preplacement_base": approach, "placement_base": place,
                      "after_reverse_withdrawal_base": withdraw},
            "map_snapshot": {"preplacement_base": to_map(approach),
                             "placement_base": to_map(place),
                             "after_reverse_withdrawal_base": to_map(withdraw)},
            "world_to_map_snapshot_xy_yaw": translation+[map_yaw],
            "scope": "Calculated snapshot references; refresh after SLAM corrections and validate route, loaded tracking and placement before production use"}


def make_node(name):
    import rclpy
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    rclpy.init(args=[])
    return rclpy, Node(name, parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])


def close_node(rclpy, node):
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


def insert(depth):
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import TwistStamped
    from rclpy.qos import qos_profile_sensor_data
    base, pallet = model_pose("forklift"), model_pose("pallet")
    if abs(base[3]) > 0.03 or abs(base[4]) > 0.03 or abs(pallet[3]) > 0.03 or abs(pallet[4]) > 0.03:
        raise RuntimeError("Initial robot/pallet roll or pitch is outside this straight-test fixture")
    heading = pallet[5]
    aligned = rotate(-heading, [base[0]-pallet[0], base[1]-pallet[1]])
    if abs(aligned[1]) > 0.02 or abs(wrap(base[5]-heading)) > 0.025:
        raise RuntimeError("Straight insertion requires initial lateral error <=20 mm and yaw error <=0.025 rad")
    goal_world_delta = rotate(heading, [-0.30-0.90+depth, 0.0])
    goal_world = [pallet[i]+goal_world_delta[i] for i in range(2)]
    remaining_world = rotate(-heading, [goal_world[i]-base[i] for i in range(2)])[0]
    if not 0.0 < remaining_world <= 0.90:
        raise RuntimeError("This forward-only insertion test requires a target 0..0.90 m ahead")
    rclpy, node = make_node("group17_manual_insertion_characterisation")
    state = {"pose": None, "time": 0.0}
    def odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        pose = [float(p.x), float(p.y), yaw]
        if all(math.isfinite(x) for x in pose):
            state.update(pose=pose, time=time.monotonic())
    sub = node.create_subscription(Odometry, "/drive_controller/odom", odom, qos_profile_sensor_data)
    pub = node.create_publisher(TwistStamped, "/drive_controller/cmd_vel", 10)
    def send(v, w):
        msg = TwistStamped()
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.header.frame_id = "base_footprint"
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        pub.publish(msg)
    owns_control = False
    try:
        deadline = time.monotonic()+15.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if state["pose"] is not None and pub.get_subscription_count() > 0 and node.get_clock().now().nanoseconds > 0:
                break
        else:
            raise RuntimeError("Insertion requires fresh odometry, advancing simulation clock and controller subscriber")
        # The test fixture owns velocity; reject unrelated publishers rather than competing with them.
        discovery_end = time.monotonic()+0.6
        while time.monotonic() < discovery_end:
            rclpy.spin_once(node, timeout_sec=0.03)
        others = [p.node_name for p in node.get_publishers_info_by_topic("/drive_controller/cmd_vel")
                  if p.node_name != node.get_name()]
        if others:
            raise RuntimeError("Other velocity publishers are active: " + ", ".join(others))
        owns_control = True
        odom_start = state["pose"][:]
        world_to_odom_yaw = wrap(odom_start[2]-base[5])
        delta_odom = rotate(world_to_odom_yaw, [goal_world[i]-base[i] for i in range(2)])
        goal = [odom_start[i]+delta_odom[i] for i in range(2)]
        goal_yaw = wrap(heading+world_to_odom_yaw)
        print("Manual geometry test: target world base", [round(x, 4) for x in goal_world],
              "insertion depth", depth, "m; maximum speed 0.03 m/s", flush=True)
        deadline, last_progress, best_remaining = time.monotonic()+90.0, time.monotonic(), float("inf")
        sim_clock, sim_seen = node.get_clock().now().nanoseconds, time.monotonic()
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.025)
            now = time.monotonic()
            if now-state["time"] > 0.8:
                raise RuntimeError("Odometry stopped updating")
            clock = node.get_clock().now().nanoseconds
            if clock > sim_clock:
                sim_clock, sim_seen = clock, now
            if now-sim_seen > 2.0:
                raise RuntimeError("Simulation clock stopped advancing")
            if node.count_publishers("/drive_controller/cmd_vel") > 1:
                raise RuntimeError("Another velocity publisher appeared")
            p = state["pose"]
            longitudinal, lateral = rotate(-goal_yaw, [goal[i]-p[i] for i in range(2)])
            yaw_error = wrap(goal_yaw-p[2])
            if abs(lateral) > 0.02 or abs(yaw_error) > 0.025:
                raise RuntimeError("Alignment left the straight insertion fixture limits")
            if longitudinal <= 0.004:
                if longitudinal < -0.02:
                    raise RuntimeError("Insertion overshot by more than 20 mm")
                break
            if longitudinal < best_remaining-0.002:
                best_remaining, last_progress = longitudinal, now
            if now-last_progress > 8.0:
                raise RuntimeError("No forward progress; inspect contacts and wheel slip")
            send(min(0.03, max(0.004, 0.65*longitudinal)), max(-0.04, min(0.04, 1.5*yaw_error)))
        else:
            raise RuntimeError("Insertion timed out")
    finally:
        if rclpy.ok() and owns_control:
            for _ in range(15):
                send(0.0, 0.0)
                rclpy.spin_once(node, timeout_sec=0.04)
        close_node(rclpy, node)
    after_base, after_pallet = model_pose("forklift"), model_pose("pallet")
    rel = rotate(-after_pallet[5], [after_base[i]-after_pallet[i] for i in range(2)])
    actual_depth = rel[0]+0.90+0.30
    yaw_error = wrap(after_base[5]-after_pallet[5])
    moved_pallet = math.hypot(after_pallet[0]-pallet[0], after_pallet[1]-pallet[1])
    if abs(actual_depth-depth) > 0.025 or abs(rel[1]) > 0.025 or abs(yaw_error) > 0.03 or moved_pallet > 0.025:
        raise RuntimeError("World-pose insertion check failed; do not lift. " + json.dumps({
            "depth_m": actual_depth, "lateral_m": rel[1], "yaw_rad": yaw_error, "pallet_shift_m": moved_pallet}))
    print("Insertion world-pose check passed:", json.dumps({"base_world_xyz_rpy": after_base,
          "pallet_world_xyz_rpy": after_pallet, "insertion_depth_m": actual_depth,
          "lateral_error_m": rel[1], "yaw_error_rad": yaw_error}), flush=True)


def measure(output):
    from tf2_ros import Buffer, TransformListener
    from rclpy.time import Time
    report_path = Path(__file__).with_name("geometry_report.json")
    if not report_path.is_file():
        raise RuntimeError("Keep geometry_report.json next to this script")
    reference = json.loads(report_path.read_text())
    rclpy, node = make_node("group17_loaded_geometry_capture")
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    try:
        deadline = time.monotonic()+15.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            try:
                tf = buffer.lookup_transform("map", "base_footprint", Time())
                break
            except Exception:
                pass
        else:
            raise RuntimeError("No map -> base_footprint TF in this ROS domain")
        # Model queries are deliberately made while stationary. TF callbacks are refreshed afterwards.
        base, pallet, zone = model_pose("forklift"), model_pose("pallet"), model_pose("dropoff_B_zone")
        deadline = time.monotonic()+0.6
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.03)
        tf = buffer.lookup_transform("map", "base_footprint", Time())
        q = tf.transform.rotation
        map_yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        map_base = [tf.transform.translation.x, tf.transform.translation.y, map_yaw]
        if math.hypot(zone[0], zone[1]+1.0) > 0.01 or abs(zone[5]) > 0.01:
            raise RuntimeError("B zone is not at world (0,-1), yaw 0")
        pallet_rotation = rotation(pallet[3:])
        bottom_z = min(pallet[2]+matvec(pallet_rotation, [x,y,0.0])[2]
                       for x,y in itertools.product((-0.3,0.3),(-0.4,0.4)))
        if bottom_z < 0.025:
            raise RuntimeError("Pallet is not at least 25 mm off the ground; minimum bottom Z = " + str(bottom_z))
        if abs(pallet[3]) > 0.05 or abs(pallet[4]) > 0.05:
            raise RuntimeError("Pallet tilt is too large for this initial placement reference")
        loaded = loaded_geometry(base, pallet, reference["unloaded_zero_lift"]["combined_convex_hull_xy_m"])
        relative = loaded["pallet_origin_xyz_in_base_m"]
        if not 0.50 <= relative[0] <= 0.85 or abs(relative[1]) > 0.04 or abs(loaded["pallet_yaw_in_base_rad"]) > 0.05:
            raise RuntimeError("Load is outside the centred carry fixture; inspect its support and relative pose")
        goals = derive_goals(base, map_base, loaded)
        result = {"test_kind": "manual_geometry_characterisation_not_autonomous_pickup",
                  "world_name": "forklift_world", "model_reference_commit": reference["main_commit"],
                  "reference_frame": "base_footprint", "units": "metres_radians",
                  "robot_world_xyz_rpy": base, "pallet_world_xyz_rpy": pallet,
                  "B_visual_zone_world_xyz_rpy": zone,
                  "map_base_xy_yaw": map_base,
                  "map_tf_sim_stamp": {"sec": tf.header.stamp.sec, "nanosec": tf.header.stamp.nanosec},
                  "minimum_pallet_bottom_world_z_m": bottom_z,
                  "loaded_geometry": loaded, "B_reference_goals": goals,
                  "scope": ["Stationary world poses and latest map TF, sampled sequentially", "No statistical localisation or pose-accuracy claim",
                            "Loaded footprint is a model projection at the measured load pose", "Planning margins and route acceptance remain Keran's integration checks",
                            "Transport, placement and withdrawal are not executed by this script"]}
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, indent=2)+"\n")
        print("MEASUREMENT COMPLETE — manual geometry test", flush=True)
        print("Pallet minimum bottom Z:", round(bottom_z, 5), "m")
        print("Pallet relative XYZ:", [round(v,6) for v in loaded["pallet_origin_xyz_in_base_m"]])
        print("Pallet relative yaw:", round(loaded["pallet_yaw_in_base_rad"],6), "rad")
        print("Loaded bounds XY:", loaded["bounds_xy_m"])
        print("Loaded radius BEFORE margins:", round(loaded["circle_radius_before_planning_margins_m"],6), "m")
        print("B WORLD references:", json.dumps(goals["world"]))
        print("B MAP snapshot references:", json.dumps(goals["map_snapshot"]))
        print("Saved:", output.resolve(), flush=True)
    finally:
        close_node(rclpy, node)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("poses", "insert", "measure"))
    parser.add_argument("--depth", type=float, default=0.53,
                        help="Straight insertion depth beyond pallet entrance, 0.45..0.54 m")
    parser.add_argument("--output", type=Path, default=Path.home()/"Desktop/Group17_Loaded_Geometry.json")
    args = parser.parse_args()
    if args.action == "poses":
        print(json.dumps({name: model_pose(name) for name in ("forklift", "pallet", "dropoff_B_zone")}, indent=2))
    elif args.action == "insert":
        if not math.isfinite(args.depth) or not 0.45 <= args.depth <= 0.54:
            parser.error("Use a finite insertion depth between 0.45 and 0.54 m")
        insert(args.depth)
    else:
        measure(args.output)


if __name__ == "__main__":
    try:
        main()
    except (RuntimeError, ValueError, subprocess.TimeoutExpired) as exc:
        raise SystemExit("Geometry test stopped: " + str(exc))
    except KeyboardInterrupt:
        raise SystemExit("Geometry test interrupted")
