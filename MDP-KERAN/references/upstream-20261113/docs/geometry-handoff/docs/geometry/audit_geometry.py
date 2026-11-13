#!/usr/bin/env python3
"""Read-only audit of the pinned Group 17 model. No ROS or Gazebo required."""
import argparse
import hashlib
import itertools
import json
import math
from pathlib import Path
import struct
import sys
import xml.etree.ElementTree as ET

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent


def blob_sha(data):
    return hashlib.sha1(b"blob " + str(len(data)).encode() + b"\0" + data).hexdigest()


def ident():
    return [[float(i == j) for j in range(4)] for i in range(4)]


def mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def transform(xyz, rpy=(0, 0, 0)):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    a = ident()
    a[0][:3] = [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr]
    a[1][:3] = [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr]
    a[2][:3] = [-sp, cp*sr, cp*cr]
    for i in range(3):
        a[i][3] = xyz[i]
    return a


def origin(node):
    if node is None:
        return ident()
    return transform([float(v) for v in node.get("xyz", "0 0 0").split()],
                     [float(v) for v in node.get("rpy", "0 0 0").split()])


def point(t, p):
    return [sum(t[i][j] * p[j] for j in range(3)) + t[i][3] for i in range(3)]


def bounds(points):
    return {"min_m": [min(p[i] for p in points) for i in range(3)],
            "max_m": [max(p[i] for p in points) for i in range(3)]}


def corners(low, high):
    return list(itertools.product(*zip(low, high)))


def hull(points):
    pts = sorted(set((round(p[0], 9), round(p[1], 9)) for p in points))
    def cross(o, a, b):
        return (a[0]-o[0])*(b[1]-o[1])-(a[1]-o[1])*(b[0]-o[0])
    lower, upper = [], []
    for seq, output in ((pts, lower), (reversed(pts), upper)):
        for p in seq:
            while len(output) >= 2 and cross(output[-2], output[-1], p) <= 0:
                output.pop()
            output.append(p)
    return lower[:-1] + upper[:-1]


def stl_vertices(data):
    count = struct.unpack_from("<I", data, 80)[0]
    if len(data) != 84 + count*50:
        raise ValueError("Expected binary STL with a matching triangle count")
    return [struct.unpack_from("<3f", data, 84+i*50+offset)
            for i in range(count) for offset in (12, 24, 36)]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--share", type=Path, required=True,
                        help="src/group17_forklift directory containing tools, config and meshes")
    parser.add_argument("--output", type=Path, default=HERE/"geometry_report.json")
    args = parser.parse_args()
    share = args.share.resolve()
    snapshot = json.loads((HERE/"source_snapshot.json").read_text())
    for name, path in (("model", "tools/model.py"), ("config", "config/robot_parameters.json")):
        if blob_sha((share/path).read_bytes()) != snapshot["files"][name]["sha"]:
            raise SystemExit("Source differs from pinned main: " + path)
    mesh_data, mesh_checks = {}, []
    for ref in snapshot["mesh_refs"]:
        path = share/"meshes"/Path(ref["path"]).name
        data = path.read_bytes()
        if blob_sha(data) != ref["sha"]:
            raise SystemExit("Mesh differs from pinned main: " + path.name)
        mesh_data[path.stem] = stl_vertices(data)
        mesh_checks.append({"file": path.name, "git_blob_sha": ref["sha"], "matches": True})
    namespace = {"__name__": "group17_pinned_model"}
    exec(compile(snapshot["files"]["model"]["content"], "pinned_model.py", "exec"), namespace)
    cfg = json.loads(snapshot["files"]["config"]["content"])
    root = ET.fromstring(namespace["robot_xml"](share, cfg, control=False))
    transforms = {"base_footprint": ident()}
    pending = list(root.findall("joint"))
    while pending:
        count = len(pending)
        for joint in pending[:]:
            parent, child = joint.find("parent").get("link"), joint.find("child").get("link")
            if parent in transforms:
                transforms[child] = mul(transforms[parent], origin(joint.find("origin")))
                pending.remove(joint)
        if len(pending) == count:
            raise ValueError("Disconnected or cyclic joint tree")
    visual_points, collision_points, collision_parts = [], [], []
    for link in root.findall("link"):
        t = transforms[link.get("name")]
        for visual in link.findall("visual"):
            name = Path(visual.find("geometry/mesh").get("filename")).stem
            tv = mul(t, origin(visual.find("origin")))
            visual_points.extend(point(tv, p) for p in mesh_data[name])
        for collision in link.findall("collision"):
            tc = mul(t, origin(collision.find("origin")))
            box, cylinder = collision.find("geometry/box"), collision.find("geometry/cylinder")
            if box is not None:
                half = [float(v)/2 for v in box.get("size").split()]
                pts = [point(tc, p) for p in corners([-v for v in half], half)]
            elif cylinder is not None:
                radius, half_length = float(cylinder.get("radius")), float(cylinder.get("length"))/2
                extent = [radius*math.hypot(tc[i][0], tc[i][1])+half_length*abs(tc[i][2]) for i in range(3)]
                pts = corners([tc[i][3]-extent[i] for i in range(3)],
                              [tc[i][3]+extent[i] for i in range(3)])
            else:
                raise ValueError("Unsupported collision geometry")
            collision_points.extend(pts)
            collision_parts.append({"name": collision.get("name"), "link": link.get("name"), **bounds(pts)})
    vb, cb = bounds(visual_points), bounds(collision_points)
    combined = visual_points + collision_points
    both = bounds(combined)
    # The caster's swivel sweep remains inside the already larger chassis/wheel bounds.
    caster = transforms["caster_swivel_link"]
    caster_local = []
    for part in collision_parts:
        if part["link"] in ("caster_swivel_link", "caster_wheel_link"):
            for p in corners(part["min_m"], part["max_m"]):
                caster_local.append(math.hypot(p[0]-caster[0][3], p[1]-caster[1][3]))
    for name in ("caster_yoke", "caster_plate", "caster_wheel"):
        link_name = "caster_wheel_link" if name == "caster_wheel" else "caster_swivel_link"
        for p in mesh_data[name]:
            p = point(transforms[link_name], p)
            caster_local.append(math.hypot(p[0]-caster[0][3], p[1]-caster[1][3]))
    caster_radius = max(caster_local)
    caster_inside = all((both["min_m"][i] <= caster[i][3]-caster_radius+1e-8 and
                         both["max_m"][i] >= caster[i][3]+caster_radius-1e-8) for i in (0, 1))
    assert caster_inside, "Caster sweep expands the projected envelope; handle explicitly"
    rect = [[both["min_m"][0], both["min_m"][1]], [both["max_m"][0], both["min_m"][1]],
            [both["max_m"][0], both["max_m"][1]], [both["min_m"][0], both["max_m"][1]]]
    fork_tines = [p for p in collision_parts if p["name"].startswith("fork_tine_")]
    fork_tip = max(p["max_m"][0] for p in fork_tines)
    camera2 = [transforms["camera2_link"][i][3] for i in range(3)]
    world = ET.fromstring(namespace["world_xml"](share, cfg))
    pallet = world.find("world/model[@name='pallet']")
    pallet_pose = [float(v) for v in pallet.findtext("pose").split()]
    entry_x = pallet_pose[0] - 0.3
    candidates = json.loads(snapshot["files"]["candidates"]["content"])
    rows = []
    for candidate in candidates["candidates"]:
        x, y, yaw = candidate["pose"]
        rows.append({"candidate_label": candidate["name"], "supplied_map_pose": candidate["pose"],
                     "only_if_world_and_map_align": {
                         "fork_tip_x_m": x+fork_tip,
                         "tip_to_entry_gap_m": entry_x-x-fork_tip,
                         "camera2_to_marker_forward_m": pallet_pose[0]+cfg["pallet_marker"]["face_center_m"][0]-x-camera2[0]},
                     "approved": False})
    marker_xyz = [pallet_pose[i]+cfg["pallet_marker"]["face_center_m"][i] for i in range(3)]
    tan_h = math.tan(cfg["camera_horizontal_fov_rad"]/2)
    tan_v = tan_h * cfg["camera_height"]/cfg["camera_width"]
    black_half = cfg["pallet_marker"]["length_m"]/2
    quiet_half = cfg["pallet_marker"]["length_m"]*4/6
    def minimum_full_square_distance(half):
        return max((abs(marker_xyz[1]-camera2[1])+half)/tan_h,
                   (abs(marker_xyz[2]-camera2[2])+half)/tan_v, 0.02)
    black_distance = minimum_full_square_distance(black_half)
    quiet_distance = minimum_full_square_distance(quiet_half)
    illustrative_insertion_depth = 0.55
    illustrative_base_x = entry_x+illustrative_insertion_depth-fork_tip
    report = {
        "status": "geometry_audit_only_not_a_navigation_or_docking_approval",
        "repository": snapshot["repository"], "main_commit": snapshot["main_commit"],
        "mdp_commit": snapshot["mdp_commit"], "units": "metres_radians", "reference_frame": "base_footprint",
        "axes": {"x": "forward", "y": "left", "z": "up"},
        "source_matches": {"model_and_parameters": True, "meshes": mesh_checks},
        "unloaded_zero_lift": {"visual_bounds": vb, "collision_bounds": cb,
                               "combined_bounding_rectangle_xy_m": rect,
                               "length_m": both["max_m"][0]-both["min_m"][0],
                               "width_m": both["max_m"][1]-both["min_m"][1],
                               "combined_convex_hull_xy_m": hull(combined),
                               "rectangle_circumscribed_radius_m": max(math.hypot(*p) for p in rect),
                               "caster_swivel_sweep_radius_m": caster_radius,
                               "caster_sweep_inside_envelope": caster_inside,
                               "planning_tracking_margin_m": None},
        "forks": {"tip_from_base_m": fork_tip, "tine_length_m": 0.55, "tine_width_m": 0.08,
                  "tine_thickness_m": 0.025, "centres_y_m": [-0.18, 0.18],
                  "top_at_zero_m": cfg["fork_surface_low_m"], "lift_travel_m": cfg["lift_max_m"],
                  "top_at_max_m": cfg["fork_surface_high_m"]},
        "camera2_at_zero_xyz_m": camera2,
        "camera2_visibility_geometry_only": {
            "assumptions": "Initial pallet pose, centred approach, zero lift, zero camera pitch; no occlusion or image-quality test",
            "minimum_forward_distance_for_full_black_square_m": black_distance,
            "minimum_forward_distance_for_full_white_quiet_zone_m": quiet_distance,
            "base_world_x_at_black_square_limit_m": marker_xyz[0]-camera2[0]-black_distance,
            "base_world_x_at_quiet_zone_limit_m": marker_xyz[0]-camera2[0]-quiet_distance,
            "illustrative_insertion_not_an_approved_goal": {
                "fork_tip_insertion_depth_m": illustrative_insertion_depth,
                "base_world_x_m": illustrative_base_x,
                "camera2_to_marker_forward_m": marker_xyz[0]-illustrative_base_x-camera2[0],
                "camera_near_clip_m": 0.02},
            "requires": "Agree and test a pose-alignment to bounded-insertion handover or revise sensing; ordinary unexpected marker loss must still stop motion"},
        "pallet": {"initial_pose_world_xyz_rpy": pallet_pose, "dimensions_m": [0.6, 0.8, 0.14],
                   "entry_face_world_x_m": entry_x,
                   "pocket_centres_y_m": [-0.18, 0.18], "pocket_width_m": 0.18,
                   "pocket_z_relative_pallet_m": [0.02, 0.11],
                   "nominal_side_clearance_m": 0.05,
                   "marker_id": cfg["pallet_marker"]["id"], "marker_black_square_side_m": cfg["pallet_marker"]["length_m"],
                   "marker_face_centre_relative_pallet_xyz_m": cfg["pallet_marker"]["face_center_m"]},
        "existing_predocking_candidates": rows,
        "goal_formula": "base_xy = entry_xy - (fork_tip_from_base + positive_tip_gap) * [cos(yaw), sin(yaw)]",
        "candidate_for_static_review_only": {"frame_id": "world", "base_xy_yaw": [0.15, 0.0, 0.0],
                                             "tip_gap_m": 0.2, "approved": False,
                                             "requires": ["map_world_alignment", "known_free_route_and_footprint", "live_marker_pose_and_visibility", "docking_capture_test"]},
        "pending": {"world_to_map_transform": None, "actual_robot_start_map_pose": None,
                    "selected_predocking_goal_map": None, "loaded_pallet_pose_in_base": None,
                    "loaded_footprint": None, "dropoff_B_pallet_pose_world": None,
                    "dropoff_B_robot_goal_map": None},
        "collision_parts": collision_parts,
        "notes": ["This audits the pinned exported simulation model, not physical manufactured dimensions.",
                  "Projected envelopes include elevated structure and intentionally overapproximate low-obstacle interactions.",
                  "Only caster swivel changes planar shape; its full sweep fits the stated unloaded envelope.",
                  "A loaded footprint requires measured pallet position and orientation relative to the base.",
                  "Predocking candidate B and transport destination Point B are different concepts.",
                  "No goals, commands, files in the simulation workspace, or GitHub branches were modified."]}
    assert abs(report["unloaded_zero_lift"]["length_m"]-1.65) < 1e-6
    assert abs(report["unloaded_zero_lift"]["width_m"]-0.75) < 1e-6
    assert abs(fork_tip-0.9) < 1e-9
    assert abs(rows[0]["only_if_world_and_map_align"]["tip_to_entry_gap_m"]+0.2) < 1e-9
    args.output.write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps({"report": str(args.output), "length_m": report["unloaded_zero_lift"]["length_m"],
                      "width_m": report["unloaded_zero_lift"]["width_m"], "fork_tip_m": fork_tip,
                      "camera2_at_zero_m": camera2, "caster_sweep_inside_envelope": caster_inside,
                      "rectangle_radius_m": report["unloaded_zero_lift"]["rectangle_circumscribed_radius_m"]}, indent=2))


if __name__ == "__main__":
    main()
