#!/usr/bin/env python3
"""Build deterministic, portable Gazebo acceptance fixtures from pinned assets."""
import copy
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import shutil
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SHARE = ROOT / 'vendor/group17_forklift'


def load_model():
    spec = importlib.util.spec_from_file_location('pinned_forklift_model', SHARE / 'tools/model.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def write_xml(root, path):
    ET.indent(root, space='  ')
    path.write_text(ET.tostring(root, encoding='unicode', xml_declaration=True) + '\n')


def box(model, name, xyz, size, color):
    link = ET.SubElement(model, 'link', name=name + '_link')
    for tag in ('collision', 'visual'):
        item = ET.SubElement(link, tag, name=name + '_' + tag)
        ET.SubElement(item, 'pose').text = ' '.join(map(str, xyz + [0, 0, 0]))
        shape = ET.SubElement(ET.SubElement(item, 'geometry'), 'box')
        ET.SubElement(shape, 'size').text = ' '.join(map(str, size))
        if tag == 'visual':
            material = ET.SubElement(item, 'material')
            for channel in ('ambient', 'diffuse'):
                ET.SubElement(material, channel).text = color


def make_suite():
    return {
        'schema_version': 1,
        'suite_id': 'group17_acceptance_10x10_20261119',
        'canonical_frame': 'world',
        'units': 'metres_radians',
        'world_name': 'forklift_world',
        'room_clear_bounds_xy_m': [-5., 5., -5., 5.],
        'wall_height_m': 2.2,
        'robot_start_world': [-3.4, -1., -math.pi / 2],
        'predocking_candidate_world': [-3.4, -3., 0.],
        'pickup_pallet_world': [-1.45, -3., 0.],
        'pallet_destination_world': [3., 3., 0.],
        'parking_reserve_world': [1., 3., math.pi],
        'withdrawal_reference_distance_m': 1.,
        'pallet_size_xyz_m': [.60, .80, .14],
        'pallet_spawn_z_m': .003,
        'robot_spawn_z_m': .005,
        'historical_load_reference_base': [.751442, -.004045, -.002721],
        'load_reference_status': 'historical_unsynchronized_geometry_only_not_live_authorization',
        'engineering_allowance_m': .10,
        'unloaded_planning_radius_m': 1.03,
        'reference_loaded_planning_radius_m': 1.23,
        'base_arrival_tolerance_m_rad': [.05, .10],
        'pallet_placement_tolerance': 'must_be_agreed_before_full_mission_acceptance',
        'pickup_marker': {'dictionary': 'DICT_4X4_50', 'id': 17, 'length_m': .10,
                          'parent': 'pallet_link', 'face_center_in_parent_m': [-.302, 0., .07],
                          'face_normal': '-X'},
        'B_marker': {'dictionary': 'DICT_4X4_50', 'id': 23, 'length_m': .30,
                     'face_center_world_m': [4.998, 3., .80], 'face_normal': '-X',
                     'face_up': '+Z', 'marker_to_pallet_goal_translation_world_m': [-1.998, 0., -.80],
                     'marker_axes_in_world': {'x': [0, -1, 0], 'y': [0, 0, 1], 'z': [-1, 0, 0]},
                     'marker_orientation_world_xyzw': [.5, -.5, -.5, .5],
                     'status': 'new_acceptance_fixture_contract_not_existing_team_vision_acceptance'},
        'navigation_autostart': False,
        'parking_execution_enabled': False,
        'oracle_grids_are_slam': False,
        'evaluation': {'worlds': 3, 'planners': ['mdp', 'astar'], 'trials_per_configuration': 20,
                       'total_trials': 120, 'static_world_full_transfer_success_target': .80,
                       'initial_map': 'fresh_unknown_slam_each_trial',
                       'same_controllers_and_parameters_for_both_planners': True,
                       'trial_seeds': list(range(17001, 17021))},
        'scenes': [
            {'id': '01_open', 'label': 'Open room / MVP', 'obstacles': []},
            {'id': '02_static_obstacles', 'label': 'Static obstacles / online replanning', 'obstacles': [
                {'id': 'central_rack', 'center_xy': [.10, 0.], 'size_xyz': [1.2, 2., 1.4]},
                {'id': 'southeast_store', 'center_xy': [3.8, -3.8], 'size_xyz': [1.4, 1.4, 1.2]},
                {'id': 'northwest_store', 'center_xy': [-3.65, 4.45], 'size_xyz': [1.1, .7, 1.4]},
            ]},
            {'id': '03_cluttered', 'label': 'Cluttered room / route choice and clearance', 'obstacles': [
                {'id': 'central_rack', 'center_xy': [-.35, 0.], 'size_xyz': [.8, 1.6, 1.4]},
                {'id': 'staggered_rack', 'center_xy': [-2.7, 1.3], 'size_xyz': [.7, 1., 1.4]},
                {'id': 'west_rack', 'center_xy': [-4.45, 1.0], 'size_xyz': [.6, 1., 1.4]},
                {'id': 'northwest_store', 'center_xy': [-3.8, 4.4], 'size_xyz': [1.4, .8, 1.2]},
                {'id': 'west_upper_box', 'center_xy': [-4.3, 3.0], 'size_xyz': [.6, .6, 1.2]},
                {'id': 'north_store', 'center_xy': [-1.8, 4.7], 'size_xyz': [.8, .4, 1.4]},
                {'id': 'north_middle_box', 'center_xy': [.3, 4.7], 'size_xyz': [.8, .4, 1.2]},
                {'id': 'south_middle_box', 'center_xy': [0., -4.75], 'size_xyz': [1., .3, 1.2]},
                {'id': 'southeast_store', 'center_xy': [4.25, -4.25], 'size_xyz': [1.1, 1.1, 1.4]},
                {'id': 'east_rack', 'center_xy': [4.65, .2], 'size_xyz': [.5, 1.6, 1.4]},
                {'id': 'northeast_box', 'center_xy': [4.45, 4.45], 'size_xyz': [.7, .7, 1.2]},
            ]},
        ],
    }


def generate():
    suite = make_suite()
    model = load_model()
    cfg = model.load_parameters(SHARE)
    model_dir = ROOT / 'models/group17_acceptance_pallet'
    (model_dir / 'meshes').mkdir(parents=True, exist_ok=True)
    shutil.copy2(SHARE / 'meshes/pallet.stl', model_dir / 'meshes/pallet.stl')
    original = ET.fromstring(model.world_xml(SHARE, cfg, sensors=True, large_room=True))
    original_pallet = original.find("world/model[@name='pallet']")
    original_pallet.find('link/visual/geometry/mesh/uri').text = (
        'model://group17_acceptance_pallet/meshes/pallet.stl')
    asset = ET.Element('sdf', version='1.9')
    asset.append(copy.deepcopy(original_pallet))
    asset.find('model/pose').text = '0 0 0 0 0 0'
    write_xml(asset, model_dir / 'model.sdf')
    config = ET.Element('model')
    for tag, value in [('name', 'Group 17 acceptance pallet'), ('version', '1.0'),
                       ('description', 'Pinned 0.60 x 0.80 m dynamic pallet with marker 17.')]:
        ET.SubElement(config, tag).text = value
    ET.SubElement(config, 'sdf', version='1.9').text = 'model.sdf'
    write_xml(config, model_dir / 'model.config')

    for scene in suite['scenes']:
        sdf = copy.deepcopy(original)
        world = sdf.find('world')
        world.remove(world.find("model[@name='low_box']"))
        # The B marker is painted on the existing east wall, adding no hidden collider.
        marker_model = ET.SubElement(world, 'model', name='B_wall_marker_23')
        ET.SubElement(marker_model, 'static').text = 'true'
        marker_link = ET.SubElement(marker_model, 'link', name='B_wall_marker_link')
        model.add_pallet_marker(marker_link, {
            'face_center_m': suite['B_marker']['face_center_world_m'], 'length_m': .30,
            'bits': ['1101', '1101', '1000', '0010']})
        for visual in marker_link.findall('visual'):
            visual.set('name', visual.get('name').replace('pallet_marker_', 'B_marker_'))
        for index, obstacle in enumerate(scene['obstacles']):
            item = ET.SubElement(world, 'model', name=obstacle['id'])
            ET.SubElement(item, 'static').text = 'true'
            xyz = obstacle['center_xy'] + [obstacle['size_xyz'][2] / 2]
            color = '0.32 0.48 0.64 1' if index % 2 == 0 else '0.66 0.43 0.24 1'
            box(item, obstacle['id'], xyz, obstacle['size_xyz'], color)
        # Fixed overview camera; it does not alter the robot or generate motion.
        gui = ET.SubElement(world, 'gui', fullscreen='false')
        camera = ET.SubElement(gui, 'camera', name='overview')
        ET.SubElement(camera, 'pose').text = '0 -0.01 15 0 1.5700 1.5708'
        write_xml(sdf, ROOT / 'worlds' / (scene['id'] + '.sdf'))

        collision_boxes = []
        for name, center, size in [
            ('east_wall', [5.05, 0.], [.1, 10.2]), ('north_wall', [0., 5.05], [10.2, .1]),
            ('west_wall', [-5.05, 0.], [.1, 10.2]), ('south_wall', [0., -5.05], [10.2, .1]),
        ] + [(o['id'], o['center_xy'], o['size_xyz'][:2]) for o in scene['obstacles']]:
            collision_boxes.append({'id': name, 'pose_world_xy_yaw': center + [0.], 'size_xy_m': size})
        transport = dict(schema_version=1, scene_id=suite['suite_id'] + '/' + scene['id'],
                         scene_commit=None, mapping_commit=None, canonical_frame='world',
                         pallet_destination_world=suite['pallet_destination_world'],
                         pickup_pallet_world=suite['pickup_pallet_world'], pallet_size_xy_m=[.6, .8],
                         parking_reserve_world=suite['parking_reserve_world'],
                         withdrawal_reference_distance_m=1., collision_boxes_world=collision_boxes,
                         source='Keran acceptance fixture; see acceptance_suite.json and SHA256SUMS.txt',
                         runtime_accepted=False, parking_execution_enabled=False,
                         note='New scene requires fresh SLAM, registration and measured cargo before transport.')
        (ROOT / 'config' / (scene['id'] + '_transport.json')).write_text(json.dumps(transport, indent=2) + '\n')
    (ROOT / 'acceptance_suite.json').write_text(json.dumps(suite, indent=2) + '\n')
    print('Generated 3 SDF worlds with identical mission fixtures and unchanged team assets.')


if __name__ == '__main__':
    generate()
