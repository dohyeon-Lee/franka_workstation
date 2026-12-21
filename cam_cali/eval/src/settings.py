"""Load saved calibration and evaluation settings without opening hardware."""
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml

from src.main import load_config, configured_serials, private_path
from droid.camera_utils.recording_metadata import pose_matrix

EVAL_ROOT = Path(__file__).resolve().parents[1]


def valid_transform(matrix):
    matrix = np.asarray(matrix, float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all() or
        not np.allclose(matrix[3], [0, 0, 0, 1]) or
        not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-5) or
        not np.isclose(np.linalg.det(matrix[:3, :3]), 1, atol=1e-5)):
        raise ValueError('Invalid saved rigid transform')
    return matrix


def load_settings(path):
    settings = yaml.safe_load(Path(path).read_text())
    for key in ('calibration_config', 'output_root'):
        value = Path(settings[key]).expanduser()
        settings[key] = str(private_path(Path(path).resolve().parent / value))
    base = load_config(settings['calibration_config'])
    motion = settings['motion']
    for key in ['enabled', 'home_on_start', 'auto_start', 'require_visible_waypoints']:
        if not isinstance(motion[key], bool):
            raise ValueError(key + ' must be a YAML boolean')
    home = np.asarray(motion['home_joints_rad'],float)
    if home.shape != (7,) or not np.isfinite(home).all():
        raise ValueError('home_joints_rad must contain seven finite values')
    for key in ['start_delay_s', 'max_initial_distance_m', 'linear_speed_m_s', 'angular_speed_deg_s',
                'minimum_duration_s', 'control_hz', 'tracking_translation_m', 'tracking_rotation_deg',
                'arrival_translation_m', 'arrival_rotation_deg', 'settle_timeout_s']:
        if not np.isfinite(motion[key]) or motion[key] <= 0:
            raise ValueError(key + ' must be positive and finite')
    for key in ['center_base_xyz_m', 'translation_range_m']:
        value = np.asarray(motion[key], float)
        if value.shape != (3,) or not np.isfinite(value).all():
            raise ValueError(key + ' requires three finite values')
    if np.any(np.asarray(motion['translation_range_m']) <= 0):
        raise ValueError('translation_range_m must be positive')
    bounds = np.asarray(motion['workspace_xyz_m'], float)
    if bounds.shape != (3, 2) or not np.isfinite(bounds).all() or np.any(bounds[:, 0] >= bounds[:, 1]):
        raise ValueError('Invalid eval workspace_xyz_m')
    centre = np.asarray(motion['center_base_xyz_m'])
    ranges = np.asarray(motion['translation_range_m'])
    if np.any(centre-ranges < bounds[:,0]) or np.any(centre+ranges > bounds[:,1]):
        raise ValueError('Eval centre/range extends beyond workspace_xyz_m')
    if motion['tracking_translation_m'] >= .06 or np.deg2rad(motion['tracking_rotation_deg']) >= .16:
        raise ValueError('Tracking limits exceed the existing NUC incremental command bounds')
    if not isinstance(motion['max_cycles'], int) or motion['max_cycles'] < 0:
        raise ValueError('max_cycles must be a nonnegative integer')
    if motion['image_margin_px'] < 0:
        raise ValueError('image_margin_px must be nonnegative')
    for key in ['max_width', 'max_height', 'axis_length_m', 'marker_size_px']:
        if not np.isfinite(settings['view'][key]) or settings['view'][key] <= 0:
            raise ValueError('Invalid view setting: ' + key)
    for key in ['wrist_show_board_outline', 'show_board_reprojection', 'show_robot_origin', 'show_eef_axes', 'tcp_offset_verified']:
        if not isinstance(settings['view'].get(key,False),bool):
            raise ValueError(key + ' must be a YAML boolean')
    offset = settings['view']['tcp_offset_m']
    if offset is not None and (np.asarray(offset).shape != (3,) or not np.isfinite(offset).all()):
        raise ValueError('tcp_offset_m requires a configured finite XYZ offset or null')
    runtime = copy.deepcopy(base)
    for key in ['translation_range_m', 'workspace_xyz_m', 'linear_speed_m_s', 'angular_speed_deg_s',
                'minimum_duration_s', 'control_hz', 'tracking_translation_m', 'tracking_rotation_deg',
                'arrival_translation_m', 'arrival_rotation_deg', 'settle_timeout_s']:
        runtime['motion'][key] = motion[key]
    runtime['motion']['rotation_range_deg'] = [0., 0., 0.]
    runtime['motion']['home_on_start'] = motion['enabled'] and motion['home_on_start']
    runtime['motion']['home_joints_rad'] = list(motion['home_joints_rad'])
    # Permit the existing fresh-server initialization only for a live HOME run.
    # Camera-only evaluation must never launch controllers.
    runtime['runtime']['initialize_controller_if_needed'] = bool(
        runtime['motion']['home_on_start'] and base['runtime']['initialize_controller_if_needed'])
    return settings, runtime


def load_calibration(settings, runtime):
    serials = configured_serials()
    names = [runtime['wrist_camera'], runtime['external_camera']]
    applied = json.loads(Path(runtime['calibration_file']).read_text())
    entries = [serials[name]+'_'+name.rsplit('_', 1)[1] for name in names]
    if settings['calibration_result'] == 'auto':
        files = [applied.get(key, {}).get('result_file') for key in entries]
        if not all(files) or len(set(files)) != 1:
            raise ValueError('Both applied cameras must reference the same successful result_file')
        result_path = private_path(files[0])
    else:
        result_path = private_path(settings['calibration_result'])
    result = json.loads(result_path.read_text())
    if result.get('quality_passed') is not True:
        raise ValueError('Evaluation requires a successful saved calibration')
    for name in names:
        if result['camera_serials'].get(name) != serials[name]:
            raise ValueError('Saved calibration camera serial mismatch: ' + name)
    for key in ['T_ee_wrist', 'T_base_external', 'T_base_board']:
        valid_transform(result[key])
    source = private_path(result_path.parent)
    for relative, expected in result.get('input_sha256', {}).items():
        path = private_path(source / relative)
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError('Calibration inputs changed after solving: ' + relative)
    if settings['calibration_result'] == 'auto':
        for key, matrix in zip(entries, ['T_ee_wrist', 'T_base_external']):
            if not np.allclose(pose_matrix(applied[key]['pose']), result[matrix], atol=1e-6):
                raise ValueError('Applied camera transform differs from its result_file')
    result['_result_file'] = str(result_path)
    return result
