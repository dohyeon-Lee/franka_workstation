#!/usr/bin/env python3
"""Fixed-board ChArUco calibration with autonomous bounded pose collection."""
import argparse
import ast
from datetime import datetime
import hashlib
import json
import os
from pathlib import Path
import shutil
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
import cv2
import numpy as np
import yaml
from scipy.spatial.transform import Rotation
from src.geometry import make_board, matrix_pose6, solve_session

PRIVATE_ROOT = ROOT.parent.resolve()


def private_path(path):
    path = Path(path).expanduser().resolve()
    # Archived calibration results/configs retain their original capture paths.
    # Resolve those paths after the workspace move without modifying raw data.
    legacy_root = PRIVATE_ROOT.parent
    if not path.is_relative_to(PRIVATE_ROOT) and path.is_relative_to(legacy_root):
        relative = path.relative_to(legacy_root)
        if not relative.parts or relative.parts[0] not in ('Skill_Boundary_Detector', 'Robot_Franka'):
            path = (PRIVATE_ROOT / relative).resolve()
    if not path.is_relative_to(PRIVATE_ROOT):
        raise ValueError(f'Output/configuration writes must stay inside {PRIVATE_ROOT}')
    return path


def atomic_json(path, value):
    path = private_path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(path.name + '.tmp')
    with temporary.open('x') as handle:
        json.dump(value, handle, indent=2, allow_nan=False)
        handle.write('\n')
    os.replace(temporary, path)


def load_config(path):
    config = yaml.safe_load(Path(path).read_text())
    board, _ = make_board(config)
    if config['wrist_camera'] == config['external_camera']:
        raise ValueError('Wrist and external camera names must differ')
    if any(key not in configured_serials() for key in (config['wrist_camera'], config['external_camera'])):
        raise ValueError('Use explicit configured camera aliases, including _left or _right')
    for key in ['max_detection_rmse_px', 'max_validation_rmse_px', 'max_board_spread_m', 'max_board_spread_deg', 'max_frame_age_s', 'max_joint_speed_rad_s']:
        if float(config[key]) <= 0:
            raise ValueError(key + ' must be positive')
    if config['min_fit_samples'] < 3 or config['min_holdout_samples'] < 1:
        raise ValueError('Need at least 3 fit poses and a separate holdout pose; defaults 12+3 recommended')
    if not 0 <= config.get('max_fit_outlier_fraction', .2) < .5:
        raise ValueError('max_fit_outlier_fraction must be >=0 and <0.5')
    for key in ('output_root', 'calibration_file'):
        value = Path(config[key]).expanduser()
        config[key] = str(private_path(Path(path).resolve().parent / value))
    from src.motion import validate_motion
    validate_motion(config)
    resolution = config['runtime']['camera_resolution']
    if resolution not in {'HD2K', 'HD1080', 'HD720', 'VGA'}:
        raise ValueError('Unsupported ZED camera_resolution')
    fps_options = {'HD2K': [15], 'HD1080': [15, 30], 'HD720': [15, 30, 60], 'VGA': [15, 30, 60, 100]}
    if config['runtime']['camera_fps'] not in fps_options[resolution]:
        raise ValueError('Unsupported frame rate for ' + resolution)
    return config


def new_session(config):
    destination = private_path(config['output_root']) / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    (destination / 'samples').mkdir(parents=True)
    atomic_json(destination / 'session.json', {'schema_version': 1, 'created_at': datetime.now().astimezone().isoformat(),
                                             'method': 'stationary_charuco_shared_by_wrist_and_external', 'config': config})
    return destination


def solve(session, require_quality=True):
    session = private_path(session)
    manifest = json.loads((session / 'session.json').read_text())
    files = sorted((session / 'samples').glob('*.json'))
    samples = [json.loads(p.read_text()) for p in files]
    result = solve_session(samples, manifest['config'])
    result['source_session'] = str(session)
    result['input_sha256'] = {str(p.relative_to(session)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    result['solved_at'] = datetime.now().astimezone().isoformat()
    destination = session / 'result.json'
    if destination.exists():
        shutil.copy2(destination, destination.with_name('result.before_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.json'))
    atomic_json(destination, result)
    print('Result:', session / 'result.json')
    print('Board position spread:', round(result['max_board_spread_m'] * 1000, 3), 'mm')
    print('Board rotation spread:', round(result['max_board_spread_deg'], 3), 'deg')
    print('Worst holdout RMSE:', max(e[k] for e in result['reprojection_errors'] if e['role'] == 'holdout' for k in ['wrist_rmse_px', 'external_rmse_px']), 'px')
    print('Consistent retained fit samples:', result['retained_fit_count'], '/', manifest['config']['min_fit_samples'],
          '; excluded original sample indices:', result['excluded_fit_indices'])
    if result['pending_exclusion_fit_indices']:
        print('Inconsistent fit frames awaiting exclusion quota:', result['pending_exclusion_fit_indices'])
    for failure in result['quality_failures']:
        print('Quality:', failure)
    if require_quality and not result['quality_passed']:
        raise ValueError('Calibration quality checks FAILED. No settings applied. Check board size/layout, motion diversity, board movement and capture quality.')
    return result


def finish_calibration(runtime, session, config):
    from src.automatic import capture_additional_fit
    result = solve(session, require_quality=False)
    while not result['quality_passed']:
        needed = result['additional_fit_samples_needed']
        if not needed:
            break
        before = result['fit_count']
        capture_additional_fit(runtime, session, needed)
        result = solve(session, require_quality=False)
        if result['fit_count'] <= before:
            raise ValueError('Additional capture made no progress; calibration stopped')
    if not result['quality_passed']:
        raise ValueError('Calibration quality checks FAILED. No settings applied. See quality_failures in result.json.')
    if config['apply_results']:
        apply_result(session, result)
    if config['evaluate_after_calibration']:
        from eval.src.project_eef import evaluate
        evaluate(session, result, source=runtime)


def configured_serials():
    path = PRIVATE_ROOT / 'droid/droid/misc/parameters.py'
    values = {}
    for node in ast.parse(path.read_text()).body:
        if isinstance(node, ast.Assign) and len(node.targets) == 1 and isinstance(node.targets[0], ast.Name):
            if node.targets[0].id in ['hand_camera_id', 'varied_camera_1_id', 'varied_camera_2_id']:
                values[node.targets[0].id] = str(ast.literal_eval(node.value))
    return {'wrist_left': values['hand_camera_id'], 'wrist_right': values['hand_camera_id'],
            'side_view_1_left': values['varied_camera_1_id'], 'side_view_1_right': values['varied_camera_1_id'],
            'side_view_2_left': values['varied_camera_2_id'], 'side_view_2_right': values['varied_camera_2_id']}


def apply_result(session, result):
    if result.get('quality_passed') is not True:
        raise ValueError('Refusing to apply a failed calibration')
    session = private_path(session)
    for relative, expected in result['input_sha256'].items():
        path = private_path(session / relative)
        if hashlib.sha256(path.read_bytes()).hexdigest() != expected:
            raise ValueError('Samples changed after solving; solve again')
    config = result['config']
    actual = configured_serials()
    entries = {}
    for key, matrix_name in [(config['wrist_camera'], 'T_ee_wrist'), (config['external_camera'], 'T_base_external')]:
        if actual.get(key) != result['camera_serials'][key]:
            raise ValueError('Camera serial does not match current Dohyeon DROID configuration: ' + key)
        matrix = np.asarray(result[matrix_name], float)
        if matrix.shape != (4, 4) or not np.isfinite(matrix).all() or not np.allclose(matrix[3], [0, 0, 0, 1]):
            raise ValueError('Invalid calibration matrix')
        R = matrix[:3, :3]
        if not np.allclose(R.T @ R, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(R), 1):
            raise ValueError('Invalid calibration rotation')
        side = key.rsplit('_', 1)[-1]
        if side not in ['left', 'right']:
            raise ValueError('Explicit left/right camera name required')
        entries[result['camera_serials'][key] + '_' + side] = {
            'pose': matrix_pose6(matrix), 'timestamp': time.time(),
            'method': 'stationary_charuco_handeye', 'result_file': str(session / 'result.json')}
    destination = private_path(config['calibration_file'])
    destination.parent.mkdir(parents=True, exist_ok=True)
    original = json.loads(destination.read_text()) if destination.exists() else {}
    backup = None
    if destination.exists():
        backup = destination.with_name(destination.name + '.before_charuco_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.bak')
        shutil.copy2(destination, backup)
    updated = {**original, **entries}
    atomic_json(destination, updated)
    assert json.loads(destination.read_text()) == updated
    atomic_json(session / 'applied.json', {'calibration_file': str(destination), 'backup': str(backup) if backup else None,
                                          'entries_updated': list(entries), 'hardware_commands_sent': False})
    print('Applied only these camera entries:', ', '.join(entries))
    print('The next Dohyeon recording node launch will load these camera extrinsics.')


def main():
    parser = argparse.ArgumentParser(description='Dohyeon autonomous ChArUco calibration. workflow/capture move the robot; check/plan/test are offline.')
    parser.add_argument('--config', default=str(ROOT / 'config.yaml'))
    parser.add_argument('command', nargs='?', default='workflow', choices=['workflow', 'capture', 'resume', 'solve', 'eval', 'apply', 'check', 'board', 'plan', 'detect', 'test'])
    parser.add_argument('--session', help='Existing session directory for solve/eval/apply')
    parser.add_argument('--once', action='store_true', help='detect only: save one pair and print detection results without GUI')
    args = parser.parse_args()
    config = load_config(args.config)
    if args.once and args.command != 'detect':
        raise ValueError('--once is only supported with detect')
    if args.command == 'detect':
        from src.diagnose import diagnose
        return diagnose(config, once=args.once)
    if args.command == 'test':
        import unittest
        suite = unittest.defaultTestLoader.discover(str(ROOT / 'eval/src/tests'), pattern='test_*.py', top_level_dir=str(ROOT))
        return 0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1
    if args.command == 'check':
        print('OpenCV:', cv2.__version__)
        print('ChArUco:', config['board'])
        print('Pattern width/height (mm):', [1000 * config['board']['square_m'] * config['board'][k] for k in ['squares_x', 'squares_y']])
        print('Configured camera serials:', configured_serials())
        print('Autonomous motion:', config['motion'])
        print('No hardware initialized or commands sent.')
        return 0
    if args.command == 'plan':
        from src.motion import pose_targets
        # Offline example only; actual origin is measured after HOME on the robot.
        origin = np.eye(4)
        bounds = np.asarray(config['motion']['workspace_xyz_m'])
        origin[:3, 3] = bounds.mean(axis=1)
        targets = pose_targets(origin, config)
        print(json.dumps({'offline_example_only': True, 'origin_T_base_ee': origin.tolist(),
                          'motion': config['motion'], 'targets_T_base_ee': [t.tolist() for t in targets]}, indent=2))
        return 0
    if args.command == 'board':
        board, _ = make_board(config)
        destination = private_path(config['output_root']) / 'board_layout_reference.png'
        destination.parent.mkdir(parents=True, exist_ok=True)
        if not cv2.imwrite(str(destination), board.generateImage((900, 1400), marginSize=0)):
            raise ValueError('Cannot save board reference image')
        print('Layout reference only; use the existing 100%-scale physical board:', destination)
        return 0
    if args.command in ['workflow', 'capture']:
        if args.session:
            raise ValueError('Capture starts a new session; omit --session')
        from src.automatic import capture_automatically
        from src.runtime import CalibrationRuntime
        session = new_session(config)
        print('Session:', session, flush=True)
        print('Automatic calibration: connect cameras and NUC, move to HOME, detect the board, then move within limits and stop for each capture.', flush=True)
        print('Secure the board to the table. Stop other franka_ros and recording programs. Clear the HOME and capture paths.', flush=True)
        with CalibrationRuntime(config, move_home=config['motion']['home_on_start']) as runtime:
            capture_automatically(runtime, session)
            if args.command == 'capture':
                return 0
            finish_calibration(runtime, session, config)
        return 0
    if not args.session:
        raise ValueError('Specify --session with solve/eval/apply')
    session = private_path(args.session)
    if args.command == 'resume':
        manifest = json.loads((session / 'session.json').read_text())
        recorded = manifest['config']
        if recorded['board'] != config['board']:
            raise ValueError('Board configuration changed since capture; start a new session')
        from src.runtime import CalibrationRuntime
        print('Resume: same fixed board/cameras required. No HOME; adding fit samples only. Holdouts are preserved.', flush=True)
        with CalibrationRuntime(recorded, move_home=False) as runtime:
            finish_calibration(runtime, session, recorded)
    elif args.command == 'solve':
        solve(session)
    else:
        result = json.loads((session / 'result.json').read_text())
        if args.command == 'apply':
            apply_result(session, result)
        else:
            from eval.src.project_eef import evaluate
            from src.runtime import CalibrationRuntime
            # Standalone eval reads cameras/state only: no HOME/controller launch.
            with CalibrationRuntime(config, move_home=False) as runtime:
                evaluate(session, result, source=runtime)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, FileNotFoundError, KeyError) as exc:
        print('ERROR:', exc, file=sys.stderr)
        sys.exit(2)
    except KeyboardInterrupt:
        print('Cancelled. Saved samples/results retained; see applied.json for whether calibration was already applied.', file=sys.stderr)
        sys.exit(130)
