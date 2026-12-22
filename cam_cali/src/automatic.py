"""Bounded autonomous move/settle/capture loop; operator can quit the live view."""
import time
import json

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from .geometry import inspect_board, detect_board
from .live import capture_sample, sample_ready
from .motion import check_workspace, pose_targets, trajectory


def preview(runtime, status, check_board=False):
    packet, images = runtime.poll()
    if check_board:
        runtime.detection_diagnostics = {key: inspect_board(image, packet['cameras'][key]['K'], runtime.config)
                                         for key, image in images.items()}
    for key, image in images.items():
        view = image.copy()
        info = runtime.detection_diagnostics[key] if check_board else None
        if info is not None and info['marker_ids'] is not None:
            cv2.aruco.drawDetectedMarkers(view, info['marker_corners'], info['marker_ids'])
        cv2.putText(view, key, (15, 25), cv2.FONT_HERSHEY_SIMPLEX, .65, (0, 255, 0), 2)
        cv2.putText(view, status, (15, 55), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 2)
        cv2.putText(view, 'Q / ESC: stop motion and abort', (15, 85), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 255), 2)
        scale = min(1., runtime.config['view_max_width']/view.shape[1], runtime.config['view_max_height']/view.shape[0])
        view = cv2.resize(view, None, fx=scale, fy=scale)
        if info is not None:
            detail = (f"markers={info['marker_count']} corners={info['charuco_count']} READY" if info['ok']
                      else f"markers={info['marker_count']} | {info['error']}")
            cv2.putText(view, detail, (10, 90), cv2.FONT_HERSHEY_SIMPLEX, .45,
                        (0, 255, 0) if info['ok'] else (0, 100, 255), 1)
        cv2.imshow('Calibration: ' + key, view)
    if cv2.waitKey(1) & 0xff in (ord('q'), 27):
        raise ValueError('Automatic calibration cancelled. Partial samples retained; no result applied.')
    return packet, images


def wait_for_board(runtime, starting_from_home=True):
    config = runtime.config
    deadline = time.monotonic() + config['motion']['board_wait_timeout_s']
    visible_since = None
    last_notice = 0
    print(('HOME' if starting_from_home else 'current pose') + ': Secure the board in both camera views. Automatic motion starts after the countdown once both cameras detect it.', flush=True)
    while time.monotonic() < deadline:
        remaining = config['motion']['start_delay_s'] if visible_since is None else max(0, config['motion']['start_delay_s'] - (time.monotonic()-visible_since))
        packet, images = preview(runtime, f'Waiting for fixed board / starts in {remaining:.1f}s', check_board=True)
        try:
            errors = [f"{key}: {info['error']} (markers={info['marker_count']})"
                      for key, info in runtime.detection_diagnostics.items() if not info['ok']]
            if errors:
                raise ValueError(' | '.join(errors))
            sample_ready(packet, list(runtime.packets.values()), config)
        except ValueError as exc:
            visible_since = None
            if time.monotonic() - last_notice > 3:
                print('Waiting:', exc, flush=True)
                last_notice = time.monotonic()
            continue
        if visible_since is None:
            visible_since = time.monotonic()
        if time.monotonic() - visible_since >= config['motion']['start_delay_s']:
            return np.asarray(packet['T_base_ee'])
    raise ValueError('Timed out waiting for a stationary robot and board visible in both cameras')


def move_to(runtime, target, origin, status):
    config = runtime.config
    packet, _ = runtime.poll()
    start = np.asarray(packet['T_base_ee'])
    check_workspace(start, config, origin)
    check_workspace(target, config, origin)
    runtime.moving = True
    previous_time = 0
    for scheduled_time, command in trajectory(start, target, config):
        deadline = time.monotonic() + scheduled_time - previous_time
        packet, _ = preview(runtime, status)
        measured = np.asarray(packet['T_base_ee'])
        check_workspace(measured, config, origin)
        check_workspace(command, config, origin)
        translation_error = np.linalg.norm(command[:3, 3] - measured[:3, 3])
        rotation_error = Rotation.from_matrix(command[:3, :3] @ measured[:3, :3].T).magnitude()
        if translation_error > config['motion']['tracking_translation_m'] or rotation_error > np.deg2rad(config['motion']['tracking_rotation_deg']):
            raise ValueError('Robot tracking error exceeded configured limit; motion stopped')
        runtime.robot.command_pose(command)
        # Slow loops lengthen the path instead of issuing a burst of catch-up commands.
        time.sleep(max(0, deadline-time.monotonic()))
        previous_time = scheduled_time
    runtime.moving = False


def settle(runtime, target, origin, status):
    deadline = time.monotonic() + runtime.config['motion']['settle_timeout_s']
    last = None
    while time.monotonic() < deadline:
        packet, images = preview(runtime, status + ' / settling')
        pose = np.asarray(packet['T_base_ee'])
        check_workspace(pose, runtime.config, origin)
        distance = float(np.linalg.norm(pose[:3, 3] - target[:3, 3]))
        angle_deg = float(np.rad2deg(Rotation.from_matrix(pose[:3, :3].T @ target[:3, :3]).magnitude()))
        last = {'T_base_ee_measured': pose.tolist(), 'T_base_ee_target': target.tolist(),
                'position_error_mm': distance*1000, 'rotation_error_deg': angle_deg,
                'position_limit_mm': runtime.config['motion']['arrival_translation_m']*1000,
                'rotation_limit_deg': runtime.config['motion']['arrival_rotation_deg'],
                'stationary_error': None}
        runtime.last_settle_diagnostics = last
        try:
            sample_ready(packet, list(runtime.packets.values()), runtime.config)
        except ValueError as exc:
            last['stationary_error'] = str(exc)
            continue
        if distance < runtime.config['motion']['arrival_translation_m'] and angle_deg < runtime.config['motion']['arrival_rotation_deg']:
            return packet, images
    detail = 'No observations'
    if last is not None:
        detail = (f"position={last['position_error_mm']:.2f}mm (limit {last['position_limit_mm']:.2f}), "
                  f"rotation={last['rotation_error_deg']:.2f}deg (limit {last['rotation_limit_deg']:.2f}), "
                  f"stationary={last['stationary_error'] or 'OK'}")
    raise ValueError('Robot did not reach and settle; motion stopped. ' + detail)


def capture_automatically(runtime, session):
    from .main import atomic_json
    config = runtime.config
    counts = {'fit': 0, 'holdout': 0}
    events = []
    try:
        origin = wait_for_board(runtime)
        targets = pose_targets(origin, config)
        atomic_json(session / 'motion_plan.json', {
            'origin_T_base_ee': origin.tolist(), 'motion': config['motion'],
            'targets_T_base_ee': [pose.tolist() for pose in targets],
            'note': 'Bounded EEF path only; no scene collision model. HOME joint path is separate.'})
        capture_sample(runtime, 'fit', session)
        counts['fit'] += 1
        for i, target in enumerate(targets):
            role = 'fit' if counts['fit'] < config['min_fit_samples'] else 'holdout'
            status = f'Pose {i+1}/{len(targets)} | fit {counts["fit"]}/{config["min_fit_samples"]} | holdout {counts["holdout"]}/{config["min_holdout_samples"]}'
            print(status, flush=True)
            event = {'target_index': i, 'role': role, 'T_base_ee_target': target.tolist()}
            try:
                move_to(runtime, target, origin, status)
                settle(runtime, target, origin, status)
            except Exception as exc:
                event.update(captured=False, motion_failed=True, reason=str(exc),
                             feedback=getattr(runtime, 'last_settle_diagnostics', None))
                events.append(event)
                atomic_json(session / 'motion_log.json', {'counts': counts, 'events': events})
                raise
            event['feedback'] = getattr(runtime, 'last_settle_diagnostics', None)
            # Reject a bad image/duplicate pose, but never continue after a motion error.
            try:
                capture_sample(runtime, role, session)
                counts[role] += 1
                event['captured'] = True
            except ValueError as exc:
                event.update(captured=False, reason=str(exc))
                print('Skipped sample:', exc, flush=True)
            events.append(event)
            atomic_json(session / 'motion_log.json', {'counts': counts, 'events': events})
            if counts['fit'] >= config['min_fit_samples'] and counts['holdout'] >= config['min_holdout_samples']:
                print('Automatic capture complete:', counts, flush=True)
                return
        raise ValueError(f'Insufficient valid samples after maximum attempts: {counts}. No result applied.')
    finally:
        runtime.moving = False
        # Keep the measured pose, including on Q, Ctrl-C, camera/RPC/IK failure.
        # This is a software hold request, not an emergency stop.
        try:
            runtime.robot.hold()
        except Exception as exc:
            print('Hold request failed; use the robot stop if needed:', exc, flush=True)
        cv2.destroyAllWindows()


def capture_additional_fit(runtime, session, requested):
    """Continue unused poses; preserve all original samples and holdout roles."""
    from .main import atomic_json
    plan = json.loads((session / 'motion_plan.json').read_text())
    log = json.loads((session / 'motion_log.json').read_text())
    samples = [json.loads(f.read_text()) for f in sorted((session / 'samples').glob('*.json'))]
    config = runtime.config
    origin = np.asarray(plan['origin_T_base_ee'])
    first_unused = max((event['target_index'] for event in log['events']), default=-1) + 1
    targets = plan['targets_T_base_ee']
    if first_unused >= len(targets):
        raise ValueError('No unused calibration poses remain; partial data retained')
    if requested > len(targets)-first_unused:
        raise ValueError('Not enough unused poses for the required replacement samples; no additional motion started')
    counts = {role: sum(s['role'] == role for s in samples) for role in ['fit', 'holdout']}
    try:
        # Read-only checks before any additional motion. Both cameras and the
        # stationary board must still match this session's physical placement.
        current_pose = wait_for_board(runtime, starting_from_home=False)
        check_workspace(current_pose, config, origin)
        packet, images = runtime.latest()
        external = config['external_camera']
        item = packet['cameras'][external]
        old = samples[0]['cameras'][external]
        if item['serial'] != old['serial'] or item['image_size'] != old['image_size']:
            raise ValueError('External camera identity/resolution changed; start a new session')
        observed = detect_board(images[external], item['K'], config)
        old_pose = np.asarray(old['T_camera_board'])
        pose = np.asarray(observed['T_camera_board'])
        displacement = np.linalg.norm(pose[:3, 3]-old_pose[:3, 3])
        angle = np.rad2deg(Rotation.from_matrix(pose[:3, :3].T @ old_pose[:3, :3]).magnitude())
        if displacement > .005 or angle > 1.:
            raise ValueError(f'Board/external camera placement changed ({displacement*1000:.1f}mm/{angle:.1f}deg). Start a new session.')
        wrist = config['wrist_camera']
        prior = json.loads((session / 'result.json').read_text())
        if packet['cameras'][wrist]['serial'] != samples[0]['cameras'][wrist]['serial']:
            raise ValueError('Wrist camera identity changed; start a new session')
        wrist_board = detect_board(images[wrist], packet['cameras'][wrist]['K'], config)
        board_now = current_pose @ np.asarray(prior['T_ee_wrist']) @ np.asarray(wrist_board['T_camera_board'])
        board_before = np.asarray(prior['T_base_board'])
        if (np.linalg.norm(board_now[:3, 3]-board_before[:3, 3]) > config['max_board_spread_m'] or
            np.rad2deg(Rotation.from_matrix(board_now[:3, :3].T @ board_before[:3, :3]).magnitude()) > config['max_board_spread_deg']):
            raise ValueError('Robot/wrist/board geometry changed since this session; start a new session')
        saved = 0
        for index in range(first_unused, len(targets)):
            target = np.asarray(targets[index])
            status = f'Additional FIT {saved}/{requested} | pose {index+1}/{len(targets)}'
            print(status, flush=True)
            event = {'target_index': index, 'role': 'fit', 'additional_capture': True,
                     'T_base_ee_target': target.tolist()}
            try:
                move_to(runtime, target, origin, status)
                settle(runtime, target, origin, status)
            except Exception as exc:
                event.update(captured=False, motion_failed=True, reason=str(exc),
                             feedback=getattr(runtime, 'last_settle_diagnostics', None))
                log['events'].append(event)
                atomic_json(session / 'motion_log.json', {'counts': counts, 'events': log['events']})
                raise
            try:
                capture_sample(runtime, 'fit', session)
                saved += 1
                counts['fit'] += 1
                event['captured'] = True
            except ValueError as exc:
                event.update(captured=False, reason=str(exc))
                print('Skipped additional sample:', exc, flush=True)
            event['feedback'] = getattr(runtime, 'last_settle_diagnostics', None)
            log['events'].append(event)
            atomic_json(session / 'motion_log.json', {'counts': counts, 'events': log['events']})
            if saved >= requested:
                return
        raise ValueError('Unused poses exhausted before enough additional fit samples were captured')
    finally:
        runtime.moving = False
        try:
            runtime.robot.hold()
        except Exception as exc:
            print('Hold request failed; use the robot stop if needed:', exc, flush=True)
        cv2.destroyAllWindows()
