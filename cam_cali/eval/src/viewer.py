"""Live evaluator. Hardware is supplied by the runtime; tests use fake runtimes."""
from datetime import datetime
import json
import time

import cv2
import numpy as np

from src.main import atomic_json, private_path
from .loop_motion import LoopMotion
from .projection import render


def validate_packet(packet, images, result, runtime_config):
    G = np.asarray(packet.get('T_base_ee'), float)
    if G.shape != (4, 4) or not np.isfinite(G).all():
        raise ValueError('Missing/invalid current EEF pose')
    for key in [runtime_config['wrist_camera'], runtime_config['external_camera']]:
        item = packet['cameras'][key]
        image = images[key]
        if item['serial'] != result['camera_serials'][key]:
            raise ValueError('Live camera serial does not match saved calibration: ' + key)
        if item['image_size'] != [image.shape[1], image.shape[0]]:
            raise ValueError('Image size does not match current intrinsics: ' + key)
        K = np.asarray(item['K'], float)
        if K.shape != (3, 3) or not np.isfinite(K).all() or min(K[0,0], K[1,1]) <= 0:
            raise ValueError('Invalid current camera intrinsics: ' + key)


def run_viewer(runtime, result, settings, allow_motion=True, home_on_start=False):
    config = runtime.config
    motion = LoopMotion(settings, config, result, enabled=allow_motion and settings['motion']['enabled'])
    output = private_path(settings['output_root']) / datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    output.mkdir(parents=True)
    atomic_json(output/'session.json', {'settings': settings, 'calibration_result': result.get('_result_file', result.get('source_session')),
                                      'robot_motion_enabled': motion.enabled, 'home_on_start': bool(home_on_start),
                                      'timestamp_note': 'Camera and robot state are not hardware synchronized; moving overlays can include latency.'})
    print('Calibration result:', result.get('_result_file', result.get('source_session')), flush=True)
    print('Eval output:', output, flush=True)
    print('External: yellow = configured gripper TCP; cyan = model robot origin. Wrist: four saved board corners, no marker detection.', flush=True)
    print('SPACE: pause/start, S: save, Q/ESC: exit. HOME is not repeated on pause/resume or exit; gripper is unchanged.', flush=True)
    if motion.enabled:
        print('AUTO MOTION:', settings['motion'], flush=True)
    previous_status = None
    last_log = 0
    last_reports = None
    try:
        with (output/'feedback.jsonl').open('a') as feedback:
            while True:
                packet, images = runtime.poll()
                validate_packet(packet, images, result, config)
                now = time.monotonic()
                status = motion.status(now)
                if motion.goal is not None and motion.phase in ['approach', 'repeat', 'settling']:
                    distance = np.linalg.norm(np.asarray(packet['T_base_ee'])[:3,3]-motion.goal[:3,3])*1000
                    status += f' | goal distance {distance:.1f}mm'
                rendered, reports = {}, {}
                for key, image in images.items():
                    view, report = render(image, packet['cameras'][key], packet, result, key, settings, status)
                    rendered[key], reports[key] = view, report
                    cv2.imshow('EEF Eval: '+key, view)
                last_reports = reports
                key = cv2.waitKey(1) & 0xff
                # Process quit/pause before issuing another command.
                if key in [ord('q'), 27]:
                    break
                if key == 32:
                    if motion.phase == 'paused':
                        motion.resume(now)
                    else:
                        motion.pause()
                if motion.hold_requested:
                    runtime.moving = False
                    runtime.robot.hold()
                    motion.hold_requested = False
                if key == ord('s'):
                    name = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
                    for camera, view in rendered.items():
                        cv2.imwrite(str(output/(name+'_'+camera+'.png')), view)
                    atomic_json(output/(name+'.json'), {'stamp_ns': packet['stamp_ns'], 'T_base_ee': packet['T_base_ee'], 'cameras': reports})
                    print('Saved overlay:', name, flush=True)
                command = motion.update(packet, now)
                runtime.moving = motion.phase in ['approach', 'repeat']
                if command is not None:
                    runtime.robot.command_pose(command)
                if motion.phase != previous_status:
                    print(motion.status(now), flush=True)
                    previous_status = motion.phase
                if now-last_log >= 1:
                    feedback.write(json.dumps({'stamp_ns': packet['stamp_ns'], 'phase': motion.phase,
                        'cycle': motion.cycle, 'T_base_ee': packet['T_base_ee'],
                        'command_T_base_ee': None if command is None else command.tolist(), 'cameras': reports})+'\n')
                    feedback.flush()
                    if motion.phase in ['approach', 'repeat', 'settling']:
                        print(status, flush=True)
                    last_log = now
    except KeyboardInterrupt:
        print('Evaluation interrupted.', flush=True)
    finally:
        runtime.moving = False
        if motion.enabled:
            try:
                runtime.robot.hold()
            except Exception as exc:
                print('Measured-pose hold request failed; use robot stop if needed:', exc, flush=True)
        atomic_json(output/'finished.json', {'phase': motion.phase, 'completed_cycles': motion.cycle,
                                           'last_projection': last_reports})
        cv2.destroyAllWindows()
