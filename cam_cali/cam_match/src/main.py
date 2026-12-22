"""Manual camera alignment using an existing demo; normal startup moves HOME."""
import argparse
from contextlib import ExitStack
import math
from pathlib import Path
import sys

import yaml

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))

from cam_cali.cam_match.src.reference import load_reference
from gello_cali.src.robot_home import RobotHome, acquire_control_lock, validate_home


def load_config(path):
    with path.open() as stream:
        config = yaml.safe_load(stream)
    validate_home(config['robot_home'])
    if config['robot_home']['enabled'] is not True:
        raise ValueError('cam_match always starts at HOME. Set robot_home.enabled to true.')
    joints = config['calibration']['reference_joints_rad']
    if len(joints) != 7 or not all(math.isfinite(v) for v in joints):
        raise ValueError('HOME requires seven valid joint angles.')
    from cam_cali.src.main import configured_serials
    if config['camera']['name'] not in configured_serials():
        raise ValueError('Camera name not found in the DROID configuration.')
    if config['camera']['resolution'] not in ('HD2K', 'HD1080', 'HD720', 'VGA'):
        raise ValueError('Choose HD2K, HD1080, HD720, or VGA for camera.resolution.')
    if type(config['camera']['fps']) is not int or config['camera']['fps'] <= 0:
        raise ValueError('camera.fps must be a positive integer.')
    if type(config['viewer']['fullscreen']) is not bool or not 0 < config['viewer']['refresh_hz'] <= 60:
        raise ValueError('Check viewer.fullscreen (boolean) and refresh_hz (0 to 60).')
    return config


def run_live(config, reference, metadata, viewer_factory=None, home_factory=RobotHome, views_factory=None):
    if viewer_factory is None:
        from cam_cali.cam_match.src.viewer import Viewer
        viewer_factory = Viewer
    if views_factory is None:
        from cam_cali.src.runtime import ZedViews
        views_factory = ZedViews
    # A missing display/reference must fail before any robot movement.
    viewer = viewer_factory(reference, metadata, config['viewer'])
    try:
        (ROOT / '.cache').mkdir(exist_ok=True)
        with ExitStack() as stack:
            stack.enter_context(acquire_control_lock(ROOT / '.cache/collect_data.lock'))
            settings = dict(config, home_ready_message='Franka has stopped at HOME. Starting camera comparison.')
            stack.enter_context(home_factory(settings))
            name = config['camera']['name']
            runtime = {'camera_resolution': config['camera']['resolution'], 'camera_fps': config['camera']['fps']}
            views = views_factory({'runtime': runtime}, camera_keys=[name])
            stack.callback(views.close)
            viewer.run(lambda: views.read()[name], config['viewer']['refresh_hz'])
    finally:
        viewer.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', nargs='?', default='run', choices=('run', 'check'))
    parser.add_argument('--config', type=Path, default=Path(__file__).resolve().parents[1] / 'config.yaml')
    args = parser.parse_args()
    try:
        config = load_config(args.config)
        reference, metadata = load_reference(config['dataset'], args.config.resolve().parent)
        print(f'Reference: ep{metadata["episode"]} / frame {metadata["frame"]} / {metadata["path"]}')
        if args.command == 'check':
            print(f'Configuration and video OK: {reference.shape[1]}x{reference.shape[0]}. No robot or camera connections.')
            return 0
        run_live(config, reference, metadata)
    except KeyboardInterrupt:
        print('\nCamera comparison ended.')
    except Exception as exc:
        print('ERROR:', exc, file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
