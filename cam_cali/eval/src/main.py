#!/usr/bin/env python3
"""Independent saved-calibration viewer with optional bounded robot motion."""
import argparse
from datetime import datetime
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

from eval.src.settings import EVAL_ROOT, load_settings, load_calibration


def run_live(settings, runtime_config, result, runtime_factory=None, viewer=None):
    # Dependency injection keeps startup behavior testable without hardware.
    if runtime_factory is None:
        from src.runtime import CalibrationRuntime
        runtime_factory = CalibrationRuntime
    if viewer is None:
        from eval.src.viewer import run_viewer
        viewer = run_viewer
    home = bool(settings['motion']['enabled'] and settings['motion']['home_on_start'])
    if home:
        print('Eval startup: HOME -> camera view -> countdown -> repeat motion. Gripper is unchanged.',flush=True)
    with runtime_factory(runtime_config, move_home=home) as runtime:
        viewer(runtime,result,settings,home_on_start=home)


def main():
    parser = argparse.ArgumentParser(description='Saved EEF projection evaluator. view can move the robot; check/offline/test never open hardware.')
    parser.add_argument('--config', default=str(EVAL_ROOT/'config.yaml'))
    parser.add_argument('command', nargs='?', default='view', choices=['view', 'check', 'offline', 'test'])
    parser.add_argument('--sample', help='offline: saved calibration sample JSON, defaults to the last source sample')
    args = parser.parse_args()
    if args.command == 'test':
        import unittest
        suite = unittest.defaultTestLoader.discover(str(EVAL_ROOT/'src/tests'), pattern='test_*.py', top_level_dir=str(ROOT))
        return 0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1
    settings, runtime_config = load_settings(args.config)
    result = load_calibration(settings, runtime_config)
    if args.command == 'check':
        print('Calibration:', result['_result_file'])
        print('Saved calibration quality:', result['quality_passed'])
        print('Motion:', json.dumps(settings['motion'], indent=2))
        print('No cameras, NUC connection, HOME or motion initialized.')
        return 0
    if args.command == 'offline':
        import cv2
        from src.main import private_path, atomic_json
        from eval.src.projection import render
        sample = Path(args.sample) if args.sample else sorted((Path(result['_result_file']).parent/'samples').glob('*.json'))[-1]
        packet = json.loads(sample.read_text())
        output = private_path(settings['output_root'])/('offline_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        output.mkdir(parents=True)
        reports = {}
        for key, item in packet['cameras'].items():
            image = cv2.imread(str(sample.parent/item['image_file']))
            if image is None:
                raise ValueError('Cannot read saved image: '+key)
            view, report = render(image, item, packet, result, key, settings, 'OFFLINE SAVED FRAME - NO ROBOT CONNECTION')
            cv2.imwrite(str(output/(key+'.png')), view)
            reports[key] = report
        atomic_json(output/'projection.json', {'source_sample': str(sample), 'calibration_result': result['_result_file'], 'cameras': reports})
        print('Offline overlays:', output)
        return 0
    # Only a configured live HOME run may initialize a fresh NUC backend;
    # check/offline/test return above without creating a runtime.
    run_live(settings,runtime_config,result)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print('Stopped.', file=sys.stderr)
        sys.exit(130)
    except Exception as exc:
        print('ERROR:', exc, file=sys.stderr)
        sys.exit(2)
