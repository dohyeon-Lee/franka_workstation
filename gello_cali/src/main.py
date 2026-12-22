#!/usr/bin/env python3
"""Workstation launcher. Tests/local-check never connect to GELLO."""
import argparse
import base64
from datetime import datetime
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import sys

import yaml
from calibration_math import migrate_saved_result, validate, validate_startup_alignment
from robot_home import validate_home
from verification import alias_ssh_arguments, validate_verification

ROOT = Path(__file__).resolve().parents[1]
PRIVATE_ROOT = ROOT.parent.resolve()


def ensure_motion_allowed():
    inhibit = PRIVATE_ROOT/'.cache/gello_motion_inhibit.json'
    if inhibit.exists():
        info = json.loads(inhibit.read_text())
        raise RuntimeError('GELLO HOME and following blocked pending investigation of sudden motion or joint errors. '
                           'Do not clear robot errors or restart. Diagnostic report: '+info['report_file'])


def load_settings(path):
    settings = yaml.safe_load(Path(path).read_text())
    validate(settings['calibration'])
    validate_home(settings['robot_home'])
    validate_verification(settings['verification'])
    from joint_transport import joint_profile
    joint_profile(settings)
    if 'startup_turn_alignment' in settings:
        validate_startup_alignment(settings['startup_turn_alignment'])
    if 'diagnostics' in settings:
        from diagnostics import validate_diagnostics
        validate_diagnostics(settings['diagnostics'])
    conn = settings['connection']
    if not re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*', conn['ssh_alias']):
        raise ValueError('ssh_alias must be a shell alias name')
    for key in ('python', 'config', 'calibration_script', 'driver_prefix'):
        if not Path(conn[key]).is_absolute():
            raise ValueError('Remote '+key+' must be an absolute path')
    for key in ('output_root', 'saved_calibration'):
        value = (Path(path).resolve().parent / Path(settings[key]).expanduser()).resolve()
        if not value.is_relative_to(PRIVATE_ROOT):
            raise ValueError(f'{key} must stay inside {PRIVATE_ROOT}')
        settings[key] = str(value)
    return settings


def ssh_arguments(settings, mode):
    payload = {'settings': settings, 'mode': mode,
               'core': (ROOT/'src/calibration_math.py').read_text(),
               'remote': (ROOT/'src/remote_calibrate.py').read_text()}
    encoded = base64.b64encode(json.dumps(payload).encode()).decode()
    bootstrap = ("import base64,json,sys,types; p=json.loads(base64.b64decode("+repr(encoded)+")); "
                 "m=types.ModuleType('calibration_math'); exec(p['core'],m.__dict__); "
                 "sys.modules['calibration_math']=m; scope={'__name__':'gello_remote'}; "
                 "exec(p['remote'],scope); sys.exit(scope['main'](p['settings'],p['mode']))")
    return alias_ssh_arguments(settings, bootstrap)


def run_remote(settings, mode, home_report=None):
    session = Path(settings['output_root'])/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    session.mkdir(parents=True)
    (session/'config.yaml').write_text(yaml.safe_dump(settings, allow_unicode=True, sort_keys=False))
    print('Session:', session, flush=True)
    result = None
    with (session/'run.log').open('w') as log:
        # SSH/alias shells never inherit the user's controlling terminal.
        # Only this foreground Python process reads Enter, then forwards it.
        process = subprocess.Popen(ssh_arguments(settings, mode), stdin=subprocess.PIPE,
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True, start_new_session=True)
        try:
            for line in process.stdout:
                log.write(line)
                log.flush()
                # Detached interactive shells are only for existing aliases;
                # these expected job-control notices stay in the raw log.
                if (line.strip() == 'bash: no job control in this shell' or
                    re.fullmatch(r'bash: cannot set terminal process group \(-?\d+\): Inappropriate ioctl for device', line.strip())):
                    continue
                if line.startswith('GELLO_CALIBRATION_INPUT='):
                    phase = line.split('=', 1)[1].strip()
                    if mode not in ('calibrate', 'dry-run') or phase not in ('release_torque', 'sample_pose'):
                        raise RuntimeError('Unexpected remote calibration input request')
                    input('Press Enter to continue: ')
                    process.stdin.write('\n')
                    process.stdin.flush()
                    continue
                if line.startswith('GELLO_CALIBRATION_RESULT='):
                    result = json.loads(line.split('=', 1)[1])
                    continue
                print(line, end='', flush=True)
            code = process.wait()
        except BaseException:
            # Stop the shell and its SSH children, not just the shell leader.
            try:
                os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                process.wait()
            raise
        finally:
            try:
                process.stdin.close()
            except BrokenPipeError:
                pass
            process.stdout.close()
    if result is not None:
        if home_report is not None:
            result['robot_home'] = home_report
        if mode == 'calibrate' and settings['calibration']['apply_results'] and result.get('calibration_ready') and not code:
            result['applied'] = True
            result['applied_to'] = 'private_fixed_offsets_for_installed_demo_node'
            result['_session_directory'] = str(session)
            destination = Path(settings['saved_calibration'])
            destination.parent.mkdir(parents=True, exist_ok=True)
            if destination.exists():
                (session/'previous_calibration.json').write_bytes(destination.read_bytes())
            temporary = destination.with_suffix('.tmp')
            temporary.write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
            os.replace(temporary, destination)
            print('Saved personal calibration:', destination, flush=True)
        (session/'result.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
    if code or result is None:
        raise RuntimeError('GELLO calibration did not complete. See '+str(session/'run.log'))
    print('Result:', session/'result.json')
    result['_session_directory'] = str(session)
    return result


def run_workflow(settings, mode, remote_runner=None, home_factory=None, verifier=None):
    remote_runner = remote_runner or run_remote
    if mode == 'verify':
        result = migrate_saved_result(json.loads(Path(settings['saved_calibration']).read_text()))
        if result.get('reference_joints_rad') != settings['calibration']['reference_joints_rad']:
            raise ValueError('Saved HOME reference differs from config.yaml')
        remote_runner(settings, 'preflight')
        if settings['robot_home']['enabled']:
            if home_factory is None:
                from robot_home import RobotHome
                home_factory = RobotHome
            with home_factory(settings):
                pass
        session = Path(settings['output_root'])/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
        session.mkdir(parents=True)
        result['_session_directory'] = str(session)
        (session/'reused_calibration.json').write_text(json.dumps(result, indent=2, allow_nan=False)+'\n')
        if verifier is None:
            from verification import run_verification
            verifier = run_verification
        return verifier(settings, result)
    if mode not in ('calibrate', 'dry-run'):
        return remote_runner(settings, mode)
    if settings['robot_home']['enabled']:
        # Verify Jetson readiness before initializing any robot controller or HOME.
        remote_runner(settings, 'preflight')
        if home_factory is None:
            from robot_home import RobotHome
            home_factory = RobotHome
        with home_factory(settings) as report:
            result = remote_runner(settings, mode, home_report=report)
    else:
        result = remote_runner(settings, mode)
    # Release HOME's ROS node and camera/control lock before the handoff.
    if mode == 'calibrate' and settings['verification']['enabled'] and isinstance(result, dict) and result.get('applied'):
        if verifier is None:
            from verification import run_verification
            verifier = run_verification
        verifier(settings, result)
    return result


def main():
    parser = argparse.ArgumentParser(description='GELLO HOME-offset calibration via existing SSH alias')
    parser.add_argument('--config', default=str(ROOT/'config.yaml'))
    parser.add_argument('command', nargs='?', default='calibrate',
                        choices=['calibrate', 'verify', 'dry-run', 'check', 'local-check', 'test'])
    args = parser.parse_args()
    if args.command == 'test':
        import unittest
        suite = unittest.defaultTestLoader.discover(str(ROOT/'src/tests'))
        return 0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1
    if args.command in ('calibrate', 'verify', 'dry-run'):
        ensure_motion_allowed()
    settings = load_settings(args.config)
    if args.command == 'local-check':
        print('Local YAML valid. No SSH, robot, or serial connection.')
        return 0
    run_workflow(settings, args.command)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print('\nStopped.', file=sys.stderr)
        sys.exit(130)
    except Exception as exc:
        print('ERROR:', exc, file=sys.stderr)
        sys.exit(2)
