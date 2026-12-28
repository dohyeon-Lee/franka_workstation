"""Launch the unchanged installed demo GELLO driver with private fixed offsets."""
import os
import json
from pathlib import Path
import shlex
import signal
import subprocess
import tempfile
import time

from calibration_math import align_startup_offsets
from remote_calibrate import demo_driver_info, load_legacy, read_legacy_sample, reject_running_driver
from joint_transport import joint_profile, transport_environment


def stop_group(child):
    for sig, timeout in [(signal.SIGINT, 10), (signal.SIGTERM, 3), (signal.SIGKILL, 3)]:
        try:
            os.killpg(child.pid, sig)
        except ProcessLookupError:
            break
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            child.poll()
            try:
                os.killpg(child.pid, 0)
            except ProcessLookupError:
                child.wait(timeout=1)
                return
            time.sleep(.1)
    child.wait(timeout=1)


def check_demo_driver(result, actual):
    expected = result.get('source_files', {}).get('demo_driver')
    if not expected:
        raise ValueError('Saved calibration has not been checked against the installed demo driver')
    if expected['package_prefix'] != actual['package_prefix']:
        raise RuntimeError('Installed demo GELLO package differs from the calibration record')
    for key in ('module', 'entrypoint', 'launch'):
        if expected[key]['sha256'] != actual[key]['sha256']:
            raise RuntimeError('Installed demo GELLO '+key+' changed since calibration review')


def private_params(base_path, output_path, result):
    """Override offsets only in a temporary YAML; keep shared demo YAML intact."""
    import yaml
    document = yaml.safe_load(base_path.read_text())
    params = document['gello_node']['ros__parameters']
    if params['joint_signs'] != result['joint_signs']:
        raise ValueError('GELLO signs differ from the saved calibration')
    params['joint_offsets'] = [float(value) for value in result['joint_offsets_deg']]
    output_path.write_text(yaml.safe_dump(document, sort_keys=False, allow_unicode=True))


def demo_launch_command(settings, params_path, transport_path=None):
    """The same ros2 launch command used by the normal demo GELLO alias."""
    expected_prefix = shlex.quote(settings['connection']['driver_prefix'])
    launch = shlex.join(['ros2', 'launch', 'gello_driver', 'gello.launch.py',
                         'params_file:='+str(params_path)])
    return '\n'.join([
        'set -e',
        'init',
        'export ROS_LOG_DIR='+shlex.quote(str(Path(params_path).parent/'ros_logs')),
        'export FRANKA_LAB_SOURCE_HEALTH='+('1' if settings.get('diagnostics',{}).get('enabled',False) else '0'),
        *(['export PYTHONPATH='+shlex.quote(str(transport_path))+':"${PYTHONPATH:-}"']
          if transport_path is not None else []),
        'export ROS_DOMAIN_ID='+str(settings['verification']['ros_domain_id']),
        '_gello_prefix="$(ros2 pkg prefix gello_driver)"',
        '[ "$_gello_prefix" = '+expected_prefix+' ] || { echo "ERROR: wrong demo GELLO package"; exit 2; }',
        'exec '+launch,
    ])


def run(settings, result):
    if result.get('parameter_semantics') != 'demo_gello_fixed_offsets':
        raise ValueError('Installed demo driver requires fixed absolute offsets, not snap/user trim')
    check_demo_driver(result, demo_driver_info(settings))
    legacy = load_legacy(settings)
    base_path = Path(settings['connection']['config'])
    params = legacy._load_params(base_path)
    if params['joint_signs'] != result['joint_signs']:
        raise ValueError('GELLO signs changed since calibration')
    port = Path(params['port']).resolve(strict=True)
    reject_running_driver(port)
    ids = list(params['joint_ids'])
    if params.get('gripper_id', -1) >= 0:
        ids.append(params['gripper_id'])

    runtime_result = result
    alignment = settings.get('startup_turn_alignment', {})
    hold = settings.get('gello_arm_hold')
    j2_home_hold = isinstance(hold, dict) and 'home_rad' in hold
    if alignment.get('enabled', False):
        # Check encoder turns with torque off before starting the demo driver.
        print('Support GELLO during the startup turn check. The calibration driver will release torque and read the encoders.', flush=True)
        reader = legacy.DynamixelDriver(ids=ids, port=str(port), baudrate=int(params['baudrate']),
                                        use_fake_fallback=False)
        try:
            if reader.is_fake:
                raise RuntimeError('Real GELLO hardware is required')
            time.sleep(settings['calibration']['settle_s'])
            raw = read_legacy_sample(reader, settings['calibration']['read_timeout_s'])
            runtime_result, report = align_startup_offsets(raw, result, alignment['max_reference_distance_deg'], j2_home_hold=j2_home_hold)
            print('GELLO_STARTUP_ALIGNMENT='+json.dumps(report), flush=True)
            print('Startup turn corrections J1..J7: '+str(report['encoder_turn_shifts'])+
                  ' (saved calibration unchanged)', flush=True)
        finally:
            reader.close()

    child = None

    def interrupted(*args):
        raise KeyboardInterrupt

    for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, interrupted)
    with tempfile.TemporaryDirectory(prefix='franka_lab_gello_') as temporary:
        config = Path(temporary)/'gello_params.yaml'
        private_params(base_path, config, runtime_result)
        profile=joint_profile(settings)
        transport_path=Path(temporary)/'joint_transport'
        # Materialize the hook here, but enable it only AFTER the interactive
        # shell's init has finished selecting the ROS/Python environment.
        discrete = settings.get('gripper_signal', {}).get('enabled', False)
        transport_environment(profile,transport_path,
            gripper=settings.get('gripper_signal'), gripper_source=settings.get('_gripper_signal_source'),
            arm_hold_enabled=settings.get('gello_arm_hold', True), arm_hold_source=settings.get('_arm_hold_source'))
        needs_hook = profile=='best_effort' or discrete or settings.get('gello_arm_hold', True) is not True
        command = demo_launch_command(settings, config,transport_path if needs_hook else None)
        try:
            print('Using unchanged installed demo driver: ros2 launch gello_driver gello.launch.py', flush=True)
            print('GELLO joint QoS: '+profile+(' / depth 1' if profile=='best_effort' else ' / depth 10'),flush=True)
            print('Private offsets stay fixed after startup; no auto snap or per-frame angle folding.', flush=True)
            child = subprocess.Popen(['/bin/bash', '+m', '-ic', command],
                                     stdin=subprocess.DEVNULL, start_new_session=True)
            while child.poll() is None:
                time.sleep(.1)
            raise RuntimeError('Installed GELLO launch exited (code %s)' % child.returncode)
        except KeyboardInterrupt:
            return 0
        finally:
            for sig in (signal.SIGHUP, signal.SIGINT, signal.SIGTERM):
                signal.signal(sig, signal.SIG_IGN)
            if child is not None:
                stop_group(child)
                deadline = time.monotonic()+5
                while True:
                    try:
                        reject_running_driver(port)
                        break
                    except RuntimeError:
                        if time.monotonic() >= deadline:
                            raise
                        time.sleep(.1)
                releaser = legacy.DynamixelDriver(ids=ids, port=str(port), baudrate=int(params['baudrate']),
                                                 use_fake_fallback=False)
                releaser.close()
                print('GELLO_DRIVER_STOPPED_TORQUE_OFF', flush=True)


def main(settings, result):
    try:
        return run(settings, result)
    except Exception as exc:
        print('ERROR: installed demo GELLO driver:', str(exc), flush=True)
        return 2
