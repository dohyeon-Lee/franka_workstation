"""Thin wrapper around the existing GELLO calibration script and driver.

No new encoder reader, snap implementation, or shared YAML writer is used.
The workstation saves absolute offsets privately and launches the installed demo node.
"""
from datetime import datetime, timezone
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time

from calibration_math import home_offsets, validate


def reject_running_driver(port):
    for process in Path('/proc').iterdir():
        if not process.name.isdigit() or int(process.name)==os.getpid():
            continue
        try:
            args=process.joinpath('cmdline').read_bytes().split(b'\0')
        except (FileNotFoundError,PermissionError,ProcessLookupError):
            continue
        if any(Path(os.fsdecode(a)).name in ('gello_node','gello_node.py') for a in args if a):
            raise RuntimeError('GELLO driver is running. Stop its launch terminal first')
    if shutil.which('fuser') is None:
        raise RuntimeError('fuser is required to check serial port ownership')
    state=subprocess.run(['fuser',str(port)],capture_output=True)
    if state.returncode==0:
        raise RuntimeError('Serial port is in use. Stop the other driver first')
    if state.returncode!=1:
        raise RuntimeError('Could not check serial port ownership')


def load_legacy(settings):
    path=Path(settings['connection']['calibration_script']).resolve(strict=True)
    spec=importlib.util.spec_from_file_location('franka_lab_existing_calibrate_offsets',path)
    module=importlib.util.module_from_spec(spec)
    sys.modules[spec.name]=module
    spec.loader.exec_module(module)
    for name in ('DynamixelDriver','_load_params','_snap_offsets_deg'):
        if not hasattr(module,name):
            raise RuntimeError('Existing calibration script lacks '+name)
    return module


def demo_driver_info(settings):
    """Resolve the package used by the unchanged demo launch command."""
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    prefix = Path(get_package_prefix('gello_driver')).resolve(strict=True)
    expected = Path(settings['connection']['driver_prefix']).resolve(strict=True)
    if prefix != expected:
        raise RuntimeError('Active gello_driver package differs from the configured demo package')
    modules = list(prefix.glob('lib/python*/site-packages/gello_driver/gello_node.py'))
    if len(modules) != 1:
        raise RuntimeError('Cannot uniquely locate the installed demo GELLO node')
    launch = Path(get_package_share_directory('gello_driver'))/'launch/gello.launch.py'
    entry = prefix/'lib/gello_driver/gello_node'
    info = {'package_prefix': str(prefix)}
    for key, path in [('module', modules[0]), ('launch', launch), ('entrypoint', entry)]:
        info[key] = {'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
    return info


def source_info(settings):
    path = Path(settings['connection']['calibration_script']).resolve(strict=True)
    return {'calibration_script': {'path': str(path), 'sha256': hashlib.sha256(path.read_bytes()).hexdigest()},
            'demo_driver': demo_driver_info(settings)}


def read_legacy_sample(driver, timeout_s):
    # Original get_joints() waits for the existing background GroupSyncRead.
    # Bound that wait, without returning cached substitutes or fake hardware.
    def expired(*args):
        raise TimeoutError('Existing GELLO driver did not provide a sample in time')
    previous=signal.signal(signal.SIGALRM,expired)
    signal.setitimer(signal.ITIMER_REAL,timeout_s)
    try:
        return driver.get_joints()
    finally:
        signal.setitimer(signal.ITIMER_REAL,0)
        signal.signal(signal.SIGALRM,previous)


def run(settings,mode):
    import numpy as np
    cfg=settings['calibration']
    validate(cfg)
    legacy=load_legacy(settings)
    path=Path(settings['connection']['config']).resolve(strict=True)
    params=legacy._load_params(path)
    if params['joint_ids']!=cfg['expected_joint_ids'] or params['joint_signs']!=cfg['expected_joint_signs']:
        raise ValueError('Existing YAML IDs/signs differ from config.yaml')
    if params.get('use_fake_driver',False):
        raise ValueError('Existing YAML uses a fake driver')
    port=Path(params['port']).resolve(strict=True)
    sources=source_info(settings)
    print('Existing calibration:',sources['calibration_script']['path'],flush=True)
    print('Installed demo driver:',sources['demo_driver']['module']['path'],flush=True)
    print('Base YAML (unchanged):',path,flush=True)
    result={'mode':mode,'created_at':datetime.now(timezone.utc).isoformat(),
            'remote_config':str(path),'source_files':sources,'applied':False,
            'joint_signs':params['joint_signs'],'reference_joints_rad':cfg['reference_joints_rad']}
    if mode=='check':
        print('Existing script/dependencies checked. No serial connection or motor commands.',flush=True)
        return result
    reject_running_driver(port)
    if not os.access(port,os.R_OK|os.W_OK):
        raise PermissionError('Serial device requires read/write permission')
    if mode=='preflight':
        print('GELLO ready. No serial connection or motor commands.',flush=True)
        return result
    ids=list(params['joint_ids'])
    if params.get('gripper_id',-1)>=0:
        ids.append(params['gripper_id'])
    print('Support GELLO. Press Enter to release torque using the existing driver.',flush=True)
    print('GELLO_CALIBRATION_INPUT=release_torque',flush=True)
    input()
    driver=legacy.DynamixelDriver(ids=ids,port=str(port),baudrate=int(params['baudrate']),use_fake_fallback=False)
    try:
        if driver.is_fake:
            raise RuntimeError('Real GELLO hardware is required')
        print('Align GELLO with the Franka HOME pose, then press Enter.',flush=True)
        print('GELLO_CALIBRATION_INPUT=sample_pose',flush=True)
        input()
        time.sleep(cfg['settle_s'])
        raw=np.asarray(read_legacy_sample(driver,cfg['read_timeout_s'])[:len(params['joint_ids'])],float)
        baseline=legacy._snap_offsets_deg(raw,cfg['snap_deg'])
        result.update(home_offsets(raw,baseline,params['joint_signs'],cfg['reference_joints_rad']))
        result['calibration_ready']=True
        print('Legacy snap offsets (deg):',baseline.tolist(),flush=True)
        print('HOME correction (deg):',result['home_corrections_deg'],flush=True)
        print('Fixed joint offsets (deg):',result['joint_offsets_deg'],flush=True)
    finally:
        driver.close()
    print('Calibration complete. Saving personal offsets on the workstation. The shared YAML is unchanged.',flush=True)
    return result


def main(settings,mode):
    try:
        print('GELLO_CALIBRATION_RESULT='+json.dumps(run(settings,mode),allow_nan=False),flush=True)
        return 0
    except KeyboardInterrupt:
        print('Stopped.',flush=True)
        return 130
    except Exception as exc:
        print('ERROR:',str(exc),flush=True)
        return 2
