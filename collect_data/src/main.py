#!/usr/bin/env python3
"""One terminal for the existing GELLO/record/collector pipeline.

The collector source is copied to the run folder. Its entry point selects spawn
for encoder workers instead of forking ROS/PyAV thread state. Recording, codec,
schema use the existing implementations. Configured tail trimming happens
before the original serializer receives the retained episode steps.
"""
import argparse
from copy import deepcopy
from datetime import datetime
import fcntl
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import yaml
from console import CollectorConsole
from gripper_signal import validate_config as validate_gripper_signal
from gello_arm_hold import validate_config as validate_arm_hold
from connection_status import session_failure

ROOT = Path(__file__).resolve().parents[1]
PRIVATE_ROOT = ROOT.parent


def gello_modules():
    sys.path.insert(0, str(PRIVATE_ROOT/'gello_cali/src'))
    # Use a distinct module name: this launcher's own file is also main.py.
    name = 'franka_lab_gello_workflow'
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, PRIVATE_ROOT/'gello_cali/src/main.py')
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module
        spec.loader.exec_module(module)
    import verification
    return sys.modules[name], verification


def write_json(path, value):
    path = Path(path)
    temporary = path.with_suffix('.tmp')
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2)+'\n')
    os.replace(temporary, path)


def load_config(path):
    path = Path(path).resolve()
    cfg = yaml.safe_load(path.read_text())
    validate_gripper_signal(cfg.get('gripper_signal', {}))
    validate_arm_hold(cfg.get('gello_arm_hold', True))
    pipeline = cfg['pipeline']
    camera_fps = pipeline.setdefault('camera_fps', 60)
    if type(camera_fps) is not int or camera_fps not in (15, 30, 60):
        raise ValueError('pipeline.camera_fps must be 15, 30, or 60 for HD720')
    for key in ('gello_config', 'collector_source', 'collector_config', 'session_root'):
        value = Path(pipeline[key]).expanduser()
        pipeline[key] = str((path.parent/value).resolve())
        if not Path(pipeline[key]).is_relative_to(PRIVATE_ROOT.resolve()):
            raise ValueError('pipeline.'+key+' must stay inside the workstation repository')
    for key in ('gello_config', 'collector_source', 'collector_config'):
        if not Path(pipeline[key]).is_file():
            raise FileNotFoundError(pipeline[key])
    timeout = pipeline['startup_timeout_s']
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('Invalid pipeline.startup_timeout_s')
    encoding=cfg.get('encoding',{})
    if type(encoding.get('parallel_video_encoding',True)) is not bool:
        raise ValueError('encoding.parallel_video_encoding must be a YAML boolean')
    if encoding.get('process_start_method','spawn')!='spawn':
        raise ValueError('encoding.process_start_method must be spawn to avoid inherited ROS/PyAV locks')
    saving=cfg.get('saving',{})
    if saving.get('wrist_camera_error_outcome','failure') not in ('success','failure'):
        raise ValueError('saving.wrist_camera_error_outcome must be success or failure')
    tail=saving.get('trim_tail_s',0.)
    if isinstance(tail,bool) or not isinstance(tail,(int,float)) or not math.isfinite(tail) or tail<0:
        raise ValueError('saving.trim_tail_s must be a finite nonnegative number')
    if type(saving.get('enabled',True)) is not bool:
        raise ValueError('saving.enabled must be a YAML boolean')
    if type(saving.get('max_pending_episodes',3)) is not int or not 1<=saving.get('max_pending_episodes',3)<=8:
        raise ValueError('saving.max_pending_episodes must be between 1 and 8')
    if type(saving.get('worker_nice',10)) is not int or not 0<=saving.get('worker_nice',10)<=19:
        raise ValueError('saving.worker_nice must be between 0 and 19')
    ui = cfg.get('ui', {'enabled':False})
    if type(ui['enabled']) is not bool:
        raise ValueError('ui.enabled must be a YAML boolean')
    ui.setdefault('python', sys.executable)
    if ui['enabled'] and (not Path(ui['python']).is_absolute() or not Path(ui['python']).is_file()):
        raise ValueError('ui.python must point to an existing absolute Python path')
    if ui['enabled'] and (not math.isfinite(ui['refresh_hz']) or not 1 <= ui['refresh_hz'] <= 30):
        raise ValueError('ui.refresh_hz must be between 1 and 30')
    overlay=ui.get('eef_overlay',{'enabled':False})
    if type(overlay['enabled']) is not bool:
        raise ValueError('ui.eef_overlay.enabled must be a YAML boolean')
    if cfg['collector'].get('record_camera_extrinsics', True) is False:
        overlay['enabled'] = False
    if overlay['enabled']:
        value=(path.parent/Path(overlay['eval_config'])).resolve()
        if not value.is_relative_to(PRIVATE_ROOT.resolve()) or not value.is_file():
            raise ValueError('ui.eef_overlay.eval_config must be an existing workstation configuration')
        overlay['eval_config']=str(value)
    original = yaml.safe_load(Path(pipeline['collector_config']).read_text())
    params = original['lerobot_dataset_collector']['ros__parameters']
    if set(cfg['collector'])-set(params):
        raise ValueError('Unknown collector setting: '+str(set(cfg['collector'])-set(params)))
    # The original recorder consumes these parameters; do not change their types.
    for key, value in cfg['collector'].items():
        if type(value) is not type(params[key]):
            raise ValueError('collector.'+key+' must use the same type as the existing YAML')
    cfg['collector'].setdefault('dataset_root', str(PRIVATE_ROOT/'datasets'))
    dataset = Path(cfg['collector']['dataset_root']).expanduser()
    cfg['collector']['dataset_root'] = str((path.parent / dataset).resolve())
    return cfg


def collector_source_bytes(cfg):
    original=Path(cfg['pipeline']['collector_source']).read_bytes()
    entry=b'if __name__ == "__main__":\n    main()'
    lines=['if __name__ == "__main__":','    import multiprocessing',
           '    multiprocessing.set_start_method("spawn", force=True)',
           '    import sys', '    sys.path.insert(0, '+repr(str(ROOT/'src'))+')',
           '    from stats_compat import install', '    install()',
           '    from outcome_storage import split_collector_class',
           '    LeRobotDatasetCollectorNode = split_collector_class(LeRobotDatasetCollectorNode)']
    if cfg.get('saving',{}).get('enabled',True):
        lines.extend(['    from save_queue import queued_collector_class',
            '    LeRobotDatasetCollectorNode = queued_collector_class(LeRobotDatasetCollectorNode,',
            '        Path(__file__).resolve().parents[2]/"pending_saves", '+
                repr(cfg.get('saving',{}).get('max_pending_episodes',3))+', '+
                repr(cfg.get('saving',{}).get('worker_nice',10))+')'])
    lines.extend(['    from episode_trimming import trim_collector_class',
        '    LeRobotDatasetCollectorNode = trim_collector_class(LeRobotDatasetCollectorNode, '+repr(cfg.get('saving',{}).get('trim_tail_s',0.))+')',
        '    import yaml', '    from episode_flow import episode_collector_class',
        '    settings = yaml.safe_load(Path('+repr(cfg['pipeline']['gello_config'])+').read_text())',
        '    LeRobotDatasetCollectorNode = episode_collector_class(LeRobotDatasetCollectorNode, settings,',
        '        Path(__file__).resolve().parents[2], wrist_camera_error_outcome='+repr(cfg.get('saving',{}).get('wrist_camera_error_outcome','failure'))+')', '    main()'])
    if cfg.get('saving',{}).get('enabled',True):
        lines.extend(['    writer = getattr(LeRobotDatasetCollectorNode, "_last_writer", None)',
                      '    if writer is not None and writer.snapshot()["failed"]:',
                      '        raise RuntimeError("Some episodes failed to save; raw episodes were retained in pending_saves.")'])
    spawn='\n'.join(lines).encode()
    if original.count(entry)!=1:
        raise ValueError('Existing collector entry point changed; refusing to guess spawn patch')
    runtime=original.replace(entry,spawn,1)
    shutdown=b'    finally:\n        if node.recording:'
    if runtime.count(shutdown)!=1:
        raise ValueError('Collector shutdown entry changed; refusing to guess episode cleanup')
    runtime=runtime.replace(shutdown,b'    finally:\n        node.stop_collection()\n        if node.recording:',1)
    # Remove only the post-finalization upload/reload block in our session copy.
    # Keep the original collector source and all local save/finalize code intact.
    upload_start=b'        if dataset is None and node.lerobot_root.exists():\n'
    upload_end=b'\n\nif __name__ == "__main__":'
    if runtime.count(upload_start)!=1 or runtime.count(upload_end)!=1:
        raise ValueError('Collector upload section changed; refusing to guess local-only shutdown')
    start=runtime.index(upload_start)
    end=runtime.index(upload_end,start)
    runtime=runtime[:start]+runtime[end:]
    if not cfg.get('encoding',{}).get('parallel_video_encoding',True):
        old=b'self.lerobot_dataset.save_episode()'
        if runtime.count(old)!=1:
            raise ValueError('Existing collector save_episode call changed')
        runtime=runtime.replace(old,b'self.lerobot_dataset.save_episode(parallel_encoding=False)',1)
    return runtime


def prepare_collector(cfg, session):
    source = Path(cfg['pipeline']['collector_source'])
    original = yaml.safe_load(Path(cfg['pipeline']['collector_config']).read_text())
    merged = deepcopy(original)
    merged['lerobot_dataset_collector']['ros__parameters'].update(cfg['collector'])
    # _default_config_path() uses source.parents[1]/config. Preserve that layout
    # so the unmodified code chooses our settings instead of appending the old
    # params-file after CLI overrides and undoing them.
    target = session/'collector/src'/source.name
    target.parent.mkdir(parents=True)
    target.write_bytes(collector_source_bytes(cfg))
    config = session/'collector/config/lerobot_dataset_collector.yaml'
    config.parent.mkdir(parents=True)
    config.write_text(yaml.safe_dump(merged, allow_unicode=True, sort_keys=False))
    write_json(session/'collector_manifest.json', {
        'original_source': str(source), 'runtime_source': str(target),
        'sha256': hashlib.sha256(source.read_bytes()).hexdigest(),
        'runtime_sha256': hashlib.sha256(target.read_bytes()).hexdigest(),
        'parallel_video_encoding':cfg.get('encoding',{}).get('parallel_video_encoding',True),
        'process_start_method':cfg.get('encoding',{}).get('process_start_method','spawn'),
        'saving_queue':cfg.get('saving',{'enabled':True,'max_pending_episodes':3}),
        'local_only':True,
        'storage_layout':'success/lerobot and failure/lerobot',
        'gripper_signal':cfg.get('gripper_signal', {'enabled':False}),
        'gello_arm_hold':cfg.get('gello_arm_hold', True),
        'gello_joint_profile':yaml.safe_load(Path(cfg['pipeline']['gello_config']).read_text()).get(
            'transport',{}).get('joint_profile','reliable'),
        'original_config': cfg['pipeline']['collector_config'], 'runtime_config': str(config),
        'collector_parameters': merged['lerobot_dataset_collector']['ros__parameters']})
    return target


def worker(config_path, session):
    cfg = load_config(config_path)
    os.environ['FRANKA_ZED_CAPTURE_FPS'] = str(cfg['pipeline']['camera_fps'])
    workflow, verification = gello_modules()
    workflow.ensure_motion_allowed()
    settings = workflow.load_settings(cfg['pipeline']['gello_config'])
    settings['gripper_signal'] = deepcopy(cfg.get('gripper_signal', {'enabled':False}))
    settings['gello_arm_hold'] = cfg.get('gello_arm_hold', True)
    from episode_flow import require_backend
    require_backend(settings)
    settings['verification']['collection_managed']=True
    settings['output_root'] = str(session/'teleop')
    last_state = [None]
    def status(state):
        last_state[0] = state
        write_json(session/'status.json', {'following': state.enabled,
            'blocked': state.blocked_start, 'j2_pending': state.j2_pending,
            'j2_confirmed': state.j2_confirmed,
            'j2_home_deg': math.degrees(settings['calibration']['reference_joints_rad'][1]) if state.j2_pending else None,
            'j2_deg': math.degrees(state.latest['GELLO'][0][1]) if state.j2_pending else None,
            'aligned': state.fresh() and max(abs(x) for x in state.joint_difference()) <= settings['verification']['max_start_joint_error_rad'],
            'display': state.display(), 'wall_ns': time.time_ns(),
            'collection':json.loads((session/'episode_flow.json').read_text()) if (session/'episode_flow.json').exists() else {}})
    def ready(result, state):
        status(state)
        write_json(session/'ready.json', {'teleop_session': result['_session_directory']})
    def verify(settings, result):
        return verification.run_verification(settings, result, on_ready=ready, on_status=status)
    # Exactly the existing saved-offset verification workflow: preflight, HOME,
    # startup turn recovery, original GELLO launch and original record node.
    try:
        workflow.run_workflow(settings, 'verify', verifier=verify)
    finally:
        if last_state[0] is not None:
            status(last_state[0])


def stop_process(process, timeout=40):
    if process is None or process.poll() is not None:
        return
    try:
        os.killpg(process.pid, signal.SIGINT)
    except ProcessLookupError:
        return
    try:
        process.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait(timeout=3)


def show_failure(log_path):
    if log_path.exists():
        print('\n'+''.join(log_path.read_text(errors='replace').splitlines(keepends=True)[-18:]), flush=True)


def finish_collector(console, process, local_only=False):
    # Enter releases the collector's input() thread and lets its own ROS
    # context shut down once. SIGINT first would shut ROS down underneath it.
    if console is None or process is None or process.poll() is not None:
        stop_process(process, timeout=120)
        return
    console.request_finish(local_only=local_only)
    # A long episode can legitimately take more than two minutes to encode.
    # Never kill a writer just because this wall-clock deadline was reached.
    process.wait()


def wait_collection_stop(session,console,collector,local_only=False):
    if collector is None or collector.poll() is not None or console is None:return
    console.request_finish(local_only=local_only)
    deadline=time.monotonic()+6
    while time.monotonic()<deadline and collector.poll() is None:
        if (session/'collection_stopped.json').exists():return
        time.sleep(0.05)


def report_controller_stop(session):
    """Called only after stopping teleop. Diagnostics must never block cleanup."""
    path = session/'controller_stop.json'
    try:
        if path.exists() or not (session/'episode_flow.json').exists():
            return
        error = json.loads((session/'episode_flow.json').read_text()).get('error')
        if not error or 'USB disconnected' in error or 'GELLO joint updates stopped' in error:
            return
        from controller_diagnosis import diagnose
        report = diagnose(session)
        if report:
            write_json(path, report)
            print(report['error'], 'Source:', report['source'], flush=True)
    except Exception as exc:
        print('Controller diagnosis unavailable:', type(exc).__name__, flush=True)


def check_camera_mode(params):
    """Reject incompatible outcome datasets before starting teleoperation."""
    root = Path(params['dataset_root']) / params['dataset_name']
    calibrated = params.get('record_camera_extrinsics', True)
    for outcome in ('success', 'failure'):
        info = root / outcome / 'lerobot/meta/info.json'
        if info.is_file():
            features = json.loads(info.read_text())['features']
            has_extrinsics = any(k.startswith('observation.camera_extrinsics.') for k in features)
            if has_extrinsics != calibrated or 'observation.recording_timestamp' not in features:
                raise ValueError(f'Incompatible camera metadata in {info}. Choose a new dataset_name.')


def run(config_path):
    cfg = load_config(config_path)
    # Do not allow two copies of this launcher to write the same collector.
    lock = (PRIVATE_ROOT/'.cache/collect_data.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        raise RuntimeError('Collection already running.')
    # Hold the same collection/upload lock while choosing or moving datasets.
    # No session, log cleanup, or hardware startup occurs on cancellation.
    try:
        if cfg.get('ui', {}).get('enabled', False):
            from dataset_picker import choose_dataset
            selected = choose_dataset(cfg['collector'], check_camera_mode,
                                      PRIVATE_ROOT/'.cache/collection_last_folder')
            if selected is None:
                lock.close()
                return 0
            cfg['collector'] = selected
        if not all(cfg['collector'].get(k) for k in ('dataset_name','language_instruction')):
            raise ValueError('Select a folder and instruction in the UI or supply both in a headless config.')
        check_camera_mode(cfg['collector'])
    except BaseException:
        lock.close()
        raise
    session = Path(cfg['pipeline']['session_root'])/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    teleop = collector = ui = console = ui_log = None
    failure = None
    interrupted = [False]
    previous = {}
    def interrupt(*_):
        interrupted[0] = True
    try:
        session.mkdir(parents=True)
        from log_cleanup import remove_logs
        remove_logs(cfg['pipeline']['session_root'], keep=session)
        os.environ['ROS_LOG_DIR']=str(session/'ros_logs')
        (session/'config.yaml').write_text(yaml.safe_dump(cfg, allow_unicode=True, sort_keys=False))
        from repair_stats import repair_if_needed
        dataset_base=Path(cfg['collector']['dataset_root'])/cfg['collector']['dataset_name']
        dataset_root=dataset_base/'lerobot'
        if (dataset_root/'meta/info.json').exists():
            raise RuntimeError('Split existing mixed data into success and failure datasets first.')
        for outcome in ('success','failure'):
            repaired=repair_if_needed(dataset_base/outcome/'lerobot',session/'recovery'/outcome,apply=True)
            if repaired.get('applied'):
                print(outcome+' recovered dataset statistics  '+str(repaired),flush=True)
        from collection_history import dataset_totals
        totals=dataset_totals(dataset_root)
        if totals['unknown']:
            raise RuntimeError('%d episodes have incomplete metadata. '
                               'Repair existing data before resuming collection.'%totals['unknown'])
        write_json(session/'dataset_totals.json', totals)
        target = prepare_collector(cfg, session)
        from connection_status import write_wrist_camera_outcome
        write_wrist_camera_outcome(session,cfg.get('saving',{}).get('wrist_camera_error_outcome','failure'))
        write_json(session/'ui_state.json', {'phase':'preparing'})
        if cfg.get('ui',{}).get('enabled',False):
            ui_log = (session/'ui.log').open('w')
            ui = subprocess.Popen([cfg['ui']['python'], '-B', '-u', str(ROOT/'src/ui.py'), '--session', str(session)],
                stdin=subprocess.DEVNULL, stdout=ui_log, stderr=subprocess.STDOUT, start_new_session=True)
        print('Collection session  '+str(session), flush=True)
        print('Keep the NUC server running. Preparing HOME and GELLO connection. Support GELLO near HOME.', flush=True)
        print('Session log  '+str(session/'teleop.log'), flush=True)
        for sig in (signal.SIGINT, signal.SIGTERM):
            previous[sig] = signal.signal(sig, interrupt)
        with (session/'teleop.log').open('w') as log:
            teleop = subprocess.Popen([sys.executable, '-B', '-u', str(Path(__file__).resolve()),
                '--config', str(session/'config.yaml'), '--worker', str(session)],
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+cfg['pipeline']['startup_timeout_s']
            while not (session/'ready.json').exists():
                if interrupted[0]:
                    return 130
                if (session/'ui_exit.request').exists():
                    return 0
                if teleop.poll() is not None:
                    show_failure(session/'teleop.log')
                    raise RuntimeError('Robot/GELLO setup failed. See '+str(session/'teleop.log'))
                if time.monotonic() >= deadline:
                    raise TimeoutError('Collection setup timed out. See '+str(session/'teleop.log'))
                time.sleep(.1)
            print('Connected. Following is OFF.', flush=True)
            print(json.loads((session/'status.json').read_text())['display'], flush=True)
            print('Record starts following and recording. Press again to finish as failure. Success and Fail save the result, stop following and return HOME.', flush=True)
            print('Exit via the UI or Enter to finish pending local saves. No upload prompt.', flush=True)
            collector = subprocess.Popen([sys.executable, '-B', '-u', str(target)],
                stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                text=True, bufsize=1, start_new_session=True)
            console = CollectorConsole(collector, session/'collector.log')
            console.start()
            write_json(session/'ui_state.json', {'phase':'collector_starting'})
            last_status = None
            finishing = ui_warned = collector_ready = False
            while collector.poll() is None:
                if interrupted[0]:
                    break
                if (session/'ui_exit.request').exists():
                    console.request_finish(local_only=True)
                if not collector_ready and console.ready.is_set():
                    collector_ready = True
                    if not finishing:
                        write_json(session/'ui_state.json', {'phase':'running'})
                if console.finish_requested.is_set() and not finishing:
                    finishing = True
                    write_json(session/'ui_state.json', {'phase':'finalizing'})
                    wait_collection_stop(session,console,collector,local_only=console.local_only)
                    stop_process(teleop, timeout=90)
                    report_controller_stop(session)
                if not finishing and teleop.poll() is not None:
                    show_failure(session/'teleop.log')
                    raise RuntimeError(session_failure(session))
                if ui is not None and ui.poll() is not None and not ui_warned:
                    ui_warned = True
                    print('Camera UI closed. Press Enter in the terminal to exit. See '+str(session/'ui.log'),flush=True)
                status = json.loads((session/'status.json').read_text())
                key = (status['following'], status.get('j2_pending'), status['blocked'], status['aligned'] if status['blocked'] else None)
                if key != last_status:
                    print('\n'+status['display'], flush=True)
                    last_status = key
                time.sleep(.1)
            if not interrupted[0] and collector.returncode:
                failure = 'Collector stopped with an error. Check collector.log.'
            return 130 if interrupted[0] else collector.returncode
    except BaseException as exc:
        failure = str(exc)
        raise
    finally:
        # Stop command forwarding before interrupting/finalizing the collector.
        # The existing verifier owns following OFF, measured hold and torque OFF.
        if session.is_dir():
            write_json(session/'ui_state.json', {'phase':'finalizing'})
        try:
            wait_collection_stop(session,console,collector,local_only=bool(failure or interrupted[0]))
            if teleop is not None and teleop.poll() is None:
                print('\nStopping following and GELLO. Waiting for pending saves.', flush=True)
            stop_process(teleop, timeout=90)
            report_controller_stop(session)
        finally:
            try:
                # Allow the existing recorder to finish an in-flight video save.
                finish_collector(console,collector,local_only=bool(failure or interrupted[0]))
            finally:
                if console is not None:
                    console.close()
                if session.is_dir():
                    write_json(session/'exit.json', {'interrupted': interrupted[0],
                        'teleop_returncode': None if teleop is None else teleop.poll(),
                        'collector_returncode': None if collector is None else collector.poll()})
                    write_json(session/'ui_state.json', {'phase':'error' if failure else 'closed','error':failure})
                if ui is not None and failure is None and ui.poll() is None:
                    try:
                        ui.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        stop_process(ui, timeout=2)
                if ui_log is not None:
                    ui_log.close()
                for sig, handler in previous.items():
                    signal.signal(sig, handler)
                lock.close()


def main():
    parser = argparse.ArgumentParser(description='Launch the unchanged DROID demo collection pipeline')
    parser.add_argument('--config', default=str(ROOT/'config.yaml'))
    parser.add_argument('--worker', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('command', nargs='?', choices=('run', 'local-check', 'test'), default='run')
    args = parser.parse_args()
    if args.command == 'test':
        import unittest
        suite = unittest.defaultTestLoader.discover(str(ROOT/'src/tests'))
        return 0 if unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful() else 1
    if args.command == 'local-check':
        cfg = load_config(args.config)
        workflow, _ = gello_modules()
        workflow.load_settings(cfg['pipeline']['gello_config'])
        print('Configuration OK. No SSH, camera or robot connections.')
        return 0
    if args.worker is not None:
        worker(args.config, args.worker)
        return 0
    return run(args.config)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(130)
    except Exception as exc:
        print('ERROR:', exc, file=sys.stderr)
        sys.exit(2)
