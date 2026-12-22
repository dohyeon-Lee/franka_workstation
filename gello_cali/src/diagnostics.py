"""Independent, subscription-only teleop recorder with a read-only NUC sampler."""
import argparse
from collections import Counter
import hashlib
import json
import math
import os
from pathlib import Path
import re
import shlex
import select
import signal
import subprocess
import sys
import threading
import time

ROOT = Path(__file__).resolve().parents[1]
PRIVATE_ROOT = ROOT.parent


def validate_diagnostics(cfg):
    if type(cfg['enabled']) is not bool:
        raise ValueError('diagnostics.enabled must be a YAML boolean')
    if not re.fullmatch(r'[A-Za-z_][A-Za-z_0-9]*', cfg['nuc_ssh_alias']):
        raise ValueError('diagnostics.nuc_ssh_alias must be a shell alias name')
    if not Path(cfg['nuc_python']).is_absolute():
        raise ValueError('diagnostics.nuc_python must be an absolute path')
    for key in ('nuc_state_hz', 'nuc_rpc_timeout_s', 'nuc_log_interval_s'):
        if not math.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError('Invalid diagnostics.'+key)


class Journal:
    """Each received sample is appended immediately, outside the control process."""
    def __init__(self, path):
        self.file = Path(path).open('a', buffering=1)
        self.counts = Counter()

    def write(self, kind, **data):
        record = dict(kind=kind, wall_ns=time.time_ns(), monotonic_ns=time.monotonic_ns(), **data)
        # Preserve invalid numeric input as a visible string, never silently drop
        # the sample or produce nonstandard NaN JSON.
        def finite(value):
            if isinstance(value, float) and not math.isfinite(value):
                return repr(value)
            if isinstance(value, (list, tuple)):
                return [finite(v) for v in value]
            if isinstance(value, dict):
                return {k: finite(v) for k, v in value.items()}
            return value
        self.file.write(json.dumps(finite(record), ensure_ascii=False, allow_nan=False)+'\n')
        self.counts[kind] += 1

    def close(self):
        self.file.flush()
        os.fsync(self.file.fileno())
        self.file.close()


def nuc_arguments(cfg):
    code = (ROOT/'src/nuc_diagnostics.py').read_text()
    program = code + '\nmain(' + repr(cfg) + ')\n'
    remote = shlex.join([cfg['nuc_python'], '-B', '-u', '-c', program])
    wrapper = PRIVATE_ROOT / '_support/bin' / cfg['nuc_ssh_alias']
    return ['/bin/bash', '+m', '-c', shlex.quote(str(wrapper))+
            ' -T -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=2 -- '+shlex.quote(remote)]


def stop_child(child):
    if child.poll() is None:
        try:
            os.killpg(child.pid, signal.SIGTERM)
        except ProcessLookupError:
            return
        try:
            child.wait(timeout=3)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            child.wait(timeout=2)


def monitor_nuc(cfg, folder, stop):
    journal = Journal(folder/'nuc.jsonl')
    child = None
    counts = Counter()
    try:
        with (folder/'nuc_ssh.log').open('a') as errors:
            while not stop.is_set():
                journal.write('connection_start')
                child = subprocess.Popen(nuc_arguments(cfg), stdin=subprocess.DEVNULL,
                    stdout=subprocess.PIPE, stderr=errors, bufsize=0, start_new_session=True)
                buffer = b''
                while not stop.is_set():
                    ready, _, _ = select.select([child.stdout], [], [], .1)
                    if not ready:
                        continue
                    block = os.read(child.stdout.fileno(), 65536)
                    if not block:
                        break
                    buffer += block
                    while b'\n' in buffer:
                        line, buffer = buffer.split(b'\n', 1)
                        try:
                            remote = json.loads(line)
                        except ValueError:
                            journal.write('remote_text', text=line.decode(errors='replace'))
                            continue
                        journal.write('nuc', remote=remote)
                        counts[remote.get('kind', 'unknown')] += 1
                        if remote.get('pipe_full') or remote.get('snapshot_truncated'):
                            counts['incomplete_controller_log'] += 1
                stop_child(child)
                child.stdout.close()
                journal.write('connection_exit', returncode=child.returncode)
                child = None
                if stop.wait(2.):
                    break
    except Exception as exc:
        journal.write('logger_error', error=repr(exc))
    finally:
        if child is not None:
            stop_child(child)
            child.stdout.close()
        journal.close()
        (folder/'nuc_summary.json').write_text(json.dumps(dict(counts), indent=2)+'\n')


class DiagnosticSession:
    """Used only by the calibration/verification supervisor, never the collector."""
    def __init__(self, settings, result):
        self.cfg = settings.get('diagnostics', {})
        self.folder = Path(result['_session_directory'])/'diagnostics'
        self.result = result
        self.child = self.log = None
        self.warned = False

    def __enter__(self):
        if not self.cfg.get('enabled', False):
            return self
        self.folder.mkdir(parents=True, exist_ok=True)
        manifest = {'config': self.cfg, 'calibration': self.result,
                    'note': 'Receive times are not hardware acquisition times. No robot commands are sent.',
                    'files': {}}
        for name in ('droid/ros2/droid_robot_env/droid_robot_env/franka_robot_env_node.py',
                     'droid/ros2/droid_robot_env/config/droid_robot_env.yaml',
                     'droid/ros2/droid_robot_env/config/lerobot_dataset_collector.yaml'):
            path = PRIVATE_ROOT/name
            if path.is_file():
                manifest['files'][name] = {'sha256': hashlib.sha256(path.read_bytes()).hexdigest()}
                if path.suffix == '.yaml':
                    manifest['files'][name]['text'] = path.read_text()
        (self.folder/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
        (self.folder/'config.json').write_text(json.dumps(self.cfg))
        self.log = (self.folder/'logger.log').open('w')
        try:
            self.child = subprocess.Popen([sys.executable, '-B', '-u', str(Path(__file__).resolve()),
                '--folder', str(self.folder)], stdin=subprocess.DEVNULL, stdout=self.log,
                stderr=subprocess.STDOUT, start_new_session=True)
            deadline = time.monotonic()+8.
            while not (self.folder/'ready').exists():
                if self.child.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError('Failed to start the diagnostic logger. See '+str(self.folder/'logger.log'))
                time.sleep(.05)
        except BaseException:
            self.__exit__(*sys.exc_info())
            raise
        print('Automatic diagnostic log: '+str(self.folder), flush=True)
        return self

    def check(self):
        if self.child is not None and self.child.poll() is not None and not self.warned:
            self.warned = True
            print('Diagnostic logger stopped. Control is unchanged. See '+str(self.folder/'logger.log'), flush=True)

    def __exit__(self, exc_type, exc, _traceback):
        if self.child is None:
            return
        try:
            with JournalContext(self.folder/'supervisor.jsonl') as journal:
                journal.write('verification_exit', error=repr(exc) if exc else None)
            # SIGTERM asks the independent logger to flush and stop its SSH only.
            if self.child.poll() is None:
                os.killpg(self.child.pid, signal.SIGTERM)
                try:
                    self.child.wait(timeout=6)
                except subprocess.TimeoutExpired:
                    os.killpg(self.child.pid, signal.SIGKILL)
                    self.child.wait(timeout=2)
            if self.child.returncode:
                print('Check diagnostic logger exit status: '+str(self.folder/'logger.log'), flush=True)
            summary = self.folder/'nuc_summary.json'
            counts = json.loads(summary.read_text()) if summary.is_file() else {}
            if not counts.get('robot_state'):
                print('No NUC state diagnostics recorded. See '+str(self.folder/'nuc.jsonl'), flush=True)
            if counts.get('incomplete_controller_log'):
                print('NUC controller log pipe full or copy truncated. Check nuc.jsonl.', flush=True)
        finally:
            self.log.close()


class JournalContext(Journal):
    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


def message_info(info, name, default=None):
    return info.get(name, default) if isinstance(info, dict) else getattr(info, name, default)


def make_executor(node):
    from rclpy.executors import SingleThreadedExecutor, await_or_execute
    class MetadataExecutor(SingleThreadedExecutor):
        # This workstation's Humble executor discards take_message()[1]. Keep
        # that metadata in our own executor; do not modify installed rclpy.
        def _take_subscription(self, sub):
            with sub.handle:
                return sub.handle.take_message(sub.msg_type, sub.raw)

        async def _execute_subscription(self, sub, taken):
            if taken is not None:
                await await_or_execute(sub.callback, taken[0], taken[1])
    executor = MetadataExecutor()
    executor.add_node(node)
    return executor


def run(folder):
    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from std_msgs.msg import Bool, Float64MultiArray, String
    from rcl_interfaces.msg import Log
    folder = Path(folder)
    cfg = json.loads((folder/'config.json').read_text())
    stopped = threading.Event()
    # The NUC reader has its own thread and pipe; no waits enter ROS callbacks.
    worker = threading.Thread(target=monitor_nuc, args=(cfg, folder, stopped), daemon=True)
    journal = Journal(folder/'topics.jsonl')
    received = {}
    node = executor = None
    def stop(*_):
        stopped.set()
    try:
        rclpy.init(args=[])
        for sig in (signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, stop)
        node = rclpy.create_node('franka_lab_teleop_diagnostics_'+str(os.getpid()))
        qos = QoSProfile(depth=500, reliability=ReliabilityPolicy.BEST_EFFORT)
        def subscribe(topic, cls):
            def record(msg, info):
                now = time.monotonic_ns()
                previous = received.get(topic)
                received[topic] = now
                data = ({'level': msg.level, 'name': msg.name, 'msg': msg.msg,
                         'file': msg.file, 'function': msg.function, 'line': msg.line,
                         'stamp_ns': msg.stamp.sec*1000000000+msg.stamp.nanosec}
                        if cls is Log else list(msg.data) if cls is Float64MultiArray else msg.data)
                journal.write('topic', topic=topic, data=data,
                    receive_gap_ns=None if previous is None else now-previous,
                    dds_source_timestamp_ns=message_info(info, 'source_timestamp'),
                    dds_received_timestamp_ns=message_info(info, 'received_timestamp'),
                    publisher_gid=list(message_info(info, 'publisher_gid', [])))
            node.create_subscription(cls, topic, record, qos)
        for topic in ('/gello/joint_command', '/droid_ros/applied_action', '/droid_ros/joint_positions',
                      '/droid_ros/joint_velocities', '/droid_ros/cartesian_position', '/droid_ros/gripper_position'):
            subscribe(topic, Float64MultiArray)
        for topic in ('/droid_ros/action_enabled', '/gello/switch/record', '/gello/switch/success',
                      '/gello/switch/failed', '/franka_lab/gello_cali/toggle_action', '/droid_ros/go_home'):
            subscribe(topic, Bool)
        for topic in ('/droid_ros/heartbeat', '/droid_ros/state_json', '/droid_ros/action_info_json',
                      '/droid_ros/timestamp_json'):
            subscribe(topic, String)
        subscribe('/rosout', Log)
        executor = make_executor(node)
        journal.write('logger_started', ros_domain_id=os.environ.get('ROS_DOMAIN_ID'),
                      timing_note='Each received message, no resampling; DDS source stamp is publish time, not encoder time')
        worker.start()
        (folder/'ready').touch()
        while not stopped.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=.1)
    finally:
        stopped.set()
        # Only the logger waits here; no waits enter the robot control process.
        worker.join(timeout=5.5) if worker.ident is not None else None
        journal.write('logger_stopped', last_topic_receive_monotonic_ns=received)
        (folder/'summary.json').write_text(json.dumps({'counts': dict(journal.counts),
            'last_topic_receive_monotonic_ns': received}, indent=2)+'\n')
        journal.close()
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--folder', required=True)
    run(parser.parse_args().folder)
