import json
import math
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

SRC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SRC))
import diagnostics
import nuc_diagnostics
from main import load_settings


class DiagnosticsTests(unittest.TestCase):
    def setUp(self):
        self.settings = load_settings(SRC.parent/'config.yaml')

    def test_pipe_snapshot_does_not_consume_original_stdout(self):
        read_fd, write_fd = os.pipe2(os.O_NONBLOCK)
        try:
            content = b'Joint velocity limit exceeded\ncontroller stopped\n'
            os.write(write_fd, content)
            snapshot = nuc_diagnostics.snapshot_pipe(Path('/proc/self/fd')/str(read_fd))
            self.assertEqual(snapshot['text'], content.decode())
            self.assertFalse(snapshot['snapshot_truncated'])
            self.assertEqual(os.read(read_fd, 65536), content)
        finally:
            os.close(read_fd)
            os.close(write_fd)

    def test_full_pipe_is_reported_without_draining_it(self):
        import fcntl
        read_fd, write_fd = os.pipe2(os.O_NONBLOCK)
        try:
            capacity = fcntl.fcntl(write_fd, fcntl.F_SETPIPE_SZ, 4096)
            os.write(write_fd, b'x'*capacity)
            snapshot = nuc_diagnostics.snapshot_pipe(Path('/proc/self/fd')/str(read_fd))
            self.assertTrue(snapshot['pipe_full'])
            self.assertEqual(len(os.read(read_fd, capacity)), capacity)
        finally:
            os.close(read_fd)
            os.close(write_fd)

    def test_pipe_snapshot_on_nuc_python_without_named_pipe_size_constant(self):
        import fcntl
        read_fd, write_fd = os.pipe2(os.O_NONBLOCK)
        value = fcntl.F_GETPIPE_SZ
        try:
            os.write(write_fd, b'NUC controller fault\n')
            del fcntl.F_GETPIPE_SZ
            snapshot = nuc_diagnostics.snapshot_pipe(Path('/proc/self/fd')/str(read_fd))
            self.assertEqual(snapshot['text'], 'NUC controller fault\n')
            self.assertEqual(os.read(read_fd, 1024), b'NUC controller fault\n')
        finally:
            fcntl.F_GETPIPE_SZ = value
            os.close(read_fd)
            os.close(write_fd)

    def test_nuc_sampler_only_calls_read_state_and_keeps_hardware_time(self):
        fields = ('joint_positions', 'joint_velocities', 'joint_torques_computed',
                  'prev_joint_torques_computed', 'prev_joint_torques_computed_safened',
                  'motor_torques_measured', 'motor_torques_external', 'motor_torques_desired')
        state = SimpleNamespace(timestamp=SimpleNamespace(seconds=123, nanos=456),
            prev_controller_latency_ms=2.5, prev_command_successful=False, error_code=3,
            **{key: [0.]*7 for key in fields})
        stub = SimpleNamespace(GetRobotState=Mock(return_value=state))
        request = object()
        result = nuc_diagnostics.sample_state(stub, SimpleNamespace(Empty=lambda:request), .15)
        stub.GetRobotState.assert_called_once_with(request, timeout=.15)
        self.assertEqual(result['robot_timestamp_ns'], 123000000456)
        self.assertEqual(result['error_code'], 3)
        self.assertFalse(result['prev_command_successful'])

    def test_samples_survive_process_exit_without_episode_finalization(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'samples.jsonl'
            code = ('import sys,os;sys.path.insert(0,sys.argv[1]);from diagnostics import Journal;'
                    'j=Journal(sys.argv[2]);j.write("topic",data=[1.23,float("nan")]);os._exit(0)')
            subprocess.run([sys.executable, '-B', '-c', code, str(SRC), str(path)], check=True)
            record = json.loads(path.read_text())
            self.assertEqual(record['data'], [1.23, 'nan'])
            self.assertIn('wall_ns', record)
            self.assertIn('monotonic_ns', record)

    def test_record_each_message_with_publish_and_receive_timing(self):
        from array import array
        callbacks = {}
        class Array:
            pass
        class Bool:
            pass
        class String:
            pass
        class Log:
            pass
        node = SimpleNamespace(create_subscription=lambda cls, topic, cb, qos:callbacks.update({topic:cb}),
                               destroy_node=Mock())
        active = [True]
        def spin(*args, **kwargs):
            # A burst must remain three distinct messages, not a 15Hz snapshot.
            for i in range(3):
                callbacks['/gello/joint_command'](SimpleNamespace(data=array('d',[i*.1]*7+[.5])),
                    {'source_timestamp':100+i, 'received_timestamp':200+i, 'publisher_gid':[7]})
            active[0] = False
        ros = SimpleNamespace(init=Mock(), ok=lambda:active[0], create_node=lambda name:node,
                              spin_once=spin, shutdown=Mock())
        modules = {'rclpy':ros, 'rclpy.qos':SimpleNamespace(QoSProfile=lambda **kw:kw,
                    ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1)),
                   'std_msgs.msg':SimpleNamespace(Bool=Bool, Float64MultiArray=Array, String=String),
                   'rcl_interfaces.msg':SimpleNamespace(Log=Log)}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path/'config.json').write_text(json.dumps(self.settings['diagnostics']))
            with patch.dict(sys.modules, modules), patch.object(diagnostics,'monitor_nuc'), \
                 patch.object(diagnostics,'make_executor',return_value=SimpleNamespace(spin_once=spin,shutdown=Mock())), \
                 patch.object(diagnostics.signal,'signal'):
                diagnostics.run(path)
            rows = [json.loads(line) for line in (path/'topics.jsonl').read_text().splitlines()]
            samples = [row for row in rows if row['kind']=='topic']
            self.assertEqual(len(samples), 3)
            self.assertEqual(samples[1]['dds_source_timestamp_ns'], 101)
            self.assertEqual(samples[2]['data'], [.2]*7+[.5])
            self.assertGreaterEqual(samples[1]['receive_gap_ns'], 0)
            self.assertTrue((path/'summary.json').is_file())
        node.destroy_node.assert_called_once()

    def test_quiet_ssh_can_be_stopped_without_orphaning_logger_child(self):
        stopped = threading.Event()
        children = []
        real_popen = subprocess.Popen
        def launch(*args, **kwargs):
            child = real_popen(*args, **kwargs)
            children.append(child)
            return child
        # This child writes no stdout; the stop flag must still be observed.
        with tempfile.TemporaryDirectory() as folder, \
             patch.object(diagnostics, 'nuc_arguments', return_value=[sys.executable, '-c', 'import time;time.sleep(30)']), \
             patch.object(diagnostics.subprocess, 'Popen', side_effect=launch):
            worker = threading.Thread(target=diagnostics.monitor_nuc,
                                      args=(self.settings['diagnostics'], Path(folder), stopped))
            worker.start()
            stopped.wait(.15)
            stopped.set()
            worker.join(timeout=5)
            self.assertFalse(worker.is_alive())
            self.assertEqual(len(children), 1)
            self.assertIsNotNone(children[0].poll())
            self.assertTrue((Path(folder)/'nuc_summary.json').is_file())

    def test_ssh_bootstrap_compiles_and_only_launches_readonly_sampler(self):
        args = diagnostics.nuc_arguments(self.settings['diagnostics'])
        outer = shlex.split(args[-1])
        self.assertEqual(Path(outer[0]), diagnostics.PRIVATE_ROOT / '_support/bin/nuc')
        inner = shlex.split(outer[-1])
        self.assertEqual(inner[:3], [self.settings['diagnostics']['nuc_python'], '-B', '-u'])
        compile(inner[-1], '<nuc diagnostics>', 'exec')
        self.assertNotIn('RobotInterface', inner[-1])
        self.assertNotIn('SetController', inner[-1])

    def test_diagnostic_session_stays_alive_through_verification_failure(self):
        import verification
        events = []
        class Session:
            def __init__(self, *args):
                pass
            def __enter__(self):
                events.append('start-logger')
            def __exit__(self, *args):
                self_error = args[1]
                self_case.assertIsInstance(self_error, RuntimeError)
                events.append('stop-logger')
        self_case = self
        def failure(*args):
            events.append('verification-cleanup')
            raise RuntimeError('controller stopped')
        with patch.object(diagnostics, 'DiagnosticSession', Session), \
             patch.object(verification, '_run_verification', side_effect=failure):
            with self.assertRaisesRegex(RuntimeError, 'controller stopped'):
                verification.run_verification(self.settings, {})
        self.assertEqual(events, ['start-logger', 'verification-cleanup', 'stop-logger'])


if __name__ == '__main__':
    unittest.main()
