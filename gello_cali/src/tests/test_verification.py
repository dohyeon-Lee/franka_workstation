from urllib.parse import urlparse
import ast
from contextlib import contextmanager
from pathlib import Path
import shlex
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

SRC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SRC))
import verification
from main import load_settings, run_workflow


class VerificationTests(unittest.TestCase):
    def setUp(self):
        self.settings = load_settings(SRC.parent/'config.yaml')
        self.settings['diagnostics']['enabled'] = False
        self.settings['startup_turn_alignment']['enabled'] = False
        self.result = {'applied': True, 'parameter_semantics': 'demo_gello_fixed_offsets',
                       'reference_joints_rad': self.settings['calibration']['reference_joints_rad'],
                       'joint_offsets_deg': [0.]*7,
                       'joint_signs': self.settings['calibration']['expected_joint_signs']}
        self.demo_info = {'package_prefix': self.settings['connection']['driver_prefix'],
                          **{key: {'sha256': 'a'*64} for key in ('module', 'entrypoint', 'launch')}}
        self.result['source_files'] = {'demo_driver': self.demo_info}
        self.now = [0.]
        self.state = verification.JointState(self.settings['verification'], clock=lambda: self.now[0])

    def fill(self, error=0.):
        self.state.receive('Franka', [0.]*7)
        self.state.receive('GELLO', [error]*7+[.5])
        self.state.receive_enabled(False)

    def test_startup_buttons_never_enable_following(self):
        self.fill()
        self.assertFalse(self.state.accept_button(True))
        self.assertFalse(self.state.enabled)

    def test_only_physical_press_when_ready_and_aligned_is_forwarded(self):
        self.fill()
        self.state.ready = True
        self.assertFalse(self.state.accept_button(False))
        self.assertTrue(self.state.accept_button(True))
        self.assertFalse(self.state.accept_button(True))  # debounce
        # The relay never itself sets enabled; that is acknowledged by DROID.
        self.assertFalse(self.state.enabled)

    def test_large_initial_error_blocks_on_but_never_blocks_off(self):
        self.fill(error=.3)
        self.state.ready = True
        self.assertFalse(self.state.accept_button(True))
        self.state.receive_enabled(True)
        self.assertTrue(self.state.accept_button(True))

    def test_stale_topics_block_on(self):
        self.fill()
        self.state.ready = True
        self.now[0] = 3
        self.assertFalse(self.state.fresh())
        self.assertFalse(self.state.accept_button(True))

    def test_button_can_resume_after_off_and_persistent_alignment_notice(self):
        self.fill()
        self.state.ready = True
        self.assertTrue(self.state.accept_button(True))
        self.state.receive_enabled(True)
        self.now[0] += .4
        self.assertTrue(self.state.accept_button(True))
        self.state.receive_enabled(False)
        self.state.receive('GELLO', [.3]*7)
        self.now[0] += .4
        self.assertFalse(self.state.accept_button(True))
        self.assertIn('Restart pending: J1', self.state.display())
        self.state.receive_enabled(False)  # A heartbeat must not erase the reason.
        self.assertIn('Restart pending: J1', self.state.display())
        self.state.receive('GELLO', [.1]*7)
        self.assertIn('Ready to restart', self.state.display())
        self.assertFalse(self.state.enabled)  # Alignment alone never enables following.
        self.now[0] += .4
        self.assertTrue(self.state.accept_button(True))
        self.state.receive_enabled(True)
        self.assertFalse(self.state.blocked_start)

    def test_display_uses_seven_joints_and_two_decimals(self):
        self.fill(error=.03333)
        text = self.state.display()
        self.assertIn('0.03', text)
        self.assertNotIn('0.03333', text)
        self.assertIn('OFF', text)
        self.assertIn('GELLO-F', text)

    def test_nonfinite_topics_rejected(self):
        for values in [[0]*6, [float('nan')]*7]:
            with self.assertRaises(ValueError):
                self.state.receive('GELLO', values)

    def test_successful_apply_starts_verification_after_home_context_closes(self):
        events = []
        @contextmanager
        def home(settings):
            events.append('home')
            yield {}
            events.append('close-home')
        def remote(settings, mode, **kwargs):
            events.append(mode)
            return {'applied': mode=='calibrate'}
        run_workflow(self.settings, 'calibrate', remote, home,
                     lambda *args: events.append('verify'))
        self.assertEqual(events, ['preflight', 'home', 'calibrate', 'close-home', 'verify'])

    def test_dry_run_or_unapplied_result_never_starts_drivers(self):
        self.settings['robot_home']['enabled'] = False
        for mode, applied in [('dry-run', True), ('calibrate', False), ('check', True)]:
            verifier = Mock()
            run_workflow(self.settings, mode, lambda *a, **kw: {'applied': applied}, verifier=verifier)
            verifier.assert_not_called()

    def test_disabled_verification_preserves_calibrate_only(self):
        self.settings['verification']['enabled'] = False
        self.settings['robot_home']['enabled'] = False
        verifier = Mock()
        run_workflow(self.settings, 'calibrate', lambda *a, **k: {'applied': True}, verifier=verifier)
        verifier.assert_not_called()

    def test_robot_handoff_forces_reuse_and_no_home_and_following_off(self):
        args = verification.robot_arguments()
        self.assertIn('record', args)
        for value in ['do_reset:=false', 'launch_robot_controller:=false', 'action_enabled:=false',
                      'action_toggle_topic:='+verification.TOGGLE_TOPIC]:
            self.assertIn(value, args)

    def test_remote_bootstrap_is_valid_and_no_hardware_is_executed(self):
        args = verification.driver_arguments(self.settings, self.result)
        outer = shlex.split(args[-1])
        self.assertEqual(Path(outer[0]).name, 'gello')
        self.assertEqual(outer[1:5], [ '-tt', '-o', 'ConnectTimeout=8', '--'])
        remote = shlex.split(outer[5])
        self.assertEqual(remote[:3], ['/bin/bash', '+m', '-ic'])
        inner = shlex.split(remote[-1].splitlines()[-1])
        self.assertEqual(inner[:5], ['exec', self.settings['connection']['python'], '-B', '-u', '-c'])
        compile(inner[-1], '<driver bootstrap>', 'exec')

    def test_changed_installed_demo_driver_is_rejected_before_starting(self):
        import remote_driver
        actual=dict(self.demo_info,module={'sha256':'b'*64})
        with self.assertRaisesRegex(RuntimeError,'module changed'):
            remote_driver.check_demo_driver(self.result,actual)

    def test_launch_uses_original_demo_command_without_custom_angle_source(self):
        import remote_driver
        command=remote_driver.demo_launch_command(self.settings,Path('/tmp/private offsets.yaml'))
        args=shlex.split(command.splitlines()[-1])
        self.assertEqual(args[:5],['exec','ros2','launch','gello_driver','gello.launch.py'])
        self.assertEqual(args[5],'params_file:=/tmp/private offsets.yaml')
        self.assertNotIn('auto_calibrate',command)
        self.assertNotIn('driver_script',command)

    def test_private_yaml_changes_only_offsets_and_preserves_shared_file(self):
        import yaml,remote_driver
        with tempfile.TemporaryDirectory() as temp:
            base=Path(temp)/'shared.yaml'
            target=Path(temp)/'private.yaml'
            original={'gello_node':{'ros__parameters':{'joint_offsets':[10.]*7,
                      'joint_signs':self.result['joint_signs'],'alpha':.8,'gripper_hold':100.}}}
            base.write_text(yaml.safe_dump(original))
            before=base.read_bytes()
            remote_driver.private_params(base,target,self.result)
            self.assertEqual(base.read_bytes(),before)
            edited=yaml.safe_load(target.read_text())
            original['gello_node']['ros__parameters']['joint_offsets']=[0.]*7
            self.assertEqual(edited,original)
            self.assertTrue(all(type(v) is float for v in edited['gello_node']['ros__parameters']['joint_offsets']))

    def test_demo_owns_startup_and_interrupt_releases_torque_with_original_driver(self):
        import remote_driver,yaml
        events=[]
        # Actual saved J2 offset from the rejected session: zero hold is not
        # HOME. Reuse it unchanged, without opening a pre-launch motor reader.
        self.result['joint_offsets_deg'][1]=352.652343751029
        with tempfile.TemporaryDirectory() as temp:
            port=Path(temp)/'device';port.touch()
            config=Path(temp)/'params.yaml'
            params={'port':str(port),'baudrate':4000000,'joint_ids':list(range(7)),
                    'joint_signs':self.result['joint_signs'],'gripper_id':7,'gripper_hold':100.}
            config.write_text(yaml.safe_dump({'gello_node':{'ros__parameters':params}}))
            self.settings['connection']['config']=str(config)
            def release(**kwargs):
                self.assertEqual(kwargs['ids'],list(range(8)))
                self.assertFalse(kwargs['use_fake_fallback'])
                events.append('original-driver-torque-off')
                return SimpleNamespace(close=lambda:events.append('close-original-driver'))
            def sleep(seconds):
                if seconds==.1:raise KeyboardInterrupt
            legacy=SimpleNamespace(_load_params=lambda path:params,DynamixelDriver=release)
            child=SimpleNamespace(poll=lambda:None)
            def launch(*args,**kwargs):
                events.append('launch-demo')
                launch_args=shlex.split(args[0][-1].splitlines()[-1])
                private=yaml.safe_load(Path(launch_args[-1].split(':=',1)[1]).read_text())
                self.assertEqual(private['gello_node']['ros__parameters']['joint_offsets'],
                                 self.result['joint_offsets_deg'])
                return child
            with patch.object(remote_driver,'demo_driver_info',return_value=self.demo_info), \
                 patch.object(remote_driver,'load_legacy',return_value=legacy), \
                 patch.object(remote_driver,'reject_running_driver',side_effect=lambda p:events.append('check-port')), \
                 patch.object(remote_driver.signal,'signal'), \
                 patch.object(remote_driver.subprocess,'Popen',side_effect=launch), \
                 patch.object(remote_driver,'stop_group',side_effect=lambda c:events.append('stop-child')), \
                 patch.object(remote_driver.time,'sleep',side_effect=sleep):
                self.assertEqual(remote_driver.run(self.settings,self.result),0)
        self.assertEqual(events,['check-port','launch-demo','stop-child','check-port',
                                 'original-driver-torque-off','close-original-driver'])

    def test_supervisor_lifecycle_with_simulated_ros_and_children(self):
        # This fake ROS module covers the legacy rollback path. Actual QoS
        # objects/endpoints are checked in test_joint_transport.
        self.settings['transport']['joint_profile']='reliable'
        events = []
        children = []
        callbacks = {}
        enabled = [False]
        pressed = [False]
        monitor_state = [None]
        now = [0.]
        class Bool:
            def __init__(inner, data=False):
                inner.data = data
        class Node:
            def get_node_names(inner):
                return []
            def create_publisher(inner, cls, topic, count):
                def publish(msg):
                    events.append('button-toggle')
                    enabled[0] = not enabled[0]
                    callbacks['/droid_ros/action_enabled'](Bool(enabled[0]))
                return SimpleNamespace(publish=publish)
            def create_subscription(inner, cls, topic, callback, count):
                callbacks[topic] = callback
            def destroy_node(inner):
                events.append('destroy-monitor')
        class Ros:
            active = False
            def ok(inner):
                return inner.active
            def init(inner, **kwargs):
                inner.active = True
                events.append('init-ros')
            def create_node(inner, name):
                return Node()
            def shutdown(inner):
                inner.active = False
                events.append('shutdown-ros')
            def spin_once(inner, node, **kwargs):
                now[0] += .1
                if len(children)>=1:
                    callbacks['/gello/joint_command'](SimpleNamespace(data=[0]*8))
                if len(children)>=2:
                    callbacks['/droid_ros/joint_positions'](SimpleNamespace(data=[0]*7))
                    callbacks['/droid_ros/action_enabled'](Bool(enabled[0]))
                    if monitor_state[0].ready:
                        if not pressed[0]:
                            self.assertFalse(enabled[0])
                            pressed[0] = True
                            callbacks['/gello/switch/record'](Bool(True))
                        else:
                            raise KeyboardInterrupt
        class Child:
            def __init__(inner, args, log_path, remote=False, env=None):
                inner.remote, inner.log_path = remote, log_path
                log_path.write_text('GELLO_J2_HOME_HOLD_ON' if remote else '')
                children.append(inner)
                events.append('start-gello' if remote else 'start-franka')
                if not remote:
                    self.assertIn('launch_robot_controller:=false', args)
            def check(inner):
                pass
            def stop(inner):
                events.append('stop-gello' if inner.remote else 'stop-franka')
                if inner.remote:
                    inner.log_path.write_text('GELLO_DRIVER_STOPPED_TORQUE_OFF')
        robot = SimpleNamespace(client=SimpleNamespace(is_running_policy=lambda: True),
                                hold=lambda: events.append('hold-franka'), close=lambda: events.append('close-rpc'))
        real_state = verification.JointState
        def state_factory(cfg):
            monitor_state[0] = real_state(cfg, clock=lambda: now[0])
            return monitor_state[0]
        with tempfile.TemporaryDirectory() as temp:
            private = Path(temp)
            (private/'.cache').mkdir()
            hold = Path('collect_data/src/gello_arm_hold.py')
            (private/hold).parent.mkdir(parents=True)
            (private/hold).write_bytes((verification.PRIVATE_ROOT/hold).read_bytes())
            session = private/'datasets/calibration/test'
            session.mkdir(parents=True)
            result = dict(self.result, _session_directory=str(session))
            with patch.dict(sys.modules, {'rclpy': Ros(), 'std_msgs.msg': SimpleNamespace(Bool=Bool, Float64MultiArray=object),
                    'cam_cali.src.runtime': SimpleNamespace(RobotConnection=lambda *a, **k: robot),
                    'droid.misc.parameters': SimpleNamespace(nuc_ip=urlparse(self.settings['robot_home']['nuc_endpoint']).hostname)}), \
                 patch.dict('os.environ', {'ROS_DOMAIN_ID': '1'}), \
                 patch.object(verification, 'PRIVATE_ROOT', private), \
                 patch.object(verification, 'Child', Child), \
                 patch.object(verification, 'JointState', side_effect=state_factory), \
                 patch.object(verification.time, 'monotonic', side_effect=lambda: now[0]):
                verification.run_verification(self.settings, result)
            self.assertTrue((session/'verification.json').is_file())
        self.assertEqual(events.count('button-toggle'), 2)  # physical ON, shutdown OFF
        self.assertLess(events.index('stop-franka'), events.index('hold-franka'))
        self.assertLess(events.index('hold-franka'), events.index('stop-gello'))
        self.assertFalse(enabled[0])


class BackendReuseTests(unittest.TestCase):
    def test_existing_nuc_backend_is_reused_without_controller_launch_or_reset(self):
        # Execute the real RobotEnv constructor with dependency doubles; no
        # import of ZED, ROS or RPC and no robot/camera connection occurs.
        path = verification.PRIVATE_ROOT/'droid/droid/robot_env.py'
        tree = ast.parse(path.read_text())
        cls = next(node for node in tree.body if isinstance(node, ast.ClassDef) and node.name=='RobotEnv')
        init = next(node for node in cls.body if isinstance(node, ast.FunctionDef) and node.name=='__init__')
        definition = ast.ClassDef(name='RobotEnv', bases=[ast.Name(id='Base', ctx=ast.Load())],
                                  keywords=[], body=[init], decorator_list=[])
        module = ast.fix_missing_locations(ast.Module(body=[definition], type_ignores=[]))
        import numpy as np
        class Base:
            def reset(inner):
                raise AssertionError('must not HOME or open gripper')
        server = Mock()
        scope = {'Base': Base, 'np': np, 'nuc_ip': '192.168.50.127', 'ServerInterface': server,
                 'MultiCameraWrapper': Mock(), 'load_calibration_info': lambda: {}, 'camera_type_dict': {}}
        exec(compile(module, str(path), 'exec'), scope)
        scope['RobotEnv'](do_reset=False, launch_robot_controller=False)
        server.assert_called_once_with(ip_address='192.168.50.127', launch=False)
        server.reset_mock()
        scope['RobotEnv'](do_reset=False)  # Existing commands retain their default behavior.
        server.assert_called_once_with(ip_address='192.168.50.127', launch=True)


if __name__ == '__main__':
    unittest.main()
