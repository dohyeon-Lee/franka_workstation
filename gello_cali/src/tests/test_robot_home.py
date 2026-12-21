from contextlib import contextmanager
import fcntl
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from main import load_settings, run_workflow
from robot_home import RobotHome, acquire_control_lock, validate_home, wait_settled


class HomeTests(unittest.TestCase):
    def setUp(self):
        self.settings = load_settings(Path(__file__).resolve().parents[2]/'config.yaml')
        self.events = []
        self.report = {'confirmed': True}

    def remote(self, settings, mode, **kwargs):
        self.events.append((mode, kwargs))
        return 0

    @contextmanager
    def home(self, settings):
        self.events.append('home')
        yield self.report
        self.events.append('close')

    def test_home_before_calibration_and_provenance_passed(self):
        run_workflow(self.settings, 'calibrate', self.remote, self.home)
        self.assertEqual(self.events, [('preflight', {}), 'home',
                                     ('calibrate', {'home_report': self.report}), 'close'])

    def test_dry_run_also_homes(self):
        run_workflow(self.settings, 'dry-run', self.remote, self.home)
        self.assertEqual(self.events[1], 'home')

    def test_check_never_homes(self):
        run_workflow(self.settings, 'check', self.remote, Mock(side_effect=AssertionError('must not HOME')))
        self.assertEqual(self.events, [('check', {})])

    def test_disabled_home_preserves_old_workflow(self):
        self.settings['robot_home']['enabled'] = False
        run_workflow(self.settings, 'calibrate', self.remote, Mock(side_effect=AssertionError('must not HOME')))
        self.assertEqual(self.events, [('calibrate', {})])

    def test_verify_reuses_saved_values_without_calibration_and_keeps_old_logs(self):
        with tempfile.TemporaryDirectory() as temp:
            saved = Path(temp)/'saved.json'
            saved.write_text(json.dumps({'applied': True,
                'parameter_semantics': 'demo_gello_fixed_offsets',
                'joint_offsets_deg': [0.]*7,
                'reference_joints_rad': self.settings['calibration']['reference_joints_rad']}))
            original = saved.read_bytes()
            self.settings['saved_calibration'] = str(saved)
            self.settings['output_root'] = str(Path(temp)/'sessions')
            observed = []
            run_workflow(self.settings, 'verify', self.remote, self.home,
                         lambda settings,result: observed.append(result))
            self.assertEqual(self.events, [('preflight', {}), 'home', 'close'])
            self.assertEqual(saved.read_bytes(), original)
            self.assertTrue((Path(observed[0]['_session_directory'])/'reused_calibration.json').exists())

    def test_failed_gello_preflight_never_connects_robot(self):
        factory = Mock(side_effect=AssertionError('must not connect'))
        with self.assertRaisesRegex(RuntimeError, 'GELLO offline'):
            run_workflow(self.settings, 'calibrate', Mock(side_effect=RuntimeError('GELLO offline')), factory)
        factory.assert_not_called()

    def test_failed_home_never_starts_sampling(self):
        @contextmanager
        def failed(settings):
            raise RuntimeError('HOME failed')
            yield
        with self.assertRaisesRegex(RuntimeError, 'HOME failed'):
            run_workflow(self.settings, 'calibrate', self.remote, failed)
        self.assertEqual(self.events, [('preflight', {})])

    def test_arrival_requires_continuous_stillness_and_running_policy(self):
        target = self.settings['calibration']['reference_joints_rad']
        cfg = self.settings['robot_home']
        t = [0.]
        def sleep(seconds):
            t[0] += seconds
        robot = SimpleNamespace(client=SimpleNamespace(is_running_policy=lambda: True))
        robot.state = lambda: ({'joint_positions': target, 'joint_velocities': [0]*7}, {'stamp': 1})
        result = wait_settled(robot, target, cfg, clock=lambda: t[0], sleep=sleep)
        self.assertGreaterEqual(t[0], cfg['settle_duration_s'])
        self.assertEqual(result['measured_joints_rad'], target)
        robot.client.is_running_policy = lambda: False
        with self.assertRaisesRegex(RuntimeError, 'controller stopped'):
            wait_settled(robot, target, cfg, clock=lambda: t[0], sleep=sleep)

    def test_moving_or_wrong_pose_times_out(self):
        target = self.settings['calibration']['reference_joints_rad']
        for q,v in [([a+.1 for a in target], [0]*7), (target, [.1]*7)]:
            t = [0.]
            def sleep(seconds):
                t[0] += seconds
            robot = SimpleNamespace(state=lambda: ({'joint_positions': q, 'joint_velocities': v}, {}))
            with self.assertRaisesRegex(RuntimeError, 'did not reach HOME'):
                wait_settled(robot, target, self.settings['robot_home'], clock=lambda: t[0], sleep=sleep)

    def test_loosened_home_limits_rejected(self):
        self.settings['robot_home']['max_joint_error_rad'] = .5
        with self.assertRaises(ValueError):
            validate_home(self.settings['robot_home'])

    def test_busy_lock_is_explained_and_owner_lock_is_preserved(self):
        with tempfile.TemporaryDirectory() as temp:
            path = Path(temp)/'control.lock'
            with path.open('a') as owner:
                fcntl.flock(owner, fcntl.LOCK_EX | fcntl.LOCK_NB)
                with self.assertRaisesRegex(RuntimeError, 'jobs -l'):
                    acquire_control_lock(path)
                with path.open('a') as probe:
                    with self.assertRaises(BlockingIOError):
                        fcntl.flock(probe, fcntl.LOCK_EX | fcntl.LOCK_NB)
            with acquire_control_lock(path):
                pass

    def simulated_runtime(self, names, fail_home=False):
        import robot_home
        robot = Mock()
        if fail_home:
            robot.home.side_effect = RuntimeError('NUC HOME rejected')
        factory = Mock(return_value=robot)
        t = [0.]
        def advance(*args, **kwargs):
            t[0] += .1
        node = Mock()
        node.get_node_names.return_value = names
        ros = Mock()
        ros.ok.return_value = False
        ros.create_node.return_value = node
        ros.spin_once.side_effect = advance
        with tempfile.TemporaryDirectory() as temp:
            (Path(temp)/'.cache').mkdir()
            with patch.object(robot_home, 'PRIVATE_ROOT', Path(temp)), \
                 patch.object(robot_home.time, 'monotonic', side_effect=lambda: t[0]), \
                 patch.object(robot_home.time, 'sleep', side_effect=advance) as delay, \
                 patch.object(robot_home, 'wait_settled', return_value=self.report):
                runtime = RobotHome(self.settings, robot_factory=factory, ros=ros)
                if names or fail_home:
                    with self.assertRaises(RuntimeError):
                        with runtime:
                            self.fail('must not start GELLO')
                else:
                    with runtime as report:
                        self.assertEqual(report, self.report)
                        factory.assert_called_once()
                        self.assertEqual(factory.call_args.kwargs, {'allow_initialize': True})
                        self.assertEqual(factory.call_args.args[0]['motion']['home_joints_rad'],
                                         self.settings['calibration']['reference_joints_rad'])
                self.assertTrue(runtime.lock.closed)
                if self.settings['robot_home']['start_delay_s'] == 0:
                    delay.assert_not_called()
                node.destroy_node.assert_called_once()
                ros.shutdown.assert_called_once()
        return robot, factory

    def test_existing_record_node_blocks_before_nuc_connection(self):
        robot, factory = self.simulated_runtime(['droid_ros'])
        factory.assert_not_called()

    def test_home_failure_requests_hold_and_closes_connection(self):
        robot, _ = self.simulated_runtime([], fail_home=True)
        robot.hold.assert_called_once()
        robot.close.assert_called_once()

    def test_success_keeps_home_without_extra_robot_commands(self):
        robot, _ = self.simulated_runtime([])
        robot.home.assert_called_once()
        robot.hold.assert_not_called()
        robot.close.assert_called_once()


if __name__ == '__main__':
    unittest.main()
