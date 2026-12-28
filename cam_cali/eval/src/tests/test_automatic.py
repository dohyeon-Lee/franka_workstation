"""Offline motion/runtime failure tests. Fake RPC only; never opens hardware."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from src.main import ROOT, load_config, finish_calibration
from src.motion import check_workspace, pose_targets, trajectory, validate_motion
from src.runtime import RobotConnection, CalibrationRuntime
from src.automatic import capture_automatically, capture_additional_fit, move_to, settle


class FakeRPC:
    def __init__(self, fresh=False):
        self.calls = []
        self.fresh = fresh
        self.failed_home = False
        self.running = True
        self.q = [0.] * 7
        self.counter = 0

    def _zerorpc_list(self):
        return ['get_robot_state', 'update_teleop_pose', 'update_joints', 'is_running_policy']

    def get_robot_state(self):
        if self.fresh:
            raise RuntimeError("AttributeError: 'FrankaRobot' object has no attribute '_robot'")
        self.counter += 1
        return {'joint_positions': self.q, 'joint_velocities': [0]*7, 'cartesian_position': [.45, 0, .5, 0, 0, 0]}, {
            'robot_timestamp_seconds': 1, 'robot_timestamp_nanos': self.counter}

    def launch_controller(self, **kwargs):
        self.calls.append('launch_controller')

    def launch_robot(self, **kwargs):
        self.calls.append('launch_robot')
        self.fresh = False

    def update_joints(self, q, *args, **kwargs):
        self.calls.append('home')
        if not self.failed_home:
            self.q = q

    def is_running_policy(self):
        return self.running

    def update_teleop_pose(self, pose):
        self.calls.append(('pose', pose))

    def close(self):
        self.calls.append('close')


class AutomaticTests(unittest.TestCase):
    def setUp(self):
        self.config = load_config(ROOT / 'config.yaml')
        self.origin = np.eye(4)
        self.origin[:3, 3] = [.45, 0, .5]

    def resume_fixture(self):
        session = Path(tempfile.mkdtemp(dir=tempfile.gettempdir()))
        (session/'samples').mkdir()
        keys = [self.config['wrist_camera'], self.config['external_camera']]
        cameras = {key: {'serial': key, 'image_size': [64, 48], 'K': np.eye(3).tolist(),
                         'T_camera_board': np.eye(4).tolist()} for key in keys}
        for i, role in enumerate(['fit', 'holdout']):
            (session/'samples'/f'{i:04d}_{role}.json').write_text(json.dumps({'role': role, 'cameras': cameras}))
        (session/'motion_plan.json').write_text(json.dumps({'origin_T_base_ee': self.origin.tolist(),
            'targets_T_base_ee': [p.tolist() for p in pose_targets(self.origin, self.config)]}))
        (session/'motion_log.json').write_text(json.dumps({'counts': {'fit': 1, 'holdout': 1},
            'events': [{'target_index': 0, 'role': 'holdout'}]}))
        (session/'result.json').write_text(json.dumps({'T_ee_wrist': np.eye(4).tolist(), 'T_base_board': self.origin.tolist()}))
        runtime = SimpleNamespace(config=self.config, moving=False, robot=unittest.mock.Mock(),
                                  last_settle_diagnostics=None, latest=lambda: ({'cameras': cameras}, {key: np.zeros((48,64,3),np.uint8) for key in keys}))
        return session, runtime

    def test_resume_refuses_changed_camera_board_placement_before_moving(self):
        session, runtime = self.resume_fixture()
        changed = np.eye(4)
        changed[0, 3] = .02
        with patch('src.automatic.wait_for_board', return_value=self.origin), patch('src.automatic.detect_board', return_value={'T_camera_board': changed.tolist()}), patch('src.automatic.move_to') as move, patch('src.automatic.cv2.destroyAllWindows'):
            with self.assertRaisesRegex(ValueError, 'placement changed'):
                capture_additional_fit(runtime, session, 2)
        move.assert_not_called()
        runtime.robot.command_pose.assert_not_called()

    def test_resume_adds_fit_samples_and_preserves_original_holdout(self):
        session, runtime = self.resume_fixture()
        holdout = session/'samples/0001_holdout.json'
        original = holdout.read_bytes()
        roles = []
        def capture(_, role, path):
            roles.append(role)
            count = len(list((path/'samples').glob('*.json')))
            (path/'samples'/f'{count:04d}_{role}.json').write_text(json.dumps({'role': role}))
        with patch('src.automatic.wait_for_board', return_value=self.origin), patch('src.automatic.detect_board', return_value={'T_camera_board': np.eye(4).tolist()}), patch('src.automatic.move_to') as move, patch('src.automatic.settle'), patch('src.automatic.capture_sample', side_effect=capture), patch('src.automatic.cv2.destroyAllWindows'):
            capture_additional_fit(runtime, session, 2)
        self.assertEqual(roles, ['fit', 'fit'])
        self.assertEqual(holdout.read_bytes(), original)
        self.assertEqual(move.call_count, 2)
        log = json.loads((session/'motion_log.json').read_text())
        self.assertEqual(log['counts'], {'fit': 3, 'holdout': 1})
        self.assertEqual([e['target_index'] for e in log['events']], [0, 1, 2])

    def test_refinement_can_add_samples_beyond_three_rounds(self):
        config = dict(self.config, apply_results=False, evaluate_after_calibration=False)
        results = [{'quality_passed': False, 'additional_fit_samples_needed': 1, 'fit_count': 12+i} for i in range(4)]
        results.append({'quality_passed': True, 'additional_fit_samples_needed': 0, 'fit_count': 16})
        with patch('src.main.solve', side_effect=results), patch('src.automatic.capture_additional_fit') as capture:
            finish_calibration(unittest.mock.Mock(), Path('/unused'), config)
        self.assertEqual(capture.call_count, 4)

    def test_insufficient_remaining_poses_stop_before_any_motion(self):
        session, runtime = self.resume_fixture()
        with patch('src.automatic.wait_for_board') as board, patch('src.automatic.move_to') as move:
            with self.assertRaisesRegex(ValueError, 'Not enough unused poses'):
                capture_additional_fit(runtime, session, 100)
        board.assert_not_called()
        move.assert_not_called()

    def test_seeded_targets_are_bounded_and_rotate_multiple_axes(self):
        poses = pose_targets(self.origin, self.config)
        np.testing.assert_allclose(poses, pose_targets(self.origin, self.config))
        self.assertEqual(len(poses), self.config['motion']['max_pose_attempts'])
        for pose in poses:
            check_workspace(pose, self.config, self.origin)
            self.assertTrue((np.abs(pose[:3, 3] - self.origin[:3, 3]) <= np.array([.03, .03, .02])).all())
        rotation_vectors = Rotation.from_matrix(np.array(poses)[:6, :3, :3]).as_rotvec()
        self.assertGreater(np.linalg.svd(rotation_vectors, compute_uv=False)[1], .1)

    def test_quintic_trajectory_obeys_speed_and_endpoint(self):
        target = pose_targets(self.origin, self.config)[2]
        sequence = list(trajectory(self.origin, target, self.config))
        previous, last_time = self.origin, 0
        for t, pose in sequence:
            dt = t-last_time
            v = np.linalg.norm(pose[:3, 3]-previous[:3, 3])/dt
            w = Rotation.from_matrix(previous[:3, :3].T @ pose[:3, :3]).magnitude()/dt
            self.assertLessEqual(v, self.config['motion']['linear_speed_m_s'] * 1.001)
            self.assertLessEqual(w, np.deg2rad(self.config['motion']['angular_speed_deg_s']) * 1.001)
            check_workspace(pose, self.config, self.origin)
            previous, last_time = pose, t
        np.testing.assert_allclose(sequence[-1][1], target, atol=1e-12)

    def test_invalid_motion_settings_and_workspace_rejected(self):
        for key, bad in [('linear_speed_m_s', 0), ('rotation_range_deg', [0, 1, 2]), ('tracking_rotation_deg', 20)]:
            config = copy.deepcopy(self.config)
            config['motion'][key] = bad
            with self.assertRaises(ValueError):
                validate_motion(config)
        pose = self.origin.copy()
        pose[2, 3] = 0
        with self.assertRaises(ValueError):
            check_workspace(pose, self.config)
        pose = self.origin.copy()
        pose[0, 3] += .1
        with self.assertRaises(ValueError):
            check_workspace(pose, self.config, self.origin)

    def test_session_aware_startup(self):
        for mode, allowed, starts in [('idle', True, True), ('recovery', True, True),
                                      ('active', True, False), ('active', False, False),
                                      ('starting', True, False), ('recovery', False, False)]:
            with self.subTest(mode=mode, allowed=allowed):
                client = FakeRPC(fresh=mode != 'active')
                methods = client._zerorpc_list()
                client._zerorpc_list = lambda: methods + ['controller_status']
                client.controller_status = lambda: dict(state=mode, session='current')
                client.launch_controller = lambda key, **kw: client.calls.append(key)
                if mode == 'active' or starts:
                    RobotConnection(self.config, allowed, client=client)
                    self.assertEqual(client.calls, ['current', 'launch_robot'] if starts else [])
                else:
                    with self.assertRaises(RuntimeError):
                        RobotConnection(self.config, allowed, client=client)
                    self.assertEqual(client.calls, ['close'])

    def test_existing_backend_and_eval_never_initialize_or_move(self):
        client = FakeRPC()
        robot = RobotConnection(self.config, allow_initialize=False, client=client)
        robot.state()
        robot.hold()  # observation-only connection must not command a hold
        robot.close()
        self.assertEqual(client.calls, ['close'])

    def test_fresh_backend_initializes_once_only_when_allowed(self):
        client = FakeRPC(fresh=True)
        robot = RobotConnection(self.config, allow_initialize=True, client=client)
        self.assertEqual(client.calls, ['launch_controller', 'launch_robot'])
        robot.home()
        self.assertEqual(client.calls[-1], 'home')
        forbidden = FakeRPC(fresh=True)
        with self.assertRaises(RuntimeError):
            RobotConnection(self.config, allow_initialize=False, client=forbidden)
        self.assertEqual(forbidden.calls, ['close'])

    def test_connection_error_does_not_trigger_controller_restart(self):
        client = FakeRPC()
        client.get_robot_state = lambda: (_ for _ in ()).throw(RuntimeError('network timeout'))
        with self.assertRaisesRegex(RuntimeError, 'network timeout'):
            RobotConnection(self.config, allow_initialize=True, client=client)
        self.assertEqual(client.calls, ['close'])

    def test_swallowed_home_failure_and_missing_policy_abort(self):
        client = FakeRPC()
        robot = RobotConnection(self.config, allow_initialize=True, client=client)
        client.failed_home = True
        with self.assertRaisesRegex(ValueError, 'HOME target'):
            robot.home()
        client.running = False
        with self.assertRaisesRegex(ValueError, 'controller stopped'):
            robot.command_pose(self.origin)
        self.assertNotIn('launch_controller', client.calls)

    def test_stale_hardware_state_aborts(self):
        client = FakeRPC()
        robot = RobotConnection(self.config, allow_initialize=False, client=client)
        state, stamp = client.get_robot_state()
        client.get_robot_state = lambda: (state, stamp)
        robot.state()
        robot.last_state_change -= 2
        with self.assertRaisesRegex(ValueError, 'stale'):
            robot.state()

    def test_false_packet_heuristic_is_not_a_motion_failure(self):
        client = FakeRPC()
        robot = RobotConnection(self.config, allow_initialize=False, client=client)
        robot.motion_started = True
        original = client.get_robot_state
        def state_with_false_packet_flag():
            state, stamp = original()
            state['prev_command_successful'] = False
            return state, stamp
        client.get_robot_state = state_with_false_packet_flag
        robot.state()
        self.assertEqual(robot.packet_status_false_count, 1)
        robot.command_pose(self.origin)
        robot.hold()
        self.assertEqual(len([call for call in client.calls if isinstance(call, tuple)]), 2)

    def test_actual_fault_code_is_not_ignored(self):
        client = FakeRPC()
        robot = RobotConnection(self.config, allow_initialize=False, client=client)
        original = client.get_robot_state
        def fault_state():
            state, stamp = original()
            state.update(prev_command_successful=True, error_code=1)
            return state, stamp
        client.get_robot_state = fault_state
        with self.assertRaisesRegex(ValueError, 'hardware error_code=1'):
            robot.state()

    def test_command_rpc_failure_still_propagates(self):
        client = FakeRPC()
        robot = RobotConnection(self.config, allow_initialize=False, client=client)
        client.update_teleop_pose = unittest.mock.Mock(side_effect=RuntimeError('ControlUpdate RPC failed'))
        with self.assertRaisesRegex(RuntimeError, 'RPC failed'):
            robot.command_pose(self.origin)

    def test_tracking_error_stops_before_sending_a_pose(self):
        class Runtime:
            config = self.config
            moving = False
            robot = unittest.mock.Mock()
            def poll(inner):
                return {'T_base_ee': self.origin.tolist()}, {}
        runtime = Runtime()
        bad = self.origin.copy()
        bad[0, 3] += .03
        with patch('src.automatic.preview', return_value=({'T_base_ee': bad.tolist()}, {})):
            with self.assertRaisesRegex(ValueError, 'tracking'):
                move_to(runtime, self.origin, self.origin, 'test')
        runtime.robot.command_pose.assert_not_called()

    def test_stationary_measured_pose_with_small_arrival_offset_is_accepted(self):
        measured = self.origin.copy()
        measured[:3, :3] = Rotation.from_euler('z', 2.96, degrees=True).as_matrix()
        measured[0, 3] += .00492
        history = [{'stamp_ns': int(t*1e9), 'action_enabled': False, 'T_base_ee': measured.tolist(),
                    'joint_velocities': [0]*7} for t in [1, 1.1, 1.2, 1.3, 1.4]]
        runtime = unittest.mock.Mock()
        runtime.config = self.config
        runtime.packets = {p['stamp_ns']: p for p in history}
        with patch('src.automatic.preview', return_value=(history[-1], {})):
            packet, _ = settle(runtime, self.origin, self.origin, 'test')
        # Preserve the measured pose; do not replace it with the intended target.
        np.testing.assert_allclose(packet['T_base_ee'], measured)
        self.assertAlmostEqual(runtime.last_settle_diagnostics['rotation_error_deg'], 2.96)

    def test_arrival_outside_tolerance_still_fails_with_diagnostics(self):
        measured = self.origin.copy()
        measured[:3, :3] = Rotation.from_euler('z', 5, degrees=True).as_matrix()
        history = [{'stamp_ns': int(t*1e9), 'action_enabled': False, 'T_base_ee': measured.tolist(),
                    'joint_velocities': [0]*7} for t in [1, 1.1, 1.2, 1.3, 1.4]]
        runtime = unittest.mock.Mock()
        runtime.config = self.config
        runtime.packets = {p['stamp_ns']: p for p in history}
        with patch('src.automatic.preview', return_value=(history[-1], {})), patch('src.automatic.time.monotonic', side_effect=[0, 1, 20]):
            with self.assertRaisesRegex(ValueError, 'rotation=5.00deg.*stationary=OK'):
                settle(runtime, self.origin, self.origin, 'test')

    def test_camera_failure_aborts_sequence_and_requests_hold(self):
        class Runtime:
            config = self.config
            robot = unittest.mock.Mock()
            moving = False
        runtime = Runtime()
        session = Path(tempfile.mkdtemp(dir=tempfile.gettempdir()))
        with patch('src.automatic.wait_for_board', side_effect=ValueError('ZED grab failed')), patch('src.automatic.cv2.destroyAllWindows'):
            with self.assertRaisesRegex(ValueError, 'ZED grab'):
                capture_automatically(runtime, session)
        runtime.robot.hold.assert_called_once()
        self.assertFalse(runtime.moving)
        self.assertFalse((session / 'result.json').exists())

    def test_automatic_sequence_skips_bad_view_and_reserves_holdouts(self):
        class Runtime:
            config = self.config
            robot = unittest.mock.Mock()
            moving = False
        runtime = Runtime()
        session = Path(tempfile.mkdtemp(dir=tempfile.gettempdir()))
        saved_roles = []
        capture_calls = 0
        def capture(_, role, path):
            nonlocal capture_calls
            capture_calls += 1
            if capture_calls == 3:
                raise ValueError('board not visible')
            saved_roles.append(role)
        with patch('src.automatic.wait_for_board', return_value=self.origin), patch('src.automatic.move_to') as move, patch('src.automatic.settle'), patch('src.automatic.capture_sample', side_effect=capture), patch('src.automatic.cv2.destroyAllWindows'):
            capture_automatically(runtime, session)
        self.assertEqual(saved_roles, ['fit']*12 + ['holdout']*3)
        self.assertEqual(move.call_count, 15)  # initial HOME + 14 successful moves + one skipped view
        log = json.loads((session/'motion_log.json').read_text())
        self.assertEqual(log['counts'], {'fit': 12, 'holdout': 3})
        self.assertEqual(sum(not e['captured'] for e in log['events']), 1)
        runtime.robot.hold.assert_called_once()

    def test_runtime_publishes_matching_image_pose_stamps_without_ros_start(self):
        runtime = CalibrationRuntime(self.config)
        runtime.robot = unittest.mock.Mock()
        runtime.robot.packet_status_false_count = 0
        runtime.robot.state.return_value = FakeRPC().get_robot_state()
        runtime.views = unittest.mock.Mock()
        key = self.config['wrist_camera']
        runtime.views.info = {key: {'serial': 'test', 'image_model': 'ZED rectified RGB',
                                   'image_size': [64, 48], 'K': [[40, 0, 32], [0, 40, 24], [0, 0, 1]]}}
        runtime.views.read.return_value = {key: np.zeros((48, 64, 3), np.uint8)}
        from builtin_interfaces.msg import Time
        runtime.node = unittest.mock.Mock()
        runtime.node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=12, nanosec=345)
        runtime.metadata_pub = unittest.mock.Mock()
        runtime.image_pubs = {key: unittest.mock.Mock()}
        packet, images = runtime.poll()
        metadata = json.loads(runtime.metadata_pub.publish.call_args.args[0].data)
        image = runtime.image_pubs[key].publish.call_args.args[0]
        self.assertEqual(metadata['stamp_ns'], image.header.stamp.sec*10**9+image.header.stamp.nanosec)
        self.assertEqual(metadata['stamp_ns'], packet['stamp_ns'])
        self.assertFalse(metadata['action_enabled'])
        np.testing.assert_allclose(np.asarray(metadata['T_base_ee'])[:3, 3], [.45, 0, .5])
        self.assertEqual(runtime.latest()[0]['stamp_ns'], metadata['stamp_ns'])
        runtime.robot.command_pose.assert_not_called()

    def test_camera_only_diagnostic_never_connects_to_robot(self):
        from src.diagnose import diagnose
        from src.geometry import make_board
        import cv2
        board, _ = make_board(self.config)
        image = np.pad(board.generateImage((1400, 900), marginSize=0), 50, constant_values=255)
        image = cv2.cvtColor(image, cv2.COLOR_GRAY2BGR)
        views = unittest.mock.Mock()
        keys = [self.config['wrist_camera'], self.config['external_camera']]
        views.read.return_value = {key: image for key in keys}
        views.info = {key: {'serial': key, 'image_size': [1500, 1000],
                           'K': [[5000, 0, 750], [0, 5000, 500], [0, 0, 1]]} for key in keys}
        config = copy.deepcopy(self.config)
        folder = Path(tempfile.mkdtemp(dir=tempfile.gettempdir()))
        config['output_root'] = str(folder / 'sessions')
        with patch('src.diagnose.ZedViews', return_value=views), patch('src.runtime.RobotConnection') as robot, patch('src.diagnose.time.monotonic', side_effect=[0, 2, 2]):
            self.assertEqual(diagnose(config, once=True), 0)
        robot.assert_not_called()
        views.close.assert_called_once()
        report = json.loads(next(folder.glob('camera_diagnostics/*/detection.json')).read_text())
        self.assertTrue(all(item['ok'] for item in report.values()))


if __name__ == '__main__':
    unittest.main()
