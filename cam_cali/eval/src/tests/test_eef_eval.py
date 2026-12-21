"""Offline evaluation tests: generated frames and fake runtimes only."""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch, Mock

import numpy as np

from eval.src.settings import EVAL_ROOT, load_settings, load_calibration
from eval.src.projection import point_projection, edge_indicator, render, board_outer_points
from eval.src.loop_motion import LoopMotion
from eval.src.viewer import run_viewer
from eval.src.main import run_live


class EefEvalTests(unittest.TestCase):
    def setUp(self):
        self.settings, self.config = load_settings(EVAL_ROOT/'config.yaml')
        self.G = np.eye(4)
        self.G[:3,3] = self.settings['motion']['center_base_xyz_m']
        self.result = {'T_base_external': np.eye(4).tolist(), 'T_ee_wrist': np.eye(4).tolist(),
                       'T_base_board': np.eye(4).tolist(), 'config': self.config,
                       'camera_serials': {self.config['wrist_camera']: 'w', self.config['external_camera']: 'e'}}
        self.settings['view']['show_board_reprojection'] = False
        self.settings['motion']['require_visible_waypoints'] = False
        self.cameras = {key: {'serial': serial, 'K': [[200,0,320],[0,200,240],[0,0,1]], 'image_size': [640,480]}
                        for key, serial in self.result['camera_serials'].items()}
        self.packet = {'T_base_ee': self.G.tolist(), 'joint_velocities': [0.]*7, 'cameras': self.cameras,
                       'stamp_ns': 1000000000}

    def test_inside_outside_and_behind_are_distinct_and_uv_not_clipped(self):
        K = [[100,0,320],[0,100,240],[0,0,1]]
        inside = point_projection([0,0,1], np.eye(4), K, [640,480])
        self.assertEqual(inside['status'], 'inside')
        self.assertEqual(inside['uv'], [320,240])
        outside = point_projection([0,-5,1], np.eye(4), K, [640,480])
        self.assertEqual(outside['status'], 'outside')
        self.assertEqual(outside['uv'], [320,-260])
        behind = point_projection([0,0,-1], np.eye(4), K, [640,480])
        self.assertEqual(behind['status'], 'behind')
        self.assertIsNone(behind['uv'])

    def test_border_arrow_points_up_without_faking_a_visible_eef(self):
        p = edge_indicator([320,-260], [640,480])
        self.assertAlmostEqual(p[1],24)
        self.assertLess(abs(p[0]-320),1)
        self.assertGreaterEqual(p[0],24)
        self.assertLessEqual(p[0],615)

    def test_overlay_marker_is_drawn_after_resize_and_reports_offscreen(self):
        image = np.zeros((480,640,3),np.uint8)
        packet = copy.deepcopy(self.packet)
        packet['T_base_ee'][0][3] = 0
        packet['T_base_ee'][1][3] = -5
        packet['T_base_ee'][2][3] = 1
        settings = copy.deepcopy(self.settings)
        settings['view']['max_width'] = 320
        settings['view']['max_height'] = 240
        key = self.config['external_camera']
        view, report = render(image, self.cameras[key], packet, self.result, key, settings, 'offline')
        self.assertEqual(view.shape[:2], (240,320))
        self.assertEqual(report['robot_origin']['status'], 'outside')
        self.assertLess(report['robot_origin']['uv'][1],0)
        self.assertGreater(np.count_nonzero(view),0)

    def test_wrist_draws_four_saved_outer_corners_without_detection(self):
        result = copy.deepcopy(self.result)
        result['T_base_board'][2][3] = 1.
        key = self.config['wrist_camera']
        blank = np.zeros((480,640,3),np.uint8)
        with patch('eval.src.projection.detect_board',side_effect=AssertionError('Wrist must not detect markers')):
            _,report = render(blank,self.cameras[key],self.packet,result,key,self.settings,'test')
        self.assertFalse(report['board_detection_used'])
        self.assertEqual(len(report['board_corners']),4)
        self.assertNotIn('robot_origin',report)
        self.assertNotIn('tcp',report)
        board = self.config['board']
        points = board_outer_points(board)
        np.testing.assert_allclose(points[2],[board['squares_x']*board['square_m'],board['squares_y']*board['square_m'],0])
        self.assertEqual([c['corner_id'] for c in report['board_corners']],[0,1,2,3])

    def test_wrist_prediction_moves_with_pose_even_on_identical_blank_images(self):
        result = copy.deepcopy(self.result)
        result['T_base_board'][2][3] = 1.
        key = self.config['wrist_camera']
        blank = np.zeros((480,640,3),np.uint8)
        packet = copy.deepcopy(self.packet)
        _,before = render(blank,self.cameras[key],packet,result,key,self.settings,'test')
        packet['T_base_ee'][0][3] += .01
        _,after = render(blank,self.cameras[key],packet,result,key,self.settings,'test')
        self.assertLess(after['board_corners'][0]['uv'][0],before['board_corners'][0]['uv'][0])
        self.assertFalse(after['board_detection_used'])

    def test_tcp_offset_rotates_in_robot_local_frame(self):
        from scipy.spatial.transform import Rotation
        packet = copy.deepcopy(self.packet)
        G = np.asarray(packet['T_base_ee'])
        G[:3,:3] = Rotation.from_euler('y',90,degrees=True).as_matrix()
        packet['T_base_ee'] = G.tolist()
        settings = copy.deepcopy(self.settings)
        settings['view']['tcp_offset_m'] = [0,0,.1]
        key = self.config['external_camera']
        _,report = render(np.zeros((480,640,3),np.uint8),self.cameras[key],packet,self.result,key,settings,'test')
        expected = point_projection((G @ [0,0,.1,1])[:3],np.eye(4),self.cameras[key]['K'],[640,480])
        np.testing.assert_allclose(report['tcp']['uv'],expected['uv'])
        self.assertGreater(report['tcp']['uv'][0],report['robot_origin']['uv'][0])
        self.assertFalse(report['tcp_offset_verified'])

    def test_motion_disabled_never_produces_commands(self):
        motion = LoopMotion(self.settings,self.config,self.result,enabled=False)
        for t in [0,100,1000]:
            self.assertIsNone(motion.update(self.packet,t))
        motion.resume(1000)
        self.assertIsNone(motion.update(self.packet,2000))

    def test_live_start_allows_fresh_backend_and_homes_once_before_viewer(self):
        settings,config = load_settings(EVAL_ROOT/'config.yaml')
        self.assertTrue(settings['motion']['home_on_start'])
        self.assertTrue(config['runtime']['initialize_controller_if_needed'])
        factory = Mock()
        from unittest.mock import MagicMock
        factory.return_value = MagicMock()
        runtime = factory.return_value.__enter__.return_value
        viewer = Mock()
        run_live(settings,config,self.result,runtime_factory=factory,viewer=viewer)
        factory.assert_called_once_with(config,move_home=True)
        viewer.assert_called_once_with(runtime,self.result,settings,home_on_start=True)

    def test_view_only_disables_home_even_when_home_flag_is_true(self):
        from unittest.mock import MagicMock
        settings = copy.deepcopy(self.settings)
        settings['motion']['enabled'] = False
        settings['motion']['home_on_start'] = True
        factory = Mock(return_value=MagicMock())
        run_live(settings,self.config,self.result,runtime_factory=factory,viewer=Mock())
        factory.assert_called_once_with(self.config,move_home=False)

    def test_repeat_translation_duration_is_three_times_faster(self):
        from src.motion import trajectory
        start,target = self.G.copy(),self.G.copy()
        start[0,3] -= .02
        target[0,3] += .02
        old = copy.deepcopy(self.config)
        old['motion']['linear_speed_m_s'] = .005
        old['motion']['minimum_duration_s'] = 2.
        old_duration = list(trajectory(start,target,old))[-1][0]
        new_duration = list(trajectory(start,target,self.config))[-1][0]
        self.assertAlmostEqual(old_duration/new_duration,3.)

    def test_home_can_be_disabled_independently_of_repeat_motion(self):
        from unittest.mock import MagicMock
        settings = copy.deepcopy(self.settings)
        settings['motion']['home_on_start'] = False
        factory = Mock(return_value=MagicMock())
        run_live(settings,self.config,self.result,runtime_factory=factory,viewer=Mock())
        factory.assert_called_once_with(self.config,move_home=False)

    def test_bounded_cycle_completes_and_keeps_orientation(self):
        settings = copy.deepcopy(self.settings)
        settings['motion']['max_cycles'] = 1
        motion = LoopMotion(settings,self.config,self.result)
        packet = copy.deepcopy(self.packet)
        commands = []
        for i in range(10000):
            command = motion.update(packet,i*.1)
            if command is not None:
                commands.append(command)
                packet['T_base_ee'] = command.tolist()  # fake perfect feedback
                np.testing.assert_allclose(command[:3,:3],self.G[:3,:3])
                self.assertTrue(np.all(np.abs(command[:3,3]-self.G[:3,3]) <= np.array([.02,.02,.01])+1e-10))
            if motion.completed:
                break
        self.assertTrue(motion.completed)
        self.assertEqual(motion.cycle,1)
        self.assertTrue(commands)
        np.testing.assert_allclose(commands[-1],self.G,atol=1e-10)

    def test_approach_limit_and_outside_waypoints_block_before_command(self):
        motion = LoopMotion(self.settings,self.config,self.result)
        packet = copy.deepcopy(self.packet)
        packet['T_base_ee'][0][3] = .10
        with self.assertRaises(ValueError):
            motion.prepare(packet)
        self.assertIsNone(motion.last_command)
        settings = copy.deepcopy(self.settings)
        settings['motion']['require_visible_waypoints'] = True
        packet = copy.deepcopy(self.packet)
        packet['cameras'][self.config['external_camera']]['K'][1][2] = -10000
        motion = LoopMotion(settings,self.config,self.result)
        with self.assertRaisesRegex(ValueError,'outside external view'):
            motion.prepare(packet)
        self.assertIsNone(motion.last_command)

    def test_pause_and_tracking_failure_stop_new_commands(self):
        motion = LoopMotion(self.settings,self.config,self.result)
        motion.update(self.packet,0)
        motion.update(self.packet,10)
        motion.pause()
        self.assertIsNone(motion.update(self.packet,20))
        self.assertTrue(motion.hold_requested)
        motion.resume(30)
        motion.update(self.packet,40)
        bad = copy.deepcopy(self.packet)
        bad['T_base_ee'][0][3] += .025
        with self.assertRaisesRegex(ValueError,'tracking error'):
            motion.update(bad,41)

    def test_q_is_processed_before_any_live_command(self):
        settings = copy.deepcopy(self.settings)
        settings['output_root'] = tempfile.mkdtemp(dir=tempfile.gettempdir())
        runtime = Mock()
        runtime.config = self.config
        images = {key: np.zeros((480,640,3),np.uint8) for key in self.cameras}
        runtime.poll.return_value = (self.packet,images)
        with patch('eval.src.viewer.cv2.imshow'),patch('eval.src.viewer.cv2.waitKey',return_value=ord('q')),patch('eval.src.viewer.cv2.destroyAllWindows'):
            run_viewer(runtime,self.result,settings)
        runtime.robot.command_pose.assert_not_called()
        runtime.robot.hold.assert_called_once()

    def test_packet_camera_mismatch_fails_before_command(self):
        settings = copy.deepcopy(self.settings)
        settings['output_root'] = tempfile.mkdtemp(dir=tempfile.gettempdir())
        runtime = Mock()
        runtime.config = self.config
        bad = copy.deepcopy(self.packet)
        bad['cameras'][self.config['external_camera']]['serial'] = 'wrong'
        runtime.poll.return_value = (bad,{key: np.zeros((480,640,3),np.uint8) for key in self.cameras})
        with patch('eval.src.viewer.cv2.destroyAllWindows'):
            with self.assertRaisesRegex(ValueError,'serial'):
                run_viewer(runtime,self.result,settings)
        runtime.robot.command_pose.assert_not_called()

    def test_readonly_review_does_not_send_motion_or_hold(self):
        settings = copy.deepcopy(self.settings)
        settings['output_root'] = tempfile.mkdtemp(dir=tempfile.gettempdir())
        runtime = Mock()
        runtime.config = self.config
        runtime.poll.return_value = (self.packet,{key: np.zeros((480,640,3),np.uint8) for key in self.cameras})
        with patch('eval.src.viewer.cv2.imshow'),patch('eval.src.viewer.cv2.waitKey',return_value=ord('q')),patch('eval.src.viewer.cv2.destroyAllWindows'):
            run_viewer(runtime,self.result,settings,allow_motion=False)
        runtime.robot.command_pose.assert_not_called()
        runtime.robot.hold.assert_not_called()

    def test_command_rpc_failure_exits_and_requests_hold(self):
        settings = copy.deepcopy(self.settings)
        settings['output_root'] = tempfile.mkdtemp(dir=tempfile.gettempdir())
        runtime = Mock()
        runtime.config = self.config
        runtime.poll.return_value = (self.packet,{key: np.zeros((480,640,3),np.uint8) for key in self.cameras})
        runtime.robot.command_pose.side_effect = RuntimeError('RPC command failed')
        with patch('eval.src.viewer.cv2.imshow'),patch('eval.src.viewer.cv2.waitKey',return_value=0),patch('eval.src.viewer.cv2.destroyAllWindows'),patch('eval.src.viewer.time.monotonic',side_effect=[0,6]):
            with self.assertRaisesRegex(RuntimeError,'RPC command failed'):
                run_viewer(runtime,self.result,settings)
        runtime.robot.command_pose.assert_called_once()
        runtime.robot.hold.assert_called_once()

    def test_applied_calibration_loads_without_hardware(self):
        # Keep synthetic transforms in a disposable folder, never on the robot.
        with tempfile.TemporaryDirectory(dir=tempfile.gettempdir()) as folder:
            result_file = Path(folder) / 'result.json'
            applied_file = Path(folder) / 'applied.json'
            self.config['calibration_file'] = str(applied_file)
            self.settings['calibration_result'] = 'auto'
            result_file.write_text(json.dumps(dict(self.result, quality_passed=True)))
            entries = {serial + '_left': {'pose': [0] * 6, 'result_file': str(result_file)}
                       for serial in self.result['camera_serials'].values()}
            applied_file.write_text(json.dumps(entries))
            with patch('eval.src.settings.configured_serials', return_value=self.result['camera_serials']):
                result = load_calibration(self.settings, self.config)
                self.assertEqual(Path(result['_result_file']), result_file)
                entries['w_left']['pose'][0] = 1
                applied_file.write_text(json.dumps(entries))
                with self.assertRaisesRegex(ValueError, 'transform differs'):
                    load_calibration(self.settings, self.config)

    def test_missing_calibration_is_rejected(self):
        with tempfile.TemporaryDirectory() as folder:
            self.config['calibration_file'] = str(Path(folder) / 'missing.json')
            with self.assertRaises(FileNotFoundError):
                load_calibration(self.settings, self.config)


if __name__ == '__main__':
    unittest.main()
