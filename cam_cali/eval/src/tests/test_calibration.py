"""Synthetic/offline tests only. Never starts a ROS node or hardware driver."""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from src.geometry import detect_board, inspect_board, make_board, project, solve_session, transform
from src.live import sample_ready
from src.main import ROOT, apply_result, configured_serials, load_config
from droid.camera_utils.recording_metadata import calibration_packet


def synthetic(config, noise=.08, fit_count=13, holdout_count=4):
    rng = np.random.default_rng(18)
    X = transform(Rotation.from_euler('xyz', [.12, -.08, .2]).as_matrix(), [.025, -.015, .065])
    B = transform(Rotation.from_euler('xyz', [0, 0, .15]).as_matrix(), [.4, -.1, .02])
    Ce = transform(Rotation.from_euler('xyz', [.1, -.15, .05]).as_matrix(), [-.08, -.14, .75])
    E = B @ np.linalg.inv(Ce)
    board, _ = make_board(config)
    points = board.getChessboardCorners().astype(float)
    K = np.array([[800, 0, 320], [0, 810, 240], [0, 0, 1.]])
    samples = []
    for i in range(fit_count + holdout_count):
        C = transform(Rotation.from_euler('xyz', rng.uniform(-.4, .4, 3)).as_matrix(), [-.08, -.12, .6] + rng.uniform(-.04, .04, 3))
        G = B @ np.linalg.inv(C) @ np.linalg.inv(X)
        sample = {'role': 'fit' if i < fit_count else 'holdout', 'T_base_ee': G.tolist(), 'cameras': {}}
        for key, pose in [(config['wrist_camera'], C), (config['external_camera'], Ce)]:
            pixels = project(points, pose, K) + rng.normal(0, noise, (len(points), 2))
            sample['cameras'][key] = {'points': points.tolist(), 'pixels': pixels.tolist(), 'T_camera_board': pose.tolist(),
                                      'K': K.tolist(), 'serial': 'synthetic-' + key, 'ids': list(range(len(points)))}
        samples.append(sample)
    return samples, X, E, B


class CalibrationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = load_config(ROOT / 'config.yaml')

    def test_board_dimensions_and_layout(self):
        board, _ = make_board(self.config)
        self.assertFalse(board.getLegacyPattern())
        self.assertEqual(board.getChessboardSize(), (9, 14))
        self.assertAlmostEqual(board.getMarkerLength(), self.config['board']['marker_m'], places=7)
        square = self.config['board']['square_m']
        np.testing.assert_allclose(board.getChessboardCorners()[0], [square, square, 0])
        self.assertEqual(len(board.getChessboardCorners()), 104)

    def test_rendered_charuco_detection_and_180_rotation(self):
        board, _ = make_board(self.config)
        canvas = np.full((1500, 1000), 255, np.uint8)
        canvas[50:1450, 50:950] = board.generateImage((900, 1400), marginSize=0)
        K = [[5000, 0, 500], [0, 5000, 750], [0, 0, 1]]
        for image in [canvas, cv2.rotate(canvas, cv2.ROTATE_180)]:
            detection = detect_board(image, K, self.config)
            self.assertGreater(len(detection['ids']), 90)
            self.assertLess(detection['rmse_px'], .5)
            self.assertGreater(np.asarray(detection['T_camera_board'])[2, 3], 0)

    def test_wrong_layout_rejected(self):
        board, _ = make_board(self.config)
        image = np.pad(board.generateImage((900, 1400), marginSize=0), 50, constant_values=255)
        wrong = copy.deepcopy(self.config)
        wrong['board']['legacy_pattern'] = True
        with self.assertRaises(ValueError):
            detect_board(image, [[5000, 0, 500], [0, 5000, 750], [0, 0, 1]], wrong)

    def test_diagnostics_preserve_counts_when_quality_gate_rejects(self):
        board, _ = make_board(self.config)
        image = np.pad(board.generateImage((900, 1400), marginSize=0), 50, constant_values=255)
        strict = copy.deepcopy(self.config)
        strict['min_charuco_corners'] = 105
        info = inspect_board(image, [[5000, 0, 500], [0, 5000, 750], [0, 0, 1]], strict)
        self.assertFalse(info['ok'])
        self.assertEqual(info['marker_count'], 63)
        self.assertEqual(info['charuco_count'], 104)
        self.assertIn('Only 104', info['error'])

    def test_handeye_and_external_recovery_with_holdout(self):
        samples, X, E, B = synthetic(self.config)
        result = solve_session(samples, self.config)
        self.assertTrue(result['quality_passed'])
        for actual, expected in [(result['T_ee_wrist'], X), (result['T_base_external'], E), (result['T_base_board'], B)]:
            actual = np.asarray(actual)
            self.assertLess(np.linalg.norm(actual[:3, 3] - expected[:3, 3]), .002)
            self.assertLess(Rotation.from_matrix(actual[:3, :3].T @ expected[:3, :3]).magnitude(), .005)
        self.assertEqual(result['holdout_count'], 4)

    def test_board_movement_in_holdout_fails_quality(self):
        samples, X, E, B = synthetic(self.config, noise=0)
        sample = samples[-1]
        moved = B.copy()
        moved[0, 3] += .04
        for key, camera_base in [(self.config['wrist_camera'], np.asarray(sample['T_base_ee']) @ X), (self.config['external_camera'], E)]:
            obs = sample['cameras'][key]
            C = np.linalg.inv(camera_base) @ moved
            obs['T_camera_board'] = C.tolist()
            obs['pixels'] = project(obs['points'], C, obs['K']).tolist()
        self.assertFalse(solve_session(samples, self.config)['quality_passed'])

    def test_fit_outlier_rejected_but_twelve_consistent_fits_still_required(self):
        samples, _, _, _ = synthetic(self.config, noise=.02)
        original = copy.deepcopy(samples)
        samples[2]['T_base_ee'][0][3] += .02
        result = solve_session(samples, self.config)
        self.assertTrue(result['quality_passed'])
        self.assertEqual(result['excluded_fit_indices'], [2])
        self.assertEqual(result['retained_fit_count'], 12)
        self.assertEqual(result['holdout_count'], 4)
        self.assertEqual(len(result['reprojection_errors']), len(samples))
        self.assertTrue(result['reprojection_errors'][2]['excluded_from_fit'])
        self.assertEqual(samples[-4:], original[-4:])

    def test_rejected_frames_do_not_count_toward_minimum(self):
        samples, _, _, _ = synthetic(self.config, noise=.02)
        samples[2]['T_base_ee'][0][3] += .02
        samples[3]['T_base_ee'][1][3] -= .02
        result = solve_session(samples, self.config)
        self.assertFalse(result['quality_passed'])
        self.assertEqual(result['retained_fit_count'], 11)
        self.assertEqual(result['additional_fit_samples_needed'], 1)
        self.assertEqual(result['holdout_count'], 4)
        self.assertTrue(all(not e['excluded_from_fit'] for e in result['reprojection_errors'] if e['role']=='holdout'))

    def test_third_inconsistent_fit_needs_replacement_and_exclusion_quota(self):
        samples, _, _, _ = synthetic(self.config, noise=.02, fit_count=14, holdout_count=3)
        for i, axis in [(0, 0), (1, 1), (3, 2)]:
            samples[i]['T_base_ee'][axis][3] += .025
        result = solve_session(samples, self.config)
        self.assertFalse(result['quality_passed'])
        self.assertEqual(result['retained_fit_count'], 11)
        self.assertEqual(result['additional_fit_samples_needed'], 1)
        self.assertTrue(result['pending_exclusion_fit_indices'])
        self.assertEqual(result['holdout_count'], 3)

    def test_fifteen_fits_allow_three_outliers_and_keep_twelve(self):
        samples, _, _, _ = synthetic(self.config, noise=.02, fit_count=15, holdout_count=3)
        for i, axis in [(0, 0), (1, 1), (3, 2)]:
            samples[i]['T_base_ee'][axis][3] += .025
        result = solve_session(samples, self.config)
        self.assertTrue(result['quality_passed'])
        self.assertEqual(result['retained_fit_count'], 12)
        self.assertEqual(result['excluded_fit_indices'], [0, 1, 3])
        self.assertEqual(result['additional_fit_samples_needed'], 0)
        self.assertEqual(result['holdout_count'], 3)

    def test_translation_only_is_rejected(self):
        samples, _, _, _ = synthetic(self.config)
        for i, sample in enumerate(samples):
            sample['T_base_ee'] = transform(np.eye(3), [i * .01, 0, .5]).tolist()
        with self.assertRaisesRegex(ValueError, 'rotation diversity'):
            solve_session(samples, self.config)

    def test_holdout_is_required(self):
        samples, _, _, _ = synthetic(self.config)
        with self.assertRaisesRegex(ValueError, 'holdout'):
            solve_session([s for s in samples if s['role'] == 'fit'], self.config)

    def test_stationary_following_off_capture_gate(self):
        pose = np.eye(4).tolist()
        history = [{'stamp_ns': int(t*1e9), 'action_enabled': False, 'T_base_ee': pose, 'joint_velocities': [0]*7} for t in [1., 1.1, 1.2, 1.3, 1.4]]
        packet = history[-1]
        np.testing.assert_equal(sample_ready(packet, history, self.config), pose)
        moving = copy.deepcopy(packet)
        moving['action_enabled'] = True
        with self.assertRaisesRegex(ValueError, 'following'):
            sample_ready(moving, history, self.config)
        moving['action_enabled'] = False
        moving['joint_velocities'][2] = .1
        with self.assertRaisesRegex(ValueError, 'moving'):
            sample_ready(moving, history, self.config)

    def test_pose_packet_exists_before_camera_extrinsics(self):
        obs = {'robot_state': {'cartesian_position': [.4, 0, .5, .1, .2, .3], 'joint_velocities': [0]*7}}
        packet = calibration_packet(obs, 123, {}, {})
        self.assertIsNotNone(packet['T_base_ee'])
        self.assertEqual(packet['cameras'], {})
        np.testing.assert_allclose(np.asarray(packet['T_base_ee'])[:3, 3], [.4, 0, .5])

    def test_apply_preserves_other_entries_and_makes_backup(self):
        session = Path(tempfile.mkdtemp(prefix='cali_apply_test_', dir=tempfile.gettempdir()))
        config = copy.deepcopy(self.config)
        config['calibration_file'] = str(session / 'calibration_info.json')
        original = {'other_serial_left': {'pose': [1, 2, 3, 0, 0, 0], 'timestamp': 1}}
        target = Path(config['calibration_file'])
        target.write_text(json.dumps(original))
        current_calibration = Path(self.config['calibration_file'])
        original_bytes = current_calibration.read_bytes() if current_calibration.exists() else None
        serials = configured_serials()
        report = {'quality_passed': True, 'input_sha256': {}, 'config': config,
                  'camera_serials': {k: serials[k] for k in [config['wrist_camera'], config['external_camera']]},
                  'T_ee_wrist': np.eye(4).tolist(), 'T_base_external': transform(np.eye(3), [1, 0, 1]).tolist()}
        apply_result(session, report)
        saved = json.loads(target.read_text())
        self.assertEqual(saved['other_serial_left'], original['other_serial_left'])
        self.assertIn(serials[config['wrist_camera']] + '_left', saved)
        self.assertEqual(len(list(session.glob('*.bak'))), 1)
        self.assertEqual(current_calibration.read_bytes() if current_calibration.exists() else None, original_bytes)
        report['quality_passed'] = False
        with self.assertRaisesRegex(ValueError, 'failed'):
            apply_result(session, report)

    def test_camera_to_base_inverse_for_uv(self):
        T = transform(np.eye(3), [1, 2, 0])
        point_base = np.array([[1, 2, 2.]])
        uv = project(point_base, np.linalg.inv(T), [[100, 0, 320], [0, 100, 240], [0, 0, 1]])
        np.testing.assert_allclose(uv, [[320, 240]])


if __name__ == '__main__':
    unittest.main(verbosity=2)
