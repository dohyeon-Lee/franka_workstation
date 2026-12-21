"""Synthetic-only geometry and LeRobot round-trip tests. No RobotEnv instance."""
import copy
import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import rclpy
from std_msgs.msg import String

from droid.camera_utils.recording_metadata import calibration_packet, image_intrinsics, pose_matrix
from droid.misc.transformations import change_pose_frame

DIRECTORY = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('camera_test_collector', DIRECTORY / 'droid_robot_env/lerobot_dataset_collector_node.py')
module = importlib.util.module_from_spec(spec)
sys.modules[spec.name] = module
spec.loader.exec_module(module)
Collector = module.LeRobotDatasetCollectorNode


class CameraRecordingTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.workspace = Path(tempfile.mkdtemp(prefix='camera_recording_', dir=tempfile.gettempdir()))
        rclpy.init(args=['test', '--ros-args', '--params-file', str(DIRECTORY / 'config/lerobot_dataset_collector.yaml'),
                         '-p', f'dataset_root:={cls.workspace}', '-p', 'dataset_name:=synthetic',
                         '-p', 'language_instruction:=synthetic test', '-p', 'use_lerobot_videos:=true'])

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = Collector()
        self.keys = ['wrist_left', 'side_view_1_left']
        self.stamp = self.node.get_clock().now().nanoseconds
        self.obs = {
            'image': {k: np.zeros((64, 64, 3), np.uint8) for k in self.keys},
            'camera_intrinsics': {k: [[100, 0, 64], [0, 100, 64], [0, 0, 1]] for k in self.keys},
            'camera_extrinsics': {'wrist_left': [0.3, 0.1, 0.5, 0, 0, 0],
                                  'wrist_left_gripper_offset': [0.02, 0, 0.05, 0, 0, 0],
                                  'side_view_1_left': [1, 0, 1, 0, 0, 0]},
        }
        self.sources = {k: {'serial': 'test-' + k, 'native_size': (128, 128), 'calibration_timestamp': 1.0} for k in self.keys}
        self.packet = calibration_packet(self.obs, self.stamp, self.sources, {'sha256': 'synthetic'})
        self.node.latest.images = copy.deepcopy(self.obs['image'])
        self.node.latest.image_stamps_ns = {k: self.stamp for k in self.keys}
        self.node.latest.image_encodings = {k: 'rgb8' for k in self.keys}
        self.install_packet(self.packet)

    def tearDown(self):
        self.node.destroy_node()

    def install_packet(self, packet):
        msg = String()
        msg.data = json.dumps(packet)
        self.node._on_camera_metadata(msg)

    def test_intrinsics_project_resized_image(self):
        K = np.array([[100, 0, 64], [0, 200, 48], [0, 0, 1]])
        resized = np.asarray(image_intrinsics(K, (128, 96), (64, 48)))
        point = np.array([.2, .3, 1])
        np.testing.assert_allclose((resized @ point)[:2], (K @ point)[:2] / 2)

    def test_wrist_transform_changes_with_robot_pose(self):
        offset = [0.02, 0, 0.05, 0.1, 0, 0]
        for ee_pose in ([0, 0, .5, 0, 0, 0], [.3, 0, .5, 0, 0, .8]):
            self.obs['camera_extrinsics']['wrist_left_gripper_offset'] = offset
            self.obs['camera_extrinsics']['wrist_left'] = change_pose_frame(offset, ee_pose)
            camera = calibration_packet(self.obs, self.stamp, self.sources, {})['cameras']['wrist_left']
            np.testing.assert_allclose(camera['T_base_camera'], np.asarray(pose_matrix(ee_pose)) @ np.asarray(camera['T_ee_camera']), atol=1e-8)

    def test_missing_extrinsics_prevents_recording(self):
        self.obs['camera_extrinsics'].pop('side_view_1_left')
        packet = calibration_packet(self.obs, self.stamp, self.sources, {})
        self.assertFalse(packet['cameras']['side_view_1_left']['valid'])
        self.assertNotIn('T_base_camera', packet['cameras']['side_view_1_left'])
        self.install_packet(packet)
        self.node._start_episode()
        self.assertFalse(self.node.recording)

    def test_exact_stamp_pairing(self):
        second = copy.deepcopy(self.packet)
        second['stamp_ns'] += 1
        second['cameras']['wrist_left']['K'][0][0] = 333
        self.install_packet(second)
        matched = self.node._matched_camera_metadata()
        self.assertEqual(matched['wrist_left']['camera']['K'][0][0], 50)
        self.node.latest.image_stamps_ns['wrist_left'] = self.stamp + 1
        self.assertEqual(self.node._matched_camera_metadata()['wrist_left']['camera']['K'][0][0], 333)

    def test_unmatched_stamp_rejected(self):
        self.node.latest.image_stamps_ns['wrist_left'] += 10
        with self.assertRaisesRegex(ValueError, 'timestamp-matched'):
            self.node._matched_camera_metadata()

    def test_stale_image_rejected(self):
        self.node.latest.image_stamps_ns['wrist_left'] = self.stamp - 5_000_000_000
        with self.assertRaisesRegex(ValueError, 'stale'):
            self.node._matched_camera_metadata()

    def test_size_mismatch_rejected(self):
        self.node.latest.images['wrist_left'] = np.zeros((32, 32, 3), np.uint8)
        with self.assertRaisesRegex(ValueError, 'image size'):
            self.node._matched_camera_metadata()

    def test_legacy_schema_not_overwritten(self):
        destination = self.workspace / 'legacy'
        self.node.lerobot_root = destination
        (destination / 'meta').mkdir(parents=True, exist_ok=True)
        target = destination / 'meta/info.json'
        original = '{"features": {}}'
        target.write_text(original)
        with self.assertRaisesRegex(ValueError, 'new dataset_name'):
            self.node._prepare_dataset_dir()
        self.assertEqual(target.read_text(), original)

    def test_missing_camera_rejected(self):
        self.node.latest.images.pop('side_view_1_left')
        self.node._start_episode()
        self.assertFalse(self.node.recording)

    def test_lerobot_video_and_matrices_roundtrip(self):
        self.node.dataset_dir = self.workspace / 'roundtrip'
        self.node.lerobot_root = self.node.dataset_dir / 'lerobot'
        self.node.dataset_dir.mkdir()
        steps = []
        for index in range(2):
            metadata = copy.deepcopy(self.node._matched_camera_metadata())
            metadata['wrist_left']['camera']['T_base_camera'][0][3] += index * .1
            steps.append({'timestamp': self.stamp / 1e9 + index / 15, 'action': [0.] * 8,
                          'states': {k: [0.] * n for k, n in zip(self.node.state_keys, [8, 8, 7, 1])},
                          'images': copy.deepcopy(self.obs['image']),
                          'image_encodings': {k: 'rgb8' for k in self.keys}, 'camera_metadata': metadata})
        self.node._save_lerobot_episode(steps, True)
        if hasattr(self.node.lerobot_dataset, 'finalize'):
            self.node.lerobot_dataset.finalize()
        info = json.loads((self.node.lerobot_root / 'meta/info.json').read_text())
        self.assertIn('observation.camera_intrinsics.wrist_left', info['features'])
        self.assertEqual(info['features']['observation.camera_extrinsics.wrist_left']['shape'], [4, 4])
        import pyarrow.parquet as pq
        rows = []
        for path in (self.node.lerobot_root / 'data').rglob('*.parquet'):
            rows.extend(pq.read_table(path).to_pylist())
        self.assertEqual(len(rows), 2)
        for i, row in enumerate(rows):
            np.testing.assert_allclose(row['observation.camera_intrinsics.wrist_left'], [[50, 0, 32], [0, 50, 32], [0, 0, 1]])
            self.assertAlmostEqual(row['observation.camera_extrinsics.wrist_left'][0][3], .3 + i * .1)
            self.assertEqual(row['observation.camera_stamp_ns.wrist_left'], self.stamp)
        note = json.loads((self.node.lerobot_root / 'meta/camera_calibration/episode_000000.json').read_text())
        self.assertEqual(note['first_frame']['wrist_left']['provenance']['sha256'], 'synthetic')
        self.assertTrue(list((self.node.lerobot_root / 'videos').rglob('*.mp4')))
        print('Synthetic round-trip artifacts:', self.node.lerobot_root)


if __name__ == '__main__':
    unittest.main(verbosity=2)
