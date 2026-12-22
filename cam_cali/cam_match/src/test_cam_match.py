"""Hardware-free reference decoding and startup/cleanup checks."""
from contextlib import contextmanager
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import cv2
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from cam_cali.cam_match.src.main import load_config, run_live
from cam_cali.cam_match.src.reference import load_reference

CONFIG = Path(__file__).resolve().parents[1] / 'config.yaml'


class CameraMatchTests(unittest.TestCase):
    def test_missing_reference_is_actionable(self):
        config = load_config(CONFIG)
        with tempfile.TemporaryDirectory() as directory:
            settings = dict(config['dataset'], root=directory)
            with self.assertRaisesRegex(ValueError, 'dataset.root'):
                load_reference(settings, CONFIG.parent)

    def test_manifest_episode_and_real_decoding(self):
        import subprocess
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            subprocess.run(['ffmpeg', '-nostdin', '-loglevel', 'error', '-f', 'lavfi',
                            '-i', 'color=size=320x180:rate=15', '-frames:v', '2',
                            '-c:v', 'mpeg4', str(root / 'test.mp4')], check=True)
            manifest = dict(episode_index=18, fps=15, frames=2,
                            videos={'external': {'file': 'test.mp4'}})
            (root / 'manifest.json').write_text(json.dumps(manifest))
            settings = dict(root='.', episode_index=18, frame_index=0,
                            video_key='observation.images.image')
            image, meta = load_reference(settings, root)
            self.assertEqual((meta['episode'], meta['frame']), (18, 0))
            self.assertEqual(image.shape, (180, 320, 3))
            settings['episode_index'] = 13
            with self.assertRaisesRegex(ValueError, 'ep18'):
                load_reference(settings, root)

    def test_v3_shared_video_episode_offset(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root / 'meta/episodes/chunk-000').mkdir(parents=True)
            (root / 'video.mp4').touch()
            (root / 'meta/info.json').write_text(json.dumps({
                'fps': 15, 'video_path': 'video.mp4'}))
            key = 'observation.images.image'
            pq.write_table(pa.Table.from_pylist([{
                'episode_index': 18, 'length': 30,
                f'videos/{key}/chunk_index': 0, f'videos/{key}/file_index': 2,
                f'videos/{key}/from_timestamp': 4.0,
            }]), root / 'meta/episodes/chunk-000/file-000.parquet')
            settings = dict(root=str(root), episode_index=18, frame_index=3, video_key=key)
            with patch('cam_cali.cam_match.src.reference.subprocess.run') as decode:
                decode.return_value.returncode = 0
                decode.return_value.stdout = cv2.imencode('.png', np.zeros((10, 20, 3), np.uint8))[1].tobytes()
                load_reference(settings, root)
                args = decode.call_args.args[0]
                self.assertEqual(args[args.index('-ss')+1], '4.200000000')
                settings['frame_index'] = 30
                with self.assertRaisesRegex(ValueError, 'Frame out of range'):
                    load_reference(settings, root)
                self.assertEqual(decode.call_count, 1)

    def test_home_before_external_camera_and_cleanup_on_error(self):
        events = []

        @contextmanager
        def home(settings):
            events.append('home')
            try:
                yield
            finally:
                events.append('home_close')

        class Views:
            def __init__(self, config, camera_keys):
                self.assert_keys = camera_keys
                events.append(tuple(camera_keys))

            def read(self):
                return {'side_view_1_left': np.zeros((10, 20, 3), np.uint8)}

            def close(self):
                events.append('camera_close')

        class Viewer:
            def __init__(self, *args):
                events.append('viewer')

            def run(self, read, hz):
                self.image = read()
                events.append('preview')
                raise ValueError('test camera failure')

            def close(self):
                events.append('viewer_close')

        @contextmanager
        def lock(_):
            yield

        with patch('cam_cali.cam_match.src.main.acquire_control_lock', lock):
            with self.assertRaisesRegex(ValueError, 'test camera failure'):
                run_live(load_config(CONFIG), None, {}, Viewer, home, Views)
        self.assertEqual(events, ['viewer', 'home', ('side_view_1_left',), 'preview',
                                  'camera_close', 'home_close', 'viewer_close'])


if __name__ == '__main__':
    unittest.main()
