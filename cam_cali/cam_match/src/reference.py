"""Decode one fixed frame, without connecting to cameras or the robot."""
import json
from pathlib import Path
import shutil
import subprocess

import cv2
import numpy as np


def inside(root, relative):
    path = (root / relative).resolve()
    if not path.is_relative_to(root):
        raise ValueError('Video path points outside the dataset.')
    if not path.is_file():
        raise ValueError(f'File not found: {path}')
    return path


def lerobot_video(root, episode, key):
    info_file = root / 'meta/info.json'
    if not info_file.is_file():
        raise ValueError(f'Missing reference dataset at {root}. Set dataset.root in '
                         'cam_cali/cam_match/config.yaml.in and rerun ./install.sh.')
    info = json.loads(info_file.read_text())
    parquet = sorted((root / 'meta/episodes').rglob('*.parquet'))
    row = None
    if parquet:
        import pyarrow.parquet as pq
        for path in parquet:
            names = pq.read_schema(path).names
            prefix = f'videos/{key}/'
            columns = ['episode_index', 'length'] + [prefix + suffix for suffix in
                       ('chunk_index', 'file_index', 'from_timestamp')]
            if prefix+'chunk_index' not in names:
                choices = [name[len('videos/'):-len('/chunk_index')] for name in names
                           if name.startswith('videos/') and name.endswith('/chunk_index')]
                raise ValueError(f'No dataset.video_key={key}. Available keys: {choices}')
            for candidate in pq.read_table(path, columns=columns).to_pylist():
                if candidate['episode_index'] == episode:
                    row = candidate
                    break
            if row is not None:
                break
        if row is None:
            raise ValueError(f'Episode {episode} not found.')
        prefix = f'videos/{key}/'
        relative = info['video_path'].format(
            video_key=key, chunk_index=row[prefix+'chunk_index'],
            file_index=row[prefix+'file_index'])
        start = float(row[prefix+'from_timestamp'])
    else:
        with (root / 'meta/episodes.jsonl').open() as stream:
            for line in stream:
                candidate = json.loads(line) if line.strip() else None
                if candidate is not None and candidate['episode_index'] == episode:
                    row = candidate
                    break
        if row is None:
            raise ValueError(f'Episode {episode} not found.')
        relative = info['video_path'].format(
            video_key=key, episode_index=episode,
            episode_chunk=episode // int(info.get('chunks_size', 1000)))
        start = 0.0
    return inside(root, relative), float(info['fps']), int(row['length']), start


def load_reference(settings, config_dir):
    root = (Path(config_dir) / Path(settings['root']).expanduser()).resolve()
    episode, frame = settings['episode_index'], settings['frame_index']
    for value in (episode, frame):
        if type(value) is not int or value < 0:
            raise ValueError('episode_index and frame_index must be nonnegative integers.')
    key = settings['video_key']
    manifest_path = root / 'manifest.json'
    if manifest_path.exists():
        manifest = json.loads(manifest_path.read_text())
        if manifest['episode_index'] != episode:
            raise ValueError(f'This reference video set contains ep{manifest["episode_index"]}. '
                             'Change dataset.root to select a different episode.')
        aliases = {'observation.images.image': 'external',
                   'observation.images.wrist_image': 'wrist'}
        video = manifest['videos'][aliases.get(key, key)]
        path = inside(root, video['file'])
        fps, length, start = float(manifest['fps']), int(manifest['frames']), float(video.get('start_s', 0))
    else:
        path, fps, length, start = lerobot_video(root, episode, key)
    if not fps > 0 or start < 0 or frame >= length:
        raise ValueError(f'Frame out of range: episode {episode} has frames 0 to {length-1}.')
    # System FFmpeg supports AV1 collection videos as well as H.264 references;
    # this Conda OpenCV build cannot decode the original AV1 files reliably.
    ffmpeg = '/usr/bin/ffmpeg' if Path('/usr/bin/ffmpeg').is_file() else shutil.which('ffmpeg')
    if not ffmpeg:
        raise ValueError('Reading the reference video requires ffmpeg.')
    result = subprocess.run([ffmpeg, '-nostdin', '-v', 'error', '-threads', '1',
                             '-ss', f'{start + frame / fps:.9f}', '-i', str(path),
                             '-frames:v', '1', '-threads', '1', '-f', 'image2pipe',
                             '-vcodec', 'png', 'pipe:1'], capture_output=True, timeout=30)
    if result.returncode or not result.stdout:
        raise ValueError(f'Cannot read video frame: {path} / {frame}: '
                         + result.stderr.decode(errors='replace')[-500:])
    image = cv2.imdecode(np.frombuffer(result.stdout, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f'Cannot decode video frame: {path} / {frame}')
    return image, {'root': str(root), 'path': str(path), 'episode': episode,
                   'frame': frame, 'fps': fps, 'video_key': key}
