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
        raise ValueError('영상 경로가 데이터셋 밖을 가리킵니다.')
    if not path.is_file():
        raise ValueError(f'파일이 없습니다: {path}')
    return path


def lerobot_video(root, episode, key):
    info = json.loads((root / 'meta/info.json').read_text())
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
                raise ValueError(f'dataset.video_key={key}가 없습니다. 선택 가능: {choices}')
            for candidate in pq.read_table(path, columns=columns).to_pylist():
                if candidate['episode_index'] == episode:
                    row = candidate
                    break
            if row is not None:
                break
        if row is None:
            raise ValueError(f'에피소드 {episode}가 없습니다.')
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
            raise ValueError(f'에피소드 {episode}가 없습니다.')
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
            raise ValueError('episode_index/frame_index는 0 이상의 정수여야 합니다.')
    key = settings['video_key']
    manifest_path = root / 'manifest.json'
    if manifest_path.exists():
        manifest = json.loads(manifest_path.read_text())
        if manifest['episode_index'] != episode:
            raise ValueError(f'이 비교 영상 묶음은 ep{manifest["episode_index"]}입니다. '
                             '다른 에피소드는 dataset.root도 변경하세요.')
        aliases = {'observation.images.image': 'external',
                   'observation.images.wrist_image': 'wrist'}
        video = manifest['videos'][aliases.get(key, key)]
        path = inside(root, video['file'])
        fps, length, start = float(manifest['fps']), int(manifest['frames']), float(video.get('start_s', 0))
    else:
        path, fps, length, start = lerobot_video(root, episode, key)
    if not fps > 0 or start < 0 or frame >= length:
        raise ValueError(f'프레임 범위 오류: ep{episode}는 0~{length-1} 프레임입니다.')
    # System FFmpeg supports AV1 collection videos as well as H.264 references;
    # this Conda OpenCV build cannot decode the original AV1 files reliably.
    ffmpeg = '/usr/bin/ffmpeg' if Path('/usr/bin/ffmpeg').is_file() else shutil.which('ffmpeg')
    if not ffmpeg:
        raise ValueError('기준 영상 읽기에 ffmpeg가 필요합니다.')
    result = subprocess.run([ffmpeg, '-nostdin', '-v', 'error', '-threads', '1',
                             '-ss', f'{start + frame / fps:.9f}', '-i', str(path),
                             '-frames:v', '1', '-threads', '1', '-f', 'image2pipe',
                             '-vcodec', 'png', 'pipe:1'], capture_output=True, timeout=30)
    if result.returncode or not result.stdout:
        raise ValueError(f'영상 프레임을 읽을 수 없습니다: {path} / {frame}: '
                         + result.stderr.decode(errors='replace')[-500:])
    image = cv2.imdecode(np.frombuffer(result.stdout, np.uint8), cv2.IMREAD_COLOR)
    if image is None:
        raise ValueError(f'영상 프레임 디코딩 실패: {path} / {frame}')
    return image, {'root': str(root), 'path': str(path), 'episode': episode,
                   'frame': frame, 'fps': fps, 'video_key': key}
