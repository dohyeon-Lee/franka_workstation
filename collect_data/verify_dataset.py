"""Read-only integrity checks for a split LeRobot v3 collection directory."""
import argparse
import json
from pathlib import Path

import av
import numpy as np
import pyarrow.parquet as pq


def require(ok, message):
    if not ok:
        raise ValueError(message)


def verify_video(path, shape, fps, count):
    last = None
    repeated = []
    with av.open(str(path)) as container:
        stream = container.streams.video[0]
        require(stream.average_rate == fps, f'Unexpected FPS in {path}')
        decoded = 0
        for index, frame in enumerate(container.decode(stream)):
            require(not frame.is_corrupt and frame.pts is not None, f'Corrupt frame {index} in {path}')
            require(abs(float(frame.pts * frame.time_base) - index / fps) < 0.001,
                    f'Unexpected presentation timestamp at frame {index} in {path}')
            rgb = frame.to_ndarray(format='rgb24')
            require(list(rgb.shape) == shape, f'Unexpected image shape in {path}')
            if last is not None and np.array_equal(last, rgb):
                repeated.append(index)
            last = rgb
            decoded += 1
        require(decoded == count, f'{path}: expected {count} frames, decoded {decoded}')
        return dict(codec=stream.codec_context.name, shape=shape, decoded=decoded,
                    identical_to_previous=repeated)


def verify(root):
    info = json.loads((root / 'meta/info.json').read_text())
    fps = info['fps']
    data = pq.read_table(root / 'data').sort_by('index').to_pydict()
    n = len(data['index'])
    require(n == info['total_frames'] and n > 0, 'Invalid frame count')
    require(np.array_equal(data['index'], np.arange(n)), 'Invalid global indices')
    columns = {k: np.asarray(v) for k, v in data.items()}
    for key, values in columns.items():
        require(np.isfinite(values).all(), f'Invalid numeric values in {key}')
    state = columns['observation.state']
    action = columns['action']
    require(state.shape == (n, 24) and action.shape == (n, 8), 'Unexpected state or action shape')
    parts = [columns['observation.' + k].reshape(n, -1) for k in
             ('joint_positions', 'joint_velocities', 'cartesian_position', 'gripper_position')]
    require(np.array_equal(state, np.concatenate(parts, axis=1)), 'State fields disagree')
    grip = parts[-1].ravel()
    cameras = ['wrist_left', 'side_view_1_left']
    episodes = pq.read_table(root / 'meta/episodes').sort_by('episode_index').to_pylist()
    require(len(episodes) == info['total_episodes'], 'Invalid episode count')
    videos = {}
    results = []
    offset = 0
    for i, episode in enumerate(episodes):
        length = episode['length']
        rows = slice(offset, offset + length)
        require(episode['episode_index'] == i and episode['dataset_from_index'] == offset
                and episode['dataset_to_index'] == offset + length and length > 0, 'Invalid episode bounds')
        require(np.all(columns['episode_index'][rows] == i), 'Episode indices disagree')
        require(np.array_equal(columns['frame_index'][rows], np.arange(length)), 'Frame index gap')
        require(np.allclose(columns['timestamp'][rows], np.arange(length)/fps, atol=1e-5, rtol=0),
                'Invalid episode timestamps')
        require(np.array_equal(columns['done'][rows], np.arange(length) == length-1), 'Invalid done flags')
        success = columns['success'][rows]
        require(np.all(success == success[0]) and success[0] in (0, 1), 'Inconsistent labels')
        outcome = 'success' if success[0] else 'failure'
        if root.parent.name in ('success', 'failure'):
            require(outcome == root.parent.name, 'Outcome folder disagrees with labels')
        sidecar = json.loads((root / f'meta/camera_calibration/episode_{i:06d}.json').read_text())
        require(sidecar['episode_index'] == i, 'Wrong calibration sidecar')
        recording = columns['observation.recording_timestamp'][rows]
        require(np.all(np.diff(recording) > 0), 'Recording clock went backwards or stopped')
        stamps = []
        timing = {}
        for camera in cameras:
            key = 'observation.images.' + camera
            meta = 'videos/' + key + '/'
            file = root / info['video_path'].format(video_key=key,
                chunk_index=episode[meta+'chunk_index'], file_index=episode[meta+'file_index'])
            start = episode[meta+'from_timestamp'] * fps
            end = episode[meta+'to_timestamp'] * fps
            require(abs(start - videos.get(file, (0, None))[0]) < .01 and abs(end-start-length) < .01,
                    'Video offsets disagree with episode length')
            shape = info['features'][key]['shape']
            videos[file] = (round(end), shape)
            require(np.all(columns['observation.camera_image_size.'+camera][rows] == shape[1::-1]),
                    'Camera size disagrees with video')
            stamp = columns['observation.camera_stamp_ns.'+camera][rows]
            require(np.all(stamp > 0) and np.all(np.diff(stamp) >= 0), 'Camera timestamps invalid')
            stamps.append(stamp)
            timing[camera] = dict(repeated_stamp_frames=(np.flatnonzero(np.diff(stamp) == 0)+1).tolist(),
                                  median_publication_age_ms=round(float(np.median(recording-stamp/1e9)*1000), 3))
        skew = np.abs(stamps[0]-stamps[1])
        results.append(dict(episode=i, outcome=outcome, frames=length,
                            calibration=sidecar.get('calibration_status'), timing=timing,
                            unequal_camera_stamps=np.flatnonzero(skew).tolist(),
                            max_skew_ms=round(float(skew.max()/1e6), 3)))
        offset += length
    require(offset == n, 'Episode lengths do not cover all rows')
    return dict(frames=n, fps=fps, seconds=n/fps, episodes=results,
                state_shape=state.shape, action_shape=action.shape,
                distinct_actions=len(np.unique(action, axis=0)), distinct_states=len(np.unique(state, axis=0)),
                gripper_state_range=[float(grip.min()), float(grip.max())],
                gripper_out_of_range=int(np.count_nonzero((grip < 0) | (grip > 1))),
                gripper_action_range=[float(action[:, -1].min()), float(action[:, -1].max())],
                videos={str(p.relative_to(root)): verify_video(p, shape, fps, count)
                        for p, (count, shape) in videos.items()})


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('root', type=Path, help='Path to success/lerobot or failure/lerobot')
    print(json.dumps(verify(parser.parse_args().root), indent=2))
