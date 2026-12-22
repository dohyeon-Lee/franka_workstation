"""Capture validation/viewer. Uses a supplied runtime or read-only ROS observer."""
from collections import OrderedDict
from datetime import datetime
import json
import time
import threading

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import CompressedImage
from std_msgs.msg import String
from scipy.spatial.transform import Rotation

from .geometry import detect_board, project


def sample_ready(packet, history, config):
    if 'action_enabled' not in packet or 'T_base_ee' not in packet:
        raise ValueError('Calibration runtime pose metadata missing')
    if packet.get('action_enabled') is not False:
        raise ValueError('Robot movement/following must be OFF before capture')
    pose = np.asarray(packet.get('T_base_ee'), float)
    if pose.shape != (4, 4) or not np.isfinite(pose).all():
        raise ValueError('T_base_ee missing from the current observation')
    speed = np.asarray(packet.get('joint_velocities'), float)
    if speed.shape != (7,) or not np.isfinite(speed).all() or np.max(np.abs(speed)) > config['max_joint_speed_rad_s']:
        raise ValueError('Robot is moving or measured joint velocity is unavailable')
    window = config['stationary_window_s']
    recent = sorted([p for p in history if 0 <= packet['stamp_ns'] - p['stamp_ns'] <= (window + .15)*1e9], key=lambda p: p['stamp_ns'])
    if len(recent) < 3 or packet['stamp_ns'] - recent[0]['stamp_ns'] < window*1e9:
        raise ValueError('Wait at least 0.3 seconds after stopping the robot')
    for old in recent:
        previous = np.asarray(old.get('T_base_ee'), float)
        if old.get('action_enabled') is not False or previous.shape != (4, 4):
            raise ValueError('Wait for a stationary, following-OFF observation window')
        displacement = np.linalg.norm(previous[:3, 3] - pose[:3, 3])
        angle = Rotation.from_matrix(previous[:3, :3].T @ pose[:3, :3]).magnitude()
        if displacement > config['stationary_translation_m'] or angle > np.deg2rad(config['stationary_rotation_deg']):
            raise ValueError('Robot pose is not stationary yet')
    return pose


class Observer(Node):
    def __init__(self, config):
        super().__init__('franka_lab_camera_calibration_observer')
        self.config = config
        self.cache_lock = threading.RLock()
        self.packets = OrderedDict()
        self.images = {key: OrderedDict() for key in [config['wrist_camera'], config['external_camera']]}
        self.subscriptions_keepalive = [self.create_subscription(String, config['metadata_topic'], self.metadata, 50)]
        for camera in self.images:
            topic = config['image_topic_prefix'] + '/' + camera + '/image_raw/compressed'
            self.subscriptions_keepalive.append(self.create_subscription(CompressedImage, topic, self.image_callback(camera), 10))

    def metadata(self, message):
        try:
            packet = json.loads(message.data)
            if packet.get('schema_version') != 1:
                return
            with self.cache_lock:
                self.packets[int(packet['stamp_ns'])] = packet
                while len(self.packets) > 40:
                    self.packets.popitem(last=False)
        except (ValueError, KeyError):
            pass

    def image_callback(self, key):
        def receive(message):
            stamp = int(message.header.stamp.sec) * 10**9 + int(message.header.stamp.nanosec)
            image = cv2.imdecode(np.frombuffer(message.data, np.uint8), cv2.IMREAD_COLOR)
            if image is not None:
                with self.cache_lock:
                    self.images[key][stamp] = image
                    while len(self.images[key]) > 12:
                        self.images[key].popitem(last=False)
        return receive

    def latest(self):
        with self.cache_lock:
            return self._latest_locked()

    def _latest_locked(self):
        for stamp, packet in reversed(self.packets.items()):
            if all(stamp in images for images in self.images.values()):
                age = (self.get_clock().now().nanoseconds - stamp) / 1e9
                if not -0.1 <= age <= self.config['max_frame_age_s']:
                    raise ValueError('Camera stream is stale or uses a different ROS clock')
                return packet, {k: frames[stamp] for k, frames in self.images.items()}
        raise ValueError('Waiting for timestamp-matched images and /droid_ros/camera_calibration. Restart the updated robot node if needed.')


def capture_sample(node, role, session):
    packet, images = node.latest()
    with node.cache_lock:
        history = list(node.packets.values())
    pose = sample_ready(packet, history, node.config)
    sample = {'stamp_ns': packet['stamp_ns'], 'role': role, 'T_base_ee': pose.tolist(), 'cameras': {},
              'robot_diagnostics': packet.get('robot_diagnostics', {})}
    for key, image in images.items():
        item = packet['cameras'][key]
        if item.get('image_model') != 'ZED rectified RGB' or item.get('image_size') != [image.shape[1], image.shape[0]]:
            raise ValueError('Expected rectified images and matching calibration resolution')
        if not item.get('serial'):
            raise ValueError('Missing camera serial')
        # Existing extrinsics may be absent: detecting them is the purpose of this tool.
        try:
            camera = detect_board(image, item['K'], node.config)
        except ValueError as exc:
            raise ValueError(key + ': ' + str(exc)) from exc
        camera.update(serial=item['serial'], image_size=item['image_size'])
        sample['cameras'][key] = camera
    for previous_path in (session / 'samples').glob('*.json'):
        previous = json.loads(previous_path.read_text())
        if previous['stamp_ns'] == packet['stamp_ns']:
            raise ValueError('This frame was already captured')
        for key in images:
            if previous['cameras'][key]['serial'] != sample['cameras'][key]['serial']:
                raise ValueError('Camera identity changed during the session')
        delta = np.linalg.inv(np.asarray(previous['T_base_ee'])) @ pose
        if np.linalg.norm(delta[:3, 3]) < node.config['minimum_pose_translation_m'] and Rotation.from_matrix(delta[:3, :3]).magnitude() < np.deg2rad(node.config['minimum_pose_rotation_deg']):
            raise ValueError('Pose too similar to an existing sample. Change position/tilt before capturing.')
    count = len(list((session / 'samples').glob('*.json')))
    name = f'{count:04d}_{role}'
    for key, image in images.items():
        path = session / 'samples' / f'{name}_{key}.png'
        if not cv2.imwrite(str(path), image):
            raise ValueError('Could not save source image')
        sample['cameras'][key]['image_file'] = path.name
    with (session / 'samples' / f'{name}.json').open('x') as handle:
        json.dump(sample, handle, indent=2)
    print(f'Saved {name}; corners: ' + ', '.join(f'{k}={len(v["ids"])}' for k, v in sample['cameras'].items()), flush=True)


def show(config, session, result=None, source=None):
    node = source
    if source is None:
        rclpy.init(args=[])
        node = Observer(config)
        executor = SingleThreadedExecutor()
        executor.add_node(node)
        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()
    warning_time = 0
    try:
        while rclpy.ok():
            time.sleep(.08)
            if source is not None:
                source.poll()
            try:
                packet, images = node.latest()
                for key, image in images.items():
                    view = image.copy()
                    if result is not None:
                        G = np.asarray(packet.get('T_base_ee'), float)
                        if G.shape != (4, 4):
                            raise ValueError('Updated robot pose metadata is missing')
                        T_base_camera = (G @ np.asarray(result['T_ee_wrist']) if key == config['wrist_camera'] else np.asarray(result['T_base_external']))
                        if packet['cameras'][key]['serial'] != result['camera_serials'][key]:
                            raise ValueError('Live camera serial differs from calibration')
                        K = np.asarray(packet['cameras'][key]['K'])
                        T_camera_base = np.linalg.inv(T_base_camera)
                        try:
                            measured = detect_board(image, K, config)
                            prediction = project(measured['points'], T_camera_base @ np.asarray(result['T_base_board']), K)
                            observed = np.asarray(measured['pixels'])
                            rmse = float(np.sqrt(np.mean(np.sum((prediction-observed)**2, axis=1))))
                            for actual, predicted in zip(observed, prediction):
                                cv2.circle(view, tuple(np.rint(actual).astype(int)), 3, (0, 255, 0), -1)
                                cv2.drawMarker(view, tuple(np.rint(predicted).astype(int)), (255, 0, 255), cv2.MARKER_CROSS, 7, 1)
                            cv2.putText(view, f'Board reprojection: {rmse:.2f}px', (15, 80), cv2.FONT_HERSHEY_SIMPLEX, .6, (255, 255, 255), 2)
                        except ValueError as exc:
                            cv2.putText(view, 'Board not detected / not visible', (15, 80), cv2.FONT_HERSHEY_SIMPLEX, .6, (0, 0, 255), 2)
                        try:
                            # This point is the DROID end-effector origin, not necessarily a fingertip.
                            point_base = (G @ np.r_[config['eef_point_offset_m'], 1.])[:3]
                            uv = project(point_base.reshape(1, 3), T_camera_base, K)[0]
                            u, v = np.rint(uv).astype(int)
                            if 0 <= u < image.shape[1] and 0 <= v < image.shape[0]:
                                cv2.drawMarker(view, (u, v), (0, 255, 255), cv2.MARKER_CROSS, 24, 2)
                                cv2.putText(view, 'EEF origin', (u+10, v), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 255, 255), 1)
                        except ValueError:
                            pass
                    cv2.putText(view, key, (15, 25), cv2.FONT_HERSHEY_SIMPLEX, .7, (0, 255, 0), 2)
                    cv2.putText(view, 'SPACE: sample/overlay | H: holdout | Q: finish', (15, 50), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
                    scale = min(1., config['view_max_width'] / view.shape[1], config['view_max_height'] / view.shape[0])
                    view = cv2.resize(view, None, fx=scale, fy=scale)
                    cv2.imshow('Calibration: ' + key, view)
                key = cv2.waitKey(1) & 0xff
                if key in (ord('q'), 27):
                    break
                if result is None and key in (32, ord('h')):
                    try:
                        capture_sample(node, 'fit' if key == 32 else 'holdout', session)
                    except (ValueError, KeyError) as exc:
                        print('Not captured:', exc, flush=True)
                elif result is not None and key == 32:
                    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S_%f')
                    for camera, image in images.items():
                        if camera == config['external_camera']:
                            # Save an independent visual check, without treating it as a fit sample.
                            T = np.linalg.inv(np.asarray(result['T_base_external']))
                            point = (np.asarray(packet['T_base_ee']) @ np.r_[config['eef_point_offset_m'], 1.])[:3]
                            uv = project(point.reshape(1, 3), T, packet['cameras'][camera]['K'])[0]
                            overlay = image.copy()
                            cv2.drawMarker(overlay, tuple(np.rint(uv).astype(int)), (0, 255, 255), cv2.MARKER_CROSS, 24, 2)
                            cv2.imwrite(str(session / f'verify_{timestamp}.png'), overlay)
                            print('Saved EEF overlay to', session, flush=True)
            except (ValueError, KeyError) as exc:
                if time.monotonic() - warning_time > 3:
                    print(str(exc), flush=True)
                    warning_time = time.monotonic()
    except KeyboardInterrupt:
        pass
    finally:
        cv2.destroyAllWindows()
        if source is None:
            executor.shutdown(timeout_sec=2)
            spin_thread.join(timeout=2)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
