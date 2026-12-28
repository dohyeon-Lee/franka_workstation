"""Calibration-only ROS publisher + existing NUC RPC. No GELLO or collector."""
from collections import OrderedDict
import fcntl
import json
from pathlib import Path
import subprocess
import threading
import time

import cv2
import numpy as np

from .geometry import matrix_pose6


def check_home(config):
    from droid.misc.parameters import nuc_ip
    if config['runtime']['nuc_endpoint'] != f'tcp://{nuc_ip}:4242':
        raise ValueError('Preflight is configured for the lab NUC only')
    script = Path(__file__).resolve().parents[2] / 'check_posture.sh'
    target = json.dumps(config['motion']['home_joints_rad'], allow_nan=False)
    subprocess.run([str(script), '--home'], input=target, text=True, check=True, timeout=25)


class RobotConnection:
    def __init__(self, config, allow_initialize, client=None):
        self.hardware = client is None
        if self.hardware:
            if allow_initialize:
                check_home(config)
            import zerorpc
            client = zerorpc.Client(timeout=3, heartbeat=20)
            client.connect(config['runtime']['nuc_endpoint'])
        self.client = client
        self.config = config
        self.motion_started = False
        self.last_state_stamp = None
        self.last_state_change = time.monotonic()
        self.packet_status_false_count = 0
        try:
            methods = client._zerorpc_list()
            required = {'get_robot_state', 'update_teleop_pose', 'update_joints', 'is_running_policy'}
            if not required.issubset(methods):
                raise ValueError('NUC is missing required RPC methods: ' + str(sorted(required - set(methods))))
            can_start = allow_initialize and config['runtime']['initialize_controller_if_needed']
            if 'controller_status' in methods:
                status = client.controller_status()
                mode = status['state']
                if mode != 'active':
                    if not can_start or mode not in ('idle', 'recovery') or not status.get('session'):
                        raise RuntimeError(f'NUC controller is {mode}. No initialization allowed.')
                    # The RPC process may have changed since the first preflight.
                    # Recheck the hardware after obtaining the new session ID.
                    if mode == 'recovery' and self.hardware:
                        check_home(config)
                    print(f'NUC {mode}: starting one controller session after preflight.', flush=True)
                    client.launch_controller(status['session'], timeout=30)
                    client.launch_robot(timeout=30)
                self.state()
            else:
                # Older NUC versions signal a fresh backend through missing interfaces.
                try:
                    self.state()
                except Exception as exc:
                    missing = 'AttributeError' in str(exc) and any(
                        name in str(exc) for name in ("'_robot'", "'_gripper'"))
                    if not (can_start and missing):
                        raise
                    print('Initializing a fresh legacy NUC controller.', flush=True)
                    client.launch_controller(timeout=30)
                    client.launch_robot(timeout=30)
                    self.state()
        except BaseException:
            client.close()
            raise

    def state(self):
        state, stamps = self.client.get_robot_state()
        q = np.asarray(state['joint_positions'], float)
        velocity = np.asarray(state['joint_velocities'], float)
        pose = np.asarray(state['cartesian_position'], float)
        if q.shape != (7,) or velocity.shape != (7,) or pose.shape != (6,) or not np.isfinite(np.r_[q, velocity, pose]).all():
            raise ValueError('Invalid NUC robot state')
        stamp = (stamps.get('robot_timestamp_seconds'), stamps.get('robot_timestamp_nanos'))
        if None in stamp:
            raise ValueError('NUC hardware state timestamps are unavailable')
        if stamp != self.last_state_stamp:
            self.last_state_change = time.monotonic()
            self.last_state_stamp = stamp
        elif time.monotonic() - self.last_state_change > self.config['max_frame_age_s']:
            raise ValueError('NUC is returning stale hardware robot states')
        # In this Polymetis Franka client this is a heuristic: False means
        # all tau_J_d values matched the preceding cycle. It is not a motion
        # acknowledgement or the libfranka current_errors/error_code field.
        # See FrankaTorqueControlClient::updateServerCommand in the NUC source.
        if state.get('prev_command_successful') is False:
            self.packet_status_false_count += 1
        # Some NUC versions expose the actual fault code; never treat an
        # omitted field as proof that the hardware has no errors.
        if state.get('error_code') is not None and int(state['error_code']) != 0:
            raise ValueError('NUC reports hardware error_code=' + str(state['error_code']))
        return state, stamps

    def home(self):
        if self.hardware:
            check_home(self.config)
        target = np.asarray(self.config['motion']['home_joints_rad'], float)
        tolerance = float(self.config['motion'].get('home_joint_tolerance_rad', .04))
        if not np.isfinite(tolerance) or not 0 < tolerance <= .06:
            raise ValueError('HOME joint arrival tolerance must be in (0, 0.06] rad')
        print('Moving to HOME with the DROID joint reset. The gripper will not open.', flush=True)
        self.motion_started = True
        self.client.update_joints(target.tolist(), False, True, None, timeout=30)
        state, _ = self.state()
        errors = np.asarray(state['joint_positions']) - target
        worst = int(np.argmax(np.abs(errors)))
        if np.abs(errors[worst]) > tolerance:
            # The installed NUC implementation can swallow a move RPC error.
            raise ValueError('HOME target was not reached: J%d error=%.5f rad (limit %.5f); '
                'joint errors=%s. Aborting instead of continuing calibration.' %
                (worst+1, errors[worst], tolerance, np.round(errors, 5).tolist()))
        if not self.client.is_running_policy():
            raise ValueError('HOME finished without a running joint-hold controller')

    def command_pose(self, pose):
        if not self.client.is_running_policy():
            raise ValueError('Robot controller stopped. No automatic restart during motion.')
        self.motion_started = True
        # Existing synchronous NUC helper validates IK, <=0.2rad joint step,
        # <=6cm/0.16rad EEF increment and propagates controller RPC errors.
        self.client.update_teleop_pose(matrix_pose6(pose) + [0.0])

    def hold(self):
        if self.motion_started:
            state, _ = self.state()
            self.client.update_teleop_pose(list(state['cartesian_position']) + [0.0])

    def close(self):
        self.client.close()


class ZedViews:
    def __init__(self, config, camera_keys=None):
        import pyzed.sl as sl
        from .main import configured_serials
        self.sl = sl
        self.cameras = {}
        self.info = {}
        serials = configured_serials()
        try:
            keys = camera_keys if camera_keys is not None else (config['wrist_camera'], config['external_camera'])
            for key in dict.fromkeys(keys):
                camera = sl.Camera()
                self.cameras[key] = (camera, sl.Mat())
                resolution = getattr(sl.RESOLUTION, config['runtime']['camera_resolution'])
                params = sl.InitParameters(camera_resolution=resolution,
                                           camera_fps=config['runtime']['camera_fps'], depth_mode=sl.DEPTH_MODE.NONE)
                params.set_from_serial_number(int(serials[key]))
                params.camera_image_flip = sl.FLIP_MODE.OFF
                params.open_timeout_sec = 5
                status = camera.open(params)
                if status != sl.ERROR_CODE.SUCCESS:
                    raise ValueError(f'Cannot open {key} ({serials[key]}): {status}. Stop other camera/record programs first.')
                settings = camera.get_camera_information().camera_configuration
                side = settings.calibration_parameters.left_cam if key.endswith('_left') else settings.calibration_parameters.right_cam
                self.info[key] = {'serial': serials[key], 'image_model': 'ZED rectified RGB',
                                  'image_size': [settings.resolution.width, settings.resolution.height],
                                  'K': [[side.fx, 0, side.cx], [0, side.fy, side.cy], [0, 0, 1]]}
        except BaseException:
            self.close()
            raise

    def read(self):
        images = {}
        for key, (camera, mat) in self.cameras.items():
            if camera.grab() != self.sl.ERROR_CODE.SUCCESS:
                raise ValueError('ZED grab failed: ' + key)
            view = self.sl.VIEW.LEFT if key.endswith('_left') else self.sl.VIEW.RIGHT
            status = camera.retrieve_image(mat, view)
            if status != self.sl.ERROR_CODE.SUCCESS:
                raise ValueError('ZED retrieve_image failed: ' + key)
            images[key] = mat.get_data()[:, :, :3].copy()
        return images

    def close(self):
        for camera, _ in self.cameras.values():
            camera.close()
        self.cameras.clear()


class CalibrationRuntime:
    def __init__(self, config, move_home=False):
        self.config = config
        self.move_home = move_home
        self.cache_lock = threading.RLock()
        self.packets = OrderedDict()
        self.frames = {}
        self.moving = False
        self.robot = self.views = self.node = self.lock_file = None
        self.owns_ros = False

    def __enter__(self):
        import rclpy
        from rclpy.node import Node
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String
        from .main import PRIVATE_ROOT
        try:
            self.lock_file = (PRIVATE_ROOT / '.cache/cam_cali.lock').open('w')
            try:
                fcntl.flock(self.lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                raise ValueError('Another cam_cali runtime is already open') from exc
            if not rclpy.ok():
                rclpy.init(args=[])
                self.owns_ros = True
            self.node = Node('franka_lab_cam_cali_runtime')
            # Discover an existing DROID control node before opening cameras or moving.
            deadline = time.monotonic() + self.config['runtime']['discovery_wait_s']
            while time.monotonic() < deadline:
                rclpy.spin_once(self.node, timeout_sec=.1)
                if 'droid_ros' in self.node.get_node_names():
                    raise ValueError('franka_ros/record node is already running. Stop it before starting cam_cali.')
            self.metadata_pub = self.node.create_publisher(String, self.config['metadata_topic'], 10)
            self.image_pubs = {key: self.node.create_publisher(CompressedImage,
                self.config['image_topic_prefix'] + '/' + key + '/image_raw/compressed', 10)
                for key in (self.config['wrist_camera'], self.config['external_camera'])}
            # Open both cameras successfully before any HOME or controller setup.
            self.views = ZedViews(self.config)
            self.robot = RobotConnection(self.config, allow_initialize=self.move_home)
            if self.move_home:
                self.robot.home()
            self.poll()
            return self
        except BaseException:
            self.__exit__(None, None, None)
            raise

    def poll(self):
        from droid.camera_utils.recording_metadata import pose_matrix
        from sensor_msgs.msg import CompressedImage
        from std_msgs.msg import String
        state, robot_stamps = self.robot.state()
        images = self.views.read()
        stamp = self.node.get_clock().now().to_msg()
        stamp_ns = int(stamp.sec)*10**9 + int(stamp.nanosec)
        packet = {'schema_version': 1, 'stamp_ns': stamp_ns, 'action_enabled': bool(self.moving),
                  'T_base_ee': pose_matrix(state['cartesian_position']),
                  'joint_velocities': state['joint_velocities'], 'joint_positions': state['joint_positions'],
                  'robot_diagnostics': {
                      'prev_packet_status_heuristic': state.get('prev_command_successful'),
                      'packet_status_false_count': self.robot.packet_status_false_count,
                      'controller_latency_ms': state.get('prev_controller_latency_ms'),
                      'hardware_error_code': state.get('error_code')},
                  'robot_timestamps': robot_stamps, 'cameras': self.views.info,
                  'timestamp_convention': 'Same observation/publication stamp; not hardware exposure synchronized.'}
        for key, image in images.items():
            message = CompressedImage()
            message.header.stamp = stamp
            message.header.frame_id = key
            message.format = 'jpeg'
            ok, encoded = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 95])
            if not ok:
                raise ValueError('Cannot encode camera image')
            message.data = encoded.tobytes()
            self.image_pubs[key].publish(message)
        message = String()
        message.data = json.dumps(packet)
        self.metadata_pub.publish(message)
        with self.cache_lock:
            self.packets[stamp_ns] = packet
            while len(self.packets) > 60:
                self.packets.popitem(last=False)
            self.frames = images
        self.last_poll = time.monotonic()
        return packet, images

    def latest(self):
        if not self.packets or time.monotonic() - self.last_poll > self.config['max_frame_age_s']:
            raise ValueError('Calibration runtime observations are stale')
        with self.cache_lock:
            return next(reversed(self.packets.values())), self.frames

    def __exit__(self, *_):
        import rclpy
        if self.robot is not None:
            try:
                self.robot.hold()
            except Exception as exc:
                print('Could not request measured-pose hold. Use the robot stop if needed:', exc, flush=True)
            self.robot.close()
        if self.views is not None:
            self.views.close()
        if self.node is not None:
            self.node.destroy_node()
        if self.owns_ros and rclpy.ok():
            rclpy.shutdown()
        if self.lock_file is not None:
            self.lock_file.close()
