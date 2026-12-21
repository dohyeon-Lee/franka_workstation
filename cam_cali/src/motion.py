"""Offline pose planning. No robot, camera, or ROS initialization."""
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def validate_motion(config):
    motion = config['motion']
    for key in ('translation_range_m', 'rotation_range_deg'):
        values = np.asarray(motion[key], float)
        if values.shape != (3,) or not np.isfinite(values).all() or (values <= 0).any():
            raise ValueError(key + ' must contain three positive finite values')
    for key in ('linear_speed_m_s', 'angular_speed_deg_s', 'minimum_duration_s', 'control_hz',
                'settle_timeout_s', 'arrival_translation_m', 'arrival_rotation_deg',
                'tracking_translation_m', 'tracking_rotation_deg', 'board_wait_timeout_s', 'start_delay_s'):
        if not np.isfinite(motion[key]) or motion[key] <= 0:
            raise ValueError(key + ' must be positive and finite')
    bounds = np.asarray(motion['workspace_xyz_m'], float)
    if bounds.shape != (3, 2) or not np.isfinite(bounds).all() or np.any(bounds[:, 0] >= bounds[:, 1]):
        raise ValueError('workspace_xyz_m must be [x_min/max, y_min/max, z_min/max] in robot base')
    q = np.asarray(motion['home_joints_rad'], float)
    if q.shape != (7,) or not np.isfinite(q).all():
        raise ValueError('home_joints_rad must contain seven finite values')
    if motion['max_pose_attempts'] < config['min_fit_samples'] + config['min_holdout_samples']:
        raise ValueError('max_pose_attempts must cover fit + holdout samples')
    if motion['tracking_translation_m'] >= .06 or motion['tracking_rotation_deg'] >= np.rad2deg(.16):
        raise ValueError('Tracking thresholds must stay below the existing NUC incremental-command limits')
    if not isinstance(motion['max_pose_attempts'], int) or not isinstance(motion['random_seed'], int):
        raise ValueError('max_pose_attempts and random_seed must be integers')


def check_workspace(pose, config, origin=None):
    pose = np.asarray(pose, float)
    if pose.shape != (4, 4) or not np.isfinite(pose).all():
        raise ValueError('Invalid measured/target robot pose')
    bounds = np.asarray(config['motion']['workspace_xyz_m'])
    if np.any(pose[:3, 3] < bounds[:, 0]) or np.any(pose[:3, 3] > bounds[:, 1]):
        raise ValueError('EEF is outside configured base-frame workspace; motion stopped')
    if origin is not None:
        margin = config['motion']['tracking_translation_m']
        if np.any(np.abs(pose[:3, 3] - origin[:3, 3]) > np.asarray(config['motion']['translation_range_m']) + margin):
            raise ValueError('EEF exceeded the calibration translation envelope')
        angle = Rotation.from_matrix(pose[:3, :3] @ origin[:3, :3].T).magnitude()
        maximum = np.linalg.norm(np.deg2rad(config['motion']['rotation_range_deg']))
        if angle > maximum + np.deg2rad(config['motion']['tracking_rotation_deg']):
            raise ValueError('EEF exceeded the calibration rotation envelope')


def pose_targets(origin, config):
    """Seeded bounded poses; initial opposing tilts provide multi-axis excitation."""
    check_workspace(origin, config)
    rng = np.random.default_rng(config['motion']['random_seed'])
    xyz = np.asarray(config['motion']['translation_range_m'])
    angles = np.deg2rad(config['motion']['rotation_range_deg'])
    targets = []
    for i in range(config['motion']['max_pose_attempts']):
        delta = rng.uniform(-angles, angles)
        if i < 6:
            delta[:] = 0
            delta[i // 2] = angles[i // 2] * (1 if i % 2 else -1)
        target = np.eye(4)
        target[:3, 3] = origin[:3, 3] + rng.uniform(-xyz, xyz)
        target[:3, :3] = Rotation.from_rotvec(delta).as_matrix() @ origin[:3, :3]
        check_workspace(target, config, origin)
        targets.append(target)
    return targets


def trajectory(start, target, config):
    """Quintic time scaling, straight XYZ and shortest rotation interpolation."""
    motion = config['motion']
    distance = np.linalg.norm(target[:3, 3] - start[:3, 3])
    angle = Rotation.from_matrix(start[:3, :3].T @ target[:3, :3]).magnitude()
    # Peak derivative of 10t^3 - 15t^4 + 6t^5 is 1.875.
    duration = max(motion['minimum_duration_s'], 1.875 * distance / motion['linear_speed_m_s'],
                   1.875 * angle / np.deg2rad(motion['angular_speed_deg_s']))
    steps = int(np.ceil(duration * motion['control_hz']))
    rotation = Slerp([0, 1], Rotation.from_matrix(np.stack([start[:3, :3], target[:3, :3]])))
    for i in range(1, steps + 1):
        t = i / steps
        s = 10*t**3 - 15*t**4 + 6*t**5
        pose = np.eye(4)
        pose[:3, 3] = start[:3, 3] + s * (target[:3, 3] - start[:3, 3])
        pose[:3, :3] = rotation(s).as_matrix()
        yield duration * t, pose
