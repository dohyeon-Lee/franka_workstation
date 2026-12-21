"""T_a_b maps points from b to a. Units: metres, radians, pixels."""
import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation


def transform(rotation, translation):
    matrix = np.eye(4)
    matrix[:3, :3] = rotation
    matrix[:3, 3] = np.asarray(translation).reshape(3)
    return matrix


def matrix_pose6(matrix):
    matrix = np.asarray(matrix, float)
    return np.r_[matrix[:3, 3], Rotation.from_matrix(matrix[:3, :3]).as_euler('xyz')].tolist()


def pose_vector(matrix):
    return np.r_[Rotation.from_matrix(matrix[:3, :3]).as_rotvec(), matrix[:3, 3]]


def from_vector(vector):
    return transform(Rotation.from_rotvec(vector[:3]).as_matrix(), vector[3:6])


def mean_transform(matrices):
    matrices = np.asarray(matrices)
    return transform(Rotation.from_matrix(matrices[:, :3, :3]).mean().as_matrix(), matrices[:, :3, 3].mean(axis=0))


def project(points, T_camera_points, K):
    points = np.asarray(points, float)
    camera = points @ T_camera_points[:3, :3].T + T_camera_points[:3, 3]
    if not np.isfinite(camera).all() or np.any(camera[:, 2] <= 1e-5):
        raise ValueError('Target points are behind the camera')
    homogeneous = camera @ np.asarray(K).T
    return homogeneous[:, :2] / homogeneous[:, 2:3]


def make_board(config):
    spec = config['board']
    x, y = int(spec['squares_x']), int(spec['squares_y'])
    square, marker = float(spec['square_m']), float(spec['marker_m'])
    if min(x, y) < 3 or not 0 < marker < square:
        raise ValueError('Invalid ChArUco dimensions')
    dictionary = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, spec['dictionary']))
    board = cv2.aruco.CharucoBoard((x, y), square, marker, dictionary)
    board.setLegacyPattern(bool(spec['legacy_pattern']))
    return board, dictionary


def detect_markers(image, config):
    board, dictionary = make_board(config)
    gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY) if image.ndim == 3 else image
    detector = cv2.aruco.ArucoDetector(dictionary, cv2.aruco.DetectorParameters())
    marker_corners, marker_ids, _ = detector.detectMarkers(gray)
    return gray, marker_corners, marker_ids


class BoardDetectionError(ValueError):
    def __init__(self, message, charuco_count=0):
        super().__init__(message)
        self.charuco_count = int(charuco_count)


def detect_board(image, K, config, marker_detection=None):
    board, _ = make_board(config)
    gray, marker_corners, marker_ids = detect_markers(image, config) if marker_detection is None else marker_detection
    if marker_ids is None:
        raise ValueError('No ArUco markers detected')
    count, corners, ids = cv2.aruco.interpolateCornersCharuco(
        marker_corners, marker_ids, gray, board, cameraMatrix=np.asarray(K, float), distCoeffs=np.zeros(5))
    if ids is None or count < config['min_charuco_corners']:
        raise BoardDetectionError(f'Only {count or 0} ChArUco corners. Check board visibility/size, lighting and configured layout.', count or 0)
    ids = ids.reshape(-1)
    points = board.getChessboardCorners()[ids].astype(float)
    pixels = corners.reshape(-1, 2).astype(float)
    if np.linalg.matrix_rank(points[:, :2] - points[:, :2].mean(axis=0)) < 2:
        raise ValueError('Detected corners are collinear')
    success, rotation, translation = cv2.solvePnP(points, pixels, np.asarray(K, float), np.zeros(5), flags=cv2.SOLVEPNP_ITERATIVE)
    if not success:
        raise ValueError('PnP failed')
    pose = transform(cv2.Rodrigues(rotation)[0], translation)
    predicted = project(points, pose, K)
    rmse = float(np.sqrt(np.mean(np.sum((predicted - pixels) ** 2, axis=1))))
    if rmse > config['max_detection_rmse_px']:
        raise ValueError(f'Board reprojection RMSE too large: {rmse:.2f}px')
    return {'ids': ids.tolist(), 'points': points.tolist(), 'pixels': pixels.tolist(), 'marker_count': len(marker_ids),
            'K': np.asarray(K).tolist(), 'T_camera_board': pose.tolist(), 'rmse_px': rmse}


def inspect_board(image, K, config):
    detection = detect_markers(image, config)
    _, corners, ids = detection
    info = {'ok': False, 'marker_count': 0 if ids is None else len(ids), 'charuco_count': 0,
            'error': None, 'marker_corners': corners, 'marker_ids': ids}
    try:
        result = detect_board(image, K, config, marker_detection=detection)
        info.update(ok=True, charuco_count=len(result['ids']), rmse_px=result['rmse_px'])
    except ValueError as exc:
        info['error'] = str(exc)
        info['charuco_count'] = getattr(exc, 'charuco_count', 0)
    return info


def excitation(poses, config):
    vectors = np.array([Rotation.from_matrix(poses[0][:3, :3].T @ p[:3, :3]).as_rotvec() for p in poses[1:]])
    singular = np.linalg.svd(vectors, compute_uv=False)
    if len(singular) < 2 or singular[1] < config['min_rotation_second_singular_value'] or np.max(np.linalg.norm(vectors, axis=1)) < np.deg2rad(config['min_rotation_span_deg']):
        raise ValueError('Insufficient rotation diversity. Collect tilted wrist poses about at least two different axes; translations alone are insufficient.')
    return singular.tolist()


def _rmse(sample, camera, prediction):
    observation = sample['cameras'][camera]
    try:
        uv = project(observation['points'], prediction, observation['K'])
        return float(np.sqrt(np.mean(np.sum((uv - observation['pixels']) ** 2, axis=1))))
    except ValueError:
        return 1e9


def _solve_once(samples, config):
    wrist, external = config['wrist_camera'], config['external_camera']
    fit = [s for s in samples if s['role'] == 'fit']
    holdout = [s for s in samples if s['role'] == 'holdout']
    if len(fit) < config['min_fit_samples'] or len(holdout) < config['min_holdout_samples']:
        raise ValueError(f"Need >= {config['min_fit_samples']} fit and >= {config['min_holdout_samples']} separate holdout samples")
    for key in (wrist, external):
        serials = {s['cameras'][key]['serial'] for s in samples}
        if len(serials) != 1 or None in serials:
            raise ValueError('Missing or changing camera serial')
        for sample in samples:
            item = sample['cameras'][key]
            if len(item['points']) < config['min_charuco_corners'] or not np.isfinite(np.asarray(item['K'])).all():
                raise ValueError('Incomplete camera sample')
    G = [np.asarray(s['T_base_ee'], float) for s in fit]
    C = [np.asarray(s['cameras'][wrist]['T_camera_board'], float) for s in fit]
    singular = excitation(G, config)
    rotation, translation = cv2.calibrateHandEye([g[:3, :3] for g in G], [g[:3, 3] for g in G],
                                               [c[:3, :3] for c in C], [c[:3, 3] for c in C], method=cv2.CALIB_HAND_EYE_PARK)
    X = transform(rotation, translation)
    if not np.isfinite(X).all() or np.linalg.det(X[:3, :3]) < .99:
        raise ValueError('Hand-eye solver returned an invalid transform')
    B = mean_transform([g @ X @ c for g, c in zip(G, C)])

    def residual(vector):
        x, b = from_vector(vector[:6]), from_vector(vector[6:])
        values = []
        for sample, g in zip(fit, G):
            obs = sample['cameras'][wrist]
            try:
                error = project(obs['points'], np.linalg.inv(g @ x) @ b, obs['K']) - obs['pixels']
            except ValueError:
                error = np.full((len(obs['points']), 2), 10000.)
            values.extend(error.reshape(-1))
        return values

    result = least_squares(residual, np.r_[pose_vector(X), pose_vector(B)], loss='soft_l1', f_scale=1, x_scale='jac', max_nfev=150)
    if not result.success or not np.isfinite(result.x).all():
        raise ValueError('Hand-eye refinement did not converge')
    X, B = from_vector(result.x[:6]), from_vector(result.x[6:])
    E = mean_transform([B @ np.linalg.inv(np.asarray(s['cameras'][external]['T_camera_board'])) for s in fit])
    # Refine the fixed external pose from the fixed-board correspondences.
    def external_residual(vector):
        pose = from_vector(vector)
        values = []
        for sample in fit:
            obs = sample['cameras'][external]
            try:
                error = project(obs['points'], np.linalg.inv(pose) @ B, obs['K']) - obs['pixels']
            except ValueError:
                error = np.full((len(obs['points']), 2), 10000.)
            values.extend(error.reshape(-1))
        return values
    refined = least_squares(external_residual, pose_vector(E), loss='soft_l1', f_scale=1, max_nfev=100)
    if not refined.success:
        raise ValueError('External camera refinement failed')
    E = from_vector(refined.x)
    estimates = [np.asarray(s['T_base_ee']) @ X @ np.asarray(s['cameras'][wrist]['T_camera_board']) for s in samples]
    spread_m = max(float(np.linalg.norm(t[:3, 3] - B[:3, 3])) for t in estimates)
    spread_deg = max(float(np.rad2deg(Rotation.from_matrix(B[:3, :3].T @ t[:3, :3]).magnitude())) for t in estimates)
    errors = []
    for sample in samples:
        g = np.asarray(sample['T_base_ee'])
        errors.append({'role': sample['role'], 'wrist_rmse_px': _rmse(sample, wrist, np.linalg.inv(g @ X) @ B),
                       'external_rmse_px': _rmse(sample, external, np.linalg.inv(E) @ B)})
    valid = (spread_m <= config['max_board_spread_m'] and spread_deg <= config['max_board_spread_deg'] and
             all(np.isfinite(e[k]) and e[k] <= config['max_validation_rmse_px'] for e in errors for k in ['wrist_rmse_px', 'external_rmse_px']))
    return {'schema_version': 1, 'quality_passed': bool(valid), 'T_ee_wrist': X.tolist(), 'T_base_external': E.tolist(),
            'T_base_board': B.tolist(), 'config': config, 'fit_count': len(fit), 'holdout_count': len(holdout),
            'camera_serials': {key: samples[0]['cameras'][key]['serial'] for key in (wrist, external)},
            'rotation_excitation_singular_values': singular, 'max_board_spread_m': spread_m,
            'max_board_spread_deg': spread_deg, 'reprojection_errors': errors,
            'caveat': 'Residual thresholds are consistency checks, not proof of physical accuracy. Validate an independent EEF/TCP point in live video before UV dataset collection.'}


def solve_session(samples, config):
    """Reject inconsistent fit frames only; holdouts never enter parameter fitting.

    Rejected samples remain in the session/provenance. They do not count toward
    min_fit_samples: collect replacements instead of lowering that requirement.
    """
    fit_indices = [i for i, s in enumerate(samples) if s['role'] == 'fit']
    if len(fit_indices) < config['min_fit_samples']:
        raise ValueError('Insufficient fit samples')
    rejected = set()
    maximum = int(np.floor(len(fit_indices) * config.get('max_fit_outlier_fraction', .2)))
    probe_config = dict(config, min_fit_samples=3)
    budget_exceeded = False
    for _ in range(6):
        active = [s for i, s in enumerate(samples) if i not in rejected]
        result = _solve_once(active, probe_config)
        active_indices = [i for i in range(len(samples)) if i not in rejected]
        bad = [index for index, error in zip(active_indices, result['reprojection_errors'])
               if samples[index]['role'] == 'fit' and
               max(error['wrist_rmse_px'], error['external_rmse_px']) > config['max_validation_rmse_px']]
        if not bad:
            break
        if len(rejected | set(bad)) > maximum or len(fit_indices)-len(rejected | set(bad)) < 3:
            budget_exceeded = True
            break
        rejected.update(bad)
    if rejected:
        result = _solve_once([s for i, s in enumerate(samples) if i not in rejected], probe_config)
    # Report every original frame, including excluded ones, against the final model.
    X, B, E = (np.asarray(result[key]) for key in ['T_ee_wrist', 'T_base_board', 'T_base_external'])
    errors = []
    for i, sample in enumerate(samples):
        G = np.asarray(sample['T_base_ee'])
        errors.append({'sample_index': i, 'role': sample['role'], 'excluded_from_fit': i in rejected,
                       'wrist_rmse_px': _rmse(sample, config['wrist_camera'], np.linalg.inv(G @ X) @ B),
                       'external_rmse_px': _rmse(sample, config['external_camera'], np.linalg.inv(E) @ B)})
    pending = [e['sample_index'] for e in errors if e['role'] == 'fit' and not e['excluded_from_fit']
               and max(e['wrist_rmse_px'], e['external_rmse_px']) > config['max_validation_rmse_px']]
    # A frame still in the model can fail the threshold when the rejection
    # quota is full. It must not be counted as a consistent retained frame.
    retained = len(fit_indices)-len(rejected)-len(pending)
    fraction = config.get('max_fit_outlier_fraction', .2)
    proposed_rejections = len(rejected)+len(pending)
    quota_needed = (max(0, int(np.ceil(proposed_rejections/fraction-1e-12))-len(fit_indices))
                    if fraction > 0 else 0)
    needed = max(0, config['min_fit_samples']-retained, quota_needed)
    if fraction == 0 and pending:
        needed = 0  # Exclusion is disabled: adding data cannot authorize it.
    failures = []
    if retained < config['min_fit_samples']:
        failures.append(f'Need {config["min_fit_samples"]-retained} additional consistent fit sample(s)')
    if budget_exceeded:
        failures.append(f'Fit exclusion quota: {proposed_rejections} inconsistent / {len(fit_indices)} fit frames; '
                        f'limit {fraction:.0%}; needs {quota_needed} additional consistent fit sample(s)')
    if result['max_board_spread_m'] > config['max_board_spread_m']:
        failures.append('Board position spread exceeds limit')
    if result['max_board_spread_deg'] > config['max_board_spread_deg']:
        failures.append('Board rotation spread exceeds limit')
    for error in errors:
        if not error['excluded_from_fit'] and max(error['wrist_rmse_px'], error['external_rmse_px']) > config['max_validation_rmse_px']:
            failures.append(f"{error['role']} sample {error['sample_index']}: reprojection exceeds limit")
    result.update(config=config, fit_count=len(fit_indices), retained_fit_count=retained,
                  excluded_fit_indices=sorted(rejected), reprojection_errors=errors,
                  pending_exclusion_fit_indices=pending, additional_fit_samples_needed=needed,
                  quality_failures=failures, quality_passed=not failures)
    return result
