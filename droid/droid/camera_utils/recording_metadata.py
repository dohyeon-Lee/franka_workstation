"""Camera geometry for recorded images; no hardware initialization."""
import numpy as np
from scipy.spatial.transform import Rotation


def pose_matrix(pose):
    pose = np.asarray(pose, dtype=np.float64)
    if pose.shape != (6,) or not np.isfinite(pose).all():
        raise ValueError("Expected finite [x,y,z,rx,ry,rz] in metres/radians")
    transform = np.eye(4, dtype=np.float64)
    transform[:3, :3] = Rotation.from_euler("xyz", pose[3:]).as_matrix()
    transform[:3, 3] = pose[:3]
    return transform.tolist()


def image_intrinsics(matrix, native_size, image_size):
    """Full-frame resize only; K maps camera coordinates to saved image pixels."""
    matrix = np.asarray(matrix, dtype=np.float64)
    native = np.asarray(native_size, dtype=np.float64)
    output = np.asarray(image_size, dtype=np.float64)
    if matrix.shape != (3, 3) or not np.isfinite(matrix).all():
        raise ValueError("Missing/invalid 3x3 camera intrinsics")
    if native.shape != (2,) or output.shape != (2,) or not np.isfinite(native).all() or not np.isfinite(output).all() or (native <= 0).any() or (output <= 0).any():
        raise ValueError("Missing/invalid native or saved image size")
    if matrix[0, 0] <= 0 or matrix[1, 1] <= 0 or not np.allclose(matrix[2], [0, 0, 1]):
        raise ValueError("Invalid pinhole camera matrix")
    scale = np.diag([output[0] / native[0], output[1] / native[1], 1])
    return (scale @ matrix).tolist()


def calibration_packet(observation, stamp_ns, sources, provenance):
    """One packet per observation, associated with image ROS publication stamps."""
    packet = {
        "schema_version": 1,
        "stamp_ns": int(stamp_ns),
        "units": {"translation": "metres", "rotation": "radians", "intrinsics": "pixels"},
        "transform_convention": "T_base_camera @ point_camera = point_base; homogeneous column vectors",
        "timestamp_convention": "ROS publication time, not hardware exposure time. Robot state and images share a DROID observation; not hardware synchronized.",
        "provenance": provenance,
        "cameras": {},
    }
    # Calibration uses the same observation as the images, before any camera
    # extrinsics exist. This never changes or sends a robot command.
    state = observation.get("robot_state", {})
    try:
        packet["T_base_ee"] = pose_matrix(state.get("cartesian_position"))
        packet["joint_velocities"] = list(state.get("joint_velocities", []))
    except (TypeError, ValueError):
        packet["T_base_ee"] = None
    for key, image in observation.get("image", {}).items():
        source = sources.get(key, {})
        item = {"serial": source.get("serial"), "image_size": [int(image.shape[1]), int(image.shape[0])], "image_model": "ZED rectified RGB", "errors": []}
        try:
            item["K"] = image_intrinsics(observation.get("camera_intrinsics", {}).get(key), source.get("native_size"), item["image_size"])
            item["native_image_size"] = list(source["native_size"])
        except (TypeError, ValueError) as exc:
            item["errors"].append(str(exc))
        try:
            item["T_base_camera"] = pose_matrix(observation.get("camera_extrinsics", {}).get(key))
            item["calibration_timestamp"] = source.get("calibration_timestamp")
            if key.startswith("wrist_"):
                item["T_ee_camera"] = pose_matrix(observation.get("camera_extrinsics", {}).get(key + "_gripper_offset"))
        except (TypeError, ValueError):
            item["errors"].append("Missing/invalid extrinsics for " + key + "; perform camera calibration")
        item["valid"] = not item["errors"]
        packet["cameras"][key] = item
    return packet


def validate_camera(item, image_size, wrist=False):
    if not item.get("valid"):
        raise ValueError("; ".join(item.get("errors", ["Missing calibration"])))
    if list(item["image_size"]) != list(image_size):
        raise ValueError("Calibration image size does not match recorded image")
    image_intrinsics(item["K"], image_size, image_size)
    for name in (["T_base_camera", "T_ee_camera"] if wrist else ["T_base_camera"]):
        transform = np.asarray(item.get(name), dtype=np.float64)
        if transform.shape != (4, 4) or not np.isfinite(transform).all() or not np.allclose(transform[3], [0, 0, 0, 1]):
            raise ValueError("Invalid " + name)
        rotation = transform[:3, :3]
        if not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(rotation), 1, atol=1e-5):
            raise ValueError("Invalid rotation in " + name)
