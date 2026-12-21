import json
import sys
import threading
import time
from copy import deepcopy
from collections import OrderedDict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
import rclpy
import cv2
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CompressedImage, Image
from std_msgs.msg import Bool, Float64MultiArray, String

from droid.camera_utils.recording_metadata import image_intrinsics, validate_camera


def _default_config_path() -> Path:
    return Path(__file__).resolve().parents[1] / "config" / "lerobot_dataset_collector.yaml"


def _with_repo_params_file(args):
    argv = list(sys.argv if args is None else args)
    config_path = _default_config_path()
    if not config_path.exists():
        raise FileNotFoundError(f"Default ROS2 config not found: {config_path}")

    print(f"[lerobot_dataset_collector_node] loading config: {config_path}", flush=True)
    if "--ros-args" in argv:
        return argv + ["--params-file", str(config_path)]
    return argv + ["--ros-args", "--params-file", str(config_path)]


def _stamp_to_sec(msg) -> float:
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9


def _image_to_array(msg: Image) -> np.ndarray:
    dtype = np.uint8
    channels = 1
    if msg.encoding in ("rgb8", "bgr8"):
        channels = 3
    elif msg.encoding in ("rgba8", "bgra8"):
        channels = 4
    elif msg.encoding in ("mono8", "8UC1"):
        channels = 1
    elif msg.encoding == "passthrough":
        channels = max(1, int(msg.step / max(1, msg.width)))
    else:
        raise ValueError(f"Unsupported image encoding: {msg.encoding}")

    array = np.frombuffer(msg.data, dtype=dtype)
    if channels == 1:
        return array.reshape((msg.height, msg.width))
    return array.reshape((msg.height, msg.width, channels))


def _compressed_image_to_array(msg: CompressedImage) -> np.ndarray:
    encoded = np.frombuffer(msg.data, dtype=np.uint8)
    image = cv2.imdecode(encoded, cv2.IMREAD_UNCHANGED)
    if image is None:
        raise ValueError("cv2.imdecode failed")
    return image


def _image_to_rgb(array: np.ndarray, encoding: str) -> np.ndarray:
    if array.ndim == 2:
        return array
    if encoding == "bgr8":
        return array[..., ::-1]
    if encoding == "bgra8":
        return array[..., [2, 1, 0, 3]]
    return array


def _state_key_from_topic(topic: str) -> str:
    parts = topic.strip("/").split("/")
    return parts[-1]


@dataclass
class LatestObservation:
    states: Dict[str, List[float]] = field(default_factory=dict)
    images: Dict[str, np.ndarray] = field(default_factory=dict)
    image_encodings: Dict[str, str] = field(default_factory=dict)
    image_timestamps: Dict[str, float] = field(default_factory=dict)
    image_stamps_ns: Dict[str, int] = field(default_factory=dict)


class LeRobotDatasetCollectorNode(Node):
    """Collects episodes from DROID ROS2 topics and Gello button triggers."""

    def __init__(self):
        super().__init__("lerobot_dataset_collector")

        self.declare_parameter("dataset_name", "droid_lerobot_dataset")
        self.declare_parameter("dataset_root", "lerobot_datasets")
        self.declare_parameter("lerobot_repo_id", "")
        self.declare_parameter("language_instruction", "")
        self.declare_parameter("operator", "")
        self.declare_parameter("robot", "franka")
        self.declare_parameter("fps", 10.0)
        self.declare_parameter("use_lerobot_native", True)
        self.declare_parameter("use_lerobot_videos", True)

        self.declare_parameter("robot_state_topics", Parameter.Type.STRING_ARRAY)
        self.declare_parameter("camera_topics", Parameter.Type.STRING_ARRAY)
        self.declare_parameter("record_camera_metadata", True)
        self.declare_parameter("record_camera_extrinsics", True)
        self.declare_parameter("camera_metadata_topic", "/droid_ros/camera_calibration")
        self.declare_parameter("max_camera_age_sec", 1.0)
        self.declare_parameter("applied_action_topic", "/droid_ros/applied_action")

        self.declare_parameter("success_topic", "/gello/mark_success")
        self.declare_parameter("failure_topic", "/gello/mark_failure")
        self.declare_parameter("button_trigger_value", True)
        self.declare_parameter("min_episode_steps", 1)
        self.declare_parameter("action_toggle_topic", "/gello/switch/record")
        self.declare_parameter("home_topic", "/droid_ros/go_home")

        self.dataset_name = self.get_parameter("dataset_name").value
        self.dataset_root = Path(self.get_parameter("dataset_root").value).expanduser()
        self.dataset_dir = self.dataset_root / self.dataset_name
        self.lerobot_root = self.dataset_dir / "lerobot"

        self.latest = LatestObservation()
        self.record_camera_metadata = bool(self.get_parameter("record_camera_metadata").value)
        self.record_camera_extrinsics = self.get_parameter("record_camera_extrinsics").value
        self.camera_metadata_packets = OrderedDict()
        self._last_camera_warning = -float("inf")
        self.latest_action: Optional[List[float]] = None
        self.latest_action_stamp: Optional[float] = None
        self.recording = False
        self.saving = False
        self.episode_steps = []
        self.episode_id = self._next_episode_id()
        self._topic_subscriptions = []
        self.lerobot_dataset = None
        self._save_thread: Optional[threading.Thread] = None

        self._prepare_dataset_dir()

        self.state_keys: List[str] = []
        for topic in self._get_robot_state_topics():
            key = _state_key_from_topic(topic)
            self.state_keys.append(key)
            self._topic_subscriptions.append(
                self.create_subscription(
                    Float64MultiArray, topic, self._make_state_callback(key), 50
                )
            )
            self.get_logger().info(f"Subscribing to state topic: {topic} -> key={key}")

        self._topic_subscriptions.append(
            self.create_subscription(
                Float64MultiArray,
                self.get_parameter("applied_action_topic").value,
                self._on_applied_action,
                50,
            )
        )

        for topic in self._get_camera_topics():
            if topic.endswith("/compressed") or topic.endswith("image_compressed"):
                self._topic_subscriptions.append(
                    self.create_subscription(CompressedImage, topic, self._make_compressed_image_callback(topic), 10)
                )
            else:
                self._topic_subscriptions.append(self.create_subscription(Image, topic, self._make_image_callback(topic), 10))

        if self.record_camera_metadata:
            self._topic_subscriptions.append(self.create_subscription(
                String, self.get_parameter("camera_metadata_topic").value, self._on_camera_metadata, 50
            ))

        self._topic_subscriptions.append(
            self.create_subscription(Bool, self.get_parameter("success_topic").value, self._on_success_button, 10)
        )
        self._topic_subscriptions.append(
            self.create_subscription(Bool, self.get_parameter("failure_topic").value, self._on_failure_button, 10)
        )

        self.action_toggle_pub = self.create_publisher(
            Bool, self.get_parameter("action_toggle_topic").value, 10
        )
        self.home_pub = self.create_publisher(
            Bool, self.get_parameter("home_topic").value, 10
        )

        fps = float(self.get_parameter("fps").value)
        self.timer = self.create_timer(1.0 / fps, self._record_tick)
        if self.episode_id > 0:
            self.get_logger().info(
                f"Continuing dataset at {self.dataset_dir} from episode {self.episode_id} "
                f"({self.episode_id} existing episodes)."
            )
        else:
            self.get_logger().info(f"New dataset at {self.dataset_dir}.")
        self.get_logger().info(f"State keys: {self.state_keys}")

    def _prepare_dataset_dir(self):
        info = self.lerobot_root / "meta" / "info.json"
        if self.record_camera_metadata and info.exists():
            features = json.loads(info.read_text()).get("features", {})
            required = self._camera_feature_schema().keys()
            if any(key not in features for key in required):
                raise ValueError("Existing dataset has no matching camera-metadata schema. Choose a new dataset_name; existing data is unchanged.")
        self.dataset_dir.mkdir(parents=True, exist_ok=True)

    def _get_robot_state_topics(self) -> List[str]:
        value = self.get_parameter("robot_state_topics").get_parameter_value()
        return list(value.string_array_value)

    def _get_camera_topics(self) -> List[str]:
        value = self.get_parameter("camera_topics").get_parameter_value()
        return list(value.string_array_value)

    def _repo_id(self) -> str:
        repo_id = self.get_parameter("lerobot_repo_id").value
        if repo_id:
            return repo_id
        return f"local/{self.dataset_name}"

    def _next_episode_id(self) -> int:
        info_path = self.lerobot_root / "meta" / "info.json"
        if not info_path.exists():
            return 0
        import json as _json
        info = _json.loads(info_path.read_text())
        return int(info.get("total_episodes", 0))

    # --- State topic callbacks ---

    def _make_state_callback(self, key: str):
        def callback(msg: Float64MultiArray):
            self.latest.states[key] = list(msg.data)
        return callback

    def _on_applied_action(self, msg: Float64MultiArray):
        self.latest_action = list(msg.data)
        self.latest_action_stamp = self.get_clock().now().nanoseconds / 1e9

    # --- Image callbacks ---

    def _make_image_callback(self, topic: str):
        camera_key = self._camera_key_from_topic(topic)

        def callback(msg: Image):
            try:
                self.latest.images[camera_key] = _image_to_array(msg).copy()
                self.latest.image_encodings[camera_key] = msg.encoding
                self.latest.image_timestamps[camera_key] = _stamp_to_sec(msg)
                self.latest.image_stamps_ns[camera_key] = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
            except Exception as exc:
                self.get_logger().warning(f"Failed to decode image from {topic}: {exc}")

        return callback

    def _make_compressed_image_callback(self, topic: str):
        camera_key = self._camera_key_from_topic(topic)

        def callback(msg: CompressedImage):
            try:
                self.latest.images[camera_key] = _compressed_image_to_array(msg).copy()
                self.latest.image_encodings[camera_key] = "bgr8"
                self.latest.image_timestamps[camera_key] = _stamp_to_sec(msg)
                self.latest.image_stamps_ns[camera_key] = int(msg.header.stamp.sec) * 10**9 + int(msg.header.stamp.nanosec)
            except Exception as exc:
                self.get_logger().warning(f"Failed to decode compressed image from {topic}: {exc}")

        return callback

    def _camera_key_from_topic(self, topic: str) -> str:
        parts = topic.strip("/").split("/")
        if "camera" in parts:
            index = parts.index("camera")
            if index + 1 < len(parts):
                return parts[index + 1]
        return topic.strip("/").replace("/", "_")

    def _on_camera_metadata(self, msg: String):
        try:
            packet = json.loads(msg.data)
            if packet.get("schema_version") != 1 or not isinstance(packet.get("cameras"), dict):
                raise ValueError("Unsupported camera calibration packet")
            stamp = int(packet["stamp_ns"])
            self.camera_metadata_packets[stamp] = packet
            self.camera_metadata_packets.move_to_end(stamp)
            while len(self.camera_metadata_packets) > 150:
                self.camera_metadata_packets.popitem(last=False)
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f"Invalid camera metadata: {exc}")

    def _matched_camera_metadata(self):
        result = {}
        now = self.get_clock().now().nanoseconds
        max_age = float(self.get_parameter("max_camera_age_sec").value)
        for topic in self._get_camera_topics():
            key = self._camera_key_from_topic(topic)
            if key not in self.latest.images or key not in self.latest.image_stamps_ns:
                raise ValueError(f"Waiting for camera image: {key}")
            stamp = self.latest.image_stamps_ns[key]
            age = (now - stamp) / 1e9
            if age < -1 or age > max_age:
                raise ValueError(f"Camera {key} image is stale or uses a different clock ({age:.2f}s)")
            packet = self.camera_metadata_packets.get(stamp)
            if packet is None or key not in packet["cameras"]:
                raise ValueError(f"Waiting for timestamp-matched metadata for {key}. Restart the Dohyeon robot node with publish_camera_metadata=true.")
            item = packet["cameras"][key]
            image = self.latest.images[key]
            try:
                size = [image.shape[1], image.shape[0]]
                if self.record_camera_extrinsics:
                    validate_camera(item, size, wrist=key.startswith("wrist_"))
                else:
                    # Keep exact stamp matching, image freshness and pinhole checks.
                    if item.get("image_size") != size:
                        raise ValueError("Camera image size mismatch")
                    image_intrinsics(item.get("K"), size, size)
                    item = {field: item[field] for field in
                            ("serial", "image_size", "native_image_size", "image_model", "K")
                            if field in item}
                    item.update(valid=False, calibration_status="uncalibrated",
                                errors=["Extrinsics disabled for this recording"])
            except ValueError as exc:
                raise ValueError(f"{key}: {exc}") from exc
            result[key] = {"camera": deepcopy(item), "stamp_ns": stamp,
                           "provenance": deepcopy(packet.get("provenance", {}))}
        return result

    def _camera_feature_schema(self):
        features = {"observation.recording_timestamp": {"dtype": "float64", "shape": (1,)}}
        for topic in self._get_camera_topics():
            key = self._camera_key_from_topic(topic)
            for kind, shape, dtype in [("camera_intrinsics", (3, 3), "float64"),
                                       ("camera_image_size", (2,), "int64"),
                                       ("camera_stamp_ns", (1,), "int64")]:
                features[f"observation.{kind}.{key}"] = {"dtype": dtype, "shape": shape}
            if not self.record_camera_extrinsics:
                continue
            features[f"observation.camera_extrinsics.{key}"] = {"dtype": "float64", "shape": (4, 4)}
            if key.startswith("wrist_"):
                features[f"observation.camera_extrinsics_ee.{key}"] = {"dtype": "float64", "shape": (4, 4)}
        return features

    def _camera_frame_fields(self, step):
        frame = {"observation.recording_timestamp": np.asarray([step["timestamp"]], dtype=np.float64)}
        for key, metadata in step["camera_metadata"].items():
            item = metadata["camera"]
            frame[f"observation.camera_intrinsics.{key}"] = np.asarray(item["K"], dtype=np.float64)
            frame[f"observation.camera_image_size.{key}"] = np.asarray(item["image_size"], dtype=np.int64)
            frame[f"observation.camera_stamp_ns.{key}"] = np.asarray([metadata["stamp_ns"]], dtype=np.int64)
            if not self.record_camera_extrinsics:
                continue
            frame[f"observation.camera_extrinsics.{key}"] = np.asarray(item["T_base_camera"], dtype=np.float64)
            if key.startswith("wrist_"):
                frame[f"observation.camera_extrinsics_ee.{key}"] = np.asarray(item["T_ee_camera"], dtype=np.float64)
        return frame

    # --- Button callbacks ---

    def _on_success_button(self, msg: Bool):
        trigger_value = bool(self.get_parameter("button_trigger_value").value)
        if bool(msg.data) != trigger_value:
            return
        if not self.recording:
            self._start_episode()
        else:
            self._finish_episode(success=True)

    def _on_failure_button(self, msg: Bool):
        trigger_value = bool(self.get_parameter("button_trigger_value").value)
        if bool(msg.data) != trigger_value:
            return
        self._finish_episode(success=False)

    # --- Robot control ---

    def _send_action_toggle(self):
        msg = Bool()
        msg.data = True
        self.action_toggle_pub.publish(msg)

    def _send_home(self):
        msg = Bool()
        msg.data = True
        self.home_pub.publish(msg)

    # --- Episode management ---

    def _start_episode(self):
        if self.recording:
            self.get_logger().warning("Start trigger ignored; already recording.")
            return
        if self.saving:
            self.get_logger().warning("Wait for the previous episode to finish saving.")
            return
        if self.record_camera_metadata:
            try:
                self._matched_camera_metadata()
            except ValueError as exc:
                self.get_logger().error(f"Recording not started: {exc}")
                return
        self.recording = True
        self.episode_steps = []
        self.get_logger().info(f"Recording episode {self.episode_id}...")

    def _finish_episode(self, success: bool):
        if not self.recording:
            self.get_logger().warning("Finish trigger ignored; no active episode.")
            return
        if self.saving:
            self.get_logger().warning("Finish trigger ignored; previous episode is still saving.")
            return

        min_steps = int(self.get_parameter("min_episode_steps").value)
        if len(self.episode_steps) < min_steps:
            self.get_logger().warning(
                f"Episode {self.episode_id} has {len(self.episode_steps)} steps; "
                f"dropping because min_episode_steps={min_steps}."
            )
            self.recording = False
            self.episode_steps = []
            return

        self.recording = False
        episode_id = self.episode_id
        steps = self.episode_steps
        self.episode_steps = []
        self.episode_id += 1
        label = "success" if success else "failure"
        self.get_logger().info(
            f"Episode {episode_id} finished ({label}, {len(steps)} steps). Saving..."
        )
        self.saving = True
        self._save_thread = threading.Thread(
            target=self._save_episode_background,
            args=(episode_id, steps, success),
            daemon=True,
        )
        self._save_thread.start()

    def _record_tick(self):
        if not self.recording:
            return
        if self.latest_action is None:
            self.get_logger().warning("Recording tick skipped; no action received yet.")
            return
        missing = [k for k in self.state_keys if k not in self.latest.states]
        if missing:
            self.get_logger().warning(f"Recording tick skipped; missing state topics: {missing}")
            return

        metadata = None
        if self.record_camera_metadata:
            try:
                metadata = self._matched_camera_metadata()
            except ValueError as exc:
                if time.monotonic() - self._last_camera_warning > 2:
                    self.get_logger().warning(f"Frame skipped: {exc}")
                    self._last_camera_warning = time.monotonic()
                return

        now_sec = self.get_clock().now().nanoseconds / 1e9
        step = {
            "timestamp": now_sec,
            "action": list(self.latest_action),
            "action_timestamp": self.latest_action_stamp,
            "states": {key: list(self.latest.states[key]) for key in self.state_keys},
            "images": {key: value.copy() for key, value in self.latest.images.items()},
            "image_encodings": dict(self.latest.image_encodings),
        }
        if metadata is not None:
            step["camera_metadata"] = metadata
        self.episode_steps.append(step)

    # --- Saving ---

    def _save_episode_background(self, episode_id: int, steps: list, success: bool):
        label = "success" if success else "failure"
        try:
            if not bool(self.get_parameter("use_lerobot_native").value):
                self.get_logger().info(f"Skipping save for {label} episode {episode_id} (use_lerobot_native=False).")
                return
            self._save_lerobot_episode(steps, success)
            self.get_logger().info(f"Saved {label} LeRobot episode {episode_id} ({len(steps)} steps).")
            print("[lerobot_dataset_collector] Ready for next episode. Press Enter to finalize and exit.", flush=True)
        except Exception as exc:
            self.get_logger().error(f"Failed to save episode {episode_id}: {exc}")
        finally:
            self.saving = False

    def _save_lerobot_episode(self, steps: list, success: bool):
        n = len(steps)
        rewards = np.zeros(n, dtype=np.float32)
        if success and n > 0:
            rewards[-1] = 1.0
        dones = np.zeros(n, dtype=np.float32)
        if n > 0:
            dones[-1] = 1.0

        if self.lerobot_dataset is None:
            self.lerobot_dataset = self._create_lerobot_dataset(steps)

        saved_episode_index = int(self.lerobot_dataset.meta.total_episodes)

        for step_idx, step in enumerate(steps):
            frame = {
                "observation.state": self._state_vector(step),
                "action": np.asarray(step["action"], dtype=np.float32),
                "reward": np.asarray([rewards[step_idx]], dtype=np.float32),
                "done": np.asarray([dones[step_idx]], dtype=np.float32),
                "success": np.asarray([1.0 if success else 0.0], dtype=np.float32),
                "task": self.get_parameter("language_instruction").value,
            }
            if self.record_camera_metadata:
                frame.update(self._camera_frame_fields(step))
            for key in self.state_keys:
                frame[f"observation.{key}"] = np.asarray(step["states"][key], dtype=np.float32)
            for camera_key, image in step["images"].items():
                frame[f"observation.images.{camera_key}"] = self._image_for_lerobot(
                    image,
                    step["image_encodings"].get(camera_key, "passthrough"),
                )
            self.lerobot_dataset.add_frame(frame)

        self.lerobot_dataset.save_episode()
        if self.record_camera_metadata:
            destination = self.lerobot_root / "meta" / "camera_calibration"
            destination.mkdir(parents=True, exist_ok=True)
            description = {
                "schema_version": 1,
                "episode_index": saved_episode_index,
                "extrinsics": "T_base_camera maps camera-frame points into robot base coordinates; T_ee_camera maps wrist-camera points into robot end-effector coordinates. Column-vector convention.",
                "units": "translations in metres; rectified-image K in saved-image pixels",
                "timestamps": "camera_stamp_ns is ROS publication time, not exposure time. Metadata and images are matched by exact publication stamp; robot and camera acquisition are not hardware synchronized.",
                "first_frame": steps[0]["camera_metadata"],
            }
            if not self.record_camera_extrinsics:
                description["calibration_status"] = "uncalibrated"
                description["extrinsics"] = None
            target = destination / f"episode_{saved_episode_index:06d}.json"
            with target.open("x") as handle:
                json.dump(description, handle, indent=2)

    def _create_lerobot_dataset(self, steps: list):
        try:
            from lerobot.datasets import LeRobotDataset
        except ImportError:
            from lerobot.datasets.lerobot_dataset import LeRobotDataset

        if self.lerobot_root.exists():
            required = [
                self.lerobot_root / "meta" / "info.json",
                self.lerobot_root / "meta" / "tasks.parquet",
            ]
            if all(f.exists() for f in required):
                self.get_logger().info(f"Resuming existing dataset at {self.lerobot_root}")
                dataset = LeRobotDataset(self._repo_id(), root=self.lerobot_root)
                return dataset
            else:
                missing = [str(f.name) for f in required if not f.exists()]
                raise ValueError(f"Incomplete dataset at {self.lerobot_root} (missing: {missing}). Choose a new dataset_name; existing files will not be deleted.")

        sample_step = steps[0]
        state_vec = self._state_vector(sample_step)
        features = {
            "observation.state": {
                "dtype": "float32",
                "shape": state_vec.shape,
                "names": self._state_names(sample_step),
            },
            "action": {
                "dtype": "float32",
                "shape": np.asarray(sample_step["action"], dtype=np.float32).shape,
                "names": [f"action_{idx}" for idx in range(len(sample_step["action"]))],
            },
            "reward": {
                "dtype": "float32",
                "shape": (1,),
                "names": ["reward"],
            },
            "done": {
                "dtype": "float32",
                "shape": (1,),
                "names": ["done"],
            },
            "success": {
                "dtype": "float32",
                "shape": (1,),
                "names": ["success"],
            },
        }
        if self.record_camera_metadata:
            features.update(self._camera_feature_schema())

        for key in self.state_keys:
            values = np.asarray(sample_step["states"][key], dtype=np.float32)
            features[f"observation.{key}"] = {
                "dtype": "float32",
                "shape": values.shape,
                "names": [f"{key}_{idx}" for idx in range(values.shape[0])],
            }

        use_videos = bool(self.get_parameter("use_lerobot_videos").value)
        for camera_key, image in sample_step["images"].items():
            image_array = self._image_for_lerobot(image, sample_step["image_encodings"].get(camera_key, "passthrough"))
            features[f"observation.images.{camera_key}"] = {
                "dtype": "video" if use_videos else "image",
                "shape": image_array.shape,
            }

        return LeRobotDataset.create(
            repo_id=self._repo_id(),
            fps=int(round(float(self.get_parameter("fps").value))),
            features=features,
            robot_type=self.get_parameter("robot").value,
            root=self.lerobot_root,
            use_videos=bool(self.get_parameter("use_lerobot_videos").value),
        )

    def _state_vector(self, step) -> np.ndarray:
        values = []
        for key in self.state_keys:
            values.extend(step["states"][key])
        return np.asarray(values, dtype=np.float32)

    def _state_names(self, step) -> List[str]:
        names = []
        for key in self.state_keys:
            n = len(step["states"][key])
            names.extend([f"{key}_{idx}" for idx in range(n)])
        return names

    def _image_for_lerobot(self, image: np.ndarray, encoding: str) -> np.ndarray:
        image = _image_to_rgb(image, encoding)
        if image.ndim == 2:
            image = np.repeat(image[..., None], 3, axis=-1)
        if image.shape[-1] == 4:
            image = image[..., :3]
        return np.ascontiguousarray(image, dtype=np.uint8)


def main(args=None):
    args = _with_repo_params_file(args)
    rclpy.init(args=args)
    node = LeRobotDatasetCollectorNode()
    shutdown_event = threading.Event()

    def _wait_for_enter():
        print("\n[lerobot_dataset_collector] Press Enter to finalize dataset and exit.\n", flush=True)
        try:
            input()
        except EOFError:
            pass
        shutdown_event.set()

    stdin_thread = threading.Thread(target=_wait_for_enter, daemon=True)
    stdin_thread.start()

    try:
        while not shutdown_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        if node.recording:
            node.get_logger().warning(
                f"Shutting down while recording episode {node.episode_id}; "
                f"discarding {len(node.episode_steps)} unsaved steps."
            )
        if node._save_thread is not None and node._save_thread.is_alive():
            node.get_logger().info("Waiting for episode save to finish...")
            node._save_thread.join()
        dataset = node.lerobot_dataset
        repo_id = node._repo_id()
        if dataset is not None:
            finalize = getattr(dataset, "finalize", None)
            if finalize is not None:
                node.get_logger().info("Finalizing LeRobot dataset...")
                finalize()
                node.get_logger().info("Dataset finalized.")
        try:
            node.destroy_node()
        except Exception:
            pass
        rclpy.shutdown()

        if dataset is None and node.lerobot_root.exists():
            required = [
                node.lerobot_root / "meta" / "info.json",
                node.lerobot_root / "meta" / "tasks.parquet",
            ]
            if all(f.exists() for f in required):
                try:
                    from lerobot.datasets import LeRobotDataset
                except ImportError:
                    from lerobot.datasets.lerobot_dataset import LeRobotDataset
                dataset = LeRobotDataset(repo_id, root=node.lerobot_root)

        if dataset is not None:
            try:
                answer = input(f"\nUpload dataset '{repo_id}' to HuggingFace Hub? [y/N] ").strip().lower()
            except EOFError:
                answer = ""
            if answer in ("y", "yes"):
                print(f"Uploading to {repo_id}...", flush=True)
                dataset.push_to_hub()
                print(f"Upload complete: https://huggingface.co/datasets/{repo_id}", flush=True)
            else:
                print("Skipping upload.", flush=True)


if __name__ == "__main__":
    main()
