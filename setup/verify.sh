#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source ./activate.sh
python - <<'PY'
import sys
from pathlib import Path
import tkinter
import av
import cv2
import pyzed.sl as sl
import rclpy
from rclpy.impl.implementation_singleton import rclpy_implementation as middleware
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from droid.misc import parameters
from droid.robot_env import RobotEnv

if not Path(parameters.__file__).resolve().is_relative_to(Path.cwd() / 'droid'):
    sys.exit('DROID imported from another checkout.')
if sys.version_info[:2] != (3, 10) or not hasattr(cv2.aruco, 'CharucoBoard'):
    sys.exit('Expected Python 3.10 and OpenCV ChArUco support.')
print('Python', sys.version.split()[0], 'OpenCV', cv2.__version__, 'ZED', sl.Camera.get_sdk_version())
print("ROS middleware", middleware.rclpy_get_rmw_implementation_identifier())
print('ROS 2, DROID and LeRobot imports OK. No devices opened.')
PY
if ! command -v ffmpeg >/dev/null; then
    echo "Camera Match unavailable. Install FFmpeg with sudo apt install ffmpeg." >&2
fi
./cam_cali/run.sh check
./gello_cali/run.sh local-check
./collect_data/run.sh local-check
