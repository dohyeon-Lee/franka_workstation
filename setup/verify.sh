#!/usr/bin/env bash
/usr/bin/python3 "$(dirname "$0")/prepare_droid.py" --check || exit 1
set -eo pipefail
cd "$(dirname "$0")/.."
source ./activate.sh
if [[ -f $CONDA_PREFIX/.franka-workstation ]]; then
    python -m pip check
    python - <<'PYTHON'
from importlib.metadata import distributions, version
import cv2
import torchcodec

providers = {dist.name.lower() for dist in distributions() if dist.name and dist.name.lower().startswith('opencv-')}
if providers != {'opencv-contrib-python'} or not cv2.currentUIFramework():
    raise SystemExit(f'Expected only desktop OpenCV with GUI support. Found {sorted(providers)}')
if version('lerobot') != '0.4.4+franka.1':
    raise SystemExit('Expected the workstation desktop build of LeRobot.')
print('OpenCV display backend', cv2.currentUIFramework(), 'TorchCodec', torchcodec.__version__)
PYTHON
else
    echo 'External environment. Checking imports only. Dependency validation applies to managed installs.'
fi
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
