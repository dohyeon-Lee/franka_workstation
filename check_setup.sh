#!/usr/bin/env bash
# Read-only checks. Never launch the controller, driver, HOME, or camera streams.
set -eo pipefail
cd "$(dirname "$0")"
source ./activate.sh

printf '\n[1/4] Workstation\n'
python - <<'PY'
import sys
from pathlib import Path
import cv2
import pyzed.sl as sl
import rclpy
from std_srvs.srv import Trigger
from sensor_msgs.msg import Image
from lerobot.datasets.lerobot_dataset import LeRobotDataset
from droid.misc import parameters as p

assert Path(p.__file__).resolve().is_relative_to(Path.cwd() / 'droid')
print("Python", sys.version.split()[0], "OpenCV", cv2.__version__, "ZED", sl.Camera.get_sdk_version())
print("NUC", p.nuc_ip, "FR3", p.robot_ip)
print("Wrist", p.hand_camera_id, "External", p.varied_camera_1_id)
PY

printf '\n[2/4] SSH and services\n'
ssh -F .local/ssh_config -o BatchMode=yes nuc "NUC_ROOT=$NUC_ROOT" '
    set -e
    hostname
    test "$(cat /sys/kernel/realtime)" = 1
    test -x $NUC_ROOT/start_server.sh
    test -f $NUC_ROOT/control/franka_adapter.py
    echo "RT kernel and private server files OK"
    ss -lnt | grep -E ":(4242|50051|50052) " || echo "No active robot services"
'
ssh -F .local/ssh_config -o BatchMode=yes gello "GELLO_WORKSPACE=$GELLO_WORKSPACE" '
    set -e
    hostname
    source /opt/ros/humble/setup.bash
    source $GELLO_WORKSPACE/ros2_ws/install/setup.bash
    ros2 pkg prefix gello_driver
'

printf '\n[3/4] Local configuration\n'
./gello_cali/run.sh local-check
./collect_data/run.sh local-check
./cam_cali/run.sh check | grep -E '^OpenCV|^Configured camera serials'

printf '\n[4/4] Calibration files (presence only)\n'
python - <<'PY'
from pathlib import Path
import yaml
for name, key in [('cam_cali', 'calibration_file'), ('gello_cali', 'saved_calibration')]:
    settings = yaml.safe_load(Path(name, 'config.yaml').read_text())
    path = (Path(name) / Path(settings[key]).expanduser()).resolve()
    print(name, 'present' if path.is_file() else 'MISSING', path)
PY
