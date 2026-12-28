# Set up the Franka workstation

Run these commands in the workstation repository as your normal user. Keep collection software stopped during installation.

## 1. Prepare the machines

- **Workstation** — Use Ubuntu 24.04 x86_64, internet over Wi-Fi or Ethernet, sudo access, and an NVIDIA GPU with a working driver compatible with CUDA 12.8. Run `nvidia-smi` first. The installer leaves the GPU driver and network interfaces unchanged.
- **GELLO PC** — Use the existing lab PC with ROS 2 Humble, `gello_driver`, and the interactive Bash command `init` already configured. This guide covers workstation access only.
- **NUC** — Follow the installation guide in `franka_nuc`. The current NUC server uses ZeroRPC and Polymetis over gRPC. It does not require ROS 2.

## 2. Check the network

The lab connects all four devices to a gigabit switch. Replace these examples with your addresses. Check the controller's C2 address in **Franka Desk > Settings > Network**.

| Device | Example address |
|---|---|
| Workstation | `192.168.50.101/24` and `10.42.0.1/24` |
| Franka controller (C2) | `192.168.50.102` |
| NUC | `192.168.50.103` |
| GELLO PC | `10.42.0.3` |

The workstation needs a wired address on the GELLO subnet as well as the robot LAN. In this example, keep `workstation_ip` set to `192.168.50.101` and configure `10.42.0.1/24` as an additional address on the workstation Ethernet connection. Use the actual lab subnet and a unique address. The installer does not configure Ethernet.

After installation, register the workstation's SSH public key on both remote accounts. Keep passwords and private keys outside the repository.

## 3. Configure this workstation

Full installation fetches the pinned DROID revision with Git. For an existing environment, install Git and prepare the files once as shown below. To use a local Git checkout offline, add `--source ~/droid` to the preparation command.

On a fresh clone, copy the template and edit the local file.

```bash
cp -n config.example.yaml config.yaml
nano config.yaml
```

Edit `config.yaml`. The `-n` option keeps an existing file unchanged. Fill in `robot_serial`, `wrist_serial`, and `external_serial`. Check the IP addresses, SSH accounts, paths, and ROS domain against your setup.

Keep the template unchanged. Enter values inside the quotes. In Nano, press **Ctrl+O**, **Enter**, then **Ctrl+X** to save and exit.

| Setting | What to enter |
|---|---|
| `robot_serial` | FR3 serial number |
| `wrist_serial`, `external_serial` | Two different ZED serial numbers as quoted strings. `99999999` is reserved. |
| `workstation_env`, `conda_root` | New environment path for `--full` and the Miniconda base directory. Keep the defaults on a fresh PC. |
| `ssh_identity` | Path to the workstation's private key |
| `nuc_root` | NUC directory containing `start_server.sh`. For example, use `/home/robot/franka_nuc` if the NUC account is `robot`. |
| `nuc_conda`, `gello_workspace` | Absolute paths on the respective remote machines |
| `franka_ip`, `nuc_ip`, `workstation_ip`, `gello_ip`, `nuc_user`, `gello_user`, `ros_domain` | Match the actual devices and ROS domain |

## 4. Install or update settings

### New workstation

```bash
./install.sh --plan
./install.sh --full
```

The plan makes no changes. Full setup asks for sudo to install Ubuntu packages, including FFmpeg and Qt. It uses the configured Miniconda installation or starts the Miniconda installer. Review the license, keep the configured installation path, and decline shell initialization if you prefer to leave your shell unchanged.

The installer creates a Python 3.10 environment with CPU PyTorch, LeRobot, OpenCV, PyAV, ROS 2 Humble, ZED SDK 5.1.2 and pyzed 5.1. Review the SDK license when prompted. The optional vendor USB rules apply to all users. Existing rules are preserved. Reconnect cameras after installing new rules.

Downloads are cached under `.cache/`. If a download fails after environment creation, correct the problem and rerun `./install.sh --full` from the same checkout. An existing environment without this checkout's installation marker is protected. If Conda stopped before creating the marker, choose a fresh environment path.

### Existing environment or changed settings

Set `workstation_env` to the existing Python 3.10 environment containing `opt/ros/humble/setup.bash`. The system Python needs PyYAML. Run the following to regenerate settings and check the local runtime without connecting to devices.

```bash
python3 setup/prepare_droid.py
./install.sh
./install.sh --check
./install.sh --verify
```

A full install prepares the ZED camera code automatically. For an existing installation, the first command above updates the known previous version and stops if it finds local edits. Running `./install.sh` alone only regenerates settings.

The installer overwrites generated files under `.local/`, DROID's `parameters.py`, and the GELLO and camera calibration YAML files. Edit the corresponding `config.yaml.in` template to keep custom calibration settings. Manage `collect_data/config.yaml` separately.

## Switch environments

Keep the current environment and checkout intact until the new one passes an on-site collection test. Only switch between sessions, with the robot stopped and both programs closed. The following steps apply to `franka_workstation`.

1. Open a fresh terminal in the workstation repository. Run `./install.sh --check` to confirm that your templates match the generated settings. Back up your config with `cp -n config.yaml .local/config.before-upgrade.yaml`. If that backup already exists, verify that it is the one you want before proceeding.
2. Edit only `workstation_env` in `config.yaml`. For a prebuilt candidate on the lab PC, use `"~/miniconda3/envs/franka_workstation"`. Run `./install.sh` followed by `./install.sh --verify`. For a new environment on another PC, choose an unused directory and run `./install.sh --full` instead.
3. Confirm that verification reports **No broken requirements found**, a desktop OpenCV backend, and successful ROS and ZED imports. Follow the device checks below. Verify the calibration files for this checkout and record a short test in a new dataset using the [collection guide](use.md). Check both videos, state, action, and calibration status before adopting the new environment.
4. To roll back after stopping the session, open a fresh terminal, restore your backup, and regenerate the local settings.

```bash
cp .local/config.before-upgrade.yaml config.yaml
./install.sh
./install.sh --verify
```

Switching environments does not move datasets or calibration files. Never run both checkouts at once.

## Set up NUC SSH access

Start the SSH server on the NUC and obtain the host key fingerprint from its console. Check `nuc_ip`, `nuc_user`, and `ssh_identity` in `config.yaml`. On the workstation, run the following after generating the configuration.

```bash
./install.sh --ssh-nuc
```

If the key pair is missing, OpenSSH creates an Ed25519 key and asks for a passphrase. Existing keys are preserved. On first connection, proceed only if the fingerprint matches the NUC console. Enter the account password in the terminal. The helper registers only the public key and checks the NUC hostname in batch mode.

If you chose a passphrase, load the key into your login session's `ssh-agent` for unattended login. Register the GELLO key separately.

## Connect the existing GELLO PC

Use the wired IP from the lab operator. If you have a console on the GELLO PC, check the values there with `ip -br -4 addr`, `whoami`, and `realpath ~/workspace`. Use the Ethernet address without the subnet suffix. Ignore Docker and loopback addresses.

| Workstation `config.yaml` field | Example only | Meaning |
|---|---|---|
| `gello_ip` | `"10.42.0.3"` | GELLO PC Ethernet address |
| `gello_user` | `"gello_user"` | SSH account on that PC |
| `gello_workspace` | `"/home/gello_user/workspace"` | Absolute directory containing `ros2_ws` |
| `ros_domain` | `1` | ROS domain used by the workstation and remote driver |

After editing `config.yaml`, run `./install.sh` on the workstation to refresh the local SSH aliases. Check the resolved address and route from the repository root.

```bash
ip=$(ssh -G -F .local/ssh_config gello 2>/dev/null | awk '$1=="hostname"{print $2}')
ip route get "$ip"
```

Check that the route uses the wired interface and a source address on the GELLO subnet. After the NUC key setup above, register the same workstation public key once if needed. Verify the GELLO host fingerprint with the operator before accepting it.

```bash
key=$(ssh -G -F .local/ssh_config gello 2>/dev/null | awk '$1=="identityfile"{print $2}')
ssh-copy-id -i "$key.pub" -F .local/ssh_config gello
```

Verify access without starting the driver. The first command should print the GELLO login name and wired IP. The second checks both remote machines and the GELLO driver package.

```bash
ssh -F .local/ssh_config -o BatchMode=yes gello 'whoami && ip -br -4 addr'
./check_setup.sh
```

## 5. Verify device setup

The installer runs these local checks during verification. To repeat one separately, use the corresponding command below.

```bash
./cam_cali/run.sh check
./gello_cali/run.sh local-check
./collect_data/run.sh local-check
```

Verify each host's identity before accepting its SSH key. Then check connectivity.

```bash
ssh -F .local/ssh_config nuc hostname
ssh -F .local/ssh_config gello hostname
./check_setup.sh
```

A fresh clone has no calibration results. Calibrate GELLO for this hardware. Reuse results only after the calibration operator verifies the serial numbers, mounts, drivers, and offsets.

- GELLO calibration goes in `datasets/calibration/gello_calibration.json`.
- Camera extrinsics go in `droid/droid/calibration/calibration_info.json`. This file is optional for uncalibrated recording.

Continue to [Collect demonstrations](use.md).

## Check the ChArUco board

The lab's Calib.io **9 × 14** board has **9 rows and 14 columns**. Use `squares_x: 14` and `squares_y: 9` with 20 mm squares, 15 mm markers, `DICT_5X5_100`, IDs 0–62, and `legacy_pattern: false`. The pattern measures 280 × 180 mm without margins.

After pulling this update, stop collection and run these commands from the repository root. The last command opens the cameras without connecting to the robot.

```bash
./install.sh
./cam_cali/run.sh check
./cam_cali/run.sh detect --once
```

If the cameras detect ArUco markers but report zero ChArUco corners, compare the marker IDs and their arrangement with the reference generated by `./cam_cali/run.sh board`. Swapping rows and columns changes the expected ID positions. For a different board, edit `cam_cali/config.yaml.in`, rerun `./install.sh`, and start a new calibration session. Running `./cam_cali/run.sh` without arguments can move the robot automatically.

## Optional camera comparison

Camera Match requires `ffmpeg` on the workstation and a reference video. The default path is `datasets/reference/lerobot`. No reference video is bundled. To select a local recording, edit `dataset.root`, `episode_index`, `frame_index`, and `video_key` in `cam_cali/cam_match/config.yaml.in`, then rerun `./install.sh`. Normal Camera Match startup moves Franka to HOME.

## Installation details

- The [lab version list](../setup/versions.txt) describes the original PC. Fresh installs use the [Conda lock](../setup/conda-linux-64.lock), [Python pins](../setup/requirements.txt), [ROS packages](../setup/ros-humble.lock) and [download checksums](../setup/downloads.lock).
- ROS 2 Humble packages for Ubuntu 22.04 are extracted into the private environment alongside their runtime libraries. They are never installed into the Ubuntu 24.04 system package database. This is the lab configuration.
- The installer checks the SHA-256 of the LeRobot 0.4.4 source archive and builds `0.4.4+franka.1` locally. The build replaces the headless OpenCV requirement with desktop `opencv-contrib-python` for ChArUco and preview windows. The LeRobot Python source is unchanged. Keep only one OpenCV distribution installed.
- Pip resolves dependencies and runs `pip check`. Managed environments also check the GUI backend and TorchCodec during verification. External environments retain the older import checks.
- This environment covers GELLO data collection and calibration. The unused DROID simulation, inverse kinematics, and point-cloud helpers require separate dependencies such as MuJoCo, dm-robotics, and Open3D.
- Two clean Python environments resolved to the same installed versions. Both calibrated and uncalibrated test episodes were saved and read back using synthetic video. A fresh OS install and on-site hardware checks are still pending.
