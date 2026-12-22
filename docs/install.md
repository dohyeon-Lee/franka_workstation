# Set up the Franka workstation

Run these commands in the workstation repository as your normal user. Keep collection software stopped during installation.

## 1. Prepare the machines

- **Workstation** — Use Ubuntu 24.04 x86_64, internet over Wi-Fi or Ethernet, sudo access, and an NVIDIA GPU with a working driver compatible with CUDA 12.8. Run `nvidia-smi` first. The installer leaves the GPU driver and network interfaces unchanged.
- **GELLO PC** — Install ROS 2 Humble and `gello_driver`. Verify that `init` loads the environment in an interactive remote Bash shell.
- **NUC** — Follow the installation guide in `franka_nuc`. The current NUC server uses ZeroRPC and Polymetis over gRPC. It does not require ROS 2.

## 2. Check the network

The lab connects all four devices to a gigabit switch. Replace these examples with your addresses. Check the controller's C2 address in **Franka Desk > Settings > Network**.

| Device | Example address |
|---|---|
| Workstation | `192.168.0.101/24` and `172.16.0.1/24` |
| Franka controller (C2) | `192.168.0.102` |
| NUC | `192.168.0.103` |
| GELLO PC | `172.16.0.3` |

After installation, register the workstation's SSH public key on both remote accounts. Keep passwords and private keys outside the repository.

## 3. Configure this workstation

On a fresh clone, copy the template and edit the local file.

```bash
cp -n config.example.yaml config.yaml
nano config.yaml
```

| Setting | What to enter |
|---|---|
| `robot_serial` | FR3 serial number |
| `wrist_serial`, `external_serial` | Two different ZED serial numbers as quoted strings. `99999999` is reserved. |
| `workstation_env`, `conda_root` | New environment path for `--full` and the Miniconda base directory. Keep the defaults on a fresh PC. |
| `ssh_identity` | Path to the workstation's private key |
| `nuc_root` | NUC directory containing `start_server.sh`. Use `/home/droid/dohyeon/franka_nuc` for a new installation or `/home/droid/dohyeon` for the original lab server. |
| `nuc_conda`, `gello_workspace` | Absolute paths on the respective remote machines |
| IP addresses, usernames, `ros_domain` | Match the actual devices and ROS domain |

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
./install.sh
./install.sh --check
./install.sh --verify
```

The installer overwrites generated files under `.local/`, DROID's `parameters.py`, and the GELLO and camera calibration YAML files. Edit the corresponding `config.yaml.in` template to keep custom calibration settings. Manage `collect_data/config.yaml` separately.

## Set up NUC SSH access

Start the SSH server on the NUC and obtain the host key fingerprint from its console. Check `nuc_ip`, `nuc_user`, and `ssh_identity` in `config.yaml`. On the workstation, run the following after generating the configuration.

```bash
./install.sh --ssh-nuc
```

If the key pair is missing, OpenSSH creates an Ed25519 key and asks for a passphrase. Existing keys are preserved. On first connection, proceed only if the fingerprint matches the NUC console. Enter the account password in the terminal. The helper registers only the public key and checks the NUC hostname in batch mode.

If you chose a passphrase, load the key into your login session's `ssh-agent` for unattended login. Register the GELLO key separately.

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

## Optional camera comparison

Camera Match requires `ffmpeg` on the workstation and a reference video. The default coffee demo (episode 18) is not bundled. To use a different LeRobot dataset, edit `dataset.root`, `episode_index`, `frame_index`, and `video_key` in `cam_cali/cam_match/config.yaml.in`, then rerun `./install.sh`. Normal Camera Match startup moves Franka to HOME.

## Installation details

- The [lab version list](../setup/versions.txt) describes the original PC. Fresh installs use the [Conda lock](../setup/conda-linux-64.lock), [Python pins](../setup/requirements.txt), [ROS packages](../setup/ros-humble.lock) and [download checksums](../setup/downloads.lock).
- ROS 2 Humble packages for Ubuntu 22.04 are extracted into the private environment alongside their runtime libraries. They are never installed into the Ubuntu 24.04 system package database. This is the lab configuration.
- The installer uses a pinned collection environment with `pip --no-deps`. `pip check` reports unmet LeRobot requirements and version conflicts in the original robotics stack. The desktop OpenCV build is intentional because calibration needs display support. Do not install additional OpenCV variants into the same environment.
- Local tests covered a new Conda environment, ROS downloads, and collection with simulated devices. A clean OS install, interactive license steps, and real hardware still need verification.
