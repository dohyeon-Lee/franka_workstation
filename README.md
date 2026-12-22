# Franka Workstation

Collect Franka FR3 demonstrations with GELLO and two ZED cameras. Run the control server separately on the NUC using `franka_nuc`.

1. [Set up the workstation](docs/install.md) and verify the device settings.
2. [Collect demonstrations](docs/use.md), save episodes, and shut down.

This repository contains the collection tools from `Robot_Franka`. Upload, conversion, and policy inference tools remain in the original project. A fresh installation and hardware tests are still pending.

| Path | Contents |
|---|---|
| `config.example.yaml` | Machine settings template |
| `setup/` | Local configuration generator and reference versions |
| `gello_cali/` | GELLO calibration and alignment checks |
| `cam_cali/` | ChArUco calibration and evaluation |
| `collect_data/` | Session launcher, UI, video and state recording |
| `droid/` | DROID and ROS 2 sources for collection |
| `datasets/` | Local calibration results and sessions, excluded from Git |

For NUC access, follow [Set up NUC SSH access](docs/install.md#set-up-nuc-ssh-access).
