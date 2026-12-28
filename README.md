# Franka Workstation

> Release candidate. Review [third-party terms](THIRD_PARTY.md) before redistribution. Use a separate checkout and replace the example network and account settings.

Collect Franka FR3 demonstrations with GELLO and two ZED cameras. Run the control server separately on the NUC using `franka_nuc`.

This project uses an existing GELLO PC. Get its wired IP, login name, and workspace path from the lab operator before setup.

## First-time setup

On a new Ubuntu 24.04 workstation, connect to the internet and check `nvidia-smi`. Follow the [installation guide](docs/install.md) for the required device settings.

```bash
cp -n config.example.yaml config.yaml
nano config.yaml
```

Edit `config.yaml`. The `-n` option keeps an existing file unchanged. Fill in `robot_serial`, `wrist_serial`, and `external_serial`. Check the IP addresses, SSH accounts, paths, and ROS domain against your setup. Save and exit before installing.

```bash
./install.sh --full
```

Use a **new** environment path for `--full`. For an existing working environment, run `python3 setup/prepare_droid.py`, `./install.sh` and then `./install.sh --verify`. None of these commands starts the robot. See [Switch environments](docs/install.md#switch-environments) before changing a working installation.

## Daily use

Follow [Collect demonstrations](docs/use.md) for pre-start checks and shutdown. In the collection window, select a dataset folder or enter a new folder name and language instruction.

Both ZED cameras use automatic exposure and gain. The cameras capture at **30 FPS** and the dataset records at **15 FPS** by default. See [camera settings](collect_data/config.yaml) and [updating an existing installation](docs/install.md#existing-environment-or-changed-settings).

Run `./collect_data/viewer/run.sh` to [watch demos or send one folder to Hugging Face](docs/use.md#watch-a-saved-demo). Select **Success only** or **Success + Failure**. Episode selection controls playback only.

## Repository layout

| Path | Contents |
|---|---|
| `config.example.yaml` | Machine settings template |
| `setup/` | Installer, dependency locks, and configuration generator |
| `gello_cali/` | GELLO calibration and alignment checks |
| `cam_cali/` | ChArUco calibration and evaluation |
| `collect_data/` | Session launcher, UI, video and state recording |
| `droid/` | ROS 2 integration and locally prepared DROID files |
| `datasets/` | Local calibration results and sessions, excluded from Git |

For SSH access, follow [Set up NUC SSH access](docs/install.md#set-up-nuc-ssh-access) and [Connect the existing GELLO PC](docs/install.md#connect-the-existing-gello-pc).
