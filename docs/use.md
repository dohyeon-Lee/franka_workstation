# Collect demonstrations

Complete [workstation setup](install.md) and hardware checks first. Never run this copy alongside another robot launcher. They use separate sessions and lock files.

## 1. Before starting

With the on-site operator, check the emergency stop, payload settings for the mounted equipment, and clearance along the HOME and working paths. Have the NUC operator start one server following the NUC guide and keep that terminal open.

On the workstation, run the checks below.

```bash
cd ~/franka_workstation
./check_setup.sh
./check_posture.sh
```

Calibrate GELLO before collection if calibration is missing or the hardware has changed.

> **Motion warning**
> Both GELLO calibration and its `dry-run` mode can move the robot to HOME.
> `./cam_cali/run.sh check` checks settings only. Without arguments, `./cam_cali/run.sh` can move to HOME and start automatic motion after detecting the board.

## 2. Choose a dataset

Choose a folder in the startup window. For a new task, enter a folder name and a language instruction. The collector sets the local dataset ID automatically. Use a new folder when switching calibration modes.

**Delete** moves the entire folder to `datasets/.trash/`. You can undo this in the same window.

In `collect_data/config.yaml`, `pipeline.camera_fps` sets the capture rate for both HD720 cameras (15, 30, or 60 FPS). The default is 30 FPS. `collector.fps` sets the dataset rate separately (15 FPS by default). Collection enables automatic exposure and gain on both cameras.

Set `collector.record_camera_extrinsics` in `collect_data/config.yaml` before launching.

| `record_camera_extrinsics` | Recording mode |
|---|---|
| `false` (default) | Saves both RGB views, intrinsics, timestamps, joint and gripper states, and actions. Marks episodes as uncalibrated, omits extrinsics, and disables the end-effector overlay. |
| `true` | Requires valid extrinsics for both cameras. Verify the calibration for the installed cameras first. |

## 3. Record episodes

**Starting collection can move the robot to HOME.** Once the area is clear, the on-site operator can launch collection. The script loads the workstation environment.

```bash
./collect_data/run.sh
```

1. Support GELLO and clear the HOME path before clicking **Start session**. J2 hold can engage near HOME. Check both live views and confirm **Following OFF**. Resolve any red errors before recording.
2. Align GELLO with the Franka pose. Check every joint indicator.
3. Press **Record** to start following and recording.
4. Press **Green** to save a success. Press **Fail** or **Record** again to save a failure. Following stops and the robot returns to HOME. Keep the path clear.
5. Check that **Saved episodes** increases. The default settings trim the last three seconds and discard episodes lasting three seconds or less.

## 4. Save and exit

End recording and wait for the HOME move and pending saves to finish. Select **Save locally and exit**. Pressing **Enter** while recording can discard unsaved frames. After the workstation program exits, have the NUC operator stop the server and verify shutdown separately.

Under `datasets/<dataset_name>/`, open `success/lerobot/` or `failure/lerobot/`. Check counts in `meta/info.json` and per-episode calibration status in `meta/camera_calibration/`.

If a session fails, keep the NUC logs and the session's `ui.log`, `collector.log`, and `teleop.log` under `datasets/collection_sessions/`. Preserve any files in `pending_saves`.

## Restart after an error

Exit the workstation program and let pending saves finish. Resolve the error before restarting. After a collision or stop, follow the lab recovery procedure and check Desk, the tool and the HOME path.

Leave the updated NUC server running. If a controller exited, wait for **RPC ready** in the NUC terminal. Start a new session with `./collect_data/run.sh`. Healthy controllers are reused. A replacement requires fresh preflight checks. Startup can move the robot to HOME. If the NUC reports a shutdown or authentication error, inspect the NUC before retrying.

## Watch a saved demo

Run `./collect_data/viewer/run.sh` from the repository root. The viewer reads local files and needs no robot, NUC, or cameras.

Choose a folder, then an episode to see the wrist and external views together. Use **Open folder** for another dataset or **Refresh** to find new recordings. Press **Space** to play or pause and **Left** or **Right** to step one frame.

### Send one folder to Hugging Face (optional)

Playback works without an HF account. To upload, create a private Hugging Face dataset and set up the viewer once.

```bash
cp -n collect_data/viewer/config.example.yaml collect_data/viewer/config.yaml
```

Set `hf.repo_id` to `owner/dataset-name` in the copy. Set `HF_TOKEN` in your environment or enter a write token in the ignored local file. Never commit the token.

After collection exits, select one folder and choose **Success only** or **Success + Failure**. Episode selection only controls playback. Click **Send to HF**, review the destination and changes, then confirm. Identical files are skipped. Missing files and compatible metadata updates are sent. Conflicting or remote-only files block the upload.

## 5. Verify a saved demo

From the repository root, replace the example path with the split you saved.

```bash
source ./activate.sh
python collect_data/verify_dataset.py datasets/test_demo/failure/lerobot
```

This read-only check decodes both videos and checks frame counts, timestamps, state, action, and labels. A failure label describes the task outcome. The command exits with an error for inconsistent data. Review the JSON report for repeated camera timestamps, gripper values outside [0, 1], and calibration status before training.

### Gripper state

The NUC uses an 80 mm command range. In new recordings, 0 means open (80–85 mm), 0.5 means 40 mm, and 1 means closed. The recorder applies this limit to all four gripper entries in the 24-value state and their individual observation fields. Actions and live control are unchanged.

Older demos may contain values down to −0.0625 at full opening. Use a new dataset name to keep recording conventions separate.
