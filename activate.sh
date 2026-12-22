# Source in a new terminal: source ./activate.sh
# Applies to this shell only. Does not change ~/.bashrc or Conda configuration.
_franka_lab_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
"$_franka_lab_root/install.sh" --check || return 1
source "$_franka_lab_root/.local/settings.sh" || return
export CONDA_REGISTER_ENVS=false
export CONDA_ENVS_PATH="$_franka_lab_root/envs"
export CONDA_PKGS_DIRS="$_franka_lab_root/.cache/conda/pkgs"
export XDG_CACHE_HOME="$_franka_lab_root/.cache"
export PIP_CACHE_DIR="$_franka_lab_root/.cache/pip"
export TMPDIR="$_franka_lab_root/.cache/tmp"
export HF_HOME="$_franka_lab_root/.cache/huggingface"
export HF_HUB_CACHE="$HF_HOME/hub"
export HUGGINGFACE_HUB_CACHE="$HF_HUB_CACHE"
export TORCH_HOME="$_franka_lab_root/.cache/torch"
export MPLCONFIGDIR="$_franka_lab_root/.cache/matplotlib"
export NUMBA_CACHE_DIR="$_franka_lab_root/.cache/numba"
export CUDA_CACHE_PATH="$_franka_lab_root/.cache/cuda"
export ROS_LOG_DIR="$_franka_lab_root/.cache/ros/log"
export PYTHONDONTWRITEBYTECODE=1
mkdir -p "$TMPDIR" "$ROS_LOG_DIR" || return
source "$CONDA_ROOT/etc/profile.d/conda.sh" || return
conda activate "$WORKSTATION_ENV" || return
if [[ -f $CONDA_PREFIX/.franka-workstation ]]; then
    export PYTHONNOUSERSITE=1
    # Existing machines may have a private FFmpeg runtime instead of system packages.
    if [[ -x $CONDA_PREFIX/opt/ffmpeg/usr/bin/ffmpeg ]]; then
        _fflib="$CONDA_PREFIX/opt/ffmpeg/usr/lib/x86_64-linux-gnu"
        export PATH="$CONDA_PREFIX/opt/ffmpeg/usr/bin:$PATH"
        export LD_LIBRARY_PATH="$_fflib:$_fflib/blas:$_fflib/lapack${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
        unset _fflib
    fi
    export ZED_DIR="$CONDA_PREFIX/opt/zed"
    export LD_LIBRARY_PATH="$ZED_DIR/lib:$CONDA_PREFIX/lib/python3.10/site-packages/nvidia/cuda_runtime/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi
source "$CONDA_PREFIX/opt/ros/humble/setup.bash" || return
export ROS_DOMAIN_ID
export PYTHONPATH="$_franka_lab_root/droid:${PYTHONPATH:-}"
export ROS_LOCALHOST_ONLY=0
export DROID_REPO_ROOT="$_franka_lab_root/droid"
case ":$PATH:" in
    *":$_franka_lab_root/_support/bin:"*) ;;
    *) export PATH="$_franka_lab_root/_support/bin:$PATH" ;;
esac
unset _franka_lab_root
