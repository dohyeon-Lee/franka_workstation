#!/usr/bin/env bash
# Set up the workstation only. No SSH sessions, hardware startup or motion.
set -eo pipefail
cd "$(dirname "$0")/.."
umask 077
die() { echo "Stopped. $*" >&2; exit 1; }

if [[ $1 == --plan ]]; then
    cat <<'PLAN'
New Ubuntu 24.04 x86_64 workstation with a working NVIDIA driver for CUDA 12.8
1. Connect to the internet and fill in config.yaml.
2. Check the GPU and install system packages with sudo.
3. Reuse Miniconda or install it locally. Create a new Python 3.10 environment.
4. Install Python packages, ROS 2 Humble, ZED SDK 5.1.2 and pyzed.
5. Review the ZED license and optional USB rules. Verify local imports.
No changes to IP addresses, remote machines, GPU drivers or running controllers.
PLAN
    exit 0
fi
[[ $1 == --full ]] || die 'Use ./install.sh --full.'
source /etc/os-release
[[ $ID == ubuntu && $VERSION_ID == 24.04 && $(uname -m) == x86_64 ]] || die 'Expected Ubuntu 24.04 x86_64.'
[[ $EUID != 0 ]] || die 'Run as your login user, without sudo.'
[[ -f config.yaml ]] || die 'Copy config.example.yaml to config.yaml and fill it in first.'
nvidia-smi -L | grep "GPU " >/dev/null || die 'Install a compatible NVIDIA driver and verify nvidia-smi first.'
mkdir -p .local
exec 9>.local/install.lock
flock -n 9 || die 'Another installer is running.'
if ! /usr/bin/python3 -c 'import yaml' 2>/dev/null; then
    sudo apt-get update
    sudo apt-get install python3-yaml
fi
/usr/bin/python3 -B setup/configure.py --validate
read_path() {
    /usr/bin/python3 -c 'import yaml,sys,pathlib; print(pathlib.Path(yaml.safe_load(open("config.yaml"))[sys.argv[1]]).expanduser().resolve())' "$1"
}
base=$(read_path conda_root)
prefix=$(read_path workstation_env)
[[ $prefix == "$HOME/"* && $prefix != "$base" ]] || die 'Choose a new workstation_env under your home directory.'
[[ $base == "$HOME/"* || -x $base/bin/conda ]] || die 'Install new Miniconda under your home directory.'
marker="$prefix/.franka-workstation"
if [[ -e $prefix ]]; then
    [[ -f $marker && $(cat "$marker") == "$PWD" ]] || die 'Existing environment protected. Run ./install.sh and then ./install.sh --verify or choose a new workstation_env.'
    [[ -x $prefix/bin/python ]] || die 'Incomplete Conda environment. Choose a new workstation_env.'
fi
if [[ -e $base && ! -x $base/bin/conda ]]; then
    die 'conda_root exists without bin/conda. Choose a new path.'
fi

echo '[1/5] System packages'
sudo apt-get update
sudo apt-get install build-essential ca-certificates curl ffmpeg libgl1 libglib2.0-0t64 \
    libqt5opengl5t64 libqt5svg5 libqt5xml5t64 libturbojpeg libusb-1.0-0 libyaml-0-2 \
    openssh-client python3-yaml zstd
./install.sh
export CONDA_REGISTER_ENVS=false CONDA_PKGS_DIRS="$PWD/.cache/conda/pkgs"
export PIP_CACHE_DIR="$PWD/.cache/pip" PYTHONNOUSERSITE=1
unset PYTHONHOME PYTHONPATH
artifact() { /usr/bin/python3 -B setup/artifacts.py "$@"; }

echo '[2/5] Miniconda and Python 3.10'
if [[ ! -x $base/bin/conda ]]; then
    installer=$(artifact miniconda)
    bash "$installer" -p "$base"
    [[ -x $base/bin/conda ]] || die 'Miniconda installation did not finish at conda_root.'
fi
if [[ ! -e $prefix ]]; then
    "$base/bin/conda" create --override-channels -c conda-forge -y -p "$prefix" --file setup/conda-linux-64.lock
    echo "$PWD" > "$marker"
fi
python="$prefix/bin/python"
"$python" -c 'import sys; assert sys.version_info[:2] == (3,10)'

echo '[3/5] Python packages and CPU PyTorch'
# Reproduce the lab package set without allowing pip to replace ROS or OpenCV.
"$python" -m pip install --no-deps --prefer-binary -r setup/requirements.txt
wheels=$(artifact wheels)
mapfile -t paths <<< "$wheels"
"$python" -m pip install --no-deps "${paths[@]}"

echo '[4/5] ROS 2 Humble and ZED SDK'
artifact ros "$prefix"
zed="$prefix/opt/zed"
if [[ ! -f $zed/99-slabs.rules || ! -f $zed/lib/libsl_zed.so ]]; then
    artifact zed "$prefix"
fi
rules=/etc/udev/rules.d/99-slabs.rules
if [[ ! -e $rules ]]; then
    echo "Review $zed/99-slabs.rules. These vendor rules change USB permissions for all users."
    read -r -p 'Install the ZED USB rules system-wide? [y/N] ' answer
    if [[ $answer == y || $answer == Y ]]; then
        sudo install -m 0644 "$zed/99-slabs.rules" "$rules"
        sudo udevadm control --reload-rules
        echo 'Reconnect the cameras before the first hardware check.'
    fi
elif ! cmp -s "$rules" "$zed/99-slabs.rules"; then
    echo 'Existing USB rules differ. Left them unchanged.'
fi
echo '[5/5] Verify the local runtime'
exec ./install.sh --verify
