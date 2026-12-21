#!/usr/bin/env bash
set -eo pipefail
_cam_match_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$_cam_match_root/../../activate.sh"
exec "$CONDA_PREFIX/bin/python" -B -u "$_cam_match_root/src/main.py" --config "$_cam_match_root/config.yaml" "$@"
