#!/usr/bin/env bash
set -e
_collect_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$_collect_root/../activate.sh"
exec "$CONDA_PREFIX/bin/python" -B -u "$_collect_root/src/main.py" --config "$_collect_root/config.yaml" "$@"
