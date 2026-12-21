#!/usr/bin/env bash
set -e
_gello_cali_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$_gello_cali_root/../activate.sh"
exec "$CONDA_PREFIX/bin/python" "$_gello_cali_root/src/main.py" --config "$_gello_cali_root/config.yaml" "$@"
