#!/usr/bin/env bash
set -e
_eval_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$_eval_root/../../activate.sh"
exec "$CONDA_PREFIX/bin/python" "$_eval_root/src/main.py" --config "$_eval_root/config.yaml" "$@"
