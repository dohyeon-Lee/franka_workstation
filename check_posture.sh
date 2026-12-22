#!/usr/bin/env bash
set -eu
case "${1-}" in
    '') option='' ;;
    --home) option=--home ;;
    *) exit 2 ;;
esac
"$(dirname "$0")/install.sh" --check >&2
source "$(dirname "$0")/.local/settings.sh"
exec ssh -F "$(dirname "$0")/.local/ssh_config" -o BatchMode=yes -o ConnectTimeout=4 nuc "source $NUC_CONDA/etc/profile.d/conda.sh && conda activate $NUC_CONDA/envs/polymetis-local && python -B $NUC_ROOT/control/preflight.py $option"
