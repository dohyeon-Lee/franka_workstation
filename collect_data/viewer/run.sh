#!/usr/bin/env bash
set -e
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
if [[ ${1:-} == --send ]]; then
    shift
    umask 077
    source "$here/../../activate.sh"
    exec "$CONDA_PREFIX/bin/python" -B -u "$here/src/uploader.py" --config "$here/config.yaml" "$@"
fi
source "$here/../../.local/settings.sh"
exec "$WORKSTATION_ENV/bin/python" -I -B "$here/src/viewer.py"
