#!/usr/bin/env bash
set -e
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$here/../../.local/settings.sh"
exec "$WORKSTATION_ENV/bin/python" -I -B "$here/src/viewer.py"
