#!/usr/bin/env bash
set -eu
cd "$(dirname "$0")"
umask 077
if [[ ${1:-} == --ssh-nuc ]]; then exec bash setup/ssh-nuc.sh; fi
exec /usr/bin/python3 -B setup/configure.py "$@"
