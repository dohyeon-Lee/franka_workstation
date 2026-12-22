#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
umask 077

usage() {
    cat <<'HELP'
Usage: ./install.sh [option]

  --plan      Show the fresh install steps without making changes
  --full      Install dependencies on a new Ubuntu 24.04 workstation
  (no flag)   Generate local settings from config.yaml
  --check     Check generated settings without changing them
  --verify    Check local imports and runtime without opening devices
  --ssh-nuc   Register your SSH public key on the NUC
HELP
}

if (( $# > 1 )); then usage >&2; exit 2; fi
case "${1:-}" in
    --help|-h) usage ;;
    --plan|--full) exec bash setup/bootstrap.sh "$1" ;;
    --verify) exec bash setup/verify.sh ;;
    --ssh-nuc) exec bash setup/ssh-nuc.sh ;;
    ''|--check) exec /usr/bin/python3 -B setup/configure.py "$@" ;;
    *) usage >&2; exit 2 ;;
esac
