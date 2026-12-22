#!/usr/bin/env bash
# Run on the workstation. OpenSSH performs host and key verification.
set -euo pipefail
cd "$(dirname "$0")/.."
./install.sh --check
config=.local/ssh_config
key=$(ssh -G -F "$config" nuc 2>/dev/null | awk '$1=="identityfile"{print $2}')
[[ $key == "$HOME"/.ssh/* && $key != *..* && $key != *.pub ]] || {
    echo 'Use an SSH identity under ~/.ssh in config.yaml' >&2
    exit 1
}
if [[ ! -e $key && ! -e $key.pub && ! -L $key && ! -L $key.pub ]]; then
    mkdir -p -m 700 "$HOME/.ssh"
    ssh-keygen -t ed25519 -f "$key" -C franka-workstation
fi
[[ -f $key && -f $key.pub ]] || { echo 'Incomplete identity pair. Existing files left unchanged.' >&2; exit 1; }
ssh-keygen -lf "$key.pub"
echo 'Verify the NUC host fingerprint on the NUC console before accepting a new host.'
ssh-copy-id -i "$key.pub" -F "$config" -o ConnectTimeout=8 nuc
ssh -F "$config" -o BatchMode=yes -o ConnectTimeout=8 nuc hostname || {
    echo 'Key-only login failed. For a protected key, load it into ssh-agent and retry.' >&2
    exit 1
}
