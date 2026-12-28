"""Read-only stop diagnosis after teleoperation has stopped."""
import json
from pathlib import Path
import re
import shlex
import subprocess

import yaml

ROOT = Path(__file__).resolve().parents[2]

# Parse timestamps on the NUC. Both these logs and the remote RPC exception
# use the NUC clock, which can differ from the workstation clock.
READ_STOPS = """
from datetime import datetime
import json, pathlib, re, sys
logs = pathlib.Path(sys.argv[1]).expanduser() / 'control/logs'
for path in sorted(logs.glob('controllers-*.log'), reverse=True)[:3]:
    with path.open('rb') as stream:
        stream.seek(max(0, path.stat().st_size - 32768))
        lines = stream.read().decode(errors='replace').splitlines()
    for i, line in enumerate(lines):
        if '[error] Franka control stopped.' in line:
            stamp = datetime.fromisoformat(line.split(']')[0].lstrip('[')).timestamp()
            print(json.dumps([stamp, path.name, '\\n'.join(lines[max(0,i-5):i+1])]))
"""


def describe_stop(block):
    line = block.splitlines()[-1]
    if 'Safety limits exceeded' in line:
        match = re.search(r'type\s*=\s*"Joint (position|velocity|torque)"\s+'
                          r'dim\s*=\s*([0-6])\s+limits\s*=\s*([^,]+),\s*(\S+)\s+'
                          r'value\s*=\s*(\S+)', block)
        if match:
            kind, dim, low, high, value = match.groups()
            units = {'position':'rad', 'velocity':'rad/s', 'torque':'Nm'}
            return (f'Franka J{int(dim)+1} {kind} limit exceeded: {float(value):.6f} '
                    f'{units[kind]} (allowed {low} to {high}).')
        return 'Franka controller safety limit exceeded.'
    if 'cartesian_reflex' in line:
        return 'Franka protective stop (cartesian_reflex). Check for contact or unexpected forces.'
    if 'joint_reflex' in line:
        return 'Franka protective stop (joint_reflex). Check for contact or unexpected joint loads.'
    if 'communication_constraints_violation' in line:
        return 'Franka real-time communication violation. Check the NUC to robot connection.'
    if 'ControlUpdate rpc failed' in line:
        return 'NUC controller RPC connection lost.'
    return 'Franka controller stopped. Check the NUC controller log.'


def read_stops():
    root = yaml.safe_load((ROOT/'config.yaml').read_text())['nuc_root']
    result = subprocess.run(
        [str(ROOT/'_support/bin/nuc'), '-o', 'ConnectTimeout=2', '--',
         'python3 - ' + shlex.quote(root)],
        input=READ_STOPS, capture_output=True, text=True, timeout=3, check=True)
    return [json.loads(line) for line in result.stdout.splitlines() if line.startswith('[')]


def diagnose(session):
    paths = sorted(session.glob('teleop/*/verification_franka.log'))
    if not paths:
        return None
    with paths[-1].open('rb') as stream:
        stream.seek(max(0, paths[-1].stat().st_size - 65536))
        log = stream.read().decode(errors='replace')
    if 'GetRobotState' not in log or 'StatusCode.UNAVAILABLE' not in log:
        return None
    message = 'NUC robot state RPC unavailable. Check the Franka controller and NUC logs.'
    times = re.findall(r'debug_error_string.*?"created":"@(\d+\.\d+)', log)
    if times:
        try:
            for stamp, name, block in read_stops():
                if any(-0.25 <= float(t)-stamp <= 5 for t in times):
                    return {'error': describe_stop(block)+' HOME will not start.', 'source':name}
        except (OSError, subprocess.SubprocessError, ValueError, KeyError, yaml.YAMLError):
            pass
    return {'error':message+' HOME will not start.', 'source':paths[-1].name}
