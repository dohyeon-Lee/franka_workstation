"""Render machine-local files without starting hardware or changing the OS."""
from ipaddress import IPv4Address
from pathlib import Path
import os
import re
import shlex
import sys
import yaml

ROOT = Path(__file__).resolve().parents[1]
os.chdir(ROOT)
config = Path('config.yaml')
if not config.exists():
    sys.exit('Copy config.example.yaml to config.yaml and fill in the local values.')
cfg = yaml.safe_load(config.read_text())
files = {}


def field(key, pattern):
    value = cfg.get(key)
    if not isinstance(value, str) or not re.fullmatch(pattern, value):
        sys.exit(f'Check config.yaml field {key}')
    return value


def path(key):
    value = Path(field(key, r'[~/a-zA-Z0-9_.-]+')).expanduser()
    if not value.is_absolute() or '..' in value.parts:
        sys.exit(f'Use an absolute path for {key}')
    return str(value)


def address(key):
    ip = IPv4Address(field(key, r'[0-9.]+'))
    if ip.is_multicast or ip.is_unspecified or ip.is_loopback:
        sys.exit(f'Invalid device address for {key}')
    return str(ip)


def save():
    files['.local/settings.sh'] = ''.join(
        f'{key}={shlex.quote(str(value))}\n' for key, value in settings.items())
    for name, data in files.items():
        p = Path(name)
        if p.suffix == '.py':
            compile(data, name, 'exec')
        if p.suffix == '.yaml':
            yaml.safe_load(data)
    for name, data in files.items():
        p = Path(name)
        if p.exists() and p.read_text() == data:
            continue
        if '--check' in sys.argv:
            sys.exit(f'{name} is missing or stale. Run ./install.sh')
        p.parent.mkdir(parents=True, exist_ok=True)
        tmp = p.with_suffix(p.suffix + '.tmp')
        tmp.write_text(data)
        tmp.replace(p)
    if '--check' not in sys.argv:
        print('Local configuration OK. No device connections.')


nuc = address('nuc_ip')
robot = address('franka_ip')
user = field('nuc_user', r'[a-z_][a-z0-9_-]*')
if nuc == robot:
    sys.exit('NUC and Franka addresses must be distinct.')
settings = {'CONDA_ROOT': path('conda_root')}
ws = address('workstation_ip')
gello = address('gello_ip')
if len({nuc, robot, ws, gello}) != 4:
    sys.exit('The four devices need distinct addresses.')
domain = cfg.get('ros_domain')
if type(domain) is not int or not 0 <= domain <= 232:
    sys.exit('Set ros_domain to an integer from 0 to 232.')
wrist = field('wrist_serial', r'[1-9][0-9]+')
external = field('external_serial', r'[1-9][0-9]+')
if len({wrist, external, '99999999'}) != 3:
    sys.exit('Use two distinct camera serials. 99999999 is reserved.')
serial = field('robot_serial', r'[A-Za-z0-9-]+')
gello_user = field('gello_user', r'[a-z_][a-z0-9_-]*')
for remote in ('nuc_root', 'nuc_conda', 'gello_workspace'):
    if not cfg[remote].startswith('/'):
        sys.exit(f'Use an absolute remote path for {remote}')
settings.update(WORKSTATION_ENV=path('workstation_env'), ROS_DOMAIN_ID=domain,
                NUC_ROOT=path('nuc_root'), NUC_CONDA=path('nuc_conda'),
                GELLO_WORKSPACE=path('gello_workspace'))
files['.local/ssh_config'] = f"""Host nuc
  HostName {nuc}
  User {user}
Host gello
  HostName {gello}
  User {gello_user}
Host nuc gello
  IdentityFile {path('ssh_identity')}
  IdentitiesOnly yes
  ForwardAgent no
"""
for name in ('cam_cali/config.yaml', 'cam_cali/cam_match/config.yaml', 'gello_cali/config.yaml'):
    data = Path(name+'.in').read_text()
    for key in ('nuc_ip','nuc_conda','gello_workspace','ros_domain'):
        data = data.replace('@'+key+'@', str(cfg[key]))
    files[name] = data
board = yaml.safe_load(files['cam_cali/config.yaml'])['board']
files['droid/droid/misc/parameters.py'] = f"""from cv2 import aruco

nuc_ip = {nuc!r}
robot_ip = {robot!r}
laptop_ip = {ws!r}
robot_type = 'fr3'
robot_serial_number = {serial!r}
varied_camera_2_id = '99999999'
hand_camera_id = {wrist!r}
varied_camera_1_id = {external!r}
CHARUCOBOARD_ROWCOUNT = {board['squares_x']!r}
CHARUCOBOARD_COLCOUNT = {board['squares_y']!r}
CHARUCOBOARD_CHECKER_SIZE = {board['square_m']!r}
CHARUCOBOARD_MARKER_SIZE = {board['marker_m']!r}
ARUCO_DICT = aruco.getPredefinedDictionary(getattr(aruco, {board['dictionary']!r}))
droid_version = '1.3'
"""
if "--validate" not in sys.argv:
    save()
