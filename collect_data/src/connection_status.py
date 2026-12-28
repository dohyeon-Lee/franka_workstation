"""Explain receive timeouts; USB failures require matching kernel evidence."""
import json
from pathlib import Path
import re
import subprocess
import time


LABELS={'wrist_left':'Wrist camera','side_view_1_left':'External camera'}


def read_wrist_camera_outcome(folder,default='failure'):
    try:
        outcome=json.loads((Path(folder)/'wrist_camera_outcome.json').read_text()).get('outcome')
        if outcome in ('success','failure'):return outcome
    except (OSError,ValueError,AttributeError):pass
    return default


def write_wrist_camera_outcome(folder,outcome):
    if outcome not in ('success','failure'):raise ValueError('Invalid wrist camera outcome')
    path=Path(folder)/'wrist_camera_outcome.json';temporary=path.with_suffix('.tmp')
    temporary.write_text(json.dumps({'outcome':outcome})+'\n');temporary.replace(path)


def usb_camera_ports():
    ports={}
    for path in Path('/sys/bus/usb/devices').glob('*'):
        try:
            if (path/'idVendor').read_text().strip()!='2b03':continue
            product=(path/'product').read_text().strip().lower()
            if 'zed-m' in product:ports[path.name]=LABELS['wrist_left']
            elif 'zed 2i' in product or 'zed-2i' in product:ports[path.name]=LABELS['side_view_1_left']
        except OSError:pass
    return ports


def recent_usb_disconnects(ports, since):
    if not ports:return []
    try:
        result=subprocess.run(['journalctl','-k','--since','@%.3f'%since,
                               '--no-pager','-o','cat'],capture_output=True,text=True,timeout=.5)
        if result.returncode:return []
        disconnected=[]
        for port in re.findall(r'usb ([\d.-]+): USB disconnect',result.stdout):
            if port in ports and ports[port] not in disconnected:disconnected.append(ports[port])
        return disconnected
    except (OSError,subprocess.TimeoutExpired):return []


def timeout_message(ages, limit, camera_ages=None, usb_disconnected=()):
    stale={name:age for name,age in ages.items() if age>limit}
    detail=', '.join('%s=%.2fs'%(name,age) for name,age in stale.items())
    cameras={LABELS.get(name,name):age for name,age in (camera_ages or {}).items() if age>1.}
    if usb_disconnected:
        reason=' - '.join(usb_disconnected)+' USB disconnected. Check the cable and port.'
        if 'GELLO' in stale:reason+=' GELLO joint updates also stopped.'
    elif set(stale)=={'GELLO'}:
        reason='GELLO joint updates stopped. Check the device and ROS 2 network.'
    elif len(cameras)>1 and 'GELLO' not in stale:
        reason='Robot state and both camera streams delayed. Cause unconfirmed. Check the NUC controller log.'
    elif cameras and 'GELLO' not in stale:
        reason=' - '.join(cameras)+' video and robot state delayed. Check camera input. USB disconnect unconfirmed.'
    elif 'GELLO' in stale and len(stale)>1:
        reason='GELLO and robot updates stopped together. Check network and workstation load.'
    else:
        reason='Robot state or following updates stopped. Check the robot node and NUC connection.'
    if cameras:detail+=', video '+', '.join('%s=%.2fs'%(name,age) for name,age in cameras.items())
    return reason+(' ('+detail+')' if detail else '')+' HOME will not start.'


def controller_error(folder):
    try:
        return json.loads((Path(folder)/'controller_stop.json').read_text()).get('error')
    except (OSError, ValueError, AttributeError):
        return None


def session_failure(folder):
    """Retain the collector diagnosis when the supervisor stops its children."""
    folder=Path(folder)
    diagnosis=controller_error(folder)
    if diagnosis:return diagnosis
    try:
        flow=json.loads((folder/'episode_flow.json').read_text())
        if flow.get('error'):return flow['error']
    except (OSError,ValueError):pass
    disconnected=recent_usb_disconnects(usb_camera_ports(),time.time()-8)
    if disconnected:return timeout_message({},2.,usb_disconnected=disconnected)
    return 'Connection monitor stopped. Check teleop.log and camera, robot and GELLO logs.'
