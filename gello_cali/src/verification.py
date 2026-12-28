"""Supervise existing GELLO + DROID record mode after successful calibration.

Imports do not connect to ROS, SSH, cameras, or NUC. The physical record button
is relayed only after readiness; no automatic command ever enables following.
"""
import base64
import json
import math
import os
from pathlib import Path
import shlex
import signal
import subprocess
import sys
import time

from robot_home import acquire_control_lock

ROOT = Path(__file__).resolve().parents[1]
PRIVATE_ROOT = ROOT.parent
TOGGLE_TOPIC = '/franka_lab/gello_cali/toggle_action'


def validate_verification(cfg):
    if type(cfg['enabled']) is not bool:
        raise ValueError('verification.enabled must be a YAML boolean')
    if type(cfg['ros_domain_id']) is not int or not 0 <= cfg['ros_domain_id'] <= 232:
        raise ValueError('Invalid verification.ros_domain_id')
    for key in ('driver_settle_s', 'startup_timeout_s', 'topic_max_age_s', 'max_start_joint_error_rad'):
        if not math.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError('Invalid verification.'+key)
    if cfg['startup_timeout_s'] <= cfg['driver_settle_s'] or cfg['max_start_joint_error_rad'] > .2:
        raise ValueError('Invalid verification startup/angle limits')


def robot_arguments():
    return [sys.executable, str(PRIVATE_ROOT/'droid/ros2/droid_robot_env/droid_robot_env/franka_robot_env_node.py'),
            'record', '--ros-args', '-p', 'do_reset:=false', '-p', 'launch_robot_controller:=false',
            '-p', 'action_enabled:=false', '-p', 'action_toggle_topic:='+TOGGLE_TOPIC]


def alias_ssh_arguments(settings, bootstrap, pty=False):
    python = shlex.join([settings['connection']['python'], '-B', '-u', '-c', bootstrap])
    remote = shlex.join(['/bin/bash', '+m', '-ic', 'init\nexec '+python])
    flag = '-tt' if pty else '-T'
    wrapper = PRIVATE_ROOT / '_support/bin' / settings['connection']['ssh_alias']
    return ['/bin/bash', '+m', '-c', shlex.quote(str(wrapper))+
            ' '+flag+' -o ConnectTimeout=8 -- '+shlex.quote(remote)]


def driver_arguments(settings, result):
    if settings.get('gripper_signal', {}).get('enabled', False):
        settings = dict(settings, _gripper_signal_source=(PRIVATE_ROOT/'collect_data/src/gripper_signal.py').read_text())
    # Standalone verification keeps J1 active. Collection supplies its own J1 flag.
    hold = settings.get('gello_arm_hold', dict(j1_enabled=True, j2_enabled=True, j2_goal_current_raw=50))
    if isinstance(hold, dict) and hold['j2_enabled']:
        home = result['reference_joints_rad'][1]
        if not math.isfinite(home) or home != settings['calibration']['reference_joints_rad'][1]:
            raise ValueError('J2 HOME differs from the saved calibration')
        hold = dict(hold, home_rad=home, tolerance_rad=settings['verification']['max_start_joint_error_rad'])
    settings = dict(settings, gello_arm_hold=hold)
    if hold is not True:
        settings = dict(settings, _arm_hold_source=(PRIVATE_ROOT/'collect_data/src/gello_arm_hold.py').read_text())
    if result.get('parameter_semantics') != 'demo_gello_fixed_offsets':
        raise ValueError('Saved calibration must use installed demo fixed offsets, not user trim')
    if len(result.get('joint_offsets_deg',[])) != 7 or not all(math.isfinite(v) for v in result['joint_offsets_deg']):
        raise ValueError('Invalid fixed joint offsets')
    payload = {'settings': settings, 'result': result,
               'core': (ROOT/'src/calibration_math.py').read_text(),
               'calibration': (ROOT/'src/remote_calibrate.py').read_text(),
               'transport': (ROOT/'src/joint_transport.py').read_text(),
               'driver': (ROOT/'src/remote_driver.py').read_text()}
    encoded = base64.b64encode(json.dumps(payload).encode()).decode()
    bootstrap = ("import base64,json,sys,types; p=json.loads(base64.b64decode("+repr(encoded)+")); "
                 "a=types.ModuleType('calibration_math'); exec(p['core'],a.__dict__); sys.modules[a.__name__]=a; "
                 "b=types.ModuleType('remote_calibrate'); exec(p['calibration'],b.__dict__); sys.modules[b.__name__]=b; "
                 "c=types.ModuleType('joint_transport'); exec(p['transport'],c.__dict__); sys.modules[c.__name__]=c; "
                 "s={'__name__':'remote_driver'}; exec(p['driver'],s); sys.exit(s['main'](p['settings'],p['result']))")
    # The managed verification session retains a remote PTY for stop delivery,
    # but its stdin is a pipe, so it never takes over the workstation terminal.
    return alias_ssh_arguments(settings, bootstrap, pty=True)


class JointState:
    def __init__(self, cfg, clock=time.monotonic):
        self.cfg, self.clock = cfg, clock
        self.latest = {}
        self.enabled = None
        self.ready = False
        self.blocked_start = False
        self.j2_pending = False
        self.j2_confirmed = False
        self.last_press = -math.inf

    def receive(self, name, values):
        values = list(values)
        if len(values) < 7 or any(not math.isfinite(v) for v in values[:7]):
            raise ValueError('Invalid '+name+' joint topic')
        self.latest[name] = (values[:7], self.clock())

    def receive_enabled(self, value):
        self.enabled = bool(value)
        self.latest['enabled'] = (self.enabled, self.clock())

    def fresh(self, names=('Franka', 'GELLO', 'enabled')):
        return all(name in self.latest and self.clock()-self.latest[name][1] <= self.cfg['topic_max_age_s'] for name in names)

    def joint_difference(self):
        return [g-r for g,r in zip(self.latest['GELLO'][0], self.latest['Franka'][0])]

    def accept_button(self, pressed):
        if not pressed or not self.ready or self.clock()-self.last_press < .3:
            return False
        if self.enabled is not True:
            if self.j2_pending or not self.fresh():
                return False
            if max(abs(v) for v in self.joint_difference()) > self.cfg['max_start_joint_error_rad']:
                self.blocked_start = True
                return False
        self.last_press = self.clock()
        self.blocked_start = False
        return True

    def display(self):
        status = 'ON' if self.enabled else 'OFF'
        lines = ['Following: '+status+' | record button: ON/OFF | Ctrl+C: stop',
                 '         '+''.join('%9s' % ('J'+str(i)) for i in range(1,8))]
        for name in ('Franka', 'GELLO'):
            values = self.latest[name][0]
            lines.append('%-9s' % name+''.join('%9.2f' % (0 if abs(v)<.005 else v) for v in values))
        lines.append('GELLO-F  '+''.join('%9.2f' % (0 if abs(v)<.005 else v) for v in self.joint_difference()))
        if self.j2_pending:
            limit = math.degrees(self.cfg['max_start_joint_error_rad'])
            lines.append(f'J2 hold pending. Support GELLO. Torque engages within +/-{limit:.1f} deg of HOME.')
        elif self.j2_confirmed:
            lines.append('J2 HOME hold ON.')
        if self.blocked_start and not self.enabled:
            differences = [abs(v) for v in self.joint_difference()]
            joint = max(range(7), key=lambda j: differences[j])
            limit = self.cfg['max_start_joint_error_rad']
            if differences[joint] > limit:
                lines.append('Restart pending: J%d difference %.2f rad > %.2f rad. Align GELLO with the current Franka pose, then press Record.' %
                             (joint+1,differences[joint],limit))
            else:
                lines.append('Ready to restart: press Record to resume following.')
        return '\n'.join(lines)


class Child:
    def __init__(self, args, log_path, remote=False, env=None):
        self.remote = remote
        self.log_path = log_path
        self.log = log_path.open('w')
        try:
            self.process = subprocess.Popen(args, stdin=subprocess.PIPE if remote else subprocess.DEVNULL,
                                            stdout=self.log, stderr=subprocess.STDOUT,
                                            start_new_session=True, env=env)
        except BaseException:
            self.log.close()
            raise

    def check(self):
        if self.process.poll() is not None:
            lines = self.log_path.read_text(errors='replace').splitlines()
            cause = next((line for line in reversed(lines) if 'Failed to start:' in line or 'RuntimeError:' in line), '')
            raise RuntimeError(f'Verification process exited. {cause} See {self.log_path}')

    def stop(self):
        try:
            if self.remote and self.process.poll() is None:
                try:
                    # SSH PTY delivers Ctrl+C to the remote supervisor, whose
                    # finally block stops launch children and disables torque.
                    self.process.stdin.write(b'\x03')
                    self.process.stdin.flush()
                    self.process.wait(timeout=30)
                except (BrokenPipeError, subprocess.TimeoutExpired):
                    pass
            for sig, timeout in [(signal.SIGINT, 8), (signal.SIGTERM, 3), (signal.SIGKILL, 2)]:
                if self.process.poll() is not None:
                    break
                try:
                    os.killpg(self.process.pid, sig)
                except ProcessLookupError:
                    break
                try:
                    self.process.wait(timeout=timeout)
                except subprocess.TimeoutExpired:
                    continue
        finally:
            if self.process.stdin is not None:
                self.process.stdin.close()
            self.log.close()


def make_monitor(ros, state):
    from std_msgs.msg import Bool, Float64MultiArray
    from joint_transport import joint_qos
    node = ros.create_node('franka_lab_gello_calibration_verification')
    toggle = node.create_publisher(Bool, TOGGLE_TOPIC, 10)
    def record(msg):
        if state.accept_button(msg.data):
            toggle.publish(Bool(data=True))
    node.create_subscription(Float64MultiArray, '/gello/joint_command', lambda msg: state.receive('GELLO', msg.data),
                             joint_qos(state.cfg.get('joint_profile','reliable')))
    node.create_subscription(Float64MultiArray, '/droid_ros/joint_positions', lambda msg: state.receive('Franka', msg.data), 10)
    node.create_subscription(Bool, '/droid_ros/action_enabled', lambda msg: state.receive_enabled(msg.data), 10)
    if not state.cfg.get('collection_managed', False):
        node.create_subscription(Bool, '/gello/switch/record', record, 10)
    return node, toggle


def wait_ready(ros, node, state, children, timeout, gello_only=False, stable_s=0):
    deadline = time.monotonic()+timeout
    since = None
    while time.monotonic() < deadline:
        for child in children:
            child.check()
        ros.spin_once(node, timeout_sec=.1)
        good = state.fresh(('GELLO',)) if gello_only else state.fresh() and state.enabled is False
        if good:
            if since is None:
                since = time.monotonic()
            if time.monotonic()-since >= stable_s:
                return
        else:
            since = None
    raise RuntimeError('Timed out waiting for fresh verification topics (following must start OFF)')


def save_startup_alignment(child, session):
    for line in child.log_path.read_text(errors='replace').splitlines():
        if line.startswith('GELLO_STARTUP_ALIGNMENT='):
            report = json.loads(line.split('=', 1)[1])
            (session/'startup_alignment.json').write_text(json.dumps(report, indent=2)+'\n')
            print('Startup turn corrections J1..J7: '+str(report['encoder_turn_shifts']), flush=True)


def run_verification(settings, result, on_ready=None, on_status=None):
    from diagnostics import DiagnosticSession
    # The independent recorder starts before either teleop child and remains
    # alive through cleanup, even if the original node raises or exits.
    with DiagnosticSession(settings, result) as diagnostics:
        return _run_verification(settings, result, diagnostics, on_ready, on_status)


def _run_verification(settings, result, diagnostics=None, on_ready=None, on_status=None):
    import rclpy
    from std_msgs.msg import Bool
    sys.path.insert(0, str(PRIVATE_ROOT))
    from cam_cali.src.runtime import RobotConnection
    from droid.misc.parameters import nuc_ip
    from joint_transport import joint_profile, transport_environment
    cfg = dict(settings['verification'],joint_profile=joint_profile(settings))
    validate_verification(cfg)
    if not result.get('applied'):
        raise ValueError('Verification requires successfully applied offsets')
    # Validate handoff command and connection before starting either driver.
    args = driver_arguments(settings, result)
    if settings['robot_home']['nuc_endpoint'] != 'tcp://'+str(nuc_ip)+':4242':
        raise ValueError('HOME and DROID must use the same NUC endpoint')
    session = Path(result['_session_directory']).resolve()
    if not session.is_relative_to(PRIVATE_ROOT.resolve()):
        raise ValueError('Verification session must stay inside the private workspace')
    lock = acquire_control_lock(PRIVATE_ROOT/'.cache/cam_cali.lock')
    node = toggle = robot = gello = franka = None
    owns_ros = False
    state = JointState(cfg)
    finished = False
    try:
        if not rclpy.ok():
            rclpy.init(args=[])
            owns_ros = True
        node, toggle = make_monitor(rclpy, state)
        deadline = time.monotonic()+settings['robot_home']['discovery_wait_s']
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if 'droid_ros' in node.get_node_names():
                raise RuntimeError('Another franka_ros/record node is running')
        rcfg = {'runtime': {'nuc_endpoint': settings['robot_home']['nuc_endpoint'],
                            'initialize_controller_if_needed': False},
                'max_frame_age_s': settings['robot_home']['state_max_age_s']}
        robot = RobotConnection(rcfg, allow_initialize=False)
        if not robot.client.is_running_policy():
            raise RuntimeError('NUC holding controller is not running. No automatic restart during verification')
        env = dict(os.environ, ROS_DOMAIN_ID=str(cfg['ros_domain_id']))
        franka_env = transport_environment(cfg['joint_profile'],session/'joint_transport',env)
        (session/'joint_transport.json').write_text(json.dumps(dict(profile=cfg['joint_profile'],
            depth=1 if cfg['joint_profile']=='best_effort' else 10,topic='/gello/joint_command'))+'\n')
        print('GELLO joint QoS: '+cfg['joint_profile'],flush=True)
        if int(os.environ.get('ROS_DOMAIN_ID', '0')) != cfg['ros_domain_id']:
            raise ValueError('Active ROS_DOMAIN_ID differs from verification setting')
        print('\nCalibration applied. Starting the GELLO driver. Support GELLO. J2 hold can engage immediately near HOME.', flush=True)
        print('Verification log:', session, flush=True)
        gello = Child(args, session/'verification_gello.log', remote=True, env=env)
        wait_ready(rclpy, node, state, [gello], cfg['startup_timeout_s'], gello_only=True, stable_s=cfg['driver_settle_s'])
        save_startup_alignment(gello, session)
        franka = Child(robot_arguments(), session/'verification_franka.log', env=franka_env)
        wait_ready(rclpy, node, state, [gello, franka], cfg['startup_timeout_s'])
        hold = settings.get('gello_arm_hold', {'j2_enabled': True})
        state.j2_pending = isinstance(hold, dict) and hold['j2_enabled']
        def check_hold():
            if state.j2_pending and 'GELLO_J2_HOME_HOLD_ON' in gello.log_path.read_text(errors='replace'):
                state.j2_pending = False
                state.j2_confirmed = True
        check_hold()
        state.ready = True
        print('Ready for verification. Following OFF. Align GELLO with Franka. Press Record to toggle following. Ctrl+C to exit.', flush=True)
        print('The data collector will stay off. Keep this terminal open during verification.', flush=True)
        if on_ready is not None:
            on_ready(result, state)
        last_display = -math.inf
        while True:
            if diagnostics is not None:
                diagnostics.check()
            gello.check()
            franka.check()
            rclpy.spin_once(node, timeout_sec=.05)
            if not state.fresh():
                raise RuntimeError('Robot/GELLO/status topic became stale; stopping verification')
            if time.monotonic()-last_display >= .2:
                check_hold()
                if on_status is not None:
                    on_status(state)
                prefix = '\033[H\033[J' if sys.stdout.isatty() else ''
                if not cfg.get('collection_managed', False):
                    print(prefix+state.display(), flush=True)
                last_display = time.monotonic()
    except KeyboardInterrupt:
        finished = True
        print('\nEnding verification...', flush=True)
    finally:
        state.ready = False
        # Disable following first. Kill the command receiver before requesting
        # measured-pose hold, then stop the remote driver and release its torque.
        try:
            if node is not None and state.enabled is True and toggle is not None and not cfg.get('collection_managed', False):
                toggle.publish(Bool(data=True))
                deadline = time.monotonic()+1.5
                while state.enabled is True and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=.05)
        finally:
            try:
                if franka is not None:
                    franka.stop()
            finally:
                try:
                    if robot is not None:
                        try:
                            if franka is not None:
                                robot.motion_started = True
                                robot.hold()
                        except Exception as exc:
                            print('Could not request Franka measured-pose hold:', exc, flush=True)
                        finally:
                            robot.close()
                finally:
                    try:
                        if gello is not None:
                            gello.stop()
                            if 'GELLO_DRIVER_STOPPED_TORQUE_OFF' not in gello.log_path.read_text(errors='replace'):
                                print('GELLO torque OFF was not confirmed. Check verification_gello.log.', flush=True)
                    finally:
                        if node is not None:
                            node.destroy_node()
                        if owns_ros and rclpy.ok():
                            rclpy.shutdown()
                        lock.close()
                        (session/'verification.json').write_text(json.dumps({'stopped_by_user': finished,
                            'last_following_state': state.enabled, 'calibration_applied': True}, indent=2)+'\n')
