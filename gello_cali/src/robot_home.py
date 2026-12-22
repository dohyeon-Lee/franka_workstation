"""HOME through the existing NUC backend; no cameras or GELLO driver started."""
from datetime import datetime, timezone
import fcntl
import math
from pathlib import Path
import sys
import time

PRIVATE_ROOT = Path(__file__).resolve().parents[2]


def acquire_control_lock(path):
    # Keep the same inode as camera calibration/eval. Never delete a lock file
    # to bypass a live process, including one suspended by shell job control.
    handle = path.open('a')
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError as exc:
        handle.close()
        raise RuntimeError('Another camera or GELLO calibration or evaluation session holds the lock. '
                           'Exit the previous session. Check for suspended jobs with jobs -l') from exc
    except BaseException:
        handle.close()
        raise
    return handle


def validate_home(cfg):
    for key in ('enabled', 'initialize_controller_if_needed'):
        if type(cfg[key]) is not bool:
            raise ValueError('robot_home.'+key+' must be a YAML boolean')
    if not isinstance(cfg['nuc_endpoint'], str) or not cfg['nuc_endpoint'].startswith('tcp://'):
        raise ValueError('Invalid robot_home.nuc_endpoint')
    if not math.isfinite(cfg['start_delay_s']) or cfg['start_delay_s'] < 0:
        raise ValueError('robot_home.start_delay_s must be nonnegative and finite')
    for key in ('discovery_wait_s', 'state_max_age_s', 'max_joint_error_rad',
                'max_joint_speed_rad_s', 'settle_duration_s', 'settle_timeout_s'):
        if not math.isfinite(cfg[key]) or cfg[key] <= 0:
            raise ValueError('robot_home.'+key+' must be positive and finite')
    if cfg['max_joint_error_rad'] > .06 or cfg['max_joint_speed_rad_s'] > .02:
        raise ValueError('HOME arrival limits may only be tightened')
    if cfg['settle_timeout_s'] <= cfg['settle_duration_s']:
        raise ValueError('HOME settle timeout must exceed the stationary window')


def wait_settled(robot, target, cfg, clock=time.monotonic, sleep=time.sleep):
    deadline = clock()+cfg['settle_timeout_s']
    stationary_since = None
    while clock() < deadline:
        state, stamps = robot.state()
        good = (max(abs(a-b) for a,b in zip(state['joint_positions'], target)) <= cfg['max_joint_error_rad']
                and max(abs(v) for v in state['joint_velocities']) <= cfg['max_joint_speed_rad_s'])
        if good:
            if stationary_since is None:
                stationary_since = clock()
            if clock()-stationary_since >= cfg['settle_duration_s']:
                if not robot.client.is_running_policy():
                    raise RuntimeError('HOME joint-hold controller stopped')
                return {'target_joints_rad': list(target), 'measured_joints_rad': list(state['joint_positions']),
                        'robot_timestamps': stamps, 'confirmed_at': datetime.now(timezone.utc).isoformat()}
        else:
            stationary_since = None
        sleep(.05)
    raise RuntimeError('Franka did not reach HOME and settle; GELLO calibration aborted')


class RobotHome:
    def __init__(self, settings, robot_factory=None, ros=None):
        self.settings = settings
        self.robot_factory = robot_factory
        self.ros = ros
        self.robot = self.node = self.lock = None
        self.owns_ros = False

    def __enter__(self):
        cfg = self.settings['robot_home']
        validate_home(cfg)
        try:
            # Same lock as camera calibration/eval: never run both control paths.
            self.lock = acquire_control_lock(PRIVATE_ROOT/'.cache/cam_cali.lock')
            if self.ros is None:
                import rclpy
                self.ros = rclpy
            if not self.ros.ok():
                self.ros.init(args=[])
                self.owns_ros = True
            self.node = self.ros.create_node('franka_lab_gello_calibration_home')
            deadline = time.monotonic()+cfg['discovery_wait_s']
            while time.monotonic() < deadline:
                self.ros.spin_once(self.node, timeout_sec=.1)
                if 'droid_ros' in self.node.get_node_names():
                    raise RuntimeError('franka_ros/record is running. Stop it before GELLO calibration')
            if cfg['start_delay_s'] > 0:
                print('Clear the HOME path. Franka will move to HOME in %.1f seconds.' % cfg['start_delay_s'], flush=True)
                time.sleep(cfg['start_delay_s'])
            else:
                print('Moving Franka to HOME.', flush=True)
            if self.robot_factory is None:
                sys.path.insert(0, str(PRIVATE_ROOT))
                from cam_cali.src.runtime import RobotConnection
                self.robot_factory = RobotConnection
            target = self.settings['calibration']['reference_joints_rad']
            config = {'runtime': {'nuc_endpoint': cfg['nuc_endpoint'],
                                  'initialize_controller_if_needed': cfg['initialize_controller_if_needed']},
                      'motion': {'home_joints_rad': list(target),
                                 'home_joint_tolerance_rad': cfg['max_joint_error_rad']},
                      'max_frame_age_s': cfg['state_max_age_s']}
            self.robot = self.robot_factory(config, allow_initialize=True)
            self.robot.home()
            report = wait_settled(self.robot, target, cfg)
            report['nuc_endpoint'] = cfg['nuc_endpoint']
            print(self.settings.get('home_ready_message',
                  'Franka has stopped at HOME. Align GELLO with the same pose.'), flush=True)
            return report
        except BaseException:
            self.__exit__(*sys.exc_info())
            raise

    def __exit__(self, exc_type, *_):
        try:
            if self.robot is not None:
                try:
                    if exc_type is not None:
                        self.robot.hold()
                except Exception as exc:
                    print('Could not request measured-pose hold:', exc, flush=True)
                finally:
                    self.robot.close()
        finally:
            if self.node is not None:
                self.node.destroy_node()
            if self.owns_ros:
                self.ros.shutdown()
            if self.lock is not None:
                self.lock.close()
