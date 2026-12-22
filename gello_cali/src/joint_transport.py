"""Reversible QoS for GELLO joint commands only; no hardware on import."""
import os
from pathlib import Path


def joint_profile(settings):
    mode=settings.get('transport',{}).get('joint_profile','reliable')
    if mode not in ('reliable','best_effort'):
        raise ValueError('transport.joint_profile must be reliable or best_effort')
    return mode


def joint_qos(mode):
    if mode=='reliable':return 10  # Exact original rclpy default.
    if mode!='best_effort':raise ValueError('Invalid GELLO joint QoS profile')
    from rclpy.qos import QoSProfile,ReliabilityPolicy
    return QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT)


# Loaded only inside private child processes. Keep installed GELLO and DROID
# files untouched. The topic AND message type guard exclude every button,
# camera, robot state and applied-action publisher/subscriber.
HOOK_SOURCE='''from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
import sys
import os
import json
import threading
import time
import atexit

def _install_gello_joint_qos():
    if getattr(Node, '_franka_lab_joint_qos_installed', False):
        return
    original_pub = Node.create_publisher
    original_sub = Node.create_subscription
    def selected(msg_type, topic):
        return str(topic).lstrip('/') == 'gello/joint_command' and msg_type.__name__ == 'Float64MultiArray'
    def qos():
        return QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    def publisher(self, msg_type, topic, qos_profile, *args, **kwargs):
        target = selected(msg_type, topic)
        if target:
            print('[GELLO JOINT QoS] publisher BEST_EFFORT depth=1',file=sys.stderr,flush=True)
        pub = original_pub(self, msg_type, topic, qos() if target else qos_profile, *args, **kwargs)
        if target:
            original_publish = pub.publish
            health = dict(entered=0, completed=0, last_entered_ns=0, last_completed_ns=0)
            def tracked_publish(message):
                health['entered'] += 1
                health['last_entered_ns'] = time.monotonic_ns()
                result = original_publish(message)
                health['completed'] += 1
                health['last_completed_ns'] = time.monotonic_ns()
                return result
            pub.publish = tracked_publish
            stopped = threading.Event()
            def report():
                while not stopped.wait(1):
                    # Local source clock survives SSH/network buffering. No
                    # servo reads, commands, or message contents are changed.
                    entry = dict(health, wall_ns=time.time_ns(), monotonic_ns=time.monotonic_ns())
                    print('[GELLO SOURCE HEALTH] '+json.dumps(entry),file=sys.stderr,flush=True)
            reporter = threading.Thread(target=report, daemon=True)
            if os.environ.get('FRANKA_LAB_SOURCE_HEALTH','1')=='1':
                reporter.start()
            def stop_reporter():
                stopped.set()
                if reporter.ident is not None:reporter.join(timeout=1)
            atexit.register(stop_reporter)
        return pub
    def subscriber(self, msg_type, topic, callback, qos_profile, *args, **kwargs):
        if selected(msg_type, topic):
            print('[GELLO JOINT QoS] subscription BEST_EFFORT depth=1',file=sys.stderr,flush=True)
        return original_sub(self, msg_type, topic, callback, qos() if selected(msg_type, topic) else qos_profile, *args, **kwargs)
    Node.create_publisher = publisher
    Node.create_subscription = subscriber
    Node._franka_lab_joint_qos_installed = True

_install_gello_joint_qos()
'''


def transport_environment(mode, directory, parent=None, gripper=None, gripper_source=None,
                          arm_hold_enabled=True, arm_hold_source=None):
    env=dict(os.environ if parent is None else parent)
    discrete = bool(gripper and gripper.get('enabled', False))
    if mode=='reliable' and not discrete and arm_hold_enabled is True:return env
    if mode not in ('reliable', 'best_effort'):raise ValueError('Invalid GELLO joint QoS profile')
    directory=Path(directory);directory.mkdir(parents=True,exist_ok=True)
    hook = HOOK_SOURCE if mode=='best_effort' else ''
    if arm_hold_enabled is not True:
        if not arm_hold_source:
            raise ValueError('Missing private GELLO arm hold override source')
        (directory/'gello_arm_hold.py').write_text(arm_hold_source)
        hook += ('\ntry:\n    from gello_arm_hold import install as _disable_arm_hold\n'
                 '    _disable_arm_hold('+repr(arm_hold_enabled)+')\n'
                 'except BaseException:\n    import traceback, os\n'
                 '    traceback.print_exc()\n    os._exit(2)\n')
    if discrete:
        if not gripper_source:
            raise ValueError('Missing private GELLO gripper conversion source')
        (directory/'gripper_signal.py').write_text(gripper_source)
        # Fail hard if conversion cannot load: Python otherwise ignores an
        # exception in sitecustomize and could run the continuous driver.
        hook += ('\ntry:\n    from gripper_signal import install as _install_gripper_signal\n'
                 '    _install_gripper_signal('+repr(gripper)+')\n'
                 'except BaseException:\n    import traceback, os\n'
                 '    traceback.print_exc()\n    os._exit(2)\n')
    (directory/'sitecustomize.py').write_text(hook)
    # Python loads sitecustomize before the unchanged installed entrypoint.
    # This environment is passed only to the managed child, never exported.
    env['PYTHONPATH']=str(directory)+os.pathsep+env.get('PYTHONPATH','')
    return env
