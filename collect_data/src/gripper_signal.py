"""Three-position GELLO commands; importing this module never touches hardware."""
import math
import sys


def validate_config(config):
    if type(config.get('enabled', False)) is not bool:
        raise ValueError('gripper_signal.enabled must be a YAML boolean')
    if not config.get('enabled', False):
        return
    for key in ('open_threshold', 'close_threshold', 'middle_value'):
        value = config.get(key)
        if type(value) not in (int, float) or not math.isfinite(value):
            raise ValueError('Invalid gripper_signal.' + key)
    if not 0 <= config['open_threshold'] < config['close_threshold'] <= 1:
        raise ValueError('gripper_signal thresholds must satisfy 0 <= open < close <= 1')
    if not 0 < config['middle_value'] < 1:
        raise ValueError('gripper_signal.middle_value must be between 0 and 1')


def quantize(value, config):
    if not math.isfinite(value):
        raise ValueError('Non-finite GELLO gripper command')
    if value <= config['open_threshold']:
        return 0.0
    if value >= config['close_threshold']:
        return 1.0
    return float(config['middle_value'])


def install(config):
    """Transform only the managed GELLO publisher, before any ROS subscriber."""
    validate_config(config)
    if not config.get('enabled', False):
        return
    from copy import deepcopy
    from rclpy.publisher import Publisher
    from std_msgs.msg import Float64MultiArray
    if getattr(Publisher, '_franka_lab_gripper_signal_installed', False):
        raise RuntimeError('GELLO gripper conversion was installed twice')
    original = Publisher.publish

    def publish(self, message):
        if self.topic_name == '/gello/joint_command' and isinstance(message, Float64MultiArray):
            if len(message.data) != 8:
                raise ValueError('Three-position GELLO requires 7 arm joints plus 1 gripper value')
            message = deepcopy(message)
            message.data[7] = quantize(message.data[7], config)
        return original(self, message)

    Publisher.publish = publish
    Publisher._franka_lab_gripper_signal_installed = True
    print('GELLO gripper: 0 / %g / 1 (open <= %g, closed >= %g)' % (
        config['middle_value'], config['open_threshold'], config['close_threshold']), file=sys.stderr, flush=True)
