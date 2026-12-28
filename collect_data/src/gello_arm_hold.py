"""Private J1/J2 startup configuration; installed gripper setup is reused."""
import math
import sys


def validate_config(config):
    if type(config) is bool:
        return
    if not isinstance(config, dict):
        raise ValueError('gello_arm_hold must be a boolean or joint settings')
    if set(config) != {'j1_enabled', 'j2_enabled', 'j2_goal_current_raw'}:
        raise ValueError('Invalid gello_arm_hold settings')
    if any(type(config[key]) is not bool for key in ('j1_enabled', 'j2_enabled')):
        raise ValueError('GELLO hold enabled values must be YAML booleans')
    if type(config['j2_goal_current_raw']) is not int or not 1 <= config['j2_goal_current_raw'] <= 100:
        raise ValueError('J2 goal current must be an integer between 1 and the original 100')


def set_goal_current(driver, joint_id, current):
    """RAM Goal Current only; do not alter the EEPROM Current Limit."""
    if driver.is_fake:
        raise RuntimeError('Real GELLO hardware is required for current-limited hold')
    packet, port = driver._packet_handler, driver._port_handler
    success = driver._dxl['COMM_SUCCESS']
    def checked(result):
        if result[-2:] != (success, 0):
            raise RuntimeError('J2 current register communication failed: '+str(result[-2:]))
        return result[0] if len(result)==3 else None
    with driver._lock:
        model = checked(packet.read2ByteTxRx(port, joint_id, 0))
        if model != 1200:
            raise RuntimeError('Expected the checked GELLO J2 XL330-M288 (model 1200)')
        limit = checked(packet.read2ByteTxRx(port, joint_id, 38))
        if not 0 < current <= limit:
            raise RuntimeError('Requested J2 current exceeds the hardware current limit')
        checked(packet.write2ByteTxRx(port, joint_id, 102, current))
        actual = checked(packet.read2ByteTxRx(port, joint_id, 102))
        if actual != current:
            raise RuntimeError('J2 Goal Current readback did not match')


def read_j2(driver, joint_id):
    """Read signed Present Position directly instead of using a cached sample."""
    with driver._lock:
        raw, result, error = driver._packet_handler.read4ByteTxRx(driver._port_handler, joint_id, 132)
    if result != driver._dxl['COMM_SUCCESS'] or error:
        raise RuntimeError('J2 position read failed during startup')
    if raw >= 1 << 31:
        raw -= 1 << 32
    return raw * math.pi / 2048


def arm_j2_when_aligned(node, joint_id, goal, tolerance):
    """Keep publishing with torque off until the operator aligns the leader."""
    driver = node._driver
    publish = node._publish_cb
    engaged = False

    def publish_with_alignment():
        nonlocal engaged
        if not engaged:
            position = read_j2(driver, joint_id)
            error = abs(position - goal)
            if not math.isfinite(error) or error >= math.pi:
                raise RuntimeError('J2 HOME encoder turn is ambiguous. Check calibration.')
            if error <= tolerance:
                driver.set_goal_position_single(joint_id, goal)
                # Confirm the arm is still in range immediately before torque ON.
                if abs(read_j2(driver, joint_id) - goal) <= tolerance:
                    try:
                        driver.set_torque_mode_ids([joint_id], True)
                    except BaseException:
                        driver.set_torque_mode_ids([joint_id], False)
                        raise
                    engaged = True
                    print('GELLO_J2_HOME_HOLD_ON', flush=True)
        return publish()

    # The installed driver registers this timer after _init_active_joints.
    node._publish_cb = publish_with_alignment


def install(config=False):
    if isinstance(config, dict) and config.get('j2_enabled'):
        config = dict(config)
        home = config.pop('home_rad')
        tolerance = config.pop('tolerance_rad')
        if not math.isfinite(home) or not 0 < tolerance <= 0.2:
            raise ValueError('Invalid J2 HOME or startup tolerance')
    validate_config(config)
    if config is True:
        return  # Exact installed J1/J2 initialization.
    if config is False:
        config = dict(j1_enabled=False, j2_enabled=False, j2_goal_current_raw=50)
    from gello_driver.gello_node import GelloNode
    from gello_driver.dynamixel_driver import CURRENT_BASED_POSITION_CTRL_MODE
    original = GelloNode._init_active_joints

    def initialize(self):
        joint_ids = self._joint_ids
        self._driver.set_torque_mode_ids(joint_ids[:2], False)
        if config['j2_enabled']:
            driver, joint_id = self._driver, joint_ids[1]
            original_close = driver.close
            restored = [False]
            def close():
                try:
                    if not restored[0]:
                        restored[0] = True
                        driver.set_torque_mode_ids([joint_id], False)
                        set_goal_current(driver, joint_id, 100)
                finally:
                    original_close()
            # Do not leave the reduced RAM setting behind for another user's
            # process after normal shutdown. Restore with J2 torque OFF.
            driver.close = close
        # The installed initializer enables the shoulder only when this list
        # has >1 entries. Its separate gripper block uses _gripper_id instead.
        # Hide arm IDs only for that initializer, then restore them before any
        # encoder sampling, calibration, publishing, or shutdown can occur.
        self._joint_ids = []
        try:
            original(self)
        finally:
            self._joint_ids = joint_ids
        for index, key in [(0, 'j1_enabled'), (1, 'j2_enabled')]:
            if not config[key]:
                continue
            joint_id = joint_ids[index]
            self._driver.set_operating_mode_ids([joint_id], CURRENT_BASED_POSITION_CTRL_MODE)
            goal = float(self._joint_offsets[index])
            if index == 1:
                # Invert q = (raw - offset) * sign without changing published angles.
                sign = self._joint_signs[index]
                if sign not in (-1, 1):
                    raise ValueError('Invalid GELLO J2 sign')
                goal += home / sign
                set_goal_current(self._driver, joint_id, config['j2_goal_current_raw'])
                arm_j2_when_aligned(self, joint_id, goal, tolerance)
                self.get_logger().info(f'Waiting for manual J2 HOME alignment: {math.degrees(home):.2f} deg, raw {math.degrees(goal):.2f} deg')
                continue
            # Set target before enabling torque so a stale goal cannot engage.
            self._driver.set_goal_position_single(joint_id, goal)
            self._driver.set_torque_mode_ids([joint_id], True)
        self.get_logger().info('GELLO hold: J1=%s, J2=%s, J2 Goal Current=%d (original 100); gripper unchanged' % (
            config['j1_enabled'],'pending' if config['j2_enabled'] else 'off',config['j2_goal_current_raw']))

    GelloNode._init_active_joints = initialize
    print('Private GELLO arm hold: '+str(config), file=sys.stderr, flush=True)
