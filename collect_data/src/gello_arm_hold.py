"""Private J1/J2 startup configuration; installed gripper setup is reused."""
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


def install(config=False):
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
            if index==1:
                set_goal_current(self._driver, joint_id, config['j2_goal_current_raw'])
            # Set the original hold target BEFORE enabling torque, avoiding
            # a transient movement toward a stale goal from the previous run.
            self._driver.set_goal_position_single(joint_id, self._joint_offsets[index])
            self._driver.set_torque_mode_ids([joint_id], True)
        self.get_logger().info('GELLO hold: J1=%s, J2=%s, J2 Goal Current=%d (original 100); gripper unchanged' % (
            config['j1_enabled'],config['j2_enabled'],config['j2_goal_current_raw']))

    GelloNode._init_active_joints = initialize
    print('Private GELLO arm hold: '+str(config), file=sys.stderr, flush=True)
