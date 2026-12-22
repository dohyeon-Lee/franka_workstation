import unittest

from outcome_storage import recording_step


class GripperRecordingTest(unittest.TestCase):
    def test_overtravel_only_changes_saved_gripper_fields(self):
        states = {'joint_positions': [-2.] * 7 + [-0.062500015],
                  'joint_velocities': [3.] * 7 + [-0.01],
                  'cartesian_position': [-3.] * 6 + [-0.02],
                  'gripper_position': [-0.062500015]}
        step = dict(states=states, action=[0.5] * 8)
        saved = recording_step(step)
        self.assertIs(saved['action'], step['action'])
        for key, original in states.items():
            self.assertEqual(saved['states'][key], original[:-1] + [0.])
            self.assertLess(original[-1], 0.)

    def test_valid_measurements_keep_original_scale(self):
        for grip in (0., 0.25, 0.5, 1.):
            step = dict(states={'gripper_position': [grip]})
            self.assertEqual(recording_step(step), step)

    def test_invalid_telemetry_is_not_silently_clipped(self):
        for bad in ([], [float('nan')], [float('inf')], [-0.1], [1.1]):
            with self.assertRaises(ValueError):
                recording_step(dict(states={'gripper_position': bad}))
