import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from controller_diagnosis import diagnose, describe_stop
from connection_status import controller_error, session_failure, timeout_message


class StopTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.session = Path(tmp.name)
        self.log = self.session/'teleop/run/verification_franka.log'
        self.log.parent.mkdir(parents=True)
        self.log.write_text('GetRobotState(EMPTY)\nStatusCode.UNAVAILABLE\n'
                            'debug_error_string = "{"created":"@100.035"}')
        self.block = ('Safety limits exceeded:\n type = "Joint position"\n dim = 3\n'
                      ' limits = -2.95, -0.16\n value = -2.9501142047\n'
                      '[error] Franka control stopped. Safety limits exceeded')

    def test_matching_stop_overrides_secondary_delays(self):
        with patch('controller_diagnosis.read_stops', return_value=[(100.,'current.log',self.block)]):
            report = diagnose(self.session)
        self.assertIn('J4 position limit exceeded: -2.950114 rad',report['error'])
        self.assertIn('-2.95 to -0.16',report['error'])
        (self.session/'controller_stop.json').write_text(json.dumps(report))
        (self.session/'episode_flow.json').write_text('{"error":"video delayed"}')
        self.assertEqual(controller_error(self.session),session_failure(self.session))
        self.assertEqual(session_failure(self.session),report['error'])

    def test_stale_or_unreachable_nuc(self):
        with patch('controller_diagnosis.read_stops',return_value=[(77.,'old.log',self.block)]):
            self.assertIn('RPC unavailable',diagnose(self.session)['error'])
        with patch('controller_diagnosis.read_stops',side_effect=subprocess.TimeoutExpired('ssh',3)):
            self.assertIn('RPC unavailable',diagnose(self.session)['error'])

    def test_no_rpc_evidence(self):
        self.log.write_text('video delayed')
        with patch('controller_diagnosis.read_stops') as read:
            self.assertIsNone(diagnose(self.session))
            read.assert_not_called()
        self.assertIn('Cause unconfirmed',timeout_message({'Franka':2.1},2,
                      {'wrist_left':1.9,'side_view_1_left':1.9}))

    def test_saving_previous_episode_does_not_mask_current_failure(self):
        from ui import Progress
        progress = Progress()
        progress.feed('Episode 27 finished (failure, 472 steps). Saving...')
        progress.feed('Saved success LeRobot episode 26 (4837 steps)')
        self.assertIn('27 saving as Failure (472 frames)',progress.stopped_note())
        progress.feed('Saved failure LeRobot episode 27 (472 steps)')
        self.assertIn('27 saved as Failure (472 frames)',progress.stopped_note())

    def test_reflex_and_communications(self):
        for key, label in [('cartesian_reflex','cartesian_reflex'),('joint_reflex','joint_reflex'),
                           ('communication_constraints_violation','real-time communication'),
                           ('ControlUpdate rpc failed','RPC connection lost')]:
            self.assertIn(label,describe_stop('[error] Franka control stopped. '+key))
