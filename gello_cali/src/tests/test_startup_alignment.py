import copy
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

SRC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SRC))
from calibration_math import align_startup_offsets
from main import load_settings
import remote_driver
from verification import save_startup_alignment


class StartupAlignmentTests(unittest.TestCase):
    def setUp(self):
        self.settings = load_settings(SRC.parent/'config.yaml')
        self.result = {'applied':True, 'parameter_semantics':'demo_gello_fixed_offsets',
            'joint_offsets_deg':[267.626953125,352.652343751029,91.845703125,
                                  371.0214843766138,361.494140625,88.52343749735728,-2.900390625],
            'joint_signs':[1,-1,1,1,1,1,1],
            'reference_joints_rad':[0.,-.6283185307,0.,-2.5132741229,0.,1.8849555922,0.]}
        self.offsets = np.array(self.result['joint_offsets_deg'])
        self.signs = np.array(self.result['joint_signs'])
        self.home = np.array(self.result['reference_joints_rad'])
        self.raw = np.radians(self.offsets)+self.home/self.signs

    def test_saved_calibration_is_not_mutated_and_no_power_cycle_is_noop(self):
        before = copy.deepcopy(self.result)
        runtime, report = align_startup_offsets(self.raw, self.result, 170.)
        self.assertEqual(self.result, before)
        self.assertEqual(runtime['joint_offsets_deg'], self.result['joint_offsets_deg'])
        self.assertEqual(report['encoder_turn_shifts'], [0]*7)

    def test_actual_power_cycle_session_j5_minus_turn_j7_plus_turn(self):
        # First published values from 20261128_024319_822511.
        observed = np.array([.0015339808,-.0377359274,-.05829126994,-2.35374012096,
                             -6.234097921967246,2.07363522911,6.082233823966567])
        raw = np.radians(self.offsets)+observed/self.signs
        runtime, report = align_startup_offsets(raw, self.result, 170.)
        corrected = (raw-np.radians(runtime['joint_offsets_deg']))*self.signs
        self.assertEqual(report['encoder_turn_shifts'], [0,0,0,0,-1,0,1])
        self.assertAlmostEqual(corrected[4], .04908738521234)
        self.assertAlmostEqual(corrected[6], -.200951483213019)
        np.testing.assert_allclose(corrected[:4], observed[:4])
        self.assertEqual(runtime['joint_offsets_deg'][:2], self.result['joint_offsets_deg'][:2])

    def test_multiple_power_cycle_turn_changes_preserve_home_correction(self):
        for shifts in [[0,0,1,-1,-2,2,1], [0,0,-1,2,1,-1,-2]]:
            raw = self.raw+np.array(shifts)*2*np.pi
            runtime, report = align_startup_offsets(raw, self.result, 170.)
            output = (raw-np.radians(runtime['joint_offsets_deg']))*self.signs
            np.testing.assert_allclose(output,self.home,atol=1e-12)
            self.assertEqual(report['encoder_turn_shifts'], shifts)

    def test_j2_turn_shift_preserves_home_and_far_start_allows_alignment(self):
        for shift, delta in [(-360, 0), (0, -85.61)]:
            raw = self.raw.copy()
            raw[1] += math.radians(shift + delta)
            runtime, report = align_startup_offsets(raw, self.result, 170., j2_home_hold=True)
            self.assertAlmostEqual(runtime['joint_offsets_deg'][1], self.offsets[1] + shift)
            self.assertAlmostEqual(report['startup_reference_residual_deg'][1], delta)
            self.assertEqual(self.result['joint_offsets_deg'][1], self.offsets[1])

    def test_crossing_180_degrees_after_startup_stays_continuous(self):
        for joint, angles in [(5,[179.9,180.1]), (3,[-179.9,-180.1])]:
            start = self.raw.copy()
            start[joint] = math.radians(self.offsets[joint]+angles[0])+2*np.pi
            runtime, _ = align_startup_offsets(start,self.result,170.)
            fixed = np.radians(runtime['joint_offsets_deg'])
            output = []
            for angle in angles:
                raw = start.copy()
                raw[joint] += math.radians(angle-angles[0])
                output.append((raw-fixed)[joint]*self.signs[joint])
            self.assertAlmostEqual(math.degrees(output[1]-output[0]),angles[1]-angles[0])

    def test_unknown_turn_near_half_turn_requires_start_near_home(self):
        raw = self.raw.copy();raw[4] += math.pi
        with self.assertRaisesRegex(ValueError,'near the calibrated HOME'):
            align_startup_offsets(raw,self.result,170.)
        with self.assertRaises(ValueError):
            align_startup_offsets([float('nan')]*7,self.result,170.)

    def test_read_close_then_launch_original_node_with_runtime_offsets(self):
        import yaml
        raw = self.raw.copy();raw[4] -= 2*np.pi;raw[6] += 2*np.pi
        events = []
        original = copy.deepcopy(self.result)
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp);port=folder/'device';port.touch()
            base=folder/'params.yaml'
            params={'port':str(port),'baudrate':4000000,'joint_ids':list(range(7)),
                    'joint_signs':self.result['joint_signs'],'gripper_id':7,
                    'joint_offsets':[1.]*7,'gripper_hold':100.}
            base.write_text(yaml.safe_dump({'gello_node':{'ros__parameters':params}}))
            base_before=base.read_bytes()
            self.settings['connection']['config']=str(base)
            def reader(**kwargs):
                events.append('torque-off-reader')
                return SimpleNamespace(is_fake=False,close=lambda:events.append('close-reader'))
            legacy=SimpleNamespace(_load_params=lambda p:params,DynamixelDriver=reader)
            def launch(args,**kwargs):
                import shlex
                events.append('launch-original-node')
                path=Path(shlex.split(args[-1].splitlines()[-1])[-1].split(':=',1)[1])
                edited=yaml.safe_load(path.read_text())['gello_node']['ros__parameters']
                expected=self.offsets.copy();expected[4]-=360;expected[6]+=360
                np.testing.assert_allclose(edited['joint_offsets'],expected)
                self.assertEqual(edited['joint_offsets'][:2],self.result['joint_offsets_deg'][:2])
                return SimpleNamespace(poll=lambda:None)
            def sleep(seconds):
                if seconds==.1:raise KeyboardInterrupt
            with patch.object(remote_driver,'check_demo_driver'), \
                 patch.object(remote_driver,'demo_driver_info'), \
                 patch.object(remote_driver,'load_legacy',return_value=legacy), \
                 patch.object(remote_driver,'reject_running_driver'), \
                 patch.object(remote_driver,'read_legacy_sample',return_value=np.r_[raw,1.]), \
                 patch.object(remote_driver.signal,'signal'), \
                 patch.object(remote_driver.time,'sleep',side_effect=sleep), \
                 patch.object(remote_driver.subprocess,'Popen',side_effect=launch), \
                 patch.object(remote_driver,'stop_group',side_effect=lambda c:events.append('stop-original-node')):
                self.assertEqual(remote_driver.run(self.settings,self.result),0)
            self.assertEqual(base.read_bytes(),base_before)
        self.assertEqual(events,['torque-off-reader','close-reader','launch-original-node',
                                 'stop-original-node','torque-off-reader','close-reader'])
        self.assertEqual(self.result,original)

    def test_session_keeps_runtime_report_separate_from_saved_calibration(self):
        _, report = align_startup_offsets(self.raw, self.result, 170.)
        with tempfile.TemporaryDirectory() as temp:
            folder=Path(temp);log=folder/'gello.log'
            log.write_text('GELLO_STARTUP_ALIGNMENT='+json.dumps(report)+'\n')
            save_startup_alignment(SimpleNamespace(log_path=log),folder)
            self.assertEqual(json.loads((folder/'startup_alignment.json').read_text()),report)


if __name__=='__main__':
    unittest.main()
