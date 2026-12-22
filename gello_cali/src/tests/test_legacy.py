import io
import json
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

SRC=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(SRC))
from calibration_math import home_offsets, migrate_saved_result
from main import ensure_motion_allowed, load_settings, run_remote
import remote_calibrate


class LegacyTests(unittest.TestCase):
    def setUp(self):
        self.settings=load_settings(SRC.parent/'config.yaml')
        self.target=np.array(self.settings['calibration']['reference_joints_rad'])
        self.signs=np.array(self.settings['calibration']['expected_joint_signs'])
        self.raw_deg=np.array([271.669921875,390.5859375,87.1962890625,227.056640625,
                               359.8681640625,204.01171875,-.439453125])

    def calibration(self):
        baseline=np.round(self.raw_deg/90)*90  # Existing script output, used as input.
        return home_offsets(np.radians(self.raw_deg),baseline,self.signs,self.target)

    def demo_output(self, raw_deg, offsets):
        return np.radians(raw_deg-offsets)*self.signs

    def test_home_correction_uses_legacy_baseline_and_demo_equation(self):
        result=self.calibration()
        np.testing.assert_allclose(np.array(result['legacy_snap_offsets_deg'])+
                                   result['home_corrections_deg'],result['joint_offsets_deg'])
        np.testing.assert_allclose(self.demo_output(self.raw_deg,np.array(result['joint_offsets_deg'])),self.target,atol=1e-10)

    def test_no_automatic_turn_folding_is_applied(self):
        result=self.calibration()
        shifted=self.raw_deg.copy()
        shifted[5]+=360
        difference=self.demo_output(shifted,np.array(result['joint_offsets_deg']))-self.target
        self.assertAlmostEqual(difference[5],2*np.pi)
        self.assertNotIn('user_offsets_deg',result)
        self.assertNotIn('startup_snap_deg',result)

    def test_saved_trim_format_uses_measured_absolute_offsets_only(self):
        old=dict(self.calibration(),applied=True,
                 parameter_semantics='existing_gello_auto_snap_plus_user_trim',user_offsets_deg=[999.]*7,startup_snap_deg=360.)
        old.pop('joint_offsets_deg')
        converted=migrate_saved_result(old)
        np.testing.assert_allclose(converted['joint_offsets_deg'],old['selected_offsets_deg'])
        self.assertNotIn('user_offsets_deg',converted)
        self.assertEqual(converted['parameter_semantics'],'demo_gello_fixed_offsets')
        with self.assertRaises(ValueError):
            migrate_saved_result({'applied':True,'user_offsets_deg':[999.]*7})

    def test_failed_calibration_cannot_be_reused(self):
        with self.assertRaises(ValueError):
            migrate_saved_result({'applied':False})

    def test_incident_inhibit_blocks_before_any_motion_workflow(self):
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp)
            (root/'.cache').mkdir()
            with patch('main.PRIVATE_ROOT',root):
                ensure_motion_allowed()
                (root/'.cache/gello_motion_inhibit.json').write_text(json.dumps({'report_file':'incident/report.json'}))
                with self.assertRaisesRegex(RuntimeError,'following blocked'):
                    ensure_motion_allowed()
                import main as entry
                for command in ('calibrate', 'verify', 'dry-run'):
                    with patch('sys.argv', ['main.py', command]), patch.object(entry, 'run_workflow') as workflow:
                        with self.assertRaisesRegex(RuntimeError, 'following blocked'):
                            entry.main()
                        workflow.assert_not_called()

    def test_workstation_saves_only_real_calibration_and_dry_run_keeps_saved_value(self):
        for mode in ('calibrate','dry-run'):
            with self.subTest(mode=mode),tempfile.TemporaryDirectory() as temp:
                settings=dict(self.settings,output_root=str(Path(temp)/'sessions'),
                              saved_calibration=str(Path(temp)/'saved.json'))
                saved=Path(settings['saved_calibration'])
                saved.write_text('{"previous":true}')
                result=dict(self.calibration(),calibration_ready=True,applied=False)
                process=SimpleNamespace(stdin=io.StringIO(),
                    stdout=io.StringIO('GELLO_CALIBRATION_RESULT='+json.dumps(result)+'\n'),wait=lambda:0)
                with patch('main.subprocess.Popen',return_value=process):
                    run_remote(settings,mode)
                current=json.loads(saved.read_text())
                if mode=='calibrate':
                    self.assertEqual(current['joint_offsets_deg'],result['joint_offsets_deg'])
                    self.assertEqual(current['applied_to'],'private_fixed_offsets_for_installed_demo_node')
                    self.assertEqual(len(list(Path(settings['output_root']).glob('*/previous_calibration.json'))),1)
                else:
                    self.assertEqual(current,{'previous':True})

    def test_existing_read_wait_is_bounded(self):
        driver=SimpleNamespace(get_joints=lambda:time.sleep(.5))
        with self.assertRaises(TimeoutError):
            remote_calibrate.read_legacy_sample(driver,.01)

    def test_wrapper_calls_original_driver_and_snap_without_writing_shared_yaml(self):
        import yaml
        with tempfile.TemporaryDirectory() as temp:
            config=Path(temp)/'params.yaml'
            port=Path(temp)/'device'
            port.touch()
            params={'port':str(port),'baudrate':4000000,'joint_ids':list(range(7)),
                    'joint_signs':self.signs.tolist(),'joint_offsets':[0.]*7,'gripper_id':7}
            config.write_text(yaml.safe_dump({'gello_node':{'ros__parameters':params}}))
            original=config.read_bytes()
            self.settings['connection']['config']=str(config)
            driver=SimpleNamespace(is_fake=False,get_joints=lambda:np.r_[np.radians(self.raw_deg),1.],close=Mock())
            factory=Mock(return_value=driver)
            snap=Mock(side_effect=lambda raw,step:np.round(np.degrees(raw)/step)*step)
            legacy=SimpleNamespace(DynamixelDriver=factory,_load_params=lambda p:params,_snap_offsets_deg=snap)
            with patch.object(remote_calibrate,'load_legacy',return_value=legacy), \
                 patch.object(remote_calibrate,'source_info',return_value={
                     'calibration_script':{'path':'existing/calibrate_offsets.py'},
                     'demo_driver':{'module':{'path':'installed/gello_node.py'}}}), \
                 patch.object(remote_calibrate,'reject_running_driver'), \
                 patch.object(remote_calibrate.time,'sleep'),patch('builtins.input',return_value=''):
                result=remote_calibrate.run(self.settings,'calibrate')
            factory.assert_called_once_with(ids=list(range(8)),port=str(port),baudrate=4000000,use_fake_fallback=False)
            snap.assert_called_once()
            self.assertEqual(snap.call_args.args[1],90.)
            driver.close.assert_called_once()
            self.assertTrue(result['calibration_ready'])
            self.assertFalse(result['applied'])  # The workstation alone saves private trim.
            self.assertEqual(config.read_bytes(),original)


if __name__=='__main__':
    unittest.main()
