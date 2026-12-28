import ast
import copy
import importlib.util
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import yaml

SRC=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(SRC))
spec=importlib.util.spec_from_file_location('franka_lab_collection_launcher',SRC/'main.py')
launcher=importlib.util.module_from_spec(spec)
sys.modules[spec.name]=launcher
spec.loader.exec_module(launcher)


class LauncherTests(unittest.TestCase):
    def test_teleop_failure_finishes_collector_via_enter_before_signals(self):
        process=SimpleNamespace(poll=lambda:None,wait=Mock())
        console=Mock()
        with patch.object(launcher,'stop_process') as stop:
            launcher.finish_collector(console,process,local_only=True)
        console.request_finish.assert_called_once_with(local_only=True)
        process.wait.assert_called_once_with()
        stop.assert_not_called()

    def test_slow_save_is_not_killed_by_an_encoding_deadline(self):
        process=SimpleNamespace(poll=lambda:None,wait=Mock())
        with patch.object(launcher,'stop_process') as stop:
            launcher.finish_collector(Mock(),process,local_only=True)
        process.wait.assert_called_once_with()
        stop.assert_not_called()

    def setUp(self):
        self.cfg=launcher.load_config(SRC.parent/'config.yaml')
        self.cfg['ui']['enabled']=False

    def test_default_collector_parameters_match_previous_pipeline_exactly(self):
        source=Path(self.cfg['pipeline']['collector_source'])
        base=Path(self.cfg['pipeline']['collector_config'])
        source_bytes,base_bytes=source.read_bytes(),base.read_bytes()
        original=yaml.safe_load(base_bytes)
        original['lerobot_dataset_collector']['ros__parameters'].update(self.cfg['collector'])
        with tempfile.TemporaryDirectory() as temp:
            copied=launcher.prepare_collector(self.cfg,Path(temp))
            original_tree=ast.parse(source_bytes)
            original_main=next(n for n in original_tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
            del original_main.body[-1].finalbody[-2:]
            self.assertEqual(ast.dump(ast.Module(body=ast.parse(copied.read_text().replace('        node.stop_collection()\n','')).body[:-1],type_ignores=[])),
                             ast.dump(ast.Module(body=original_tree.body[:-1],type_ignores=[])))
            # Execute only the original source's config-path function: no
            # imports, Node constructor, ROS, camera, dataset or robot calls.
            tree=ast.parse(copied.read_text())
            definition=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='_default_config_path')
            scope={'Path':Path,'__file__':str(copied)}
            exec(compile(ast.Module(body=[definition],type_ignores=[]),str(copied),'exec'),scope)
            effective=scope['_default_config_path']()
            self.assertEqual(yaml.safe_load(effective.read_text()),original)
        self.assertEqual(source.read_bytes(),source_bytes)
        self.assertEqual(base.read_bytes(),base_bytes)

    def test_user_yaml_changes_only_selected_parameters(self):
        self.cfg['collector'].update(dataset_name='another_demo',language_instruction='Move the block')
        original=yaml.safe_load(Path(self.cfg['pipeline']['collector_config']).read_text())
        original['lerobot_dataset_collector']['ros__parameters'].update(self.cfg['collector'])
        with tempfile.TemporaryDirectory() as temp:
            launcher.prepare_collector(self.cfg,Path(temp))
            effective=yaml.safe_load((Path(temp)/'collector/config/lerobot_dataset_collector.yaml').read_text())
            self.assertEqual(effective,original)

    def test_parallel_encoder_and_all_collector_methods_stay_original(self):
        original=ast.parse(Path(self.cfg['pipeline']['collector_source']).read_text())
        runtime=ast.parse(launcher.collector_source_bytes(self.cfg).replace(b'        node.stop_collection()\n',b''))
        # Normalize only the two post-finalization upload/reload statements.
        original_main=next(n for n in original.body if isinstance(n,ast.FunctionDef) and n.name=='main')
        del original_main.body[-1].finalbody[-2:]
        # Every collection/encoding/save function and feature schema is unchanged.
        self.assertEqual(ast.dump(ast.Module(body=runtime.body[:-1],type_ignores=[])),
                         ast.dump(ast.Module(body=original.body[:-1],type_ignores=[])))
        source=launcher.collector_source_bytes(self.cfg)
        self.assertIn(b'self.lerobot_dataset.save_episode()',source)
        self.assertNotIn(b'parallel_encoding=False',source)

    def test_local_only_finalizes_without_upload_prompt_or_network_upload(self):
        source=launcher.collector_source_bytes(self.cfg)
        self.assertNotIn(b'Upload dataset',source)
        self.assertNotIn(b'push_to_hub',source)
        tree=ast.parse(source)
        main=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='main')
        cleanup=main.body[-1].finalbody
        dataset=Mock()
        node=Mock(recording=False,_save_thread=None,lerobot_dataset=dataset)
        ros=Mock()
        with patch('builtins.input',side_effect=AssertionError('Unexpected upload prompt')):
            exec(compile(ast.Module(body=cleanup,type_ignores=[]),'<local shutdown>','exec'),
                 {'node':node,'rclpy':ros})
        dataset.finalize.assert_called_once_with()
        dataset.push_to_hub.assert_not_called()
        node.stop_collection.assert_called_once_with()
        ros.shutdown.assert_called_once_with()

    def test_spawn_is_selected_before_main_and_children_do_not_run_collector(self):
        import types
        entry=ast.parse(launcher.collector_source_bytes(self.cfg)).body[-1]
        compiled=compile(ast.Module(body=[entry],type_ignores=[]),'<entry only>','exec')
        events=[]
        module=types.SimpleNamespace(set_start_method=lambda name,force:events.append((name,force)))
        modules={'multiprocessing':module,'stats_compat':types.SimpleNamespace(install=lambda:None),
                 'save_queue':types.SimpleNamespace(queued_collector_class=lambda base,*a:base)}
        with patch.dict(sys.modules,modules):
            exec(compiled,{'__name__':'__main__','__file__':'/tmp/session/collector/src/collector.py',
                           'Path':Path,'LeRobotDatasetCollectorNode':object,'main':lambda:events.append('collector-main')})
            self.assertEqual(events,[('spawn',True),'collector-main'])
            events.clear()
            exec(compiled,{'__name__':'__mp_main__','main':lambda:events.append('must-not-run')})
            self.assertEqual(events,[])

    def test_worker_reuses_existing_verify_workflow_without_recalibration(self):
        events=[]
        settings={'verification':{'max_start_joint_error_rad':.2}}
        state=SimpleNamespace(enabled=False,blocked_start=False,j2_pending=False,j2_confirmed=False,fresh=lambda:True,
                              joint_difference=lambda:[0]*7,display=lambda:'Following: OFF')
        def workflow_run(gello_settings, mode, verifier):
            events.append(mode)
            self.assertEqual(mode,'verify')
            verifier(gello_settings,{'applied':True,'_session_directory':'existing/teleop/session'})
        def verify(gello_settings,result,on_ready,on_status):
            events.append('original-verification')
            on_ready(result,state)
            on_status(state)
        workflow=SimpleNamespace(ensure_motion_allowed=lambda:events.append('check'),
            load_settings=lambda p:copy.deepcopy(settings),run_workflow=workflow_run)
        with tempfile.TemporaryDirectory() as temp, \
             patch('episode_flow.require_backend'), \
             patch.object(launcher,'gello_modules',return_value=(workflow,SimpleNamespace(run_verification=verify))):
            launcher.worker(SRC.parent/'config.yaml',Path(temp))
            self.assertTrue((Path(temp)/'ready.json').is_file())
            self.assertFalse(json.loads((Path(temp)/'status.json').read_text())['following'])
        self.assertEqual(events,['check','verify','original-verification'])

    def simulated_run(self, teleop_fails=False):
        events=[];processes=[]
        with tempfile.TemporaryDirectory() as temp:
            root=Path(temp);(root/'.cache').mkdir()
            cfg=copy.deepcopy(self.cfg);cfg['pipeline']['session_root']=str(root/'sessions')
            cfg['collector'].update(dataset_root=str(root/'datasets'), dataset_name='test_demo', language_instruction='Test')
            cfg['pipeline']['startup_timeout_s']=1.
            def popen(args,**kwargs):
                if '--worker' in args:
                    session=Path(args[-1])
                    events.append('start-teleop')
                    if not teleop_fails:
                        launcher.write_json(session/'status.json',{'following':False,'blocked':False,'aligned':True,'display':'Following: OFF'})
                        launcher.write_json(session/'ready.json',{'teleop_session':'existing'})
                    proc=SimpleNamespace(pid=100,poll=lambda:2 if teleop_fails else None,wait=Mock(return_value=0))
                else:
                    events.append('start-collector')
                    self.assertEqual(Path(args[-1]).read_bytes(),launcher.collector_source_bytes(cfg))
                    self.assertEqual(kwargs['stdin'],subprocess.PIPE)
                    proc=SimpleNamespace(pid=200,poll=lambda:0,returncode=0)
                processes.append(proc)
                return proc
            def stop(proc,**kwargs):
                if proc is not None:events.append('stop-teleop' if proc.pid==100 else 'stop-collector')
            with patch.object(launcher,'PRIVATE_ROOT',root), \
                 patch('repair_stats.repair_if_needed',return_value={'needed':False}), \
                 patch.object(launcher,'load_config',return_value=cfg), \
                 patch.object(launcher.subprocess,'Popen',side_effect=popen), \
                 patch.object(launcher,'CollectorConsole'), \
                 patch.object(launcher,'stop_process',side_effect=stop), \
                 patch.object(launcher.signal,'signal'):
                if teleop_fails:
                    with self.assertRaisesRegex(RuntimeError,'setup failed'):launcher.run(SRC.parent/'config.yaml')
                else:self.assertEqual(launcher.run(SRC.parent/'config.yaml'),0)
            self.assertEqual(len(list((root/'sessions').glob('*/exit.json'))),1)
        return events

    def test_collector_starts_only_after_teleop_ready_and_cleanup_stops_teleop_first(self):
        self.assertEqual(self.simulated_run(),['start-teleop','start-collector','stop-teleop','stop-collector'])

    def test_failed_teleop_never_starts_collector(self):
        self.assertEqual(self.simulated_run(teleop_fails=True),['start-teleop','stop-teleop'])

    def test_existing_workflow_import_has_no_robot_side_effects(self):
        workflow,verification=launcher.gello_modules()
        self.assertTrue(callable(workflow.run_workflow))
        self.assertTrue(callable(verification.run_verification))

    def test_new_session_child_keeps_original_terminal_input(self):
        # Verify Enter/finalization and the upload prompt with a PTY, without
        # importing or starting the real recorder or any hardware pipeline.
        import pty,select
        master,slave=pty.openpty()
        child=subprocess.Popen([sys.executable,'-u','-c',
            'input("Press Enter to finalize:");print("FINALIZED");a=input("Upload? [y/N] ");print("ANSWER="+a)'],
            stdin=slave,stdout=slave,stderr=slave,start_new_session=True)
        os.close(slave)
        try:
            os.write(master,b'\nn\n')
            child.wait(timeout=3)
            output=b''
            while select.select([master],[],[],.1)[0]:
                try:block=os.read(master,4096)
                except OSError:break
                if not block:break
                output+=block
            self.assertEqual(child.returncode,0,output)
            self.assertIn(b'FINALIZED',output)
            self.assertIn(b'ANSWER=n',output)
        finally:
            if child.poll() is None:child.kill();child.wait()
            os.close(master)


if __name__=='__main__':unittest.main()
