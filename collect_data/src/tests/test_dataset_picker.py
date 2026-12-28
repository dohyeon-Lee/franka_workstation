import importlib.util
import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

import pyarrow as pa
import pyarrow.parquet as pq
import yaml

SRC = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(SRC))
from dataset_picker import Picker, move_to_trash, read_dataset, selection

spec = importlib.util.spec_from_file_location('picker_launcher', SRC/'main.py')
launcher = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launcher)


class DatasetPickerTests(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.base = Path(temp.name).resolve()
        self.root = self.base/'datasets'
        self.folder = self.root/'pick_cup'
        self.meta = self.folder/'success/lerobot/meta'
        self.chunk = self.meta/'episodes/chunk-000'
        self.chunk.mkdir(parents=True)
        (self.meta/'info.json').write_text(json.dumps({'total_episodes': 2}))
        pq.write_table(pa.table({'tasks': [['Lift it'], ['Pick up the cup']]}),
                       self.chunk/'file-000.parquet')
        self.params = {'dataset_root':str(self.root),'dataset_name':'old',
                       'language_instruction':'Previous', 'lerobot_repo_id':'local/old'}

    def test_existing_prompt_is_read_without_changing_prior_episodes(self):
        item = read_dataset(self.folder)
        self.assertEqual((item.prompt,item.success,item.failure), ('Pick up the cup',2,0))
        chosen = selection(self.params, item.name, 'New prompt', False)
        self.assertEqual(chosen['language_instruction'],'New prompt')
        self.assertEqual(read_dataset(self.folder),item)
        self.assertEqual(self.params['language_instruction'],'Previous')

    def test_new_session_writes_effective_collector_parameters(self):
        cfg = launcher.load_config(SRC.parent/'config.yaml')
        cfg['collector']['dataset_root'] = str(self.root)
        cfg['collector'] = selection(cfg['collector'],'cups_2','Move cup: left',True)
        launcher.prepare_collector(cfg,self.base)
        path = self.base/'collector/config/lerobot_dataset_collector.yaml'
        active = yaml.safe_load(path.read_text())['lerobot_dataset_collector']['ros__parameters']
        self.assertEqual(active['dataset_name'],'cups_2')
        self.assertEqual(active['language_instruction'],'Move cup: left')
        self.assertEqual(active['lerobot_repo_id'],'local/cups_2')

    def test_reject_invalid_new_folders_and_empty_prompt(self):
        for name in ('', 'pick_cup','../other','a/b','/tmp','collection_sessions','.trash','calibration'):
            with self.subTest(name=name), self.assertRaises(ValueError):
                selection(self.params, name, 'Task', True)
        with self.assertRaises(ValueError):
            selection(self.params, 'test', '  ', True)

    def test_delete_is_local_recoverable_and_scoped(self):
        item = read_dataset(self.folder)
        (self.root/'alias').symlink_to(self.folder)
        self.assertIsNone(read_dataset(self.root/'alias'))
        (self.folder/'notes').touch()
        with self.assertRaises(ValueError):
            move_to_trash(self.root,item)
        (self.folder/'notes').unlink()
        target = move_to_trash(self.root,item)
        self.assertEqual(target.parent,self.root/'.trash')
        self.assertFalse(self.folder.exists())
        target.rename(self.folder)
        self.assertEqual(read_dataset(self.folder),item)

    def test_cancel_does_not_start_processes_or_create_session(self):
        cfg = launcher.load_config(SRC.parent/'config.yaml')
        cfg['ui']['enabled'] = True
        cfg['pipeline']['session_root'] = str(self.base/'sessions')
        (self.base/'.cache').mkdir()
        with patch.object(launcher,'PRIVATE_ROOT',self.base), patch.object(launcher,'load_config',return_value=cfg), \
             patch('dataset_picker.choose_dataset',return_value=None),patch.object(launcher.subprocess,'Popen') as start:
            self.assertEqual(launcher.run('unused'),0)
            start.assert_not_called()
        self.assertFalse((self.base/'sessions').exists())

    @unittest.skipUnless(os.environ.get('DISPLAY'),'Tk needs a display')
    def test_picker_controls_on_disposable_data(self):
        import tkinter as tk
        window = tk.Tk()
        window.withdraw()
        self.addCleanup(lambda: window.destroy() if not picker.result else None)
        picker = Picker(window,self.params,lambda params:None,'pick_cup')
        self.assertEqual(picker.prompt.get(),'Pick up the cup')
        picker.search.set('cup')
        row, = picker.rows.winfo_children()
        delete = next(child for child in row.winfo_children() if isinstance(child,tk.Button))
        with patch('tkinter.messagebox.askyesno',return_value=False):
            delete.invoke()
        self.assertTrue(self.folder.exists())
        with patch('tkinter.messagebox.askyesno',return_value=True):
            delete.invoke()
        self.assertFalse(self.folder.exists())
        picker.undo.invoke()
        self.assertTrue(self.folder.exists())
        picker.new()
        picker.name.set('another')
        picker.prompt.set('Move the mug')
        picker.start()
        self.assertEqual(picker.result['dataset_name'],'another')
