import json
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parent))
import hf_upload as hf


class ViewerUploadTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name).resolve()
        for name in ['coffee','cups','.trash']:
            for split, n in [('success',3),('failure',1)]:
                meta = self.root/name/split/'lerobot/meta'
                meta.mkdir(parents=True)
                (meta/'info.json').write_text(json.dumps({'total_episodes': n}))
        self.target = 'user/private/data'

    def test_single_folder_and_explicit_local_check(self):
        for full in [False, True]:
            selected = hf.plan(self.root,self.target,'coffee',full)
            args = hf.command(selected,full,True)
            self.assertIn('--check',args)
            self.assertEqual('--full' in args,full)
            self.assertEqual(selected['folders']['coffee'],{'success':3,'failure':1} if full else {'success':3})
            self.assertNotIn('token', json.dumps(selected))

    def test_empty_or_missing_success(self):
        for names in ['', 'bad', '.trash', ['coffee','cups']]:
            with self.assertRaises(ValueError):
                hf.plan(self.root,self.target,names,False)

    @unittest.skipUnless(os.environ.get('DISPLAY'),'Tk requires a display')
    def test_review_cancel_and_confirm(self):
        import viewer
        window = hf.tk.Tk()
        window.withdraw()
        self.addCleanup(window.destroy)
        parent = object.__new__(viewer.Viewer)
        parent.window = window
        parent.items = [Mock(outcome='success') for _ in range(3)] + [Mock(outcome='failure')]
        with patch.object(hf,'destination',return_value=self.target), patch.object(hf.UploadDialog,'review') as review:
            dialog = hf.UploadDialog(parent,self.root,'coffee',True)
            review.assert_called_once()
        self.assertEqual(dialog.selection['folders'],{'coffee':{'success':3,'failure':1}})
        with patch.object(hf.messagebox,'askyesno',side_effect=[False,True]),patch.object(dialog,'start') as start:
            report = dict(folders={"coffee/success":dict(new=1,updated=2,identical=3)},bytes=100,approval="abc")
            dialog.confirm(report)
            start.assert_not_called()
            dialog.confirm(report)
            start.assert_called_once_with(False,"abc")
            args = hf.command(dialog.selection,True)
            self.assertIn("--remote-check",args)
            self.assertNotIn("--remote-check",hf.command(dict(dialog.selection,approval="abc"),True))
        dialog.close()
