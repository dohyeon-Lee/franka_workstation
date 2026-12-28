"""Exercise incremental uploads without contacting the Hub."""
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

sys.path.insert(0,str(Path(__file__).resolve().parent))
from incremental import commit_changes, compare, fingerprint


class IncrementalTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        folder = Path(tmp.name)
        self.local = folder/'lerobot'
        self.local.mkdir()
        self.api = Mock()
        self.plans = [('demo/success', folder, {})]
        self.remote = []
        self.api.list_repo_tree.return_value = self.remote
        for name,lfs in [('data.parquet',True),('calibration.json',False)]:
            p = self.local/name
            p.write_bytes(b'original')
            self.remote.append(SimpleNamespace(path='base/demo/success/lerobot/'+name,
                blob_id=fingerprint(p,False), lfs=SimpleNamespace(sha256=fingerprint(p,True)) if lfs else None))

    def compare(self, revision='abc'):
        return compare(self.api,'user/repo','base',revision,self.plans)

    def test_noop(self):
        report, changes = self.compare()
        self.assertEqual(report['folders']['demo/success']['identical'],2)
        commit_changes(self.api,'user/repo','abc',changes)
        self.api.create_commit.assert_not_called()

    def test_only_new_file_and_pinned_revision(self):
        p = self.local/'new.mp4'
        p.write_bytes(b'new')
        report,changes = self.compare()
        self.assertEqual(changes,[('base/demo/success/lerobot/new.mp4',p)])
        commit_changes(self.api,'user/repo','abc',changes)
        args = self.api.create_commit.call_args.kwargs
        self.assertEqual(args['parent_commit'],'abc')
        self.assertEqual([op.path_in_repo for op in args['operations']],[changes[0][0]])
        self.assertNotEqual(report['approval'],self.compare('def')[0]['approval'])
        p.write_bytes(b'edit')
        self.assertNotEqual(report['approval'],self.compare()[0]['approval'])

    def test_conflict_and_remote_only(self):
        p = self.local/'data.parquet'
        p.write_bytes(b'conflict')
        with self.assertRaisesRegex(ValueError,'File differs'):
            self.compare()
        p.unlink()
        with self.assertRaisesRegex(ValueError,'Remote-only'):
            self.compare()
        self.api.create_commit.assert_not_called()
