import ast
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
from unittest.mock import Mock
import unittest

import numpy as np
import pyarrow.parquet as pq

SRC=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(SRC))
from outcome_storage import split_collector_class
from collection_history import dataset_totals
from save_queue import EpisodeSaveQueue


class OutcomeTests(unittest.TestCase):
    def test_original_serializer_routes_and_resumes_both_datasets(self):
        source=SRC.parents[1]/'droid/ros2/droid_robot_env/droid_robot_env/lerobot_dataset_collector_node.py'
        tree=ast.parse(source.read_text())
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='LeRobotDatasetCollectorNode')
        methods=[n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name in ('_save_lerobot_episode','_create_lerobot_dataset')]
        scope={'np':np,'json':json}
        exec(compile(ast.Module(body=methods,type_ignores=[]),str(source),'exec'),scope)
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder)/'task'
            class Base:
                _save_lerobot_episode=scope['_save_lerobot_episode']
                _create_lerobot_dataset=scope['_create_lerobot_dataset']
                def __init__(self):
                    self.dataset_dir=root;self.lerobot_root=root/'lerobot'
                    self.episode_id=self._next_episode_id();self.lerobot_dataset=None
                    self.record_camera_extrinsics=True;self.record_camera_metadata=True;self.state_keys=[]
                def _state_vector(self,step):return np.asarray([.1,.2],dtype=np.float32)
                def _state_names(self,step):return ['a','b']
                def _repo_id(self):return 'local/outcome_test'
                def get_logger(self):return Mock()
                def get_parameter(self,key):return SimpleNamespace(value=dict(
                    language_instruction='test',use_lerobot_videos=False,fps=15,robot='franka')[key])
                def _camera_feature_schema(self):return {'camera_K':dict(dtype='float32',shape=(9,))}
                def _camera_frame_fields(self,step):return {'camera_K':np.arange(9,dtype=np.float32)}
            Split=split_collector_class(Base)
            node=Split()
            queue=EpisodeSaveQueue(node._save_lerobot_episode,Mock(),Path(folder)/'pending',max_pending=3)
            for i,success in enumerate([True,False,True]):
                steps=[dict(action=[float(i)]*8,states={},images={},image_encodings={},camera_metadata={'K':list(range(9))}) for _ in range(2)]
                queue.submit(i,steps,success)
            queue.join(10);self.assertFalse(queue.snapshot()['failed'])
            self.assertEqual(dataset_totals(root/'lerobot')['unknown'],0)
            node.lerobot_dataset.finalize()
            self.assertFalse((root/'lerobot').exists())
            totals=dataset_totals(root/'lerobot')
            self.assertAlmostEqual(totals.pop('success_duration_s'),4/15)
            self.assertEqual(totals,dict(total=3,success=2,failure=1,unknown=0))
            for outcome,expected,actions in [('success',1.,[0.,2.]),('failure',0.,[1.])]:
                rows=[]
                for path in (root/outcome/'lerobot/data').rglob('*.parquet'):rows.extend(pq.read_table(path).to_pylist())
                for row in rows:
                    value=np.asarray(row['success']).reshape(-1)[0]
                    self.assertEqual(value,expected)
                    self.assertEqual(row['camera_K'],list(range(9)))
                    self.assertIn(row['action'][0],actions)
                for i in range(len(actions)):
                    path=root/outcome/f'lerobot/meta/camera_calibration/episode_{i:06d}.json'
                    self.assertEqual(json.loads(path.read_text())['episode_index'],i)
            resumed=Split();self.assertEqual(resumed.episode_id,3);resumed.lerobot_dataset.finalize()


if __name__=='__main__':unittest.main()
