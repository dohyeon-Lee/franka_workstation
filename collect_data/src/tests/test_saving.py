import json
from pathlib import Path
import pickle
import os
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
from save_queue import EpisodeSaveQueue, queued_collector_class
from stats_compat import install
from ui import Progress


class SavingTests(unittest.TestCase):
    def test_fifo_and_accept_next_while_previous_busy_and_shutdown_drains(self):
        with tempfile.TemporaryDirectory() as directory:
            started,release=threading.Event(),threading.Event()
            saved=[];priorities=[]
            main_priority=os.getpriority(os.PRIO_PROCESS,threading.get_native_id())
            def save(steps,success):
                priorities.append(os.getpriority(os.PRIO_PROCESS,threading.get_native_id()))
                saved.append(steps[0]['id'])
                if len(saved)==1:
                    started.set();self.assertTrue(release.wait(3))
            writer=EpisodeSaveQueue(save,Mock(),directory,max_pending=2)
            writer.submit(0,[{'id':0,'image':np.zeros((3,4,3),np.uint8)}],True)
            self.assertTrue(started.wait(3))
            self.assertTrue(writer.accepting)
            writer.submit(1,[{'id':1}],False)
            self.assertFalse(writer.accepting)
            self.assertEqual(saved,[0])
            self.assertTrue((Path(directory)/'episode_000000.pkl').is_file())
            release.set();writer.join(3)
            self.assertEqual(saved,[0,1])
            self.assertEqual(priorities,[10,10])
            self.assertEqual(os.getpriority(os.PRIO_PROCESS,threading.get_native_id()),main_priority)
            self.assertEqual(writer.snapshot()['pending'],[])
            self.assertEqual(list(Path(directory).glob('*.pkl')),[])

    def test_failure_retains_raw_and_does_not_append_more_to_partial_dataset(self):
        with tempfile.TemporaryDirectory() as directory:
            logger=Mock();save=Mock(side_effect=RuntimeError('mock save error'))
            writer=EpisodeSaveQueue(save,logger,directory)
            writer.submit(0,[{'id':0}],True)
            writer.submit(1,[{'id':1}],False)
            writer.join(3)
            self.assertEqual(save.call_count,1)
            self.assertFalse(writer.accepting)
            self.assertEqual(len(writer.snapshot()['failed']),2)
            for index in [0,1]:
                with (Path(directory)/f'episode_{index:06d}.pkl').open('rb') as stream:
                    self.assertEqual(pickle.load(stream)['steps'],[{'id':index}])

    def test_save_ack_of_previous_episode_does_not_stop_current_recording(self):
        progress=Progress()
        progress.feed('Recording episode 0...')
        progress.feed('Episode 0 finished (success, 10 steps). Saving...')
        progress.feed('Recording episode 1...')
        self.assertTrue(progress.recording)
        self.assertTrue(progress.saving)
        progress.feed('Saved success LeRobot episode 0 (10 steps).')
        self.assertTrue(progress.recording)
        self.assertEqual(progress.episode,1)
        self.assertFalse(progress.saving)
        self.assertEqual(progress.total,1)

    def test_camera_size_is_numeric_but_rgb_shapes_still_checked(self):
        install()
        from lerobot.datasets.compute_stats import _validate_stat_value
        _validate_stat_value(np.array([1280,720]),'min','observation.camera_image_size.wrist_left')
        with self.assertRaises(ValueError):
            _validate_stat_value(np.zeros(3),'min','observation.camera_image_size.wrist_left')
        with self.assertRaises(ValueError):
            _validate_stat_value(np.zeros(2),'min','observation.images.wrist_left')
        with self.assertRaises(ValueError):
            _validate_stat_value(np.zeros(2),'count','observation.camera_image_size.wrist_left')

    def test_repair_rebuilds_all_episode_stats_and_keeps_backup(self):
        import pyarrow as pa
        import pyarrow.parquet as pq
        from repair_stats import repair_if_needed
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)/'lerobot';(root/'meta/episodes').mkdir(parents=True);(root/'data').mkdir()
            (root/'meta/info.json').write_text(json.dumps(dict(total_episodes=2,total_frames=3)))
            def stats(count,value):
                return {key:([count] if key=='count' else [value]) for key in ['count','min','max','mean','std']}
            rows=[{'episode_index':0,'length':1,**{'stats/action/'+k:v for k,v in stats(1,1).items()}},
                  {'episode_index':1,'length':2,**{'stats/action/'+k:v for k,v in stats(2,2).items()}}]
            pq.write_table(pa.Table.from_pylist(rows),root/'meta/episodes/episodes.parquet')
            pq.write_table(pa.table({'episode_index':[0,1,1]}),root/'data/data.parquet')
            old=json.dumps({'action':stats(1,1)});(root/'meta/stats.json').write_text(old)
            result=repair_if_needed(root,Path(directory)/'recovery',apply=False)
            self.assertTrue(result['needed']);self.assertFalse(result['applied'])
            self.assertEqual((root/'meta/stats.json').read_text(),old)
            result=repair_if_needed(root,Path(directory)/'recovery',apply=True)
            self.assertTrue(result['applied'])
            updated=json.loads((root/'meta/stats.json').read_text())
            self.assertEqual(updated['action']['count'],[3])
            self.assertEqual((Path(directory)/'recovery/stats.before.json').read_text(),old)


if __name__=='__main__':unittest.main()
