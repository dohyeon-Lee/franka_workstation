"""Offline upload/export checks. No Hub requests or robot connections."""
import json
import io
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
from contextlib import contextmanager,redirect_stdout
from unittest.mock import Mock, patch

sys.path.insert(0,str(Path(__file__).resolve().parent))
from export_dataset import export_success, selection
from uploader import private_repo
from progress import observe_upload
import uploader as sender


class Meter:
    def __init__(self):self.done=0;self.total=1;self.fractions=[]
    def set_total(self,total):self.total=total
    def advance(self,amount=1,detail=''):self.done+=amount
    def partial(self,value,detail):self.fractions.append(value)
    def note(self,detail):pass


class UploadTests(unittest.TestCase):
    def test_upload_progress_counts_retries_once_and_skipped_content(self):
        from huggingface_hub import HfApi, _commit_api as commit
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'video.bin';path.write_bytes(b'1234567890')
            operation=commit.CommitOperationAdd('target/video.bin',path)
            api=HfApi(token=False);meter=Meter()
            @contextmanager
            def stream(path):
                with open(path,'rb') as handle:yield handle
            with patch.object(api,'_prepare_upload_folder_additions',return_value=[operation]),\
                    patch.object(commit,'tqdm_stream_file',stream),\
                    patch.object(commit,'post_lfs_batch_info',return_value=([dict(oid=operation.upload_info.sha256.hex(),actions=None)],[])):
                with observe_upload(api,folder,meter):
                    api._prepare_upload_folder_additions()
                    with operation.as_file(with_tqdm=True) as handle:
                        self.assertEqual(handle.read(4),b'1234')
                        self.assertEqual(meter.done,4)
                        handle.seek(0);handle.read(4)
                        self.assertEqual(meter.done,4)
                    commit.post_lfs_batch_info()
                    self.assertEqual(meter.done,10)
                self.assertEqual((meter.done,meter.total),(10,10))
            failed=Meter()
            with self.assertRaises(RuntimeError):
                with observe_upload(api,folder,failed):raise RuntimeError('simulated upload failure')
            self.assertEqual(failed.done,0)

    def test_public_repo_rejected(self):
        fake=Mock()
        fake.repo_info.return_value=SimpleNamespace(private=False)
        with self.assertRaises(ValueError):private_repo(fake,'user/repo')

    def test_no_implicit_upload(self):
        for names in ([], ['../private'], ['.trash'], ['x','x'], ['x','y']):
            with self.subTest(names=names), patch.object(sender, 'load_config') as read:
                with self.assertRaises(ValueError):
                    sender.run(SimpleNamespace(config='unused',names=names,auth_check=False))
                read.assert_not_called()

    def test_default_sends_success_and_full_selects_both_without_conversion(self):
        import pyarrow as pa
        import pyarrow.parquet as pq
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder);(root/'.cache').mkdir()
            for key,value in [('success',1.),('failure',0.)]:
                meta=root/'datasets/coffee'/key/'lerobot/meta';(meta/'episodes').mkdir(parents=True)
                (meta/'info.json').write_text(json.dumps(dict(total_episodes=1,total_frames=2)))
                pq.write_table(pa.Table.from_pylist([dict(episode_index=0,length=2,
                    **{'stats/success/min':[value],'stats/success/max':[value]})]),meta/'episodes/one.parquet')
            config=root/'config.yaml'
            config.write_text(json.dumps(dict(hf=dict(repo_id='user/repo',token='',path_in_repo='dataset_realworld'),
                transfer=dict(ignore_proxy=False,disable_xet=True))))
            for full in [False,True]:
                output=io.StringIO()
                with patch.object(sender,'PRIVATE_ROOT',root),redirect_stdout(output):
                    self.assertEqual(sender.run(SimpleNamespace(config=config,names=['coffee'],check=True,auth_check=False,full=full)),0)
                self.assertIn('coffee/success',output.getvalue())
                self.assertEqual('coffee/failure' in output.getvalue(),full)

    def test_success_export_preserves_actions_calibration_and_only_selected_video_frames(self):
        import numpy as np
        import pyarrow.parquet as pq
        import av
        sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src'))
        from stats_compat import install
        install()
        from lerobot.datasets.lerobot_dataset import LeRobotDataset
        features={
            'observation.state':dict(dtype='float32',shape=(2,)),
            'action':dict(dtype='float32',shape=(8,)),
            'success':dict(dtype='float32',shape=(1,)),
            'observation.images.external':dict(dtype='video',shape=(3,64,64),names=['channels','height','width']),
            'observation.camera_image_size.external':dict(dtype='float32',shape=(2,)),
            'observation.camera_intrinsics.external':dict(dtype='float32',shape=(3,3)),
            'observation.camera_extrinsics.external':dict(dtype='float32',shape=(4,4)),
        }
        with tempfile.TemporaryDirectory() as folder:
            source=Path(folder)/'source';output=Path(folder)/'export'
            root=source/'lerobot'
            dataset=LeRobotDataset.create(repo_id='local/send_test',root=root,fps=15,
                features=features,use_videos=True,image_writer_threads=1)
            for episode,success in enumerate([False,True]):
                for i in range(3):
                    action=np.array([episode,i,0,0,0,0,0,.5],dtype=np.float32)
                    dataset.add_frame({'observation.state':np.array([episode,i],dtype=np.float32),
                        'action':action,'success':np.array([float(success)],dtype=np.float32),
                        'observation.images.external':np.full((64,64,3),episode*100+i,dtype=np.uint8),
                        'observation.camera_image_size.external':np.array([64,64],dtype=np.float32),
                        'observation.camera_intrinsics.external':np.arange(9,dtype=np.float32).reshape(3,3),
                        'observation.camera_extrinsics.external':np.arange(16,dtype=np.float32).reshape(4,4),
                        'task':'test'})
                dataset.save_episode(parallel_encoding=False)
            dataset.finalize();dataset.stop_image_writer()
            side=root/'meta/camera_calibration';side.mkdir()
            for i in range(2):
                (side/f'episode_{i:06d}.json').write_text(json.dumps(dict(episode_index=i,marker='calibration'+str(i))))
            before=(root/'meta/info.json').read_bytes()
            self.assertEqual(selection(root)['selected'],[1])
            self.assertEqual(selection(root,full=True)['selected'],[0,1])
            meter=Meter()
            export_success(source,output,[1],progress=meter)
            self.assertEqual(meter.done,meter.total)
            self.assertTrue(meter.fractions)
            rows=[]
            for p in (output/'lerobot/data').rglob('*.parquet'):rows+=pq.read_table(p).to_pylist()
            self.assertEqual(len(rows),3)
            for i,row in enumerate(rows):
                self.assertEqual(row['episode_index'],0)
                self.assertEqual(row['action'],[1.,float(i),0.,0.,0.,0.,0.,.5])
                self.assertEqual(np.asarray(row['observation.camera_intrinsics.external']).reshape(-1).tolist(),list(range(9)))
                self.assertEqual(np.asarray(row['observation.camera_extrinsics.external']).reshape(-1).tolist(),list(range(16)))
                self.assertEqual(np.asarray(row['success']).reshape(-1).tolist(),[1.])
            for p in (output/'lerobot/videos').rglob('*.mp4'):
                with av.open(str(p)) as video:self.assertEqual(sum(1 for _ in video.decode(video=0)),3)
            doc=json.loads((output/'lerobot/meta/camera_calibration/episode_000000.json').read_text())
            self.assertEqual((doc['episode_index'],doc['source_episode_index'],doc['marker']),(0,1,'calibration1'))
            self.assertEqual(before,(root/'meta/info.json').read_bytes())


if __name__=='__main__':unittest.main()
