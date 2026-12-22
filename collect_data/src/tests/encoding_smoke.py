"""Explicit offline test of the real collector methods and two video encoders.

No ROS Node, camera driver, robot interface or network upload is instantiated.
Run manually; not part of the fast unit suite.
"""
import argparse
import ast
import faulthandler
import json
import multiprocessing
from pathlib import Path
import sys
import threading
import time
from typing import List
from types import SimpleNamespace

import numpy as np

SRC=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(SRC))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--uncalibrated', action='store_true')
    parser.add_argument('--root',required=True,type=Path)
    parser.add_argument('--method',choices=['spawn','fork'],default='spawn')
    parser.add_argument('--real-images',type=Path)
    parser.add_argument('--frames',type=int,default=12)
    args=parser.parse_args()
    multiprocessing.set_start_method(args.method,force=True)
    from main import load_config,collector_source_bytes
    cfg=load_config(SRC.parent/'config.yaml')
    tree=ast.parse(collector_source_bytes(cfg))
    source=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='LeRobotDatasetCollectorNode')
    names={'_matched_camera_metadata','_save_lerobot_episode','_create_lerobot_dataset','_repo_id','_get_camera_topics',
           '_camera_key_from_topic','_camera_feature_schema','_camera_frame_fields',
           '_state_vector','_state_names','_image_for_lerobot'}
    methods=[n for n in source.body if isinstance(n,ast.FunctionDef) and n.name in names]
    helper=next(n for n in tree.body if isinstance(n,ast.FunctionDef) and n.name=='_image_to_rgb')
    cls=ast.ClassDef(name='OfflineCollector',bases=[],keywords=[],body=methods,decorator_list=[])
    from copy import deepcopy
    sys.path.insert(0,str(SRC.parents[1]/'droid'))
    from droid.camera_utils.recording_metadata import image_intrinsics, validate_camera
    scope={'np':np,'deepcopy':deepcopy,'validate_camera':validate_camera,'image_intrinsics':image_intrinsics,'Path':Path,'json':json,'List':List}
    exec(compile(ast.fix_missing_locations(ast.Module(body=[helper,cls],type_ignores=[])),
                 '<original collector methods>','exec'),scope)
    collector=scope['OfflineCollector']()
    parameters={'max_camera_age_sec':1.,'fps':15.,'robot':'franka','use_lerobot_videos':True,
                'lerobot_repo_id':'local/offline_encoding_smoke','language_instruction':'offline test',
                'camera_topics':['/droid_ros/camera/wrist_left/image_raw/compressed',
                                 '/droid_ros/camera/side_view_1_left/image_raw/compressed']}
    collector.get_parameter=lambda name:SimpleNamespace(value=parameters[name],
        get_parameter_value=lambda:SimpleNamespace(string_array_value=parameters[name]))
    collector.record_camera_metadata=True
    collector.record_camera_extrinsics=not args.uncalibrated
    collector.state_keys=['joint_positions','joint_velocities','cartesian_position','gripper_position']
    collector.lerobot_dataset=None;collector.lerobot_root=args.root/'lerobot'
    keys=['wrist_left','side_view_1_left']
    steps=[]
    from PIL import Image
    for i in range(args.frames):
        images={}
        for j,key in enumerate(keys):
            if args.real_images is not None:
                path=args.real_images/('observation.images.'+key)/'episode-000000'/('frame-%06d.png'%i)
                images[key]=np.asarray(Image.open(path).convert('RGB'))[...,::-1].copy()
            else:
                images[key]=np.full((96,128,3),[20+i*5,50+j*20,90],dtype=np.uint8)
        metadata={}
        for key,image in images.items():
            h,w=image.shape[:2];camera={'K':[[500.,0.,w/2],[0.,500.,h/2],[0.,0.,1.]],
                'T_base_camera':np.eye(4).tolist(),'T_ee_camera':np.eye(4).tolist(),
                'image_size':[w,h],'valid':True,'serial':key}
            if args.uncalibrated:
                camera.pop('T_base_camera')
                camera.pop('T_ee_camera')
                camera.update(valid=False,errors=['Missing extrinsics'])
            metadata[key]=camera
        stamp=1000000000+i*66666667
        collector.latest=SimpleNamespace(images=images,image_stamps_ns=dict.fromkeys(keys,stamp))
        collector.camera_metadata_packets={stamp:{'cameras':metadata}}
        collector.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=stamp))
        metadata=collector._matched_camera_metadata()
        steps.append({'timestamp':1.+i/15.,'action':[0.]*8,
            'states':{'joint_positions':[0.]*8,'joint_velocities':[0.]*8,
                      'cartesian_position':[0.]*7,'gripper_position':[0.]},
            'images':images,'image_encodings':{key:'bgr8' for key in keys},'camera_metadata':metadata})
    from outcome_storage import recording_step
    for step in steps:
        for values in step['states'].values():
            values[-1] = -0.062500015
    steps = [recording_step(step) for step in steps]
    errors=[];started=time.monotonic()
    def save():
        try:collector._save_lerobot_episode(steps,True)
        except BaseException as exc:errors.append(exc)
    # Match the real saving path: a background thread in a multithreaded
    # process, not a top-level single-threaded encoder invocation.
    faulthandler.dump_traceback_later(45,repeat=True)
    thread=threading.Thread(target=save)
    thread.start();thread.join()
    faulthandler.cancel_dump_traceback_later()
    if errors:raise errors[0]
    collector.lerobot_dataset.finalize()
    root=collector.lerobot_root;info=json.loads((root/'meta/info.json').read_text())
    videos=list((root/'videos').rglob('*.mp4'))
    assert info['total_episodes']==1 and info['total_frames']==args.frames,info
    assert len(videos)==2,videos
    assert (root/'meta/camera_calibration/episode_000000.json').is_file()
    sidecar=json.loads((root/'meta/camera_calibration/episode_000000.json').read_text())
    if args.uncalibrated:
        assert sidecar['calibration_status']=='uncalibrated' and sidecar['extrinsics'] is None
        assert not any('extrinsics' in key for key in info['features'])
        for item in sidecar['first_frame'].values():
            assert item['camera']['valid'] is False and 'T_base_camera' not in item['camera']
    else:
        assert 'observation.camera_extrinsics_ee.wrist_left' in info['features']
    import pyarrow.parquet as pq
    table=pq.read_table(next((root/'data').rglob('*.parquet')))
    assert np.all(np.asarray(table['observation.state'].to_pylist())[:, [7, 15, 22, 23]] == 0)
    for key in collector.state_keys:
        assert np.all(np.asarray(table['observation.' + key].to_pylist()).reshape(args.frames, -1)[:, -1] == 0)
    for field in ['action','observation.joint_positions','observation.camera_intrinsics.wrist_left',
                  'observation.camera_stamp_ns.side_view_1_left']:
        assert len(table[field])==args.frames
    import av
    video_reports=[]
    for path in videos:
        with av.open(str(path)) as stream:
            video=stream.streams.video[0]
            decoded=sum(1 for _ in stream.decode(video=0))
            assert decoded==args.frames,decoded
            assert video.codec_context.name in ['av1','libdav1d']
            video_reports.append({'path':str(path.relative_to(root)),'frames':decoded,
                'codec':video.codec_context.name,'width':video.width,'height':video.height,
                'fps':str(video.average_rate)})
    report={'method':args.method,'elapsed_s':time.monotonic()-started,'frames':args.frames,
            'fps':info['fps'],'videos':video_reports,'features':list(info['features']),
            'real_source_frames':args.real_images is not None,'robot_connections':False}
    (args.root/'result.json').write_text(json.dumps(report,indent=2)+'\n')
    print('OFFLINE_RESULT='+json.dumps(report),flush=True)


if __name__=='__main__':main()
