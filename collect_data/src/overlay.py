"""Preview-only TCP overlay using the existing calibration eval geometry."""
from functools import lru_cache
from pathlib import Path
import sys

import numpy as np
import yaml


@lru_cache(maxsize=1)
def geometry():
    root=Path(__file__).resolve().parents[2]
    sys.path.insert(0,str(root/'cam_cali'))
    sys.path.insert(0,str(root/'droid'))
    from eval.src.projection import point_projection,edge_indicator
    from droid.camera_utils.recording_metadata import validate_camera
    return point_projection,edge_indicator,validate_camera


class EefOverlay:
    def __init__(self,config):
        self.camera=config['camera']
        self.path=Path(config['eval_config'])
        view=yaml.safe_load(self.path.read_text())['view']
        self.offset=view['tcp_offset_m']
        self.verified=view.get('tcp_offset_verified',False)
        if self.offset is not None and (np.asarray(self.offset).shape!=(3,) or not np.isfinite(self.offset).all()):
            raise ValueError('Eval TCP offset must be three finite values or null')
        self.label='EEF' if self.offset is None else ('TCP' if self.verified else 'TCP (model)')
        self.project,self.edge,self.validate=geometry()

    def describe(self):
        return {'camera':self.camera,'eval_config':str(self.path),'tcp_offset_m':self.offset,
                'tcp_offset_verified':self.verified,'purpose':'preview only; no recorded image or control changes'}

    def projection(self,packet,native_size):
        if packet is None:
            raise ValueError('Waiting for matching calibration data')
        item=packet['cameras'][self.camera]
        self.validate(item,native_size,wrist=False)
        g=np.asarray(packet['T_base_ee'],float)
        if g.shape!=(4,4) or not np.isfinite(g).all():
            raise ValueError('Missing end-effector pose')
        local=np.zeros(3) if self.offset is None else np.asarray(self.offset,float)
        point=(g@np.r_[local,1.])[:3]
        return self.project(point,np.asarray(item['T_base_camera'],float),np.asarray(item['K'],float),native_size)

    def draw(self,image,packet,native_size):
        from PIL import ImageDraw
        result=self.projection(packet,native_size)
        if result['uv'] is None:
            return self.label+' - Behind camera'
        uv=np.asarray(result['uv'])*np.asarray(image.size)/native_size
        draw=ImageDraw.Draw(image)
        if result['status']=='inside':
            x,y=uv;radius=10
            for color,width in [('#101820',5),('#ffe066',2)]:
                draw.line((x-radius,y,x+radius,y),fill=color,width=width)
                draw.line((x,y-radius,x,y+radius),fill=color,width=width)
            draw.ellipse((x-3,y-3,x+3,y+3),fill='#ffe066')
        else:
            point=self.edge(uv,image.size,margin=16)
            if point is not None:
                direction=uv-np.array(image.size)/2;direction/=np.linalg.norm(direction)
                start=point-direction*22
                draw.line([tuple(start),tuple(point)],fill='#101820',width=6)
                draw.line([tuple(start),tuple(point)],fill='#ffe066',width=3)
                a=point-direction*9+np.array([-direction[1],direction[0]])*5
                b=point-direction*9-np.array([-direction[1],direction[0]])*5
                draw.polygon([tuple(point),tuple(a),tuple(b)],fill='#ffe066')
        return self.label+(' - Yellow cross' if result['status']=='inside' else ' - Off-screen direction')
