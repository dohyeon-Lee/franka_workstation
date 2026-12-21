from pathlib import Path
import sys
import unittest

import numpy as np
from PIL import Image

SRC=Path(__file__).resolve().parents[1];sys.path.insert(0,str(SRC))
from overlay import EefOverlay


class OverlayTests(unittest.TestCase):
    def setUp(self):
        root=SRC.parents[1]
        self.overlay=EefOverlay({'camera':'side_view_1_left','eval_config':str(root/'cam_cali/eval/config.yaml')})
        self.overlay.offset=[0.,0.,.15]
        g=np.eye(4);g[2,3]=1.
        self.packet={'T_base_ee':g.tolist(),'cameras':{'side_view_1_left':{
            'valid':True,'image_size':[640,480],'K':[[500.,0.,320.],[0.,500.,240.],[0.,0.,1.]],
            'T_base_camera':np.eye(4).tolist()}}}

    def test_uses_same_projection_as_eval_and_tcp_offset(self):
        projected=self.overlay.projection(self.packet,[640,480])
        self.assertEqual(projected['status'],'inside')
        np.testing.assert_allclose(projected['uv'],[320.,240.])
        self.assertAlmostEqual(projected['camera_z_m'],1.15)

    def test_offset_rotates_with_eef_instead_of_adding_to_base_z(self):
        g=np.eye(4);g[:3,:3]=[[0,0,1],[0,1,0],[-1,0,0]];g[2,3]=1.
        self.packet['T_base_ee']=g.tolist()
        projected=self.overlay.projection(self.packet,[640,480])
        np.testing.assert_allclose(projected['uv'],[395.,240.])

    def test_overlay_scales_to_preview_and_does_not_touch_source_frame(self):
        original=Image.new('RGB',(640,480),'black');preview=original.copy();preview.thumbnail((320,240))
        before=original.tobytes()
        self.overlay.draw(preview,self.packet,[640,480])
        self.assertEqual(original.tobytes(),before)
        self.assertEqual(preview.getpixel((160,120)),(255,224,102))

    def test_missing_packet_or_wrong_resolution_does_not_guess_marker(self):
        with self.assertRaises(ValueError):self.overlay.projection(None,[640,480])
        with self.assertRaises(ValueError):self.overlay.projection(self.packet,[1280,720])

    def test_behind_or_offscreen_points_are_not_shown_as_inside(self):
        self.packet['T_base_ee'][2][3]=-1.
        self.assertEqual(self.overlay.projection(self.packet,[640,480])['status'],'behind')
        self.packet['T_base_ee'][2][3]=1.;self.packet['T_base_ee'][0][3]=10.
        self.assertEqual(self.overlay.projection(self.packet,[640,480])['status'],'outside')


if __name__=='__main__':unittest.main()
