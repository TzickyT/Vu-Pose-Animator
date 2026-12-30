import copy
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock
from PIL import Image
from pose_animator import Bone,quat_from_euler,rig_pose_positions,parse_iaf,editor_rotation
from avatar_rig import make_bones
from mirror_pose import whole_pose
from photo_multiview_ui import make_photo_app
from pose_photo_to_iaf import write_iaf
from photo_session import save_session,load_session

class PhotoMirrorTests(unittest.TestCase):
    def setUp(self):
        self.bones=make_bones(Bone);self.r={b.id:[0,0,0] for b in self.bones}
        self.r.update({1:[10,20,-15],3:[45,10,20],4:[0,30,0],26:[20,40,10],27:[0,0,70],15:[5,15,0]})

    def test_twice_restores_pose_without_mutating_source(self):
        original=copy.deepcopy(self.r);result=whole_pose(self.bones,whole_pose(self.bones,self.r))
        self.assertEqual(self.r,original)
        for bid in result:
            a,b=quat_from_euler(*self.r[bid]),quat_from_euler(*result[bid])
            self.assertAlmostEqual(abs(sum(x*y for x,y in zip(a,b))),1,places=6)

    def test_leg_motion_changes_sides(self):
        rest={b.id:[0,0,0] for b in self.bones};r=copy.deepcopy(rest);r[3]=[50,20,10]
        mirrored=whole_pose(self.bones,r)
        self.assertTrue(any(abs(v)>1 for v in mirrored[9]))
        self.assertTrue(all(abs(v)<1e-8 for v in mirrored[3]))
        a,b=rig_pose_positions(self.bones,r),rig_pose_positions(self.bones,mirrored)
        for got,want in zip(b[10],[-a[4][0],a[4][1],a[4][2]]):self.assertAlmostEqual(got,want,delta=2)

    def test_output_toggle_and_export_match(self):
        class Base:pass
        a=object.__new__(make_photo_app(Base));a.bones=self.bones;a.rotations=self.r;a.mirror_output=Mock()
        a.mirror_output.get.return_value=False;self.assertEqual(a.output_rotations(),self.r)
        a.mirror_output.get.return_value=True;out=a.output_rotations()
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'mirror.iaf';write_iaf(path,self.bones,out);_,tracks=parse_iaf(path)
            for bid,frames in tracks.items():
                q1=quat_from_euler(*out[bid]);q2=quat_from_euler(*editor_rotation(bid,frames[0]['quaternion']))
                self.assertAlmostEqual(abs(sum(x*y for x,y in zip(q1,q2))),1,places=6)
        a.mirror_output.get.return_value=False;self.assertEqual(a.output_rotations(),self.r)

    def test_photo_set_remembers_mirror_toggle(self):
        with tempfile.TemporaryDirectory() as d:
            d=Path(d);im=d/'p.png';Image.new('RGB',(10,10)).save(im)
            path=d/'s.json';save_session(path,[dict(path=str(im),width=10,height=10,name='Front',points=None)],'Single photo',False,False,True)
            self.assertTrue(load_session(path)['mirror_output'])

if __name__=='__main__':unittest.main()
