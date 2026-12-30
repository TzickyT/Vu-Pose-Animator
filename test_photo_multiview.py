import unittest
import tempfile
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from photo_multiview import camera_rows,reconstruct,CORE
from photo_fit import retarget_points,unit,sub,fit_pose
from pose_animator import (Bone,rig_pose_positions,parse_iaf,editor_rotation)
from avatar_rig import make_bones
from pose_photo_to_iaf import write_iaf

class MultiViewTests(unittest.TestCase):
    def setUp(self):
        self.points=np.random.default_rng(38).normal(size=(33,3))*.13
        self.points[:,2]*=2

    def view(self,yaw=0,elevation=0,scale=1,center=(.7,-.5),mirrored=False):
        p=self.points@camera_rows(yaw,elevation).T*scale+center
        return dict(name=str(yaw),yaw=yaw,elevation=elevation,roll=0,width=1400,height=1000,mirrored=mirrored,
                    points=[dict(x=1-x/1.4 if mirrored else x/1.4,y=-y,z=0,visibility=1) for x,y in p])

    def test_front_and_side_recover_depth_and_different_zoom(self):
        result=reconstruct([self.view(),self.view(90,scale=.7)])
        got=np.array(result['points']);got-=got.mean(0)
        expected=self.points-self.points.mean(0)
        self.assertLess(np.max(np.abs(got-expected)),1e-5)
        self.assertLess(max(result['errors']),1e-6)

    def test_top_back_and_mirror(self):
        result=reconstruct([self.view(),self.view(90,scale=1.5,mirrored=True),self.view(180),self.view(0,90,scale=.8)])
        got=np.array(result['points']);got-=got.mean(0)
        self.assertLess(np.max(np.abs(got-(self.points-self.points.mean(0)))),1e-5)

    def test_front_back_not_enough(self):
        with self.assertRaisesRegex(ValueError,'Insufficient'):reconstruct([self.view(),self.view(180)])

    def test_hidden_core_joint_requires_another_view(self):
        a,b=self.view(),self.view(90);b['points'][15]['excluded']=True
        with self.assertRaisesRegex(ValueError,'left wrist'):reconstruct([a,b])

    def test_disagreement_is_reported(self):
        a,b,c=self.view(),self.view(90),self.view(180)
        c['points'][15]['y']+=.2
        result=reconstruct([a,b,c]);self.assertGreater(max(result['errors']),.01)

    def test_calibrated_perspective(self):
        pts=self.points+[0,0,3]
        views=[]
        for t in (0,-1):
            p=np.array([[900,0,700,900*t],[0,900,500,0],[0,0,1,0]],float)
            q=np.c_[pts,np.ones(33)]@p.T;q=q[:,:2]/q[:,2,None]
            views.append(dict(width=1400,height=1000,projection=p.tolist(),points=[dict(x=x/1400,y=y/1000,z=0) for x,y in q]))
        result=reconstruct(views)
        self.assertLess(np.max(np.abs(np.array(result['points'])-pts)),1e-8)
        self.assertLess(max(result['errors']),1e-10)

    def test_retarget_preserves_reclined_limb_directions_and_export(self):
        bones=make_bones(Bone);rot={b.id:[0,0,0] for b in bones}
        rot.update({1:[55,10,-25],26:[35,60,30],27:[10,80,40],57:[-20,45,15],58:[30,10,70],3:[40,70,20],4:[10,0,85],9:[-30,55,25],10:[15,0,100]})
        pos=rig_pose_positions(bones,rot)
        mapping={11:26,12:57,13:27,14:58,15:28,16:59,23:3,24:9,25:4,26:10,27:5,28:11}
        points=[[0,0,0] for _ in range(33)]
        for j,b in mapping.items():points[j]=pos[b]
        fitted=retarget_points(bones,points,False);actual=rig_pose_positions(bones,fitted)
        for a,b in ((26,27),(27,28),(57,58),(58,59),(3,4),(4,5),(9,10),(10,11)):
            self.assertLess(np.linalg.norm(np.array(unit(sub(actual[b],actual[a])))-unit(sub(pos[b],pos[a]))),1e-7)
        with tempfile.TemporaryDirectory() as d:
            path=Path(d)/'pose.iaf';write_iaf(path,bones,fitted)
            _,tracks=parse_iaf(path)
            recovered={bid:editor_rotation(bid,frames[0]['quaternion']) for bid,frames in tracks.items()}
            loaded=rig_pose_positions(bones,recovered)
            self.assertLess(max(np.linalg.norm(np.array(loaded[b])-actual[b]) for b in loaded),1e-7)

    def test_single_photo_aspect_ratio_is_applied(self):
        points=[SimpleNamespace(x=float(x+.5),y=float(.5-z),z=float(-y)) for x,y,z in self.points]
        bones=make_bones(Bone)
        r=fit_pose(bones,points,aspect=2,include_head_feet=False)
        pos=rig_pose_positions(bones,r)
        expected=unit([2*(points[13].x-points[11].x),-2*(points[13].z-points[11].z),-(points[13].y-points[11].y)])
        self.assertLess(np.linalg.norm(np.array(unit(sub(pos[27],pos[26])))-expected),1e-7)

    def test_floor_offset_survives_export(self):
        bones=make_bones(Bone);rot={b.id:[0,0,0] for b in bones};rot[1]=[45,0,0]
        pos=rig_pose_positions(bones,rot);offset=[0,0,-650-min(pos[i][2] for i in (5,6,7,11,12,13))]
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'floor.iaf';write_iaf(p,bones,rot,offset);_,tracks=parse_iaf(p)
            from imvu_bind import PELVIS_TRANSLATION
            self.assertAlmostEqual(tracks[1][0]['translation'][2],PELVIS_TRANSLATION[2]+offset[2])

    def test_photo_set_roundtrip_and_validation(self):
        from PIL import Image
        from photo_session import save_session,load_session
        import json
        with tempfile.TemporaryDirectory() as d:
            d=Path(d);image=d/'photo.png';Image.new('RGB',(1400,1000)).save(image)
            v=self.view();v['path']=str(image);v['world']=None;v['points'][15]['excluded']=True
            path=d/'set.json';save_session(path,[v],'Multiple views',False)
            raw=json.loads(path.read_text());self.assertEqual(raw['views'][0]['path'],'photo.png')
            loaded=load_session(path)
            self.assertEqual(loaded['views'][0]['path'],str(image.resolve()))
            self.assertTrue(loaded['views'][0]['points'][15]['excluded'])
            raw['views'][0]['width']=100;path.write_text(json.dumps(raw))
            with self.assertRaisesRegex(ValueError,'size changed'):load_session(path)

    def test_ui_changes_invalidate_shared_pose(self):
        from photo_multiview_ui import make_photo_app
        from unittest.mock import Mock
        class Base:pass
        app=object.__new__(make_photo_app(Base));app.ready=True;app.mode=Mock();app.mode.get.return_value='Multiple views'
        app.shared={'points':[]};app.shared_rotations={};app.rotations={};app.notice=Mock()
        app.invalidate()
        self.assertIsNone(app.shared);self.assertIsNone(app.rotations);self.assertIsNone(app.shared_rotations)

if __name__=='__main__':unittest.main()
