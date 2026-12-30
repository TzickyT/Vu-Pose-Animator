import unittest
import test_timeline_fixed as harness
import pose_animator as m
from mirror_pose import partner,mirrored
from keyframe_editor import edit_key

class MirrorTests(unittest.TestCase):
    def setUp(self):
        c=harness.TimelineTests();c.setUp();self.addCleanup(c.doCleanups);self.a=c.a

    def test_pairing_and_roundtrip_rotation(self):
        a=self.a
        for source,target in ((2,8),(3,9),(4,10),(5,11),(6,12),(24,55),(25,56),(26,57),(27,58),(28,59),(29,60),(36,67)):
            self.assertEqual(partner(a.bones,source),target)
            _,rotation=mirrored(a,source,[17,-28,39]);_,back=mirrored(a,target,rotation)
            for x,y in zip(m.quat_from_euler(*back),m.quat_from_euler(17,-28,39)):self.assertAlmostEqual(x,y,places=6)
        self.assertIsNone(partner(a.bones,1))

    def test_live_edit_and_paired_undo_restores_asymmetric_original(self):
        a=self.a;a.select_bone(3);a.bone_map()[9].rotation=[12,7,3];a.mirror_limbs.set(True)
        a._begin_bone_edit();a.rotation_vars[0].set(40);a._rotation_changed();a._end_bone_edit()
        pair=list(a.bone_map()[9].rotation);self.assertNotEqual(pair,[12,7,3])
        a.undo_selected_bone();self.assertEqual(a.bone_map()[9].rotation,[12,7,3])
        a.redo_selected_bone();self.assertEqual(a.bone_map()[9].rotation,pair)

    def test_paired_keys_and_timeline_undo(self):
        a=self.a;a.mirror_limbs.set(True);a.select_bone(4);a.bone_map()[4].rotation=[0,0,35]
        edit_key(a,4,'add',0);self.assertIn('0.0',a.keyframes['10'])
        edit_key(a,4,'move',0,.5);self.assertIn('0.5',a.keyframes['10'])
        edit_key(a,4,'delete',.5);self.assertFalse(a.keyframes['4']);self.assertFalse(a.keyframes['10'])
        a.undo_timeline();self.assertIn('0.5',a.keyframes['4']);self.assertIn('0.5',a.keyframes['10'])

    def test_knee_displacement_mirrors_in_avatar_space(self):
        a=self.a
        for b in a.bones:b.rotation=[0,0,0]
        before=a.world_positions();a.bone_map()[4].rotation=[0,0,40]
        target,rotation=mirrored(a,4,[0,0,40]);a.bone_map()[target].rotation=rotation
        after=a.world_positions()
        left=[after[5][i]-before[5][i] for i in range(3)]
        right=[after[11][i]-before[11][i] for i in range(3)]
        for i,sign in enumerate((-1,1,1)):self.assertAlmostEqual(left[i]*sign,right[i],delta=1.0)

if __name__=='__main__':unittest.main()
