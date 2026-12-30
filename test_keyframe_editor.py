import unittest
import test_timeline_fixed as harness
from keyframe_editor import edit_key

class EditorTests(unittest.TestCase):
    def setUp(self):
        self.case=harness.TimelineTests();self.case.setUp();self.addCleanup(self.case.doCleanups);self.a=self.case.a

    def test_save_replace_delete_only_current_bone_and_undo(self):
        a=self.a;a.select_bone(3);a.bone_map()[3].rotation=[10,20,30]
        a.keyframes={'4':{'0.0':[0,0,15]}}
        edit_key(a,3,'add',0);self.assertEqual(a.keyframes['3']['0.0'],[10,20,30])
        a.bone_map()[3].rotation=[40,0,0];edit_key(a,3,'add',0)
        self.assertEqual(a.keyframes['3']['0.0'],[40,0,0])
        edit_key(a,3,'delete',0);self.assertFalse(a.keyframes['3'])
        self.assertEqual(a.keyframes['4'],{'0.0':[0,0,15]})
        a.undo_timeline();self.assertEqual(a.keyframes['3']['0.0'],[40,0,0])

    def test_move_collision_and_undo(self):
        a=self.a;a.keyframes={'3':{'0.0':[10,0,0],'1.0':[20,0,0]}}
        with self.assertRaises(ValueError):edit_key(a,3,'move',0,1)
        self.assertFalse(a.timeline_undo)
        edit_key(a,3,'move',0,.5);self.assertNotIn('0.0',a.keyframes['3'])
        self.assertEqual(a.keyframes['3']['0.5'],[10,0,0])
        a.undo_timeline();self.assertIn('0.0',a.keyframes['3'])

    def test_pelvis_bone_and_position_are_independent(self):
        a=self.a;a.avatar_offset=[1,2,3]
        edit_key(a,1,'add',0);self.assertFalse(a.root_keyframes)
        edit_key(a,None,'add',0);self.assertEqual(a.root_keyframes['0.0'],[1,2,3])
        edit_key(a,1,'delete',0);self.assertTrue(a.root_keyframes)

    def test_group_isolation_and_project_persistence(self):
        a=self.a;a.add_group_character();edit_key(a,3,'add',.25)
        self.assertFalse(a.group_characters[0]['keyframes'])
        d=a.project_data();a._apply_project_document(d)
        self.assertIn('0.25',a.keyframes['3'])
        a.switch_group_character(0);self.assertFalse(a.keyframes)

    def test_invalid_times_and_missing_key_do_not_make_history(self):
        for value in (-1,3,float('nan'),float('inf')):
            with self.assertRaises(ValueError):edit_key(self.a,3,'add',value)
        with self.assertRaises(ValueError):edit_key(self.a,3,'delete',0)
        self.assertFalse(self.a.timeline_undo)

if __name__=='__main__':unittest.main()
