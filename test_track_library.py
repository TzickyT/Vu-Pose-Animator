import unittest
import copy
from unittest.mock import patch
import test_timeline_fixed as harness
from track_library import bundle,stage,install,toggle
import pose_animator as m

class TrackTests(unittest.TestCase):
    def setUp(self):
        c=harness.TimelineTests();c.setUp();self.addCleanup(c.doCleanups);self.a=c.a

    def test_hold_first_key_and_resume_without_deleting(self):
        a=self.a;a.keyframes={'4':{'0.2':[0,0,10],'1.0':[0,0,80]},'3':{'0.0':[0,0,0],'1.0':[50,0,0]}}
        original=copy.deepcopy(a.keyframes);toggle(a,4);a._seek(1)
        self.assertEqual(a.bone_map()[4].rotation,[0,0,10]);self.assertEqual(a.bone_map()[3].rotation,[50,0,0])
        self.assertEqual(a.keyframes,original);toggle(a,4);a._seek(1)
        self.assertEqual(a.bone_map()[4].rotation,[0,0,80])

    def test_group_hold_saved_and_undoable(self):
        a=self.a;a.keyframes={'4':{'0.0':[0,0,10],'1.0':[0,0,80]}};a.add_group_character();toggle(a,4)
        a.undo_timeline();self.assertFalse(a.disabled_tracks);a.redo_timeline();self.assertIn('4',a.disabled_tracks)
        d=m.validate_project(a.project_data());a._apply_project_document(d)
        self.assertIn('4',a.disabled_tracks);a.switch_group_character(0);self.assertFalse(a.disabled_tracks)

    def test_portable_rows_replace_only_matching_tracks_and_undo(self):
        a=self.a;a.keyframes={'4':{'0.0':[0,0,10],'2.0':[0,0,80]}};a.disabled_tracks={'4'}
        data=bundle(a,{4})
        with patch.object(a,'_confirm_replace_project',return_value=True):a.new_project()
        a.keyframes={'3':{'0.0':[20,0,0]}}
        prepared=stage(a,data);install(a,prepared)
        self.assertEqual(a.keyframes['3'],{'0.0':[20,0,0]});self.assertIn('2.0',a.keyframes['4']);self.assertIn('4',a.disabled_tracks)
        a.undo_timeline();self.assertNotIn('4',a.keyframes);self.assertFalse(a.disabled_tracks)

    def test_bad_import_is_rejected_before_changes(self):
        a=self.a;data=bundle(a,{4});before=a.project_data()
        data['rows'][0]['name']='MissingBone'
        with self.assertRaises(ValueError):stage(a,data)
        self.assertEqual(before,a.project_data())

    def test_position_hold_and_library(self):
        a=self.a;a.root_keyframes={'0.0':[0,0,0],'1.0':[25,30,40]};toggle(a,None);a._seek(1)
        self.assertEqual(a.avatar_offset,[0,0,0]);data=bundle(a,{None})
        self.assertEqual(data['rows'][0]['kind'],'position');self.assertFalse(data['rows'][0]['animate'])

if __name__=='__main__':unittest.main()
