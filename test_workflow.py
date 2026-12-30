import unittest,copy,tempfile
from pathlib import Path
import test_timeline_fixed as harness
import pose_animator as m
from limb_ik import capture,solve,CHAINS,norm,sub
from multi_keys import change,copy_keys

class WorkflowTests(unittest.TestCase):
    def setUp(self):
        c=harness.TimelineTests();c.setUp();self.addCleanup(c.doCleanups);self.a=c.a

    def test_feet_stay_at_targets_when_pelvis_lowers(self):
        a=self.a;locks={name:capture(a.bones,a.avatar_offset,name,0) for name in ('Left foot','Right foot')}
        a.avatar_offset[2]-=35;self.assertEqual(solve(a.bones,a.avatar_offset,locks),[])
        positions=a.world_positions()
        for name,lock in locks.items():self.assertLess(norm(sub(positions[CHAINS[name][2]],lock['target'])),.01)

    def test_hand_target_and_unreachable_target(self):
        a=self.a;a.bone_map()[27].rotation=[0,45,0]
        lock=capture(a.bones,a.avatar_offset,'Left hand',0);a.avatar_offset[0]+=10
        solve(a.bones,a.avatar_offset,{'Left hand':lock})
        self.assertLess(norm(sub(a.world_positions()[29],lock['target'])),.01)
        lock['target']=[10000,10000,10000]
        self.assertEqual(solve(a.bones,a.avatar_offset,{'Left hand':lock}),['Left hand'])

    def test_locks_roundtrip_and_undo(self):
        a=self.a;a.toggle_limb_lock('Left foot');self.assertIn('Left foot',a.ik_locks)
        d=m.validate_project(a.project_data());a._apply_project_document(d);self.assertIn('Left foot',a.ik_locks)
        a.toggle_limb_lock('Left foot');a.undo_timeline();self.assertIn('Left foot',a.ik_locks)

    def test_export_holds_bone_and_root_without_mutating_keys(self):
        a=self.a;a.keyframes={'4':{'0.0':[0,0,10],'1.0':[0,0,70]}};a.root_keyframes={'0.0':[0,0,0],'1.0':[40,0,50]};a.disabled_tracks={'4','position'}
        before=copy.deepcopy((a.keyframes,a.root_keyframes))
        with tempfile.TemporaryDirectory() as folder:
            p=Path(folder)/'held.xaf';a._write_xaf(p);_,tracks=m.parse_animation(p)
            self.assertEqual(len(tracks['4']),1)
            self.assertTrue(all(f['translation']==tracks['1'][0]['translation'] for f in tracks['1']))
            p=Path(folder)/'held.iaf';a._write_iaf(p);_,tracks=m.parse_iaf(p)
            self.assertTrue(all(f['quaternion']==tracks[4][0]['quaternion'] for f in tracks[4]))
        self.assertEqual(before,(a.keyframes,a.root_keyframes))

    def test_ik_bake_preserves_tracks(self):
        a=self.a;a.duration=.1;a.root_keyframes={'0.0':[0,0,0],'0.1':[0,0,-30]}
        a.ik_locks={'Left foot':capture(a.bones,a.avatar_offset,'Left foot',0)}
        before=a._timeline_state();tracks,roots=a._baked_ik_tracks();self.assertEqual(len(tracks['3']),4)
        self.assertEqual(before,a._timeline_state())
        for t in roots:
            bones=copy.deepcopy(a.bones)
            for bone in bones:
                if str(bone.id) in tracks:bone.rotation=tracks[str(bone.id)][t]
            positions=m.rig_pose_positions(bones,root_offset=roots[t])
            self.assertLess(norm(sub(positions[5],a.ik_locks['Left foot']['target'])),.01)

    def test_ik_exports_xaf_and_iaf(self):
        a=self.a;a.duration=.1;a.duration_var.set(.1)
        a.root_keyframes={'0.0':[0,0,0],'0.1':[0,0,-25]}
        a.ik_locks={'Left foot':capture(a.bones,a.avatar_offset,'Left foot',0)}
        with tempfile.TemporaryDirectory() as folder:
            for extension,writer,parser in (('xaf',a._write_xaf,m.parse_animation),('iaf',a._write_iaf,m.parse_iaf)):
                path=Path(folder)/('locked.'+extension);writer(path);_,tracks=parser(path)
                keys=tracks['3'] if extension=='xaf' else tracks[3]
                self.assertEqual(len(keys),4)

    def test_locks_group_facing_keeps_target_position(self):
        a=self.a;locks={'Left foot':capture(a.bones,a.avatar_offset,'Left foot',90)}
        a.avatar_offset[2]-=20;solve(a.bones,a.avatar_offset,locks,90)
        state={'bones':a.bones,'avatar_offset':a.avatar_offset,'yaw':90}
        point=a._group_positions_for_state(state)[5]
        self.assertLess(norm(sub(point,locks['Left foot']['target'])),.01)

    def test_multiple_move_copy_paste_delete_and_undo(self):
        a=self.a;a.keyframes={'3':{'0.0':[10,0,0],'0.5':[20,0,0]},'4':{'0.0':[0,0,10]}}
        selection={(3,0),(4,0)};clipboard=copy_keys(a,selection)
        moved=change(a,selection,'move',.25);self.assertEqual(moved,{(3,.25),(4,.25)})
        a.time_var.set(1);pasted=change(a,set(),'paste',clipboard=clipboard);self.assertEqual(pasted,{(3,1),(4,1)})
        change(a,pasted,'delete');self.assertNotIn('1.0',a.keyframes['3'])
        a.undo_timeline();self.assertIn('1.0',a.keyframes['3'])

    def test_multi_key_collision_is_atomic(self):
        a=self.a;a.keyframes={'3':{'0.0':[10,0,0],'0.5':[20,0,0]},'4':{'0.0':[0,0,10]}}
        before=copy.deepcopy(a.keyframes)
        with self.assertRaises(ValueError):change(a,{(3,0),(4,0)},'move',.5)
        self.assertEqual(before,a.keyframes);self.assertFalse(a.timeline_undo)

if __name__=='__main__':unittest.main()
