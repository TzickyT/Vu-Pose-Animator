"""Studio renderer checks, using the real renderer with a recording canvas."""
import ast
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import pose_animator as m
import test_timeline_fixed as harness

REFRESH_AXES=m.AnimatorApp._refresh_axis_buttons
RENDER=m.AnimatorApp._render

class Canvas:
    def __init__(self,w=1100,h=820):self.w=w;self.h=h;self.polygons=[];self.text=[]
    def winfo_width(self):return self.w
    def winfo_height(self):return self.h
    def delete(self,*a):self.polygons=[];self.text=[]
    def configure(self,**kw):pass
    def create_polygon(self,*a,**kw):self.polygons.append((a,kw))
    def create_rectangle(self,*a,**kw):pass
    def create_line(self,*a,**kw):pass
    def create_oval(self,*a,**kw):pass
    def create_text(self,*a,**kw):self.text.append(kw.get('text',''))

class StudioTests(unittest.TestCase):
    def setUp(self):
        self.case=harness.TimelineTests();self.case.setUp();self.addCleanup(self.case.doCleanups)
        self.a=self.case.a;self.a.canvas=Canvas()

    def test_joint_handles_and_fields_follow_free_joints_toggle(self):
        a=self.a;RENDER(a)
        class Control:
            def state(self,flags):self.disabled="disabled" in flags
        a.axis_buttons=[Control() for _ in range(3)]
        a.rotation_controls=[(Control(),Control()) for _ in range(3)]
        for free in (False,True,False):
            a.free_joints.set(free)
            for bid in a.rig_world:
                a.selected=bid;a._render_rig_gizmo();REFRESH_AXES(a)
                expected=set("XYZ") if free else (set(m.JOINT_TYPES[bid]) & set("XYZ") if bid<len(m.JOINT_TYPES) else set())
                self.assertEqual(set(a.rig_gizmo_segments),expected)
                for axis,button,pair in zip("XYZ",a.axis_buttons,a.rotation_controls):
                    self.assertEqual(button.disabled,axis not in expected)
                    self.assertTrue(all(w.disabled==(axis not in expected) for w in pair))

    def test_free_joints_roundtrip_and_relocking_preserves_pose(self):
        a=self.a;a.select_bone(4);a.bone_map()[4].rotation=[12,23,34]
        a.free_joints.set(True);d=a.project_data();a.free_joints.set(False)
        a._apply_project_document(m.validate_project(d));RENDER(a)
        self.assertTrue(a.free_joints.get());self.assertEqual(set(a.rig_gizmo_segments),set("XYZ"))
        a.set_drag_axis(0);self.assertEqual(a.drag_axis,0)
        class Control:
            def state(self,flags):pass
        a.axis_buttons=[Control() for _ in range(3)];a.rotation_controls=[(Control(),Control()) for _ in range(3)]
        a.free_joints.set(False);REFRESH_AXES(a);RENDER(a)
        self.assertIsNone(a.drag_axis);self.assertEqual(set(a.rig_gizmo_segments),{'Z'})
        self.assertEqual(a.bone_map()[4].rotation,[12,23,34])

    def test_playback_updates_pose_once_without_rebuilding_controls(self):
        a=self.a;a.select_bone(3)
        a.keyframes={'3':{'0.0':[0,0,0],'2.0':[80,0,0]}}
        a._ensure_group_started();a._save_active_group_character();a.playing=True
        tracks=a.keyframes;history=a.timeline_undo
        with patch.object(a,'_render') as render,patch.object(a,'_refresh_bones') as tree,patch.object(a,'_load_character_snapshot') as load,patch.object(a,'_draw_motion_bar') as timeline:
            a.apply_group_time(1)
            render.assert_called_once();tree.assert_not_called();load.assert_not_called();timeline.assert_not_called()
        self.assertEqual(a.bone_map()[3].rotation,[40,0,0])
        self.assertIs(a.keyframes,tracks);self.assertIs(a.timeline_undo,history)
        a.stop();self.assertEqual(a.group_characters[0]['bones'][3].rotation,[40,0,0])

    def test_playback_timer_accounts_for_render_time_and_recovers(self):
        a=self.a;a.playing=True;a.play_started=9
        with patch.object(m.time,'monotonic',side_effect=[10,10.020]),patch.object(a,'apply_group_time') as frame,patch.object(a,'after') as after:
            a._tick();frame.assert_called_once_with(1);self.assertEqual(after.call_args.args[0],13)
        a.playing=True
        with patch.object(a,'apply_group_time',side_effect=ValueError('bad frame')),patch.object(a,'after') as after:
            a._tick();self.assertFalse(a.playing);after.assert_called_once()
        self.assertIn('bad frame',a.status_var.get())

    def test_low_poly_playback_keeps_body_and_restores_detail_on_stop(self):
        a=self.a;a.show_body.set(True);a.show_skeleton.set(False);a.play()
        RENDER(a);self.assertGreater(sum(len(points)==4 for points,_ in a.canvas.polygons),300)
        self.assertTrue(a.show_body.get());self.assertFalse(a.show_skeleton.get())
        a.playback_body_var.set(True);RENDER(a)
        self.assertGreater(sum(len(points)==3 for points,_ in a.canvas.polygons),5000)
        a.playback_body_var.set(False);a.stop();RENDER(a)
        self.assertGreater(sum(len(points)==3 for points,_ in a.canvas.polygons),5000)
        self.assertTrue(a.show_body.get());self.assertFalse(a.show_skeleton.get())

    def test_low_poly_shells_are_closed_and_follow_pose(self):
        from low_poly import mannequin_faces
        a=self.a;before=mannequin_faces(a.world_positions())
        self.assertEqual(len(before),340)
        edges={}
        for face in before:
            for x,y in zip(face,face[1:]+face[:1]):
                edge=tuple(sorted((tuple(x),tuple(y))));edges[edge]=edges.get(edge,0)+1
        self.assertTrue(all(count==2 for count in edges.values()))
        a.bone_map()[3].rotation=[45,0,0]
        self.assertNotEqual(before,mannequin_faces(a.world_positions()))

    def test_body_is_visible_by_default(self):
        self.assertTrue(self.a.show_body.get());self.assertFalse(self.a.show_skeleton.get())

    def test_body_hides_during_orbit_and_restores(self):
        a=self.a;RENDER(a)
        expected=sum(len(indices)//3 for _,indices,_ in a.glb.last_vertices)
        self.assertEqual(sum(len(points)==3 for points,_ in a.canvas.polygons),expected)
        a._orbit_start(SimpleNamespace(x=0,y=0));a._orbit_drag(SimpleNamespace(x=20,y=10));RENDER(a)
        self.assertEqual(sum(len(points)==3 for points,_ in a.canvas.polygons),0)
        self.assertTrue(a.show_body.get())
        a._camera_end();RENDER(a)
        self.assertEqual(sum(len(points)==3 for points,_ in a.canvas.polygons),expected)

    def test_all_presets_allow_orbit_and_pan(self):
        a=self.a
        for view in ('front','back','left','right','top','bottom','perspective'):
            a.set_view(view);a._pan_start(SimpleNamespace(x=0,y=0));before=list(a.cam_pan)
            a._pan_drag(SimpleNamespace(x=12,y=15));self.assertEqual(a.cam_pan,[before[0]+12,before[1]+15]);a._camera_end()
            a._orbit_start(SimpleNamespace(x=0,y=0));before=(a.cam_yaw,a.cam_pitch)
            a._orbit_drag(SimpleNamespace(x=20,y=10));self.assertNotEqual((a.cam_yaw,a.cam_pitch),before)
            a._orbit_idle();self.assertFalse(a._orbit_moving);a._camera_end()

    def test_rotation_draft_and_limits(self):
        a=self.a;a.select_bone(2);a._rotation_editing=0
        a.rotation_entry_vars[0].set('123.456789');self.assertTrue(a._rotation_entry_changed())
        self.assertEqual(a.rotation_entry_vars[0].get(),'123.457')
        a.rotation_entry_vars[0].set('900');a._rotation_entry_changed();self.assertEqual(a.rotation_vars[0].get(),180)
        a.rotation_entry_vars[0].set('-900');a._rotation_entry_changed();self.assertEqual(a.rotation_vars[0].get(),-180)
        a.rotation_entry_vars[0].set('-');self.assertFalse(a._rotation_entry_changed());self.assertEqual(a.rotation_entry_vars[0].get(),'-')

    def test_removed_style_is_ignored_in_older_projects(self):
        a=self.a;d=a.project_data();d['display']['body_style']='Black top + jeans'
        a._apply_project_document(m.validate_project(d));RENDER(a)
        self.assertNotIn('body_style',a.project_data()['display'])
        self.assertGreater(len(a.canvas.polygons),5000)

    def test_display_wrapping_preserves_unedited_imported_rotation(self):
        a=self.a;a.bone_map()[2].rotation=[540,0,0];a.select_bone(2)
        self.assertTrue(-180<=a.rotation_vars[0].get()<=180)
        self.assertTrue(a._rotation_entry_changed());self.assertEqual(a.bone_map()[2].rotation,[540,0,0])

    def test_render_does_not_change_pose_or_animation(self):
        a=self.a;self.case.pose(2,20);a.add_keyframe()
        before=a._timeline_state();RENDER(a);a.cam_yaw=75;RENDER(a)
        self.assertEqual(a._timeline_state(),before)

    def test_legacy_display_flags_cannot_restore_old_renderer(self):
        a=self.a;d=a.project_data();d['display']['rig_rig']=True;d['display']['torso_guide']=True
        a._apply_project_document(m.validate_project(d))
        self.assertFalse(a.rig_overlay.get());self.assertFalse(a.show_torso_guide.get())
        RENDER(a);self.assertFalse(any('Flash' in text or 'torso' in text.lower() for text in a.canvas.text))

    def test_removed_controls_are_absent(self):
        tree=ast.parse(Path(m.__file__).read_text(encoding='utf-8'))
        cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='AnimatorApp')
        ui=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='_make_ui')
        labels=[n.value for n in ast.walk(ui) if isinstance(n,ast.Constant) and isinstance(n.value,str)]
        self.assertNotIn('Flash look',labels);self.assertNotIn('Torso guide',labels)
        self.assertIn('Fit scene',labels)

    def test_fit_scene_contains_group_bones(self):
        a=self.a;a.add_group_character();a.frame_scene()
        points=list(a.world_positions().values())+list(a._group_positions_for_state(a.group_characters[0]).values())
        for p in points:
            x,y=a.project(p)
            self.assertTrue(0<=x<=a.canvas.w);self.assertTrue(0<=y<=a.canvas.h)

    def test_face_depth_changes_with_camera(self):
        a=self.a;model=SimpleNamespace(last_vertices=[([[10,0,0],[11,0,0],[10,1,0]],[0,1,2],[1,1,1])])
        state={'avatar_offset':[0,0,0],'yaw':0}
        a.cam_pitch=0;a.cam_yaw=0
        d0=a._studio_body_faces(model,state,True)[0][0]
        a.cam_yaw=90
        d1=a._studio_body_faces(model,state,True)[0][0]
        self.assertNotAlmostEqual(d0,d1)

    def test_all_views_fit_and_project_finite(self):
        a=self.a
        import math
        for view in ['perspective','front','back','left','right','top','bottom']:
            a.set_view(view)
            for p in a.world_positions().values():self.assertTrue(all(math.isfinite(v) for v in a.project(p)))

    def test_gizmo_origin_matches_facing_rotated_pelvis(self):
        a=self.a;a.add_group_character();a.select_bone(1);a.group_yaw=90;RENDER(a)
        self.assertTrue(a.rig_gizmo_segments)
        for start,end in a.rig_gizmo_segments.values():
            for actual,expected in zip(start,a.screen_bones[1]):self.assertAlmostEqual(actual,expected)

    def test_body_color_changes_material_without_changing_pose(self):
        a=self.a;before=a._timeline_state();colors=set()
        for name in m.BODY_COLORS:
            a.body_color_var.set(name);colors.add(a._studio_material_color([0,0,1]))
        self.assertEqual(len(colors),8);self.assertEqual(a._timeline_state(),before)

    def test_material_has_distinct_light_and_shadow_colors(self):
        a=self.a
        self.assertNotEqual(a._studio_material_color([-.35,-.45,.82]),a._studio_material_color([.45,-.35,0]))

    def test_body_color_is_saved_and_restored(self):
        a=self.a;a.body_color_var.set('Lavender');d=m.validate_project(a.project_data())
        a.body_color_var.set('Rose');a._apply_project_document(d)
        self.assertEqual(a.body_color_var.get(),'Lavender')


if __name__=='__main__':unittest.main(verbosity=2)
