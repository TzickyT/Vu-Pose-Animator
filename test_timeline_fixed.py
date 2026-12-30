import sys, unittest, tempfile
from pathlib import Path
from unittest.mock import patch
sys.path.insert(0,str(Path(__file__).resolve().parent))
import pose_animator as m

class Widget:
    def __init__(self,*a,value=0,**kw):self.value=value;self.options={};self.rectangles=[];self.lines=[]
    def get(self):return self.value
    def set(self,v):self.value=v
    def config(self,*a,**kw):self.options.update(kw)
    configure=config
    def exists(self,*a):return False
    def selection(self):return ()
    def delete(self,*a):pass
    def focus_set(self):pass
    def winfo_width(self):return 1000
    def create_rectangle(self,*a,**kw):self.rectangles.append((a,kw))
    def create_line(self,*a,**kw):self.lines.append((a,kw))

def make_ui(a):
    for name in ['selected_label','position_label','xaf_root_label','time_label','time_scale','bone_tree','motion_bar','bone_undo_button','bone_redo_button','timeline_undo_button','timeline_redo_button']:
        setattr(a,name,Widget())
    a.time_var=Widget();a.goto_time_var=Widget(value='0.0000');a.duration_var=Widget(value=2)

class TimelineTests(unittest.TestCase):
    def setUp(self):
        for name in ['__init__','title','geometry','minsize','configure','after','protocol']:
            p=patch.object(m.tk.Tk,name,lambda *a,**kw:None);p.start();self.addCleanup(p.stop)
        for name in ['DoubleVar','BooleanVar','StringVar','IntVar']:
            p=patch.object(m.tk,name,Widget);p.start();self.addCleanup(p.stop)
        for name in ['_make_menu','_make_style','_refresh_bones','_render','_refresh_axis_buttons','_refresh_group_controls','_refresh_group_window','_refresh_prop_controls']:
            p=patch.object(m.AnimatorApp,name,lambda *a,**kw:None);p.start();self.addCleanup(p.stop)
        p=patch.object(m.AnimatorApp,'_make_ui',make_ui);p.start();self.addCleanup(p.stop)
        self.a=m.AnimatorApp()
    def pose(self,bid,angle):
        self.a.select_bone(bid)
        for v,x in zip(self.a.rotation_vars,[angle,0,0]):v.set(x)
        self.a._rotation_changed()
    def test_save_delete_undo_redo(self):
        a=self.a;self.pose(2,20);a.add_keyframe();a.delete_keyframe()
        self.assertFalse(a.keyframes['2']);a.undo_timeline();self.assertEqual(a.keyframes['2']['0.0'][0],20)
        a.redo_timeline();self.assertFalse(a.keyframes['2'])
    def test_replace_undo(self):
        a=self.a;self.pose(2,20);a.add_keyframe();self.pose(2,30);a.add_keyframe();a.undo_timeline()
        self.assertEqual(a.keyframes['2']['0.0'][0],20)
    def test_pelvis_keys_include_position(self):
        a=self.a;a.avatar_offset=[1,2,3];a.select_bone(1);a.add_keyframe()
        self.assertEqual(a.root_keyframes['0.0'],[1,2,3]);a.delete_keyframe();self.assertFalse(a.root_keyframes)
    def test_imported_key_precision(self):
        a=self.a;a.keyframes={'2':{'0.03333333333333333':[1,2,3]}};a.select_bone(2);a._seek(1/30);a.delete_keyframe()
        self.assertFalse(a.keyframes['2'])
    def test_group_seek_and_history_isolation(self):
        a=self.a;self.pose(2,10);a.add_keyframe();a.add_group_character()
        self.assertFalse(a.timeline_undo);self.assertFalse(a.bone_undo)
        a.keyframes={'2':{'0.0':[0,0,0],'2.0':[40,0,0]}};a._save_active_group_character();a.switch_group_character(0);a._seek(1)
        self.assertEqual(a.group_characters[1]['bones'][2].rotation[0],20)
    def test_duration_committed_and_protects_later_keys(self):
        a=self.a;a.duration_var.set(3);a._prepare_animation_export();self.assertEqual(a.duration,3)
        a.root_keyframes={'4.0':[0,0,0]};a.duration_var.set(1);a._duration_changed();self.assertEqual(a.duration,4)
    def test_xaf_retains_root_and_unkeyed_bones(self):
        a=self.a;a.keyframes={'2':{'0.0':[0,0,0],'2.0':[20,0,0]}};a.root_keyframes={'0.0':[0,0,0],'2.0':[0,0,100]}
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'a.xaf';a._write_xaf(p);duration,tracks=m.parse_animation(p)
        self.assertEqual(len(tracks),85);self.assertEqual(len(tracks['1']),2)
        self.assertAlmostEqual(tracks['1'][1]['translation'][2]-tracks['1'][0]['translation'][2],100)
    def test_export_does_not_add_key(self):
        a=self.a;a.time_var.set(1);a._prepare_animation_export();self.assertFalse(a.root_keyframes)
    def test_edit_pauses(self):
        a=self.a;a.playing=True;self.pose(2,30);self.assertFalse(a.playing)
    def test_preset_cancel_and_undo(self):
        a=self.a;self.pose(2,20);a.add_keyframe()
        with patch.object(m.messagebox,'askyesno',return_value=False):a.apply_pose_preset('standing')
        self.assertTrue(a.keyframes)
        with patch.object(m.messagebox,'askyesno',return_value=True):a.apply_pose_preset('standing')
        self.assertFalse(a.keyframes);a.undo_timeline();self.assertTrue(a.keyframes)
    def test_new_clears_group(self):
        a=self.a;a.add_group_character()
        with patch.object(m.messagebox,'askyesnocancel',return_value=False):a.new_project()
        self.assertFalse(a.group_characters);self.assertFalse(a.group_enabled)
    def test_playback_continues(self):
        a=self.a;a.play();a._tick();self.assertTrue(a.playing)
    def test_batch_export_restores_active_and_keeps_independent_keys(self):
        a=self.a;self.pose(2,10);a.add_keyframe();a.add_group_character();self.pose(2,40);a.add_keyframe()
        with tempfile.TemporaryDirectory() as d:
            paths=a._export_all_avis(Path(d)/'group.xaf','.xaf',a._write_xaf,'XAF')
            _,one=m.parse_animation(paths[0]);_,two=m.parse_animation(paths[1])
        self.assertEqual(a.group_active,1);self.assertNotEqual(one['2'],two['2'])
        self.assertEqual(a.keyframes['2']['0.0'][0],40)
    def test_height_change_undo(self):
        a=self.a;a.hip_distance_var.set(m.PELVIS_TRANSLATION[2]+25);a._hip_distance_changed()
        self.assertAlmostEqual(a.avatar_offset[2],25);a.undo_timeline()
        self.assertFalse(a.root_keyframes);self.assertAlmostEqual(a.avatar_offset[2],0)
    def test_empty_block_only_seeks(self):
        a=self.a
        from types import SimpleNamespace
        a._motion_bar_click(SimpleNamespace(x=500));self.assertFalse(a.keyframes);self.assertFalse(a.root_keyframes)

    def test_bone_undo_redo_pause(self):
        a=self.a;self.pose(2,10);a._remember_bone(2);self.pose(2,20)
        a.play();a.undo_selected_bone();self.assertFalse(a.playing)
        a.play();a.redo_selected_bone();self.assertFalse(a.playing)

    def test_preset_undo_restores_time(self):
        a=self.a;a._seek(1.5);self.pose(2,20);a.add_keyframe()
        with patch.object(m.messagebox,'askyesno',return_value=True):a.apply_pose_preset('standing')
        a.undo_timeline();self.assertEqual(a.time_var.get(),1.5)
        a.redo_timeline();self.assertEqual(a.time_var.get(),0)

    def test_invalid_rotation_does_not_save_or_export(self):
        a=self.a;a.select_bone(2)
        with patch.object(a.rotation_vars[0],'get',side_effect=m.tk.TclError('invalid')):
            a.add_keyframe();a.save_full_pose_keyframe()
            with tempfile.TemporaryDirectory() as d:
                p=Path(d)/'bad.xaf';self.assertIs(a._write_xaf(p),False);self.assertFalse(p.exists())
        self.assertFalse(a.keyframes);self.assertFalse(a.timeline_undo)

    def test_nonfinite_rotation_does_not_save(self):
        a=self.a;a.rotation_vars[0].set(float('nan'));a.add_keyframe();self.assertFalse(a.keyframes)

    def test_iaf_collision_latest_key_wins(self):
        a=self.a;a.keyframes={'2':{'0.0':[0,0,0],'0.01':[10,0,0]}}
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'collision.iaf';a._write_iaf(p);root=m.ET.fromstring(p.read_text())
            keys=[(n.get('bone'),n.get('frame')) for n in root.findall('.//skel')]
            self.assertEqual(len(keys),len(set(keys)));self.assertEqual(len(keys),85)
            _,tracks=m.parse_iaf(p)
            actual=m.editor_rotation(2,tracks[2][0]['quaternion'])
            self.assertAlmostEqual(actual[0],10,places=4)

    def test_playback_does_not_copy_undo_history(self):
        a=self.a;self.pose(2,10);a.add_keyframe();a.play()
        history=a.timeline_undo
        a._tick();self.assertIs(a.timeline_undo,history)
        self.assertIs(a.group_characters[0]['timeline_undo'],history)

    def test_timeline_precision_and_navigation(self):
        a=self.a;a.duration=2
        self.assertEqual(a._timeline_slot_time(26.333),.0333)
        a.keyframes={'2':{'0.033333333333':[0,0,0],'0.125':[10,0,0]}}
        a._jump_key(1);self.assertEqual(a.time_var.get(),.0333)
        a._jump_key(1);self.assertEqual(a.time_var.get(),.125)
        a._jump_key(-1);self.assertEqual(a.time_var.get(),.0333)
        self.assertAlmostEqual(a.motion_bar.lines[-1][0][0],10+980*.0333/2)

    def test_history_buttons_and_marker_colors(self):
        a=self.a;a._draw_motion_bar();self.assertEqual(a.timeline_undo_button.options['state'],'disabled')
        self.pose(2,10);a.add_keyframe();self.assertEqual(a.timeline_undo_button.options['state'],'normal')
        a.time_var.set(1);self.pose(3,20);a.add_keyframe();a.motion_bar.rectangles=[];a._draw_motion_bar()
        colors={kw.get('fill') for _,kw in a.motion_bar.rectangles}
        self.assertTrue({'#24877c','#91a5b6'}.issubset(colors))

    def test_cancel_new_preserves_work(self):
        a=self.a;self.pose(2,20);a.add_keyframe()
        with patch.object(m.messagebox,'askyesnocancel',return_value=None):a.new_project()
        self.assertEqual(a.keyframes['2']['0.0'][0],20)

    def test_cancel_save_prevents_replace(self):
        a=self.a;self.pose(2,20)
        with patch.object(m.messagebox,'askyesnocancel',return_value=True),patch.object(m.filedialog,'asksaveasfilename',return_value=''):
            self.assertFalse(a._confirm_replace_project())

    def test_navigation_not_unsaved_edit(self):
        a=self.a;self.pose(2,20);a.add_keyframe();a.time_var.set(1);self.pose(2,40);a.add_keyframe();a._mark_project_saved()
        a._seek(.5)
        self.assertEqual(a._project_fingerprint(),a._saved_fingerprint)

    def test_group_save_does_not_serialize_history(self):
        a=self.a;self.pose(2,20);a.add_keyframe();a.add_group_character()
        data=a.project_data()
        self.assertNotIn('timeline_undo',data['group_pose']['characters'][0])

    def test_unsaved_edit_to_keyed_bone_is_detected(self):
        a=self.a;self.pose(2,20);a.add_keyframe();a._mark_project_saved();self.pose(2,30)
        self.assertNotEqual(a._project_fingerprint(),a._saved_fingerprint)

    def test_cancel_open_keeps_current_project(self):
        a=self.a;self.pose(2,20);a.add_keyframe()
        import json
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'incoming.json';p.write_text(json.dumps(a.project_data()))
            with patch.object(m.messagebox,'askyesnocancel',return_value=None),patch.object(m.filedialog,'askopenfilename',return_value=str(p)):
                self.assertFalse(a.open_project())
        self.assertTrue(a.keyframes)

    def test_save_failure_prevents_replacement(self):
        a=self.a;self.pose(2,20);a.add_keyframe()
        with patch.object(m.messagebox,'askyesnocancel',return_value=True),patch.object(m.filedialog,'asksaveasfilename',return_value='unused.json'),patch.object(Path,'write_text',side_effect=OSError('disk full')),patch.object(m.messagebox,'showerror'):
            a.new_project()
        self.assertEqual(a.keyframes['2']['0.0'][0],20)

    def test_save_and_open_roundtrip(self):
        a=self.a;self.pose(2,20);a.add_keyframe();a._seek(1);self.pose(2,40);a.add_keyframe()
        with tempfile.TemporaryDirectory() as d:
            p=Path(d)/'project.json'
            with patch.object(m.filedialog,'asksaveasfilename',return_value=str(p)):self.assertTrue(a.save_project())
            with patch.object(m.filedialog,'askopenfilename',return_value=str(p)),patch.object(m.messagebox,'showerror') as error:
                a.open_project();error.assert_not_called()
        self.assertEqual(a.keyframes['2']['1.0'][0],40)
        self.assertEqual(a.time_var.get(),1)
        self.assertEqual(a._project_fingerprint(),a._saved_fingerprint)

if __name__=='__main__':unittest.main(verbosity=2)


