"""Regression tests for the six project-preservation failures from review."""
import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from copy import deepcopy

from test_timeline_fixed import TimelineTests
import pose_animator as m


class PreservationTests(unittest.TestCase):
    def setUp(self):
        self.harness = TimelineTests()
        self.harness.setUp()
        self.addCleanup(self.harness.doCleanups)
        self.a = self.harness.a
        self.pose = self.harness.pose
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.folder = Path(self.temp.name)

    def save(self, name='saved.json'):
        p = self.folder / name
        with patch.object(m.filedialog, 'asksaveasfilename', return_value=str(p)):
            self.assertTrue(self.a.save_project())
        return p

    def open(self, p, answer=False):
        with patch.object(m.filedialog, 'askopenfilename', return_value=str(p)), patch.object(m.messagebox, 'askyesnocancel', return_value=answer):
            return self.a.open_project()

    def state(self):
        a = self.a
        return deepcopy((a.project_data(), a.bone_undo, a.bone_redo, a.timeline_undo, a.timeline_redo, a._saved_fingerprint))

    def xaf(self):
        p = self.folder / 'import.xaf'
        q = m.export_rotation(2, [70, 0, 0])
        p.write_text('<HEADER MAGIC="XAF" VERSION="919"/><ANIMATION DURATION="2"><TRACK BONEID="2"><KEYFRAME TIME="0"><ROTATION>' + ' '.join(map(str, q)) + '</ROTATION></KEYFRAME></TRACK></ANIMATION>')
        return p

    def test_malformed_json_keeps_pose_keys_history_and_saved_status(self):
        self.pose(2, 20); self.a.add_keyframe(); self.pose(2, 30)
        p = self.folder / 'bad.json'; p.write_text('{bad')
        before = self.state()
        with patch.object(m.messagebox, 'showerror') as error:
            self.assertFalse(self.open(p)); error.assert_called_once()
        self.assertEqual(self.state(), before)

    def test_invalid_project_fields_never_partially_install(self):
        self.pose(2, 20); self.a.add_keyframe()
        self.a.add_group_character(); self.pose(2, 30); self.a.add_keyframe()
        good = self.a.project_data()
        bad_docs = []
        for value in ('invalid', 0, -1, float('nan'), float('inf')):
            d = deepcopy(good); d['keyframes'] = {}; d['duration'] = value; bad_docs.append(d)
        d = deepcopy(good); d['group_pose']['characters'][1]['bones'][2]['parent'] = 2; bad_docs.append(d)
        d = deepcopy(good); d['display']['floor_height'] = 'bad'; bad_docs.append(d)
        d = deepcopy(good); d['group_pose']['active'] = 10; bad_docs.append(d)
        d = deepcopy(good); d['mesh'] = {'vertices': [[0, 0, 0]], 'faces': [[0, 1, 2]]}; bad_docs.append(d)
        d = deepcopy(good); d['keyframes']['2'] = {'0': [1, 2]}; bad_docs.append(d)
        for d in bad_docs:
            with self.subTest(document=d):
                p = self.folder / 'bad.json'; p.write_text(json.dumps(d))
                before = self.state()
                with patch.object(m.messagebox, 'showerror'), patch.object(m.messagebox, 'askyesnocancel') as prompt:
                    with patch.object(m.filedialog, 'askopenfilename', return_value=str(p)):
                        self.assertFalse(self.a.open_project())
                    prompt.assert_not_called()
                self.assertEqual(self.state(), before)

    def test_save_reopen_keeps_live_rotation_position_cursor_and_selection(self):
        a = self.a
        self.pose(2, 20); a.save_full_pose_keyframe()
        a._seek(1.25); self.pose(2, 30)
        a.avatar_offset = [12, 34, 56]
        a._sync_pose_controls()
        p = self.save()
        self.assertTrue(self.open(p))
        self.assertEqual(a.bone_map()[2].rotation, [30, 0, 0])
        self.assertEqual(a.avatar_offset, [12, 34, 56])
        self.assertEqual(a.time_var.get(), 1.25)
        self.assertEqual(a.selected, 2)
        self.assertEqual(a.keyframes['2']['0.0'][0], 20)
        # Seeking is an explicit request to evaluate the saved animation.
        a._seek(0); self.assertEqual(a.bone_map()[2].rotation[0], 20)

    def test_group_save_reopen_keeps_each_live_pose(self):
        a = self.a
        self.pose(2, 20); a.add_keyframe(); self.pose(2, 30)
        a.add_group_character(); self.pose(2, 40); a.add_keyframe(); self.pose(2, 50)
        p = self.save(); self.assertTrue(self.open(p))
        self.assertEqual(a.group_active, 1)
        self.assertEqual(a.bone_map()[2].rotation[0], 50)
        a.switch_group_character(0)
        self.assertEqual(a.bone_map()[2].rotation[0], 30)

    def test_reset_undo_restores_live_edit_not_old_key(self):
        a = self.a
        self.pose(2, 20); a.add_keyframe(); a._seek(.75); self.pose(2, 30)
        a.reset_all(); a.undo_timeline()
        self.assertEqual(a.bone_map()[2].rotation[0], 30)
        self.assertEqual(a.time_var.get(), .75)
        self.assertEqual(a.keyframes['2']['0.0'][0], 20)
        a.redo_timeline(); self.assertEqual(a.bone_map()[2].rotation[0], 0)

    def test_preset_undo_restores_live_root_and_group_edit(self):
        a = self.a; a.add_group_character()
        self.pose(2, 20); a.save_full_pose_keyframe(); a._seek(1.25); self.pose(2, 30)
        a.avatar_offset = [10, 20, 30]; a._sync_pose_controls()
        with patch.object(m.messagebox, 'askyesno', return_value=True):a.apply_pose_preset('standing')
        a.undo_timeline()
        self.assertEqual(a.bone_map()[2].rotation[0], 30)
        self.assertEqual(a.avatar_offset, [10, 20, 30])
        self.assertEqual(a.time_var.get(), 1.25)

    def test_xaf_cancel_protects_existing_animation(self):
        self.pose(2, 20); self.a.add_keyframe(); before = self.state()
        with patch.object(m.filedialog, 'askopenfilename', return_value=str(self.xaf())), patch.object(m.messagebox, 'askyesnocancel', return_value=None) as prompt:
            self.assertFalse(self.a.load_animation()); prompt.assert_called_once()
        self.assertEqual(self.state(), before)

    def test_xaf_import_immediately_evaluates_pose_and_controls(self):
        self.pose(2, 20); self.a.add_keyframe()
        with patch.object(m.filedialog, 'askopenfilename', return_value=str(self.xaf())), patch.object(m.messagebox, 'askyesnocancel', return_value=False) as prompt:
            self.assertTrue(self.a.load_animation()); prompt.assert_called_once()
        self.assertAlmostEqual(self.a.bone_map()[2].rotation[0], 70)
        self.assertAlmostEqual(self.a.rotation_vars[0].get(), 70)
        self.assertEqual(self.a.time_var.get(), 0)
        self.assertFalse(self.a.timeline_undo)

    def test_import_save_failure_keeps_existing_work(self):
        self.pose(2, 20); self.a.add_keyframe(); before = self.state()
        with patch.object(m.filedialog, 'askopenfilename', return_value=str(self.xaf())), patch.object(m.messagebox, 'askyesnocancel', return_value=True), patch.object(self.a, 'save_project', return_value=False):
            self.assertFalse(self.a.load_animation())
        self.assertEqual(self.state(), before)

    def test_invalid_import_does_not_prompt_or_clear_history(self):
        self.pose(2, 20); self.a.add_keyframe(); before = self.state()
        p = self.folder / 'invalid.xaf'; p.write_text('<ANIMATION><TRACK BONEID="2"><KEYFRAME TIME="0"><ROTATION>nan 0 0 1</ROTATION></KEYFRAME></TRACK></ANIMATION>')
        with patch.object(m.filedialog, 'askopenfilename', return_value=str(p)), patch.object(m.messagebox, 'askyesnocancel') as prompt, patch.object(m.messagebox, 'showerror'):
            self.assertFalse(self.a.load_animation()); prompt.assert_not_called()
        self.assertEqual(self.state(), before)

    def test_all_destructive_import_types_offer_cancel(self):
        a = self.a; self.pose(2, 20); a.add_keyframe()
        iaf = self.folder / 'valid.iaf'; a._write_iaf(iaf)
        xpf = self.folder / 'valid.xpf'; xpf.write_text('<ANIMATION DURATION="2"><TRACK MORPHNAME="Smile"><KEYFRAME TIME="0"><WEIGHT>1</WEIGHT></KEYFRAME></TRACK></ANIMATION>')
        xsf = self.folder / 'valid.xsf'; xsf.write_text('<SKELETON><BONE ID="0" NAME="Root"><PARENTID>-1</PARENTID><TRANSLATION>0 0 0</TRANSLATION></BONE></SKELETON>')
        xmf = self.folder / 'valid.xmf'; xmf.write_text('<MESH><SUBMESH><VERTEX ID="0"><POS>0 0 0</POS></VERTEX><VERTEX ID="1"><POS>1 0 0</POS></VERTEX><VERTEX ID="2"><POS>0 1 0</POS></VERTEX><FACE VERTEXID="0 1 2"/></SUBMESH></MESH>')
        for path, method in ((iaf,a.load_iaf),(xpf,a.load_animation),(xsf,a.load_xsf),(xmf,a.load_xmf)):
            with self.subTest(path=path):
                before = self.state()
                with patch.object(m.filedialog, 'askopenfilename', return_value=str(path)), patch.object(m.messagebox, 'askyesnocancel', return_value=None) as prompt:
                    self.assertFalse(method()); prompt.assert_called_once()
                self.assertEqual(self.state(), before)

    def test_saved_settings_are_detected_and_roundtrip(self):
        a = self.a; a.floor_height = 123; a.floor_height_var.set(123)
        a.floor_size_var.set(3); a.floor_solid_var.set(True); a.show_torso_guide.set(True)
        a.cam_yaw = 80; a.cam_pitch = 20; a.cam_pan = [12, 34]; a.zoom = 2
        self.assertNotEqual(a._project_fingerprint(), a._saved_fingerprint)
        expected = a._project_settings(); p = self.save()
        self.assertTrue(self.open(p)); self.assertEqual(a._project_settings(), expected)
        self.assertEqual(a._project_fingerprint(), a._saved_fingerprint)

    def test_each_saved_setting_participates_in_dirty_detection(self):
        a = self.a
        changes = [lambda:setattr(a,'floor_height',123), lambda:a.floor_size_var.set(2),
                   lambda:a.floor_solid_var.set(not a.floor_solid_var.get()), lambda:a.show_floor.set(False),
                   lambda:a.free_joints.set(True), lambda:setattr(a,'view','front'),
                   lambda:setattr(a,'zoom',2), lambda:setattr(a,'cam_yaw',80),
                   lambda:setattr(a,'cam_pitch',30), lambda:setattr(a,'cam_pan',[4,5])]
        for change in changes:
            a._mark_project_saved(); change()
            self.assertNotEqual(a._project_fingerprint(),a._saved_fingerprint)

    def test_failed_save_does_not_truncate_existing_file(self):
        p = self.folder / 'existing.json'; p.write_text('original bytes')
        self.pose(2, 20)
        with patch.object(m.filedialog, 'asksaveasfilename', return_value=str(p)), patch.object(m.os, 'replace', side_effect=OSError('cannot replace')), patch.object(m.messagebox, 'showerror'):
            self.assertFalse(self.a.save_project())
        self.assertEqual(p.read_text(), 'original bytes')
        self.assertFalse(list(self.folder.glob('.pose-save-*')))

    def test_install_failure_rolls_back_group_and_histories(self):
        a = self.a; self.pose(2,20); a.add_keyframe(); a.add_group_character(); self.pose(2,30); a.add_keyframe()
        before = self.state(); d = m.validate_project(a.project_data()); d['duration'] = 4
        original = a._sync_pose_controls
        calls = []
        def fail_once():
            calls.append(1)
            if len(calls) == 1:raise RuntimeError('simulated UI failure')
            return original()
        with patch.object(a, '_sync_pose_controls', side_effect=fail_once), patch.object(m.messagebox, 'showerror'):
            self.assertFalse(a._install_project_document(d, 'test'))
        self.assertEqual(self.state(),before)

    def test_legacy_v3_project_keeps_saved_pose_without_cursor(self):
        a = self.a; self.pose(2,20); a.add_keyframe(); self.pose(2,30)
        d = a.project_data(); d['version'] = 3; d.pop('current_time'); d.pop('selected')
        p = self.folder/'legacy.json'; p.write_text(json.dumps(d))
        self.assertTrue(self.open(p)); self.assertEqual(a.bone_map()[2].rotation[0],30)
        self.assertEqual(a.time_var.get(),0)

    def test_group_import_preserves_other_history_and_active_selection(self):
        a=self.a; self.pose(2,20); a.add_keyframe()
        a.add_group_character(); self.pose(2,30); a.add_keyframe()
        old_history=deepcopy(a.group_characters[0]['timeline_undo'])
        with patch.object(m.filedialog,'askopenfilename',return_value=str(self.xaf())),patch.object(m.messagebox,'askyesnocancel',return_value=False):
            self.assertTrue(a.load_animation())
        self.assertEqual(a.group_active,1)
        self.assertEqual(a.group_characters[0]['timeline_undo'],old_history)
        self.assertAlmostEqual(a.bone_map()[2].rotation[0],70)


if __name__ == '__main__':
    unittest.main(verbosity=2)
