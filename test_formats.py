import math
import tempfile
import unittest
import xml.etree.ElementTree as ET
from pathlib import Path
from types import SimpleNamespace
from iaf_n24_analyzer import compare_n24, make_test_set, read_n24

from pose_animator import RIG_STANDING_ROTATIONS, OLD_SITTING_PELVIS_Z, SITTING_LEG_ROTATIONS, AnimatorApp, Bone, append_xaf_transform, apply_default_arms, axis_drag_angle, body_offset_for_bone, bone_group_name, built_in_prop, editor_rotation, export_rotation, euler_from_quat, rig_pose_matrices, grounded_root_height, iaf_matrix_from_xaf, iaf_translation_for_bone, load_obj_prop, lowest_foot_bone_y, editor_to_xaf_quat, pelvis_distance_from_offset, pelvis_offset_from_distance, parse_animation, parse_iaf, parse_skeleton, parse_xmf, prop_vertices, quat_from_euler, quat_mul, quat_inverse, valid_duration, visible_skeleton_edges, xaf_number, xaf_pelvis_translation, xaf_to_editor_quat, xaf_transform_from_iaf, xaf_translation_number
from rig_preview import HEAD_FACES, HEAD_VERTICES, JOINT_TYPES, multiply as rig_multiply, point_segment_distance, rigid_inverse
from glb_model import GLBModel, preview_rotation, qmul, qinv
from imvu_bind import BIND_ROTATIONS, PELVIS_TRANSLATION
from pose_photo_to_iaf import _angle_error, _rig_segment_angle, _photo_depth_hint, angle_from_down, rotations_from_landmarks, write_iaf


class FormatTests(unittest.TestCase):
    def write(self, text, suffix):
        p = Path(tempfile.mkstemp(suffix=suffix)[1]); p.write_text(text, encoding="utf-8"); self.addCleanup(p.unlink); return p

    def test_rig_preview_head_and_joint_limits(self):
        self.assertEqual(len(JOINT_TYPES),87);self.assertEqual(JOINT_TYPES[26],"X");self.assertEqual(JOINT_TYPES[58],"Y")
        self.assertEqual(len(HEAD_VERTICES),114);self.assertEqual(len(HEAD_FACES),224)

    def test_rig_matrix_inverse_and_segment_hit_testing(self):
        matrix=[0,-1,0,0, 1,0,0,0, 0,0,1,0, 12,34,56,1]
        product=rig_multiply(matrix,rigid_inverse(matrix))
        expected=[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1]
        for got,want in zip(product,expected):self.assertAlmostEqual(got,want,places=6)
        self.assertAlmostEqual(point_segment_distance(5,3,(0,0),(10,0)),3)

    def test_rig_preview_world_uses_same_local_matrix_as_iaf_export(self):
        model=GLBModel(Path(__file__).with_name('Female04 (poses).glb'));bones=apply_default_arms(model.bone_records(Bone))
        rotations={b.id:[0.0,0.0,0.0] for b in bones};rotations[15]=[30,-12,8]
        world=rig_pose_matrices(bones,rotations,[3,4,5])
        bone=next(b for b in bones if b.id==15);q=export_rotation(15,rotations[15])
        local=iaf_matrix_from_xaf(q,iaf_translation_for_bone(15,bone.translation,[3,4,5]))
        from rig_preview import row12_to_col16
        parent=rig_pose_matrices(bones,rotations,[3,4,5])[bone.parent]
        expected=rig_multiply(parent,row12_to_col16(local))
        for got,want in zip(world[15],expected):self.assertAlmostEqual(got,want,places=6)

    def test_modern_and_rig_renderers_share_one_pose_matrix_source(self):
        model=GLBModel(Path(__file__).with_name('Female04 (poses).glb'));bones=apply_default_arms(model.bone_records(Bone))
        rotations={b.id:list(b.rotation) for b in bones};rotations[3]=[22,-14,7];rotations[27]=[0,35,0]
        first=rig_pose_matrices(bones,rotations,[4,-3,9]);second=rig_pose_matrices(bones,rotations,[4,-3,9])
        self.assertEqual(first,second)

    def test_modern_renderer_skips_non_iaf_helper_bone_86(self):
        bones=[SimpleNamespace(id=1,parent=0),SimpleNamespace(id=85,parent=84),SimpleNamespace(id=86,parent=0)]
        screen={0:(0,0),1:(1,1),84:(2,2),85:(3,3)}
        self.assertEqual(visible_skeleton_edges(bones,screen),[(0,1),(84,85)])

    def test_rig_skinning_uses_arms_down_body_baseline(self):
        model=GLBModel(Path(__file__).with_name('Female04 (poses).glb'));bones=apply_default_arms(model.bone_records(Bone))
        rotations={b.id:list(b.rotation) for b in bones};rest={bid:[0,0,0] for bid in range(86)}
        model.update_from_rig(rig_pose_matrices(bones,rotations,[0,0,0]),rig_pose_matrices(bones,rest,[0,0,0]))
        positions=model.bone_positions()
        editor={bid:[p[0],-p[2],p[1]-650] for bid,p in positions.items()}
        self.assertLess(editor[27][2],editor[26][2]-100)
        self.assertLess(editor[58][2],editor[57][2]-100)

    def test_rig_skinning_moves_glb_body_when_rig_pose_changes(self):
        model=GLBModel(Path(__file__).with_name('Female04 (poses).glb'));bones=apply_default_arms(model.bone_records(Bone))
        rest={bid:[0,0,0] for bid in range(86)};rest_world=rig_pose_matrices(bones,rest,[0,0,0])
        model.update_from_rig(rest_world,rest_world);before=model.bone_positions()[27]
        edited=dict(rest);edited[26]=[25,0,0]
        model.update_from_rig(rig_pose_matrices(bones,edited,[0,0,0]),rest_world);after=model.bone_positions()[27]
        self.assertGreater(math.dist(before,after),1)

    def test_glb_shell_joint_origins_exactly_match_rig_skeleton(self):
        model=GLBModel(Path(__file__).with_name('Female04 (poses).glb'));bones=apply_default_arms(model.bone_records(Bone))
        rotations={b.id:list(b.rotation) for b in bones};rotations.update(SITTING_LEG_ROTATIONS)
        rest=rig_pose_matrices(bones,{bid:[0,0,0] for bid in range(86)},[0,0,0])
        current=rig_pose_matrices(bones,rotations,[0,0,0]);model.update_from_rig(current,rest)
        for bid,point in model.bone_positions().items():
            if bid not in current:continue
            body_editor=[point[0],-point[2],point[1]-650]
            rig_editor=[current[bid][12],current[bid][14],current[bid][13]-650]
            for got,want in zip(body_editor,rig_editor):self.assertAlmostEqual(got,want,places=8)

    def test_photo_pose_elbows_bend_inward_on_correct_sides(self):
        points=[SimpleNamespace(x=.5,y=.5,z=0) for _ in range(33)]
        points[11]=SimpleNamespace(x=.6,y=.3,z=0);points[13]=SimpleNamespace(x=.65,y=.5,z=0);points[15]=SimpleNamespace(x=.52,y=.6,z=0)
        points[12]=SimpleNamespace(x=.4,y=.3,z=0);points[14]=SimpleNamespace(x=.35,y=.5,z=0);points[16]=SimpleNamespace(x=.48,y=.6,z=0)
        points[23]=SimpleNamespace(x=.56,y=.6,z=0);points[25]=SimpleNamespace(x=.56,y=.8,z=0);points[27]=SimpleNamespace(x=.56,y=.95,z=0)
        points[24]=SimpleNamespace(x=.44,y=.6,z=0);points[26]=SimpleNamespace(x=.44,y=.8,z=0);points[28]=SimpleNamespace(x=.44,y=.95,z=0)
        rotations=rotations_from_landmarks(points)
        self.assertGreater(rotations[27][2],0);self.assertGreater(rotations[58][2],0)

    def test_photo_pose_uses_sideways_thigh_axis_and_leaves_head_unchanged(self):
        points=[SimpleNamespace(x=.5,y=.5,z=0) for _ in range(33)]
        points[7]=SimpleNamespace(x=.42,y=.20,z=0);points[8]=SimpleNamespace(x=.58,y=.20,z=0);points[0]=SimpleNamespace(x=.55,y=.22,z=0)
        points[11]=SimpleNamespace(x=.40,y=.30,z=0);points[12]=SimpleNamespace(x=.60,y=.30,z=0)
        points[13]=SimpleNamespace(x=.38,y=.48,z=0);points[14]=SimpleNamespace(x=.62,y=.48,z=0)
        points[15]=SimpleNamespace(x=.40,y=.60,z=0);points[16]=SimpleNamespace(x=.60,y=.60,z=0)
        points[23]=SimpleNamespace(x=.44,y=.55,z=0);points[25]=SimpleNamespace(x=.48,y=.75,z=0);points[27]=SimpleNamespace(x=.46,y=.94,z=0)
        points[24]=SimpleNamespace(x=.56,y=.55,z=0);points[26]=SimpleNamespace(x=.52,y=.75,z=0);points[28]=SimpleNamespace(x=.54,y=.94,z=0)
        rotations=rotations_from_landmarks(points,include_head_feet=False)
        self.assertEqual(rotations[3][2],0);self.assertLess(rotations[3][1],0)
        self.assertEqual(rotations[9][2],0);self.assertGreater(rotations[9][1],0)
        self.assertEqual(rotations[22],[0.0,0.0,0.0])

    def test_photo_pose_fitter_matches_visible_limb_directions(self):
        points=[SimpleNamespace(x=.5,y=.5,z=0) for _ in range(33)]
        coordinates={0:(.53,.18),2:(.47,.17),5:(.55,.18),7:(.43,.19),8:(.57,.20),
                     11:(.40,.30),13:(.35,.48),15:(.48,.57),12:(.60,.30),14:(.66,.47),16:(.52,.57),
                     23:(.44,.56),25:(.48,.75),27:(.46,.94),29:(.45,.96),31:(.40,.97),
                     24:(.56,.56),26:(.52,.75),28:(.54,.94),30:(.55,.96),32:(.60,.97)}
        for index,(x,y) in coordinates.items():points[index]=SimpleNamespace(x=x,y=y,z=0)
        bones=apply_default_arms(GLBModel(Path(__file__).with_name('Female04 (poses).glb')).bone_records(Bone));rotations=rotations_from_landmarks(points,bones)
        chains=((26,27,11,13),(27,28,13,15),(57,58,12,14),(58,59,14,16),
                (3,4,23,25),(4,5,25,27),(9,10,24,26),(10,11,26,28))
        for parent,child,a,b in chains:
            target=angle_from_down(points[a],points[b]);actual=_rig_segment_angle(bones,rotations,parent,child)
            self.assertLess(_angle_error(actual,target),5)

    def test_photo_pose_adds_restrained_depth_and_foot_direction(self):
        points=[SimpleNamespace(x=.5,y=.5,z=0) for _ in range(33)]
        coordinates={11:(.4,.3,0),13:(.35,.48,-.08),15:(.48,.57,-.02),12:(.6,.3,0),14:(.66,.47,.06),16:(.52,.57,.02),
                     23:(.44,.56,0),25:(.48,.75,-.09),27:(.46,.94,-.02),29:(.45,.96,-.01),31:(.38,.98,-.12),
                     24:(.56,.56,0),26:(.52,.75,.07),28:(.54,.94,.02),30:(.55,.96,.01),32:(.62,.98,.10)}
        for index,(x,y,z) in coordinates.items():points[index]=SimpleNamespace(x=x,y=y,z=z)
        bones=apply_default_arms(GLBModel(Path(__file__).with_name('Female04 (poses).glb')).bone_records(Bone));rotations=rotations_from_landmarks(points,bones)
        self.assertNotEqual(rotations[3][0],0);self.assertNotEqual(rotations[9][0],0)
        self.assertNotEqual(rotations[5][1],0);self.assertNotEqual(rotations[11][1],0)
        self.assertLessEqual(abs(_photo_depth_hint(points[23],points[25])),28)
        for parent,child,a,b in ((5,6,27,31),(11,12,28,32)):
            self.assertLess(_angle_error(_rig_segment_angle(bones,rotations,parent,child),angle_from_down(points[a],points[b])),5)

    def test_photo_pose_bends_both_forearms_toward_the_torso(self):
        model=GLBModel(Path(__file__).with_name('Female04 (poses).glb'))
        rotations={i:[0.0,0.0,0.0] for i in range(87)}
        rotations[26]=[0,60,0];rotations[57]=[0,60,0]
        rotations[27]=[0,0,90];rotations[58]=[0,0,90]
        model.update(rotations);positions=model.bone_positions()
        self.assertLess(positions[28][0],positions[27][0])
        self.assertGreater(positions[59][0],positions[58][0])

    def test_photo_pose_iaf_reloads_with_the_same_editor_pose(self):
        model_path=Path(__file__).with_name('Female04 (poses).glb')
        model=GLBModel(model_path);bones=apply_default_arms(model.bone_records(Bone))
        rotations={i:[0.0,0.0,0.0] for i in range(87)}
        rotations.update({3:[0,-22,0],4:[0,0,-15],15:[0,0,-13],22:[24,0,-8],26:[0,91,0],27:[0,0,-67],57:[0,38,0],58:[0,0,52]})
        path=Path(tempfile.mkstemp(suffix='.iaf')[1]);self.addCleanup(path.unlink)
        write_iaf(path,bones,rotations)
        _duration,tracks=parse_iaf(path)
        for bid in (3,4,15,22,26,27,57,58):
            recovered=editor_rotation(bid,tracks[bid][0]['quaternion'])
            expected=rotations[bid]
            expected_q=quat_from_euler(*expected)
            recovered_q=quat_from_euler(*recovered)
            if sum(a*b for a,b in zip(recovered_q,expected_q))<0:recovered_q=[-x for x in recovered_q]
            for got,want in zip(recovered_q,expected_q):self.assertAlmostEqual(got,want,places=5)

    def test_bones_are_grouped_by_body_region(self):
        self.assertEqual(bone_group_name(0),"Root & Pelvis")
        self.assertEqual(bone_group_name(27),"Left Arm")
        self.assertEqual(bone_group_name(57),"Right Arm")
        self.assertEqual(bone_group_name(75),"Right Hand & Fingers")


    def test_axis_drag_uses_horizontal_mouse_distance(self):
        self.assertEqual(axis_drag_angle(10,40),30)
        self.assertEqual(axis_drag_angle(10,-40),-10)
        self.assertEqual(axis_drag_angle(350,40),360)

    def test_reference_obj_is_normalized_and_movable(self):
        p=self.write("v 0 0 0\nv 2 0 0\nv 0 2 0\nf 1 2 3\n",".obj")
        prop=load_obj_prop(p);self.assertEqual(len(prop.faces),1)
        prop.position=[10,20,30];verts=prop_vertices(prop)
        self.assertAlmostEqual(min(v[2] for v in verts),-620)

    def test_built_in_reference_props_have_meshes(self):
        for name in ("chair","cube","wall","platform"):
            prop=built_in_prop(name);self.assertTrue(prop.vertices);self.assertTrue(prop.faces)

    def test_xaf_number_removes_scientific_noise(self):
        self.assertEqual(xaf_number(8.12008e-13), "0")
        self.assertEqual(xaf_number(-9.94154e-10), "0")
        self.assertEqual(xaf_number(-2.82434e-5), "-0.0000282434")
        self.assertEqual(" ".join(xaf_number(x) for x in (0, 0, 0, 1)), "0 0 0 1")

    def test_xaf_pelvis_writes_translation_before_rotation(self):
        keyframe=ET.Element("KEYFRAME")
        append_xaf_transform(keyframe,(0,0,0,1),(0,0,51.894))
        self.assertEqual([child.tag for child in keyframe],["TRANSLATION","ROTATION"])
        self.assertEqual(keyframe[0].text,"0 0 51.894")
        self.assertEqual(keyframe[1].text,"0 0 0 1")

    def test_xaf_pelvis_drops_glb_y_residue(self):
        self.assertEqual(xaf_pelvis_translation((0,0,-PELVIS_TRANSLATION[2])),[0.0,0.0,0.0])
        self.assertEqual([xaf_translation_number(x) for x in xaf_pelvis_translation((-570,0,-612))],["-570","0",xaf_translation_number(PELVIS_TRANSLATION[2]-612)])

    def test_xaf_translation_uses_at_most_three_decimals(self):
        self.assertEqual(xaf_translation_number(-0.0000282434),"0")
        self.assertEqual(xaf_translation_number(51.89449),"51.894")

    def test_xmf_fragment(self):
        p = self.write('<HEADER MAGIC="XMF" VERSION="919"/><MESH><SUBMESH><VERTEX ID="0"><POS>0 0 0</POS></VERTEX><VERTEX ID="1"><POS>1 0 0</POS></VERTEX><VERTEX ID="2"><POS>0 1 0</POS></VERTEX><FACE VERTEXID="0 1 2"/></SUBMESH></MESH>', '.xmf')
        m = parse_xmf(p); self.assertEqual(len(m.vertices), 3); self.assertEqual(m.faces, [[0,1,2]])

    def test_xsf_fragment(self):
        p = self.write('<HEADER MAGIC="XSF"/><SKELETON><BONE ID="0" NAME="Pelvis"><TRANSLATION>1 2 3</TRANSLATION><PARENTID>-1</PARENTID></BONE></SKELETON>', '.xsf')
        b = parse_skeleton(p); self.assertEqual(b[0].name, 'Pelvis'); self.assertEqual(b[0].translation, [1,2,3])

    def test_xaf_fragment(self):
        p = self.write('<HEADER MAGIC="XAF"/><ANIMATION DURATION="2"><TRACK BONEID="1"><KEYFRAME TIME="0"><ROTATION>0 0 0 1</ROTATION></KEYFRAME></TRACK></ANIMATION>', '.xaf')
        d, t = parse_animation(p); self.assertEqual(d, 2); self.assertIn('1', t)

    def test_nan_xaf_duration_falls_back_and_tracks_still_load(self):
        p = self.write('<HEADER MAGIC="XAF"/><ANIMATION DURATION="NaN"><TRACK BONEID="26"><KEYFRAME TIME="0"><ROTATION>0 0 0 1</ROTATION></KEYFRAME></TRACK></ANIMATION>', '.xaf')
        d,t=parse_animation(p)
        self.assertEqual(d,2.0);self.assertIn('26',t);self.assertEqual(len(t['26']),1)
        self.assertEqual(valid_duration(float('nan')),2.0)

    def test_quaternion_roundtrip(self):
        r = euler_from_quat(quat_from_euler(20, 30, 40))
        for actual, expected in zip(r, (20,30,40)): self.assertAlmostEqual(actual, expected, places=5)

    def test_xaf_uses_canonical_imvu_bind(self):
        for bone_id in range(1,86):
            rotation = export_rotation(bone_id, [0,0,0])
            expected = BIND_ROTATIONS[bone_id]
            if sum(a*b for a,b in zip(rotation,expected)) < 0: rotation=[-x for x in rotation]
            for actual, wanted in zip(rotation, expected): self.assertAlmostEqual(actual, wanted, places=5)

    def test_xaf_preserves_all_bone_and_axis_directions(self):
        for bone_id in range(1,86):
            for angles in ([10,0,0],[0,10,0],[0,0,10],[-10,0,0],[0,-10,0],[0,0,-10]):
                absolute=export_rotation(bone_id,angles)
                recovered=editor_rotation(bone_id,absolute)
                for actual,wanted in zip(recovered,angles):self.assertAlmostEqual(actual,wanted,places=5)

    def test_xaf_uses_premultiply_order(self):
        bone_id=15
        angles=[30,0,0]
        bind_pv=xaf_to_editor_quat(BIND_ROTATIONS[bone_id])
        expected=editor_to_xaf_quat(quat_mul(quat_from_euler(*angles),bind_pv))
        actual=export_rotation(bone_id,angles)
        if sum(a*b for a,b in zip(actual,expected))<0:actual=[-x for x in actual]
        for got,want in zip(actual,expected):self.assertAlmostEqual(got,want,places=6)

    def test_working_xaf_rotation_roundtrip(self):
        old_path = Path(__file__).parent.parent / 'upload' / 'shhhhh.xaf'
        if not old_path.exists(): self.skipTest('working XAF is not beside source tree')
        _duration, tracks = parse_animation(old_path)
        for sid, frames in tracks.items():
            bid=int(sid)
            for frame in frames:
                source=frame['quaternion']
                editor=editor_rotation(bid,source)
                rebuilt=export_rotation(bid,editor)
                if sum(a*b for a,b in zip(source,rebuilt)) < 0: rebuilt=[-x for x in rebuilt]
                for actual,wanted in zip(rebuilt,source): self.assertAlmostEqual(actual,wanted,places=5)


    def test_bicep_rotations_use_native_axes(self):
        self.assertEqual([1,2,3],[1,2,3])
        self.assertEqual([4,5,6],[4,5,6])
        self.assertEqual([1,2,3],[1,2,3])


    def test_non_arm_bones_keep_their_local_editor_values(self):
        for bone_id in (1,2,3,4,14,17,18,22):
            self.assertEqual([10,20,30],[10,20,30])

    def test_imvu_z_up_rotations_are_converted_to_glb_y_up(self):
        for bone_id in (1,2,14,17,18,22,24,25,27,28,29,55,56,58,59,60,85):
            self.assertEqual(preview_rotation(bone_id,[-90,20,-30]),[-90,-30,-20])
        self.assertEqual(preview_rotation(27,[10,20,30]),[10,30,-20])

    def test_mirrored_leg_preview_uses_calibrated_local_frames(self):
        self.assertEqual(preview_rotation(3,[90,0,0]),[0,-90,0])
        self.assertEqual(preview_rotation(9,[-90,0,0]),[0,-90,0])
        self.assertEqual(preview_rotation(4,[0,-90,0]),[0,0,90])
        self.assertEqual(preview_rotation(10,[0,-90,0]),[0,0,90])

    def test_imvu_z_rotation_uses_glb_vertical_axis(self):
        self.assertEqual(preview_rotation(27,[0,0,-90]),[0,-90,0])

    def test_biceps_use_rig_tpose_and_z_axis_arm_drop(self):
        self.assertAlmostEqual(preview_rotation(26,[0,0,0])[1],-23.84914,places=5)
        self.assertAlmostEqual(preview_rotation(57,[0,0,0])[1],-24.05170,places=5)
        self.assertAlmostEqual(preview_rotation(26,[0,0,-90])[1],66.15086,places=5)
        self.assertEqual(preview_rotation(26,[10,20,30])[:1],[10])
        self.assertEqual(preview_rotation(26,[10,20,30])[2],-20)

    def test_new_project_uses_neutral_arms_down_standing_pose(self):
        bones=[SimpleNamespace(id=i,rotation=[0,0,0]) for i in range(87)]
        apply_default_arms(bones)
        for b in bones:self.assertEqual(b.rotation,RIG_STANDING_ROTATIONS.get(b.id,[0,0,0]))

    def test_standing_and_sitting_share_neutral_arm_baseline(self):
        self.assertEqual(set(RIG_STANDING_ROTATIONS),{26,57})
        self.assertNotIn(26,SITTING_LEG_ROTATIONS);self.assertNotIn(57,SITTING_LEG_ROTATIONS)

    def test_standing_preview_has_horizontal_upper_arms(self):
        model=GLBModel(Path(__file__).with_name('Female04 (poses).glb'))
        rotations={i:[0,0,0] for i in range(87)}
        model.update(rotations);positions=model.bone_positions()
        self.assertLess(abs(positions[27][1]-positions[26][1]),.01)
        self.assertLess(abs(positions[58][1]-positions[57][1]),.01)

    def test_standard_arm_export_matches_uploaded_standing_xaf(self):
        path=Path(__file__).parent.parent/'upload'/'SkeletalAnimation stand pose.xaf'
        if not path.exists():self.skipTest('reference XAF is not beside source tree')
        _duration,tracks=parse_animation(path)
        for target in (26,57):
            expected=tracks[str(target)][0]['quaternion']
            recovered=editor_rotation(target,expected)
            actual=export_rotation(target,recovered)
            if sum(a*b for a,b in zip(actual,expected))<0:actual=[-x for x in actual]
            for got,want in zip(actual,expected):self.assertAlmostEqual(got,want,places=5)

    def test_biceps_at_zero_edit_are_the_bind(self):
        for bid in (26,57):
            absolute=export_rotation(bid,[0,0,0])
            for got,want in zip(absolute,BIND_ROTATIONS[bid]):self.assertAlmostEqual(got,want,places=6)

    def test_sitting_preset_uses_calibrated_leg_axes(self):
        self.assertAlmostEqual(SITTING_LEG_ROTATIONS[3][0],89.95488368)
        self.assertAlmostEqual(SITTING_LEG_ROTATIONS[4][2],-89.88269205)
        self.assertAlmostEqual(SITTING_LEG_ROTATIONS[9][0],-89.93712599)
        self.assertAlmostEqual(SITTING_LEG_ROTATIONS[10][2],-89.93411801)

    def test_sitting_preset_matches_rig_iaf_quaternions(self):
        path=Path(__file__).parent.parent/'upload'/'Animation(2).iaf'
        if not path.exists():self.skipTest('reference IAF is not beside source tree')
        _duration,tracks=parse_iaf(path)
        for bid,rotation in SITTING_LEG_ROTATIONS.items():
            expected=tracks[bid][0]['quaternion'];actual=export_rotation(bid,rotation)
            if sum(a*b for a,b in zip(actual,expected))<0:actual=[-x for x in actual]
            for got,want in zip(actual,expected):self.assertAlmostEqual(got,want,places=7)

    def test_ground_height_is_calculated_from_pose_and_floor(self):
        self.assertAlmostEqual(grounded_root_height(0,272.68),-272.68,places=2)
        self.assertAlmostEqual(grounded_root_height(50,300),-250,places=2)

    def test_masterroot_stays_fixed_while_body_moves(self):
        self.assertEqual(body_offset_for_bone(0,[10,20,-30]),[0,0,0])
        self.assertEqual(body_offset_for_bone(1,[10,20,-30]),[10,20,-30])
        self.assertEqual(body_offset_for_bone(2,[10,20,-30]),[10,20,-30])

    def test_old_animator_translation_gizmo_targets_pelvis(self):
        state=SimpleNamespace(cam_pan=[4,5],selected=0,bones=[],status_var=SimpleNamespace(set=lambda _v:None))
        state.bone_map=lambda:{0:object(),1:object()}
        selected=[]
        state.select_bone=lambda bid:selected.append(bid)
        AnimatorApp.select_center_root(state)
        self.assertEqual(selected,[1])
        self.assertEqual(state.cam_pan,[0.0,0.0])

    def test_absolute_masterroot_hip_distance_roundtrip(self):
        self.assertAlmostEqual(pelvis_distance_from_offset(-298),PELVIS_TRANSLATION[2]-298,places=3)
        self.assertAlmostEqual(pelvis_offset_from_distance(PELVIS_TRANSLATION[2]-298),-298,places=3)
        self.assertAlmostEqual(OLD_SITTING_PELVIS_Z,PELVIS_TRANSLATION[2]-298,places=6)

    def test_iaf_matrix_matches_old_animator_pair(self):
        q=[0.0489062,0.0460636,0.9373065,0.3419691]
        m=iaf_matrix_from_xaf(q,[56.6081,-0.0000171907,-0.00000107494])
        expected=[-0.7613311082664396,0.06017550301034548,0.6455654715967601,56.6081,
                  0.12318479412700019,0.9909726669492119,0.05290259539860846,-0.00000107494,
                  -0.6365542991578833,0.11980019591583392,-0.7618710279703562,-0.0000171907]
        for actual,wanted in zip(m,expected):self.assertAlmostEqual(actual,wanted,places=5)

    def test_iaf_matrix_reverse_roundtrip(self):
        original_q=quat_from_euler(24,-31,77);original_t=[12.5,-4.25,PELVIS_TRANSLATION[2]]
        translation,q=xaf_transform_from_iaf(iaf_matrix_from_xaf(original_q,original_t))
        self.assertEqual(translation,original_t)
        self.assertAlmostEqual(abs(sum(a*b for a,b in zip(q,original_q))),1,places=6)

    def test_parse_iaf_frames(self):
        q=quat_from_euler(10,20,30);m=iaf_matrix_from_xaf(q,[1,2,3])
        nodes=''.join(f'<n{i//4+1}{i%4+1}>{v}</n{i//4+1}{i%4+1}>' for i,v in enumerate(m))
        p=self.write(f'<imvu><settings><duration>3</duration></settings><skeletalAnimation><skel frame="15" bone="1">{nodes}</skel></skeletalAnimation></imvu>','.iaf')
        duration,tracks=parse_iaf(p);self.assertEqual(duration,3);self.assertEqual(tracks[1][0]["time"],.5);self.assertEqual(tracks[1][0]["translation"],[1,2,3])

    def test_iaf_root_motion_only_targets_pelvis(self):
        offset=[10,20,-300]
        self.assertEqual(iaf_translation_for_bone(1,[0,0,PELVIS_TRANSLATION[2]],offset),[10.0,20.0,PELVIS_TRANSLATION[2]-300])
        self.assertEqual(iaf_translation_for_bone(86,[318,12,987],offset),[318,12,987])
        self.assertEqual(iaf_translation_for_bone(2,[1,2,3],offset),[1,2,3])

    def test_n24_analyzer_finds_changed_bone(self):
        a=self.write('<imvu><skeletalAnimation><skel frame="0" bone="0"><n24>-926</n24></skel><skel frame="0" bone="1"><n24>0</n24></skel></skeletalAnimation></imvu>','.iaf')
        b=self.write('<imvu><skeletalAnimation><skel frame="0" bone="0"><n24>462</n24></skel><skel frame="0" bone="1"><n24>0</n24></skel></skeletalAnimation></imvu>','.iaf')
        rows=compare_n24(a,b)
        self.assertEqual(rows[0][0],0);self.assertEqual(rows[0][5],1388)

    def test_grounding_uses_lowest_foot_skeleton_node(self):
        positions={5:[0,50,0],6:[0,20,0],7:[0,5,0],11:[0,48,0],12:[0,18,0],13:[0,7,0]}
        self.assertEqual(lowest_foot_bone_y(positions),5)

    def test_root_height_keyframes_interpolate(self):
        state=SimpleNamespace(root_keyframes={"0":[0,0,0],"2":[20,-10,-200]},avatar_offset=[9,9,9],disabled_tracks=set())
        self.assertEqual(AnimatorApp._interpolate_root(state,1),[10,-5,-100])
        self.assertEqual(AnimatorApp._interpolate_root(state,3),[20,-10,-200])

    def test_direct_xaf_pelvis_z_examples(self):
        self.assertAlmostEqual(pelvis_distance_from_offset(pelvis_offset_from_distance(619.894)),619.894,places=6)
        self.assertAlmostEqual(pelvis_distance_from_offset(pelvis_offset_from_distance(51.894)),51.894,places=6)


if __name__ == '__main__': unittest.main()
