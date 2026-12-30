import math
import unittest
from pathlib import Path

from glb_model import GLBModel
from pose_animator import Bone, apply_default_arms, rig_pose_matrices
from pose_animator import AnimatorApp

MODEL = Path(__file__).with_name("Female04 (poses).glb")


@unittest.skipUnless(MODEL.exists(), "Local body model not installed")
class BodyPreviewTests(unittest.TestCase):
    def test_overlay_uses_the_same_joints_as_skin(self):
        model = GLBModel(MODEL)
        bones = model.bone_records(Bone)
        apply_default_arms(bones)
        next(b for b in bones if b.id == 26).rotation[2] += 18
        class Preview:
            _studio_pose = AnimatorApp._studio_pose
            _skin_joint_positions = AnimatorApp._skin_joint_positions
            _group_editor_vertex = AnimatorApp._group_editor_vertex
            _rotate_group_point = staticmethod(AnimatorApp._rotate_group_point)
        preview = Preview()
        state = {"avatar_offset": [100, 25, 30], "yaw": 40}
        overlay = preview._skin_joint_positions(model, bones, state)
        current, rest = preview._studio_pose(model, bones)
        model.update_from_rig(current, rest)
        for bid, point in model.bone_positions().items():
            self.assertLess(math.dist(overlay[bid], preview._group_editor_vertex(point, state)), 1e-6)

    def test_standing_reference_preserves_glb_mesh(self):
        model = GLBModel(MODEL)
        bones = model.bone_records(Bone)
        apply_default_arms(bones)
        standing = rig_pose_matrices(bones, {b.id: b.rotation for b in bones}, [0, 0, 0])
        model._skin(model.globals({26: [0, 0, -90], 57: [0, 0, -90]}))
        expected = [v for verts, _, _ in model.last_vertices for v in verts]
        model.update_from_rig(standing, standing)
        actual = [v for verts, _, _ in model.last_vertices for v in verts]
        self.assertEqual(len(expected), len(actual))
        self.assertLess(max(math.dist(a, b) for a, b in zip(expected, actual)), 1e-6)

    def test_arm_edit_moves_hand_without_moving_opposite_arm(self):
        model = GLBModel(MODEL)
        bones = model.bone_records(Bone)
        apply_default_arms(bones)
        standing = rig_pose_matrices(bones, {b.id: b.rotation for b in bones}, [0, 0, 0])
        model.update_from_rig(standing, standing)
        before = model.bone_positions()
        next(b for b in bones if b.id == 26).rotation[2] += 25
        edited = rig_pose_matrices(bones, {b.id: b.rotation for b in bones}, [0, 0, 0])
        model.update_from_rig(edited, standing)
        after = model.bone_positions()
        self.assertGreater(math.dist(before[29], after[29]), 10)
        self.assertLess(math.dist(before[60], after[60]), 1e-6)
