import unittest
from types import SimpleNamespace
from unittest.mock import Mock
import pose_animator as m

class FreeDragTests(unittest.TestCase):
    def test_drag_crosses_ninety_and_reaches_full_range(self):
        for direction in (-1,1):
            r=[0,0,0]
            for n in range(1,360):
                r=m.trackball_rotation(r,((n-1)*direction,0),(n*direction,0),(0,0))
                self.assertAlmostEqual(r[1],n*direction*.5,places=5)
                self.assertAlmostEqual(r[0],0,places=5)
                self.assertAlmostEqual(r[2],0,places=5)
            for n in range(360,401):
                r=m.trackball_rotation(r,((n-1)*direction,0),(n*direction,0),(0,0))
            self.assertAlmostEqual(r[1],-160*direction,places=5)

    def test_euler_branch_preserves_orientation(self):
        for r in ([20,110,35],[-40,-150,80],[0,90,0],[30,-90,45]):
            q=m.quat_from_euler(*r)
            recovered=m.continuous_euler(q,r)
            actual=m.quat_from_euler(*recovered)
            self.assertAlmostEqual(abs(sum(a*b for a,b in zip(q,actual))),1)
            for a,b in zip(r,recovered):self.assertAlmostEqual(a,b)

    def test_trackball_turn_and_roll(self):
        turn=m.trackball_rotation([0,0,0],(0,0),(30,40),(0,0))
        self.assertGreater(abs(turn[0]),1)
        self.assertGreater(abs(turn[1]),1)
        roll=m.trackball_rotation([0,0,0],(100,0),(0,100),(0,0))
        self.assertAlmostEqual(abs(roll[2]),90)
        unchanged=m.trackball_rotation([20,30,40],(10,10),(10,10),(0,0))
        for a,b in zip(unchanged,[20,30,40]):self.assertAlmostEqual(a,b)

    def test_two_directions_and_reverse(self):
        r=m.free_drag_rotation([0,0,0],40,20)
        self.assertTrue(abs(r[0])>1 and abs(r[1])>1)
        self.assertTrue(all(-180<=x<=180 for x in r))
        q=m.quat_from_euler(*m.free_drag_rotation([0,0,0],40,0))
        self.assertAlmostEqual(sum(v*v for v in q),1)
    def test_hinge_preserves_locked_axes_and_limits(self):
        self.assertEqual(m.free_drag_rotation([12,23,170],100,80,'Z'),[12,23,180])
        self.assertEqual(m.free_drag_rotation([12,23,34],100,80,''),[12,23,34])
    def test_joint_drag_routes_through_existing_edit_path(self):
        a=object.__new__(m.AnimatorApp)
        a.canvas=Mock();a.drag_axis=None;a.selected=4
        a.screen_bones={4:(100,100)};a.rig_gizmo_segments={'Z':((100,100),(160,100))}
        a.select_bone=Mock();a._begin_bone_edit=Mock();a._end_bone_edit=Mock()
        a._rotation_changed=Mock();a.free_joints=Mock();a.free_joints.get.return_value=False
        a.bone_map=lambda:{4:SimpleNamespace(rotation=[0,0,0])}
        a.rotation_vars=[Mock(),Mock(),Mock()];a._axis_drag_start=None;a._gizmo_axis_temporary=False
        a._canvas_left_press(SimpleNamespace(x=125,y=100))
        self.assertIsNone(a.drag_axis)
        a._axis_drag_motion(SimpleNamespace(x=145,y=130))
        a.rotation_vars[2].set.assert_called_once_with(10)
        a._rotation_changed.assert_called_once()
        a._axis_drag_end();a._end_bone_edit.assert_called_once()
        self.assertIsNone(a._free_drag_start)
        # Unlocking joints uses the same always-on drag path without a mode button.
        a.free_joints.get.return_value=True
        a._canvas_left_press(SimpleNamespace(x=100,y=100))
        a._axis_drag_motion(SimpleNamespace(x=130,y=140))
        self.assertGreater(abs(a.rotation_vars[0].set.call_args.args[0]),1)
        self.assertGreater(abs(a.rotation_vars[1].set.call_args.args[0]),1)
        a._axis_drag_end()
        # An explicit axis applies to one gesture, then normal dragging resumes.
        a.status_var=Mock()
        a.set_drag_axis(1)
        a._axis_drag_start=(0,0)
        a._axis_drag_end()
        self.assertIsNone(a.drag_axis)

if __name__=='__main__':unittest.main()
