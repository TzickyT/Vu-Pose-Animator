import importlib.machinery
import sys
import types
import unittest
from pathlib import Path
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parent))
import numpy as np
import rtm_detector as rtm

W, H = 400, 800


def mp_landmarks(z=0.1):
    """A plain MediaPipe-style standing result (normalised coordinates)."""
    pts = [SimpleNamespace(x=.5, y=.5, z=z, visibility=.9) for _ in range(33)]
    for i, (x, y) in {11: (.6, .3), 12: (.4, .3), 13: (.65, .45), 14: (.35, .45), 15: (.66, .6), 16: (.34, .6),
                      23: (.56, .55), 24: (.44, .55), 25: (.57, .75), 26: (.43, .75), 27: (.57, .94), 28: (.43, .94),
                      29: (.57, .96), 30: (.43, .96), 31: (.6, .97), 32: (.4, .97)}.items():
        pts[i].x, pts[i].y = x, y
    return pts


def rtm_keypoints(n=26, dx=0.0):
    """RTMPose-style pixel output (COCO order for 0-16, Halpe feet at 20/21/24/25)."""
    k = np.zeros((n, 2)); s = np.full(n, .9)
    px = {5: (.6, .3), 6: (.4, .3), 7: (.65, .45), 8: (.35, .45), 9: (.66, .6), 10: (.34, .6),
          11: (.56, .55), 12: (.44, .55), 13: (.57, .75), 14: (.43, .75), 15: (.57, .94), 16: (.43, .94)}
    if n >= 26:
        px.update({24: (.57, .96), 25: (.43, .96), 20: (.6, .97), 21: (.4, .97)})
    for i, (x, y) in px.items():
        k[i] = ((x + dx) * W, y * H)
    return k, s


class MergeTests(unittest.TestCase):
    def test_joint_positions_replaced_and_depth_kept(self):
        k, s = rtm_keypoints(dx=.02)
        out, used = rtm.merge_landmarks(mp_landmarks(z=.123), k, s, W, H)
        self.assertGreaterEqual(used, 12)
        self.assertAlmostEqual(out[11].x, .62, places=5)      # shoulder moved to RTMPose's x
        self.assertAlmostEqual(out[11].z, .123, places=6)     # MediaPipe depth preserved
        self.assertEqual(len(out), 33)

    def test_original_landmarks_not_modified(self):
        base = mp_landmarks();before = [(p.x, p.y) for p in base]
        k, s = rtm_keypoints(dx=.02);rtm.merge_landmarks(base, k, s, W, H)
        self.assertEqual(before, [(p.x, p.y) for p in base])

    def test_implausible_joint_is_ignored(self):
        k, s = rtm_keypoints();k[7] = (.05 * W, .95 * H)     # left elbow far away from MediaPipe's guess
        out, _ = rtm.merge_landmarks(mp_landmarks(), k, s, W, H)
        self.assertAlmostEqual(out[13].x, .65, places=5);self.assertAlmostEqual(out[13].y, .45, places=5)

    def test_low_confidence_joint_is_ignored(self):
        k, s = rtm_keypoints(dx=.02);s[9] = .1
        out, _ = rtm.merge_landmarks(mp_landmarks(), k, s, W, H)
        self.assertAlmostEqual(out[15].x, .66, places=5)     # wrist unchanged

    def test_too_few_joints_returns_original(self):
        base = mp_landmarks();k, s = rtm_keypoints();s[:] = .1
        out, used = rtm.merge_landmarks(base, k, s, W, H)
        self.assertIs(out, base);self.assertEqual(used, 0)

    def test_17_point_model_leaves_feet_alone(self):
        k, s = rtm_keypoints(n=17, dx=.02)
        out, used = rtm.merge_landmarks(mp_landmarks(), k, s, W, H)
        self.assertGreater(used, 0)
        self.assertAlmostEqual(out[31].x, .6, places=5)      # foot index still MediaPipe's

    def test_feet_come_from_26_point_model(self):
        k, s = rtm_keypoints(dx=.02)
        out, _ = rtm.merge_landmarks(mp_landmarks(), k, s, W, H)
        self.assertAlmostEqual(out[31].x, .62, places=5);self.assertAlmostEqual(out[29].x, .59, places=5)

    def test_without_mediapipe_all_33_points_usable(self):
        k, s = rtm_keypoints()
        out, used = rtm.merge_landmarks(None, k, s, W, H)
        self.assertGreaterEqual(used, 12);self.assertEqual(len(out), 33)
        self.assertEqual((out[17].x, out[17].y), (out[15].x, out[15].y))   # hand points sit on the wrist
        self.assertEqual(out[11].z, 0.0)
        self.assertTrue(all(0 <= p.x <= 1 and 0 <= p.y <= 1 for p in out))

    def test_bad_image_size_is_safe(self):
        base = mp_landmarks();k, s = rtm_keypoints()
        self.assertEqual(rtm.merge_landmarks(base, k, s, 0, H), (base, 0))

    def test_nan_keypoint_is_ignored(self):
        k, s = rtm_keypoints();k[5] = (float('nan'), 3.0)
        out, _ = rtm.merge_landmarks(mp_landmarks(), k, s, W, H)
        self.assertAlmostEqual(out[11].x, .6, places=5)


class FakeRtmlib:
    """Stands in for rtmlib so detect()/available() can be tested without it."""
    def __init__(self, people):
        self.calls = []
        outer = self
        class BodyWithFeet:
            def __init__(self, **kw):self.kw = kw
            def __call__(self, bgr):
                outer.calls.append(bgr);return people
        self.module = types.ModuleType('rtmlib');self.module.BodyWithFeet = BodyWithFeet
        self.module.__spec__ = importlib.machinery.ModuleSpec('rtmlib', None)


class DetectTests(unittest.TestCase):
    def install(self, people):
        fake = FakeRtmlib(people)
        ort = types.ModuleType('onnxruntime');ort.__spec__ = importlib.machinery.ModuleSpec('onnxruntime', None)
        for name, mod in (('rtmlib', fake.module), ('onnxruntime', ort)):
            old = sys.modules.get(name)
            sys.modules[name] = mod
            self.addCleanup(lambda n=name, o=old: sys.modules.pop(n, None) if o is None else sys.modules.__setitem__(n, o))
        rtm._model = None;self.addCleanup(lambda: setattr(rtm, '_model', None))
        return fake

    def image(self):
        arr = np.zeros((H, W, 3), dtype=np.uint8);arr[..., 0] = 200       # pure red in RGB
        from PIL import Image
        return Image.fromarray(arr)

    def test_available_and_bgr_conversion(self):
        k, s = rtm_keypoints()
        fake = self.install((k[None], s[None]))
        self.assertTrue(rtm.available())
        found = rtm.detect(self.image())
        self.assertEqual(found[0].shape, (26, 2))
        self.assertEqual(int(fake.calls[0][0, 0, 2]), 200)               # red moved to the BGR 'R' slot
        self.assertEqual(int(fake.calls[0][0, 0, 0]), 0)

    def test_most_prominent_person_is_chosen(self):
        big, sb = rtm_keypoints();small = big * .3;ss = sb * .95
        fake = self.install((np.stack([small, big]), np.stack([ss, sb])))
        found = rtm.detect(self.image())
        self.assertTrue(np.allclose(found[0], big))

    def test_no_people_returns_none(self):
        self.install((np.zeros((0, 26, 2)), np.zeros((0, 26))))
        self.assertIsNone(rtm.detect(self.image()))

    def test_unavailable_without_package(self):
        for name in ('rtmlib', 'onnxruntime'):
            old = sys.modules.pop(name, None)
            if old is not None:self.addCleanup(lambda n=name, o=old: sys.modules.__setitem__(n, o))
        import importlib.util as iu
        real = iu.find_spec
        iu.find_spec = lambda name, *a, **k: None if name in ('rtmlib', 'onnxruntime') else real(name, *a, **k)
        self.addCleanup(lambda: setattr(iu, 'find_spec', real))
        self.assertFalse(rtm.available())


class WiringTests(unittest.TestCase):
    """The Photo to Pose window should use RTMPose when it helps and never break detection."""
    def setUp(self):
        import pose_photo_to_iaf as ppi
        self.ppi = ppi
        self.messages = []
        self.app = SimpleNamespace(status=SimpleNamespace(set=self.messages.append), update_idletasks=lambda: None,
                                   image=SimpleNamespace(width=W, height=H), landmarks=mp_landmarks(),
                                   world_landmarks=[SimpleNamespace(x=0, y=0, z=0)], _detector_note='')

    def run_refine(self):
        self.ppi.SinglePhotoApp._refine_with_rtm(self.app)

    def test_refinement_applied(self):
        k, s = rtm_keypoints(dx=.02)
        orig = (rtm.detect, rtm.merge_landmarks)
        rtm.detect = lambda image: (k, s)
        self.addCleanup(lambda: (setattr(rtm, 'detect', orig[0])))
        self.run_refine()
        self.assertAlmostEqual(self.app.landmarks[11].x, .62, places=5)
        self.assertIn('RTMPose', self.app._detector_note)

    def test_failure_keeps_mediapipe_result(self):
        before = [(p.x, p.y) for p in self.app.landmarks]
        orig = rtm.detect
        def boom(image):raise RuntimeError('model download failed')
        rtm.detect = boom;self.addCleanup(lambda: setattr(rtm, 'detect', orig))
        self.run_refine()
        self.assertEqual(before, [(p.x, p.y) for p in self.app.landmarks])
        self.assertIn('MediaPipe', self.app._detector_note);self.assertIn('RuntimeError', self.app._detector_note)

    def test_no_person_keeps_mediapipe_result(self):
        orig = rtm.detect;rtm.detect = lambda image: None;self.addCleanup(lambda: setattr(rtm, 'detect', orig))
        before = self.app.landmarks;self.run_refine()
        self.assertIs(self.app.landmarks, before)


class MergeIntoOneAppTests(unittest.TestCase):
    def test_analyzer_is_a_child_window_and_standalone_files_are_gone(self):
        import iaf_n24_analyzer as a, pose_animator as m
        self.assertTrue(issubclass(a.Analyzer, m.tk.Toplevel))
        self.assertTrue(hasattr(m.AnimatorApp, 'launch_n24_analyzer'))
        self.assertTrue(hasattr(m.AnimatorApp, 'launch_photo_pose_tool'))
        folder = Path(__file__).parent
        for name in ('run_photo_pose.bat', 'run_n24_analyzer.bat', 'build_n24_analyzer_exe.bat'):
            self.assertFalse((folder / name).exists(), name)
        self.assertNotIn('run_standalone', (folder / 'pose_photo_to_iaf.py').read_text(encoding='utf-8'))


if __name__ == '__main__':
    unittest.main()
