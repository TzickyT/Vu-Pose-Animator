import os, tempfile, unittest
from pathlib import Path

import skeleton_data as sd

TINY = (
    '<HEADER MAGIC="XSF" VERSION="919" />\r\n<SKELETON NUMBONES="3">'
    '<BONE NAME="Root" NUMCHILDS="1" ID="0"><TRANSLATION>0 0 0</TRANSLATION><ROTATION>0 0 0 1</ROTATION>'
    '<LOCALTRANSLATION>0 0 0</LOCALTRANSLATION><LOCALROTATION>{l0}</LOCALROTATION><PARENTID>-1</PARENTID><CHILDID>1</CHILDID></BONE>'
    '<BONE NAME="A" NUMCHILDS="1" ID="1"><TRANSLATION>1 2 3</TRANSLATION><ROTATION>0 0 0.7071068 0.7071068</ROTATION>'
    '<LOCALTRANSLATION>0 0 0</LOCALTRANSLATION><LOCALROTATION>{l1}</LOCALROTATION><PARENTID>0</PARENTID><CHILDID>2</CHILDID></BONE>'
    '<BONE NAME="B" NUMCHILDS="0" ID="2"><TRANSLATION>4 5 6</TRANSLATION><ROTATION>0.7071068 0 0 0.7071068</ROTATION>'
    '<LOCALTRANSLATION>0 0 0</LOCALTRANSLATION><LOCALROTATION>{l2}</LOCALROTATION><PARENTID>1</PARENTID></BONE>'
    '</SKELETON>'
)


class SkeletonDataTests(unittest.TestCase):
    def write(self, text):
        d = tempfile.TemporaryDirectory(); self.addCleanup(d.cleanup)
        p = Path(d.name) / "s.xsf"; p.write_text(text, encoding="utf-8"); return p

    def test_parse_basic_fields(self):
        p = self.write(TINY.format(l0="0 0 0 1", l1="0 0 0 1", l2="0 0 0 1"))
        bones = sd.parse_skeleton_file(p)
        self.assertEqual([b.name for b in bones], ["Root", "A", "B"])
        self.assertEqual(bones[1].translation, (1.0, 2.0, 3.0))
        self.assertAlmostEqual(bones[2].rotation[0], 0.7071068)
        self.assertEqual(bones[2].parent, 1)

    def test_not_an_xsf(self):
        with self.assertRaises(ValueError):
            sd.parse_skeleton_file(self.write("hello"))

    def test_id_gap_rejected(self):
        text = TINY.format(l0="0 0 0 1", l1="0 0 0 1", l2="0 0 0 1").replace('ID="2"', 'ID="5"')
        with self.assertRaises(ValueError):
            sd.parse_skeleton_file(self.write(text))

    def test_consistency_check_detects_inverse_absolute(self):
        # abs(A)=Rz90, abs(B)=Rz90*Rx90 (parent*child); LOCALROTATION is the conjugate.
        import math
        s = math.sqrt(0.5)
        rz = (0, 0, s, s); ab = sd._qmul(rz, (s, 0, 0, s))
        conj = lambda q: " ".join(repr(x) for x in (-q[0], -q[1], -q[2], q[3]))
        p = self.write(TINY.format(l0="0 0 0 1", l1=conj(rz), l2=conj(ab)))
        self.assertIn("parent*child", sd.check_bind_consistency(sd.parse_skeleton_file(p)))

    def test_consistency_check_flags_garbage(self):
        p = self.write(TINY.format(l0="0 0 0 1", l1="1 0 0 0", l2="0 1 0 0"))
        self.assertIsNone(sd.check_bind_consistency(sd.parse_skeleton_file(p)))

    def test_missing_file_message_is_helpful(self):
        old = os.environ.get(sd.ENV_VAR)
        os.environ[sd.ENV_VAR] = str(Path(tempfile.gettempdir()) / "definitely_not_here.xsf")
        try:
            orig = sd.candidate_paths
            sd.candidate_paths = lambda: iter([Path(os.environ[sd.ENV_VAR])])
            with self.assertRaises(sd.SkeletonFileMissing) as cm:
                sd.find_skeleton_file()
            self.assertIn("create.imvu.com", str(cm.exception))
            self.assertIn(sd.SKELETON_FILENAME, str(cm.exception))
        finally:
            sd.candidate_paths = orig
            if old is None: os.environ.pop(sd.ENV_VAR, None)
            else: os.environ[sd.ENV_VAR] = old


if __name__ == "__main__":
    unittest.main()
