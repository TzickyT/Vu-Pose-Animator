import re, tempfile, unittest
from pathlib import Path
import xml.etree.ElementTree as ET

import couple_export as ce


def body(text):
    return text.split("\r\n", 1)[1]


class CoupleExportTests(unittest.TestCase):
    def test_xsf_is_wellformed_and_counts_match(self):
        text = ce.build_couple_xsf([[1, 2, 3], [4, 5, 6]])
        self.assertTrue(text.startswith('<HEADER MAGIC="XSF" VERSION="919"'))
        root = ET.fromstring(body(text))
        bones = root.findall("BONE")
        self.assertEqual(int(root.get("NUMBONES")), len(bones))
        self.assertEqual(len(bones), 9)
        ids = [int(b.get("ID")) for b in bones]
        self.assertEqual(ids, list(range(9)))
        for b in bones:
            self.assertEqual(int(b.get("NUMCHILDS")), len(b.findall("CHILDID")))

    def test_handles_carry_requested_translation(self):
        root = ET.fromstring(body(ce.build_couple_xsf([[1, 2, 3], [4.5, -5, 6]])))
        by_name = {b.get("NAME"): b for b in root.findall("BONE")}
        self.assertEqual(by_name["Handle01"].findtext("TRANSLATION"), "1 2 3")
        self.assertEqual(by_name["Handle02"].findtext("TRANSLATION"), "4.5 -5 6")
        self.assertEqual(by_name["Handle01"].findtext("LOCALTRANSLATION"), "-1 -2 -3")

    def test_expected_node_names(self):
        root = ET.fromstring(body(ce.build_couple_xsf([[0, 0, 0], [0, 0, 0]])))
        names = {b.get("NAME") for b in root.findall("BONE")}
        for n in ("Catcher01.Standing", "Handle01", "Pitcher01.Standing", "Seat01.Red",
                  "Catcher02.Standing", "Handle02", "Pitcher02.Standing", "Seat02.Blue"):
            self.assertIn(n, names)

    def test_parent_child_links_consistent(self):
        root = ET.fromstring(body(ce.build_couple_xsf([[0, 0, 0]])))
        bones = {int(b.get("ID")): b for b in root.findall("BONE")}
        for i, b in bones.items():
            parent = int(b.findtext("PARENTID"))
            if parent >= 0:
                kids = [int(c.text) for c in bones[parent].findall("CHILDID")]
                self.assertIn(i, kids)

    def test_no_negative_zero(self):
        self.assertNotIn("-0 ", ce.build_couple_xsf([[0, -0.0, 0]]).replace("-0.", "x"))

    def test_bad_handle_rejected(self):
        with self.assertRaises(ValueError):
            ce.build_couple_xsf([[1, 2]])

    def test_floor_xmf_wellformed(self):
        text = ce.build_floor_xmf(half_extent=100)
        self.assertTrue(text.startswith('<HEADER MAGIC="XMF" VERSION="919"'))
        root = ET.fromstring(body(text))
        sub = root.find("SUBMESH")
        self.assertEqual(len(sub.findall("VERTEX")), int(sub.get("NUMVERTICES")))
        self.assertEqual(len(sub.findall("FACE")), int(sub.get("NUMFACES")))
        for f in sub.findall("FACE"):
            for v in f.get("VERTEXID").split():
                self.assertLess(int(v), 4)

    def test_files_load_with_app_parsers(self):
        import pose_animator as m
        with tempfile.TemporaryDirectory() as d:
            xsf = Path(d) / "s.xsf"; xmf = Path(d) / "f.xmf"
            ce.save_couple_xsf(xsf, [[0, 0, 0], [1, 1, 1]]); ce.save_floor_xmf(xmf)
            self.assertTrue(m.parse_skeleton(str(xsf)))
            mesh = m.parse_xmf(str(xmf))
            self.assertEqual(len(mesh.vertices), 4); self.assertEqual(len(mesh.faces), 2)


if __name__ == "__main__":
    unittest.main()
