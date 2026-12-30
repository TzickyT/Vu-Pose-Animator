from pathlib import Path
import xml.etree.ElementTree as ET

from pose_animator import append_xaf_transform, quat_from_euler, quat_mul
from imvu_bind import BIND_ROTATIONS, PELVIS_TRANSLATION


def main():
    output = Path(__file__).with_name("Female04_GLB_TPose_Test.xaf")
    animation = ET.Element("ANIMATION", NUMTRACKS="85", DURATION="2")
    for bone_id in range(1, 86):
        track = ET.SubElement(
            animation, "TRACK", BONEID=str(bone_id), NUMKEYFRAMES="1"
        )
        keyframe = ET.SubElement(track, "KEYFRAME", TIME="0")
        translation = PELVIS_TRANSLATION if bone_id == 1 else None
        # IMVU's bind pose has the arms down, while the GLB rest pose has both
        # arms horizontal. Apply the required local quarter-turn to the biceps.
        rotation = BIND_ROTATIONS[bone_id]
        if bone_id in (26, 57):
            rotation = quat_mul(rotation, quat_from_euler(0, 90, 0))
        append_xaf_transform(keyframe, rotation, translation)

    ET.indent(animation)
    body = ET.tostring(animation, encoding="unicode")
    output.write_text(
        f'<HEADER MAGIC="XAF" VERSION="919" />\n{body}\n', encoding="utf-8"
    )
    print(output)


if __name__ == "__main__":
    main()
