"""Anisotropically scale white_yellow_mug.xml.

When the scale is A:
    - height direction (world z) is stretched by A
    - the other two directions (world x, y) are stretched by 0.8 * A

So the factor vector applied in world axes is (0.8A, 0.8A, A).

Always reads from white_yellow_mug.xml.bak so re-running with different SCALE
values won't compound. Edit SCALE below or pass as CLI arg.

Note on rotated collision boxes:
    Most collision boxes carry a `quat`, so their local axes are NOT aligned
    with world x/y/z. Non-uniform scaling can't be applied component-wise to
    `size`; instead each local box axis is rotated into world coordinates and
    the effective stretch along that axis is computed and multiplied onto the
    corresponding half-size. Positions live in the body frame and are scaled
    per world axis directly.

Caveat:
    Because "other directions" use 0.8A, A=1.0 does NOT restore the original
    (it squishes x/y to 0.8). For a true restore use the .bak file.

Usage:
    python scale_mug.py            # uses SCALE below
    python scale_mug.py 1.3        # override scale A

Rollback to original:
    cp white_yellow_mug.xml.bak white_yellow_mug.xml
"""
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

SCALE = 1.31  # A: height *= A, x/y *= 0.8 * A

# Ratio of the non-height (horizontal) stretch relative to A.
HORIZONTAL_RATIO = 0.8

HERE = Path(__file__).parent
XML_PATH = HERE / "white_yellow_mug.xml"
BACKUP_PATH = HERE / "white_yellow_mug.xml.bak"


def quat_to_cols(quat_str: str):
    """MuJoCo quat (w x y z) -> the 3 rotation-matrix columns (local axes in world)."""
    w, x, y, z = (float(v) for v in quat_str.split())
    n = math.sqrt(w * w + x * x + y * y + z * z) or 1.0
    w, x, y, z = w / n, x / n, y / n, z / n
    col0 = (1 - 2 * (y * y + z * z), 2 * (x * y + w * z), 2 * (x * z - w * y))
    col1 = (2 * (x * y - w * z), 1 - 2 * (x * x + z * z), 2 * (y * z + w * x))
    col2 = (2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y))
    return col0, col1, col2


def scale_vec(s: str, factors) -> str:
    """Scale a 3-vector string component-wise by world-axis factors (fx, fy, fz)."""
    return " ".join(f"{float(v) * f:.5f}" for v, f in zip(s.split(), factors))


def scale_box_size(size_str: str, quat_str: str, factors) -> str:
    """Scale a box's local half-sizes by the effective world stretch along each local axis."""
    fx, fy, fz = factors
    cols = quat_to_cols(quat_str)
    out = []
    for h, (cx, cy, cz) in zip((float(v) for v in size_str.split()), cols):
        eff = math.sqrt((fx * cx) ** 2 + (fy * cy) ** 2 + (fz * cz) ** 2)
        out.append(f"{h * eff:.5f}")
    return " ".join(out)


def main(scale: float):
    if not BACKUP_PATH.exists():
        # First run: create backup so future runs always start from the original
        import shutil
        shutil.copy(XML_PATH, BACKUP_PATH)

    fh = HORIZONTAL_RATIO * scale  # x, y factor
    fv = scale                     # z (height) factor
    factors = (fh, fh, fv)

    tree = ET.parse(BACKUP_PATH)
    root = tree.getroot()

    # Visual mesh: scale is a world-axis 3-vector (x y z)
    for mesh in root.iter("mesh"):
        if "scale" in mesh.attrib:
            mesh.set("scale", scale_vec(mesh.attrib["scale"], factors))

    for geom in root.iter("geom"):
        if "pos" in geom.attrib:
            geom.set("pos", scale_vec(geom.attrib["pos"], factors))
        if "size" in geom.attrib:
            size = geom.attrib["size"]
            if len(size.split()) == 3:
                # box: needs rotation-aware scaling (quat defaults to identity)
                quat = geom.attrib.get("quat", "1 0 0 0")
                geom.set("size", scale_box_size(size, quat, factors))
            else:
                # sphere/capsule/cylinder radius etc.: scale by horizontal factor
                geom.set("size", scale_vec(size, [fh] * len(size.split())))

    for site in root.iter("site"):
        if "pos" in site.attrib:
            site.set("pos", scale_vec(site.attrib["pos"], factors))
        if "size" in site.attrib:
            # marker radius (scalar): scale by horizontal factor
            site.set("size", scale_vec(site.attrib["size"], [fh] * len(site.attrib["size"].split())))

    tree.write(XML_PATH, encoding="utf-8", xml_declaration=False)
    print(f"Wrote {XML_PATH.name} with A={scale} -> factors (x,y,z)=({fh:.4f}, {fh:.4f}, {fv:.4f})")


if __name__ == "__main__":
    s = float(sys.argv[1]) if len(sys.argv) > 1 else SCALE
    main(s)
