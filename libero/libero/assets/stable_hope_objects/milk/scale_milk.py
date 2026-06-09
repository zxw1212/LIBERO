"""Scale the height (world-Y) and front-back depth (world-Z) of milk.xml.

Always reads from milk.xml.bak so re-running won't compound.

Usage:
    python scale_milk.py                # uses SCALE_Y / SCALE_Z below  高 / 厚
    python scale_milk.py 0.5 0.8        # override both
    python scale_milk.py 1.0 1.0        # restore original
"""
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np

SCALE_Y = 0.8   # height
SCALE_Z = 0.8   # front-back depth

HERE = Path(__file__).parent
XML_PATH = HERE / "milk.xml"
BACKUP_PATH = HERE / "milk.xml.bak"


def sc_idx(s: str, idx: int, k: float) -> str:
    vals = s.split()
    vals[idx] = f"{float(vals[idx]) * k:.5f}"
    return " ".join(vals)


def world_axis_local_idx(quat_str: str, world_axis: int) -> int:
    """Return which local size index most aligns with the given world axis (0=X,1=Y,2=Z)."""
    w, x, y, z = map(float, quat_str.split())
    R = np.array([
        [1-2*(y*y+z*z), 2*(x*y-w*z),   2*(x*z+w*y)],
        [2*(x*y+w*z),   1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y),   2*(y*z+w*x),   1-2*(x*x+y*y)]
    ])
    return int(np.argmax(np.abs(R[world_axis, :])))


def main(ky: float, kz: float):
    if not BACKUP_PATH.exists():
        shutil.copy(XML_PATH, BACKUP_PATH)

    tree = ET.parse(BACKUP_PATH)
    root = tree.getroot()

    # Visual mesh: scale Y and Z
    for mesh in root.iter("mesh"):
        if "scale" in mesh.attrib:
            s = mesh.attrib["scale"]
            s = sc_idx(s, 1, ky)
            s = sc_idx(s, 2, kz)
            mesh.set("scale", s)

    for geom in root.iter("geom"):
        if "pos" in geom.attrib:
            p = geom.attrib["pos"]
            p = sc_idx(p, 1, ky)
            p = sc_idx(p, 2, kz)
            geom.set("pos", p)
        if geom.attrib.get("type") == "box" and "size" in geom.attrib:
            quat = geom.attrib.get("quat", "1 0 0 0")
            y_idx = world_axis_local_idx(quat, 1)
            z_idx = world_axis_local_idx(quat, 2)
            s = geom.attrib["size"]
            s = sc_idx(s, y_idx, ky)
            if z_idx != y_idx:
                s = sc_idx(s, z_idx, kz)
            geom.set("size", s)

    for site in root.iter("site"):
        if "pos" in site.attrib:
            p = site.attrib["pos"]
            p = sc_idx(p, 1, ky)
            p = sc_idx(p, 2, kz)
            site.set("pos", p)

    tree.write(XML_PATH, encoding="utf-8", xml_declaration=False)
    print(f"Wrote {XML_PATH.name} with scale_y={ky} scale_z={kz}")


if __name__ == "__main__":
    ky = float(sys.argv[1]) if len(sys.argv) > 1 else SCALE_Y
    kz = float(sys.argv[2]) if len(sys.argv) > 2 else SCALE_Z
    main(ky, kz)
