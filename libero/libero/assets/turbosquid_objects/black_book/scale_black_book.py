"""Uniformly scale black_book.xml (visual mesh, collision box, geom/site positions).

Always reads from black_book.xml.bak so re-running won't compound.

Usage:
    python scale_black_book.py          # uses SCALE below
    python scale_black_book.py 0.7      # override
    python scale_black_book.py 1.0      # restore original
"""
import shutil
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

SCALE = 1.12

HERE = Path(__file__).parent
XML_PATH = HERE / "black_book.xml"
BACKUP_PATH = HERE / "black_book.xml.bak"


def sc_all(s: str, k: float) -> str:
    return " ".join(f"{float(v) * k:.5f}" for v in s.split())


def main(k: float):
    if not BACKUP_PATH.exists():
        shutil.copy(XML_PATH, BACKUP_PATH)

    tree = ET.parse(BACKUP_PATH)
    root = tree.getroot()

    # Visual mesh: uniform scale on all 3 axes
    for mesh in root.iter("mesh"):
        if "scale" in mesh.attrib:
            mesh.set("scale", sc_all(mesh.attrib["scale"], k))

    # Geoms: scale positions and primitive sizes (collision box). Uniform scale
    # leaves the box's quat untouched.
    for geom in root.iter("geom"):
        if "pos" in geom.attrib:
            geom.set("pos", sc_all(geom.attrib["pos"], k))
        if geom.attrib.get("type") in ("box", "cylinder", "sphere") and "size" in geom.attrib:
            geom.set("size", sc_all(geom.attrib["size"], k))

    # Sites (bottom/top/horizontal_radius encode object extents for placement)
    for site in root.iter("site"):
        if "pos" in site.attrib:
            site.set("pos", sc_all(site.attrib["pos"], k))

    tree.write(XML_PATH, encoding="utf-8", xml_declaration=False)
    print(f"Wrote {XML_PATH.name} with uniform scale={k}")


if __name__ == "__main__":
    k = float(sys.argv[1]) if len(sys.argv) > 1 else SCALE
    main(k)
