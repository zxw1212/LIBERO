"""Scale all collision box pos/size and the visual mesh scale of white_yellow_mug.xml.

Always reads from white_yellow_mug.xml.bak so re-running with different SCALE values
won't compound. Edit SCALE below or pass as CLI arg.

Usage:
    python scale_mug.py            # uses SCALE below (default 1.5)
    python scale_mug.py 2.0        # override scale
    python scale_mug.py 1.0        # restore original size

Rollback to original:
    cp white_yellow_mug.xml.bak white_yellow_mug.xml
"""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

SCALE = 1.5

HERE = Path(__file__).parent
XML_PATH = HERE / "white_yellow_mug.xml"
BACKUP_PATH = HERE / "white_yellow_mug.xml.bak"


def sc(s: str, k: float) -> str:
    return " ".join(f"{float(v) * k:.5f}" for v in s.split())


def main(scale: float):
    if not BACKUP_PATH.exists():
        # First run: create backup so future runs always start from the original
        XML_PATH.replace(BACKUP_PATH)
        BACKUP_PATH.replace(BACKUP_PATH)  # no-op; just for clarity
        # Re-create xml from backup so we can write to it
        import shutil
        shutil.copy(BACKUP_PATH, XML_PATH)

    tree = ET.parse(BACKUP_PATH)
    root = tree.getroot()

    for mesh in root.iter("mesh"):
        if "scale" in mesh.attrib:
            mesh.set("scale", sc(mesh.attrib["scale"], scale))

    for geom in root.iter("geom"):
        for k in ("pos", "size"):
            if k in geom.attrib:
                geom.set(k, sc(geom.attrib[k], scale))

    for site in root.iter("site"):
        for k in ("pos", "size"):
            if k in site.attrib:
                site.set(k, sc(site.attrib[k], scale))

    tree.write(XML_PATH, encoding="utf-8", xml_declaration=False)
    print(f"Wrote {XML_PATH.name} with scale={scale}")


if __name__ == "__main__":
    s = float(sys.argv[1]) if len(sys.argv) > 1 else SCALE
    main(s)
