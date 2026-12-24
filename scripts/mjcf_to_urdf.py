"""Regenerate the URDF of an MJCF CAD export (coaria.robots.mjcf_urdf).

  PYTHONPATH=src .venv/bin/python scripts/mjcf_to_urdf.py            # backhoe20 (cad_backhoe20)
  PYTHONPATH=src .venv/bin/python scripts/mjcf_to_urdf.py --check    # exit 1 if it differs

Reads assets/models/backhoe20_description/mjcf/excavator.xml and writes
assets/models/backhoe20_description/urdf/backhoe20.urdf (name mapping in
coaria.robots.mjcf_urdf.BACKHOE20_LINKS / BACKHOE20_JOINTS).
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "src"))

from coaria.robots.mjcf_urdf import BACKHOE20, convert

PKG = ROOT / "assets" / "models" / "backhoe20_description"


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--mjcf", default=str(PKG / "mjcf" / "excavator.xml"))
    ap.add_argument("--out", default=str(PKG / "urdf" / "backhoe20.urdf"))
    ap.add_argument("--check", action="store_true", help="compare only, write nothing")
    args = ap.parse_args()
    text = convert(args.mjcf, **BACKHOE20)
    out = Path(args.out)
    if args.check:
        same = out.is_file() and out.read_text() == text
        print(f"{out}: {'up to date' if same else 'DIFFERS'}")
        return 0 if same else 1
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(text)
    print(out, len(text), "bytes")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
