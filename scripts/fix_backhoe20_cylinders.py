#!/usr/bin/env python3
"""Close the rod/barrel gap of the backhoe20 hydraulic cylinders.

The MJCF export's rod meshes overlap their barrels by only 0.2 m at stroke 0,
so the rod's inner end leaves the barrel mouth over most of the stroke
(up to 0.27 m of visible gap).  This script edits the exported STLs once:

* every rod: the inner end of the plain shaft is moved further into the
  barrel along the slide axis (vertices below ``cut`` are shifted);
* the boom barrels: the gland (mouth) end is moved outward by ``BOOM_MOUTH``,
  because their tube is barely longer than the stroke range in use.

Only visual meshes change (the cylinders are ``contype=0``; their masses and
inertias are written in the MJCF), so the URDF, joints, closures and physics
are unchanged.  The input must be the original export (SHA-256 checked);
running it on already-edited meshes is refused.

    python scripts/fix_backhoe20_cylinders.py            # edit in place
    python scripts/fix_backhoe20_cylinders.py --check    # verify edited meshes
"""
from __future__ import annotations

import argparse
import hashlib
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1] / "assets/models/backhoe20_description"
MJCF = PKG / "mjcf/excavator.xml"

# rod body -> (cut [m] along the slide axis in the rod frame, inward shift [m]).
# Shaft radius is constant between the inner end and the cut; the cut must not
# fold a face that straddles it (checked: a face normal may not turn over).
ROD_SHIFT = {
    "boom_cyl_l_rod": (1.30, 0.28),
    "boom_cyl_r_rod": (1.30, 0.28),
    "arm_cyl_rod": (1.75, 0.50),
    "bucket_cyl_rod": (1.80, 0.50),
}
# barrel body -> (cut [m] in the rod frame at stroke 0, outward shift [m]).
BOOM_MOUTH = 0.06
BARREL_SHIFT = {
    "boom_cyl_l_barrel": (1.12, BOOM_MOUTH),
    "boom_cyl_r_barrel": (1.12, BOOM_MOUTH),
}

ORIGINAL_SHA256 = {
    "backhoe20-boom_cyl_l_rod.stl":
        "3fe97d6606d5f68131a8fb8ca835ef3b2fdf0dd665ecf924fcdd46a0352de868",
    "backhoe20-boom_cyl_r_rod.stl":
        "b65f60fc75e17b91306654635d96d6d5df20c533ec56ac2c3b0391dc98d2933b",
    "backhoe20-arm_cyl_rod.stl":
        "bc2e6b42ef5f95f99d5bea38a0cb8dd857e6c11fdc524a4a16db0febc68321d1",
    "backhoe20-bucket_cyl_rod.stl":
        "895bb661c25966ffa5fcf9d46aa1ae7d51f187bb098abc02980ca64e99da0b97",
    "backhoe20-boom_cyl_l_barrel.stl":
        "5ffa7a22cbb7a0d6ec7f2a9c95db56fb19620d2b25cd6389fa11784dbd81be35",
    "backhoe20-boom_cyl_r_barrel.stl":
        "508a17af77f027bc1947c55996515ef7247d3324ba94a0b330050df16c508545",
}
EDITED_SHA256 = {
    "backhoe20-boom_cyl_l_rod.stl":
        "e14ed508a917ad01132230411b61d30cce9c5f9b9cc54c040fed476feb7cf643",
    "backhoe20-boom_cyl_r_rod.stl":
        "6c23e2165ddb85b663d74884c93a94033f5ea72a18b2845a85f001c30640cb8f",
    "backhoe20-arm_cyl_rod.stl":
        "e350129d47875bbfd0d83e271b13da587f7e118aeec8cfe0e3c8f71ba5b8a172",
    "backhoe20-bucket_cyl_rod.stl":
        "8351a6d452c7af46aeb1346d4348ee1392a05d8072239bf6a0776e91a0ec6452",
    "backhoe20-boom_cyl_l_barrel.stl":
        "06b3e08b0b18702413748c2512adaffca3f43f4ee5666debbfc334333cd49851",
    "backhoe20-boom_cyl_r_barrel.stl":
        "52361647c74bfec34486e202acb780a0076b42cebf28a5f952fe5b02c779f767",
}


def _xyaxes(s: str) -> np.ndarray:
    a = np.array(s.split(), float)
    x = a[:3] / np.linalg.norm(a[:3])
    y = a[3:] - x * (x @ a[3:])
    y /= np.linalg.norm(y)
    return np.stack([x, y, np.cross(x, y)], 1)


def _sha(p: Path) -> str:
    return hashlib.sha256(p.read_bytes()).hexdigest()


def _body(root, name):
    b = root.find(f".//body[@name='{name}']")
    if b is None:
        raise SystemExit(f"body {name} not in {MJCF}")
    return b


def _geom(body):
    g = body.find("geom")
    return (_xyaxes(g.get("xyaxes")), np.array(g.get("pos").split(), float),
            PKG / "meshes" / ("backhoe20-" + g.get("mesh").split("-", 1)[1] + ".stl"))


def edits() -> dict[Path, tuple[np.ndarray, float, float, int]]:
    """mesh file -> (unit axis in mesh coords, cut, shift, side), side=-1:
    move vertices below cut by -shift; side=+1: above cut by +shift (all along
    the rod-frame slide axis)."""
    root = ET.parse(MJCF).getroot()
    out = {}
    for rod, (cut, d) in ROD_SHIFT.items():
        R, p, f = _geom(_body(root, rod))
        ax = R.T @ np.array([0.0, 0.0, 1.0])       # rod-frame z in mesh coords
        out[f] = (ax, cut - (R.T @ p) @ ax, d, -1)
    for bar, (cut, d) in BARREL_SHIFT.items():
        b = _body(root, bar)
        rod = b.find("body")
        Rr = _xyaxes(rod.get("xyaxes"))
        pr = np.array(rod.get("pos").split(), float)
        R, p, f = _geom(b)
        z = Rr @ np.array([0.0, 0.0, 1.0])          # slide axis in barrel frame
        ax = R.T @ z
        out[f] = (ax, cut + pr @ z - (R.T @ p) @ ax, d, +1)
    return out


def apply(path: Path, ax, cut, d, side) -> object:
    import trimesh
    m = trimesh.load(path, force="mesh", process=False)
    v = np.asarray(m.vertices, float).copy()
    s = v @ ax
    sel = s < cut if side < 0 else s > cut
    v[sel] += side * d * ax
    n0 = np.asarray(m.face_normals).copy()
    m.vertices = v
    flipped = int(((np.asarray(m.face_normals) * n0).sum(1) < 0).sum())
    if flipped:
        raise SystemExit(f"{path.name}: the cut folds {flipped} face(s); move the cut")
    return m


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true",
                    help="only verify the committed meshes are the edited ones")
    a = ap.parse_args()
    plan = edits()
    names = {f.name for f in plan}
    assert names == set(ORIGINAL_SHA256), names
    if a.check:
        bad = [n for n in sorted(names) if _sha(PKG / "meshes" / n) != EDITED_SHA256[n]]
        for n in bad:
            print(f"not the edited mesh: {n}", file=sys.stderr)
        return 1 if bad else 0
    for f, (ax, cut, d, side) in plan.items():
        h = _sha(f)
        if h == EDITED_SHA256[f.name]:
            print(f"already edited: {f.name}")
            continue
        if h != ORIGINAL_SHA256[f.name]:
            raise SystemExit(f"{f.name}: not the original export (sha256 {h})")
        apply(f, ax, cut, d, side).export(f)
        print(f"edited {f.name}: {'-' if side < 0 else '+'}{d:.2f} m beyond cut")
    return 0


if __name__ == "__main__":
    sys.exit(main())
