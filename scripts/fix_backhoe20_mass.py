#!/usr/bin/env python3
"""Redistribute the backhoe20 upper-structure mass over its parts.

The MJCF export gives ``upper_structure`` the inertia of its whole mesh at one
uniform density (8,200 kg over 13.16 m^3, about 620 kg/m^3): the mostly hollow
cab weighs as much per volume as the counterweight block, and the upper
structure's centre of mass sits only 0.48 m behind the swing axis.  This
script splits the watertight mesh into its shells, groups them into parts
and gives each part an assumed mass (same 8,200 kg in total), then writes the
resulting centre of mass and inertia into the MJCF ``<inertial>`` of
``upper_structure``.  Regenerate the URDF afterwards with
``scripts/mjcf_to_urdf.py``.

The part masses are assumptions for a 20 t class machine, not product data.

    python scripts/fix_backhoe20_mass.py            # edit the MJCF in place
    python scripts/fix_backhoe20_mass.py --check    # verify the MJCF holds it
"""
from __future__ import annotations

import argparse
import hashlib
import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

PKG = Path(__file__).resolve().parents[1] / "assets/models/backhoe20_description"
MJCF = PKG / "mjcf/excavator.xml"
MESH = PKG / "meshes/backhoe20-upper_structure.stl"
MESH_SHA256 = "5c209c4f6934a18b3a3245d7d38ac8e156896a517bb01223e769df6d7f606d5f"

# part -> assumed mass [kg]; total = the export's 8,200 kg.
PART_MASS = {
    "counterweight": 3800.0,  # rear block (cast counterweight)
    "housing": 2000.0,        # engine room: engine, pumps, tanks, valves
    "deck": 1400.0,           # revolving frame plate
    "cab": 600.0,             # operator cab (mostly hollow)
    "tank_box": 400.0,        # front-left fuel tank / tool box
}
TOTAL = 8200.0

_INERTIAL = re.compile(
    r'(<body name="upper_structure"[^>]*>\s*<inertial )pos="[^"]*" mass="([^"]*)" '
    r'fullinertia="[^"]*"(/>)')


def _xyaxes(s: str) -> np.ndarray:
    a = np.array(s.split(), float)
    x = a[:3] / np.linalg.norm(a[:3])
    y = a[3:] - x * (x @ a[3:])
    y /= np.linalg.norm(y)
    return np.stack([x, y, np.cross(x, y)], 1)


def _part(shell) -> str:
    """Part of one shell, by where it sits in the body frame (+y is the rear,
    -y the front with the boom foot, +x the cab side)."""
    c = shell.center_mass
    if c[1] > 2.0:
        return "counterweight"
    if c[1] < 0 and c[0] > 0.4:
        return "cab"
    if c[1] < 0 and c[0] < -0.6:
        return "tank_box"
    if shell.bounds[1][2] <= 0.21 and shell.volume > 1.0:
        return "deck"
    return "housing"


def inertial() -> tuple[np.ndarray, np.ndarray, dict[str, float]]:
    """(centre of mass, inertia about it, part volumes) in the body frame."""
    import trimesh
    root = ET.parse(MJCF).getroot()
    g = next(g for g in root.find(".//body[@name='upper_structure']").findall("geom")
             if g.get("type") == "mesh")
    T = np.eye(4)
    T[:3, :3] = _xyaxes(g.get("xyaxes"))
    T[:3, 3] = np.array(g.get("pos").split(), float)
    mesh = trimesh.load(MESH, force="mesh")
    mesh.apply_transform(T)
    shells = mesh.split(only_watertight=False)
    if not all(s.is_watertight and s.volume > 0 for s in shells):
        raise SystemExit("upper_structure: a shell is not closed; cannot split the mass")
    vol: dict[str, float] = {}
    for s in shells:
        vol[_part(s)] = vol.get(_part(s), 0.0) + s.volume
    if set(vol) != set(PART_MASS):
        raise SystemExit(f"upper_structure parts {sorted(vol)} != {sorted(PART_MASS)}")
    parts = []
    for s in shells:
        rho = PART_MASS[_part(s)] / vol[_part(s)]
        parts.append((rho * s.volume, s.center_mass, rho * s.moment_inertia))
    m = sum(p[0] for p in parts)
    c = sum(p[0] * p[1] for p in parts) / m
    inertia = np.zeros((3, 3))
    for mi, ci, Ii in parts:
        d = ci - c
        inertia += Ii + mi * ((d @ d) * np.eye(3) - np.outer(d, d))
    return c, inertia, vol


def _fmt(x: float) -> str:
    return repr(float(round(x, 6)))  # far coarser than the summation-order noise (~1e-11)


def new_text(text: str) -> str:
    c, inertia, _ = inertial()
    full = [inertia[0, 0], inertia[1, 1], inertia[2, 2],
            inertia[0, 1], inertia[0, 2], inertia[1, 2]]
    m = _INERTIAL.search(text)
    if m is None or abs(float(m.group(2)) - TOTAL) > 1e-6:
        raise SystemExit("upper_structure <inertial> with mass 8200 not found in the MJCF")
    line = (f'{m.group(1)}pos="{" ".join(_fmt(v) for v in c)}" mass="{_fmt(TOTAL)}" '
            f'fullinertia="{" ".join(_fmt(v) for v in full)}"{m.group(3)}')
    return text[:m.start()] + line + text[m.end():]


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true",
                    help="only verify the MJCF holds the redistributed inertia")
    a = ap.parse_args()
    assert abs(sum(PART_MASS.values()) - TOTAL) < 1e-9
    h = hashlib.sha256(MESH.read_bytes()).hexdigest()
    if h != MESH_SHA256:
        raise SystemExit(f"{MESH.name}: not the mesh these parts were defined on ({h})")
    text = MJCF.read_text()
    out = new_text(text)
    if a.check:
        if out != text:
            print(f"{MJCF}: upper_structure inertia is not the redistributed one",
                  file=sys.stderr)
            return 1
        return 0
    if out == text:
        print("already redistributed")
        return 0
    MJCF.write_text(out)
    c, _, vol = inertial()
    print(f"upper_structure centre of mass {np.round(c, 3)} (body frame, +y rear); "
          + ", ".join(f"{k} {PART_MASS[k]:.0f} kg / {vol[k]:.2f} m3" for k in PART_MASS))
    return 0


if __name__ == "__main__":
    sys.exit(main())
