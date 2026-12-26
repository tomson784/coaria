"""URDF variant for the Nyx renderer (gs-nyx-plugin 0.1.12; docs/architecture.md §8.5).

Nyx addresses the parts of a URDF by link name only, so of a link with several <visual> elements
(e.g. body, paint and glass of a cab) only one is drawn. Here every further visual moves to a
child link of its own, fixed to the original link. Load the result with merge_fixed_links=False.
Rendering only: the extra links carry a negligible mass, and the link list differs from the
original model.
"""
from __future__ import annotations

import os
import xml.etree.ElementTree as ET
from pathlib import Path

_MASS = "1e-3"
_INERTIA = "1e-6"


def srgb_to_linear(c: float) -> float:
    """sRGB transfer function (IEC 61966-2-1), one channel in 0..1."""
    return c / 12.92 if c <= 0.04045 else ((c + 0.055) / 1.055) ** 2.4


def split_visuals(text: str, linear_colors: bool = False) -> str:
    """URDF text with at most one visual per link; `linear_colors` converts the sRGB material
    colours to linear values (alpha unchanged)."""
    root = ET.fromstring(text)
    names = {e.get("name") for e in root if e.tag in ("link", "joint")}
    for link in root.findall("link"):
        for k, visual in enumerate(link.findall("visual")[1:], 1):
            name = f"{link.get('name')}__visual{k}"
            if name in names or f"{name}_joint" in names:
                raise ValueError(f"URDF already has a link or joint named {name}")
            link.remove(visual)
            child = ET.SubElement(root, "link", name=name)
            inertial = ET.SubElement(child, "inertial")
            ET.SubElement(inertial, "mass", value=_MASS)
            ET.SubElement(inertial, "inertia", ixx=_INERTIA, iyy=_INERTIA, izz=_INERTIA,
                          ixy="0", ixz="0", iyz="0")
            child.append(visual)
            joint = ET.SubElement(root, "joint", name=f"{name}_joint", type="fixed")
            ET.SubElement(joint, "parent", link=link.get("name"))
            ET.SubElement(joint, "child", link=name)
    if linear_colors:
        for color in root.iter("color"):
            r, g, b, a = color.get("rgba").split()
            color.set("rgba", " ".join([f"{srgb_to_linear(float(c)):.6f}" for c in (r, g, b)]
                                       + [a]))
    return ET.tostring(root, encoding="unicode")


def write_nyx_urdf(src: Path, linear_colors: bool = False) -> Path:
    """Write the variant next to `src` (relative mesh paths stay valid) and return its path."""
    dst = src.with_name(f"{src.stem}_nyx{'_lin' if linear_colors else ''}.urdf")
    text = split_visuals(src.read_text(encoding="utf-8"), linear_colors)
    if not dst.exists() or dst.read_text(encoding="utf-8") != text:
        tmp = dst.with_name(f".{dst.name}.{os.getpid()}.tmp")
        tmp.write_text(text, encoding="utf-8")
        os.replace(tmp, dst)
    return dst
