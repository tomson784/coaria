"""URDF variant for the Nyx renderer: one visual per link."""
import xml.etree.ElementTree as ET

import pytest

from coaria.robots.nyx_urdf import split_visuals, srgb_to_linear, write_nyx_urdf


def _visual(mesh, rgba):
    return (f'<visual><origin xyz="1 2 3" rpy="0 0 0"/><geometry><mesh filename="{mesh}"/>'
            f'</geometry><material name="{mesh}"><color rgba="{rgba}"/></material></visual>')


URDF = ('<robot name="r"><link name="body">' + _visual("a.stl", "0.2 0.2 0.2 1")
        + _visual("b.stl", "1 0.7 0 1") + _visual("c.stl", "0.4 0.5 0.6 0.4")
        + '</link><link name="arm">' + _visual("d.stl", "0 0 0 1") + '</link>'
        '<joint name="j" type="revolute"><parent link="body"/><child link="arm"/></joint></robot>')


def test_every_visual_is_kept_on_its_own_link():
    root = ET.fromstring(split_visuals(URDF))
    assert all(len(link.findall("visual")) <= 1 for link in root.findall("link"))
    assert sorted(m.get("filename") for m in root.iter("mesh")) == [
        "a.stl", "b.stl", "c.stl", "d.stl"]
    fixed = [(j.find("parent").get("link"), j.find("child").get("link"))
             for j in root.findall("joint") if j.get("type") == "fixed"]
    assert fixed == [("body", "body__visual1"), ("body", "body__visual2")]
    # no joint offset: the visual keeps its pose relative to the original link
    assert all(j.find("origin") is None for j in root.findall("joint"))
    assert [j.get("name") for j in root.findall("joint") if j.get("type") != "fixed"] == ["j"]


def test_linear_colors_keep_alpha():
    root = ET.fromstring(split_visuals(URDF, linear_colors=True))
    rgba = {m.get("name"): [float(c) for c in m.find("color").get("rgba").split()]
            for m in root.iter("material")}
    assert rgba["c.stl"] == pytest.approx([srgb_to_linear(c) for c in (0.4, 0.5, 0.6)] + [0.4],
                                          abs=1e-6)
    assert srgb_to_linear(0.0) == 0.0 and srgb_to_linear(1.0) == pytest.approx(1.0)


def test_name_clash_is_refused():
    with pytest.raises(ValueError, match="body__visual1"):
        split_visuals(URDF.replace('name="arm"', 'name="body__visual1"'))


def test_write_is_idempotent(tmp_path):
    src = tmp_path / "m.urdf"
    src.write_text(URDF)
    first = write_nyx_urdf(src)
    assert first == write_nyx_urdf(src) and first.parent == tmp_path
    assert src.read_text() == URDF
