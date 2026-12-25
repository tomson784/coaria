"""Body clash monitor: body links against the trucks, machine against machine, truck against
truck, the body geometry helpers and the poses of links Genesis merges into a fixed parent
(CPU, no Genesis; docs/contacts.md)."""
import xml.etree.ElementTree as ET

import pytest

np = pytest.importorskip("numpy")

from coaria.robots.clearance import (
    ClashMonitor,
    LinkClashBoxes,
    _primitive_surface,
    body_clash_boxes,
    collision_links,
    merged_link_poses,
    points_in_boxes,
    points_min_gap,
)
from coaria.robots.dump_truck import CAD_TRUCK
from coaria.robots.kinematics import URDFKinematics

URDF = """<robot name="m">
  <link name="base_link"/>
  <link name="body"><collision><geometry><box size="2 1 1"/></geometry></collision></link>
  <link name="wheel"><collision><origin rpy="1.5708 0 0"/>
    <geometry><cylinder radius="0.5" length="0.4"/></geometry></collision></link>
  <link name="arm"><collision><geometry><box size="1 0.2 0.2"/></geometry></collision></link>
  <link name="deco"><visual><geometry><box size="1 1 1"/></geometry></visual></link>
  <joint name="body_fixed" type="fixed"><parent link="base_link"/><child link="body"/>
    <origin xyz="0 0 1"/></joint>
  <joint name="wheel_joint" type="continuous"><parent link="body"/><child link="wheel"/>
    <origin xyz="0.5 0.7 -0.5"/><axis xyz="0 1 0"/></joint>
  <joint name="arm_joint" type="revolute"><parent link="body"/><child link="arm"/>
    <origin xyz="1.5 0 0"/><axis xyz="0 1 0"/><limit lower="-1" upper="1"/></joint>
  <joint name="deco_fixed" type="fixed"><parent link="body"/><child link="deco"/>
    <origin xyz="0 0 1"/></joint>
</robot>"""


def _T(x=0.0, y=0.0, z=0.0):
    T = np.eye(4)
    T[:3, 3] = (x, y, z)
    return T


def _cube(name, half=0.25, spacing=0.05):
    """A cube link `name` (half extent `half`) with samples on its faces."""
    g = np.arange(-half, half + 1e-9, spacing)
    P = np.array([[s * half if a == i else (u if (a + 1) % 3 == i else v) for i in range(3)]
                  for a in range(3) for s in (-1, 1) for u in g for v in g])
    return LinkClashBoxes((name,), np.eye(4)[None], np.full((1, 3), half), {name: P})


def test_collision_links_and_body_boxes():
    assert collision_links(URDF) == ("body", "wheel", "arm")  # no visual-only link
    b = body_clash_boxes(URDF, exclude=("arm",), spacing=0.1)
    assert set(b.links) == {"body", "wheel"} and set(b.points) == {"body", "wheel"}
    # the wheel cylinder sampled on its surface (not the 27 points of its box)
    W = b.points["wheel"]
    assert len(W) > 100
    r = np.hypot(W[:, 0], W[:, 2])  # axis along y after the origin rpy
    assert r.max() == pytest.approx(0.5, abs=1e-4)  # rpy 1.5708: not exactly a quarter turn
    side = np.abs(np.abs(W[:, 1]) - 0.2) > 1e-4  # off the caps
    assert side.any() and np.allclose(r[side], 0.5, atol=1e-4)


def test_primitive_surface_spacing():
    geo = ET.fromstring('<sphere radius="1.0"/>')
    P = _primitive_surface(geo, 0.2)
    assert np.allclose(np.linalg.norm(P, axis=1), 1.0)
    assert len(P) >= 4 * np.pi / 0.04 - 1
    B = _primitive_surface(ET.fromstring('<box size="1 2 3"/>'), 0.5)
    assert np.allclose(np.abs(B).max(axis=0), (0.5, 1.0, 1.5))
    assert _primitive_surface(ET.fromstring('<mesh filename="x.stl"/>'), 0.1) is None


def test_merged_link_poses_walk_fixed_joints_only():
    kin = URDFKinematics(URDF)
    known = {"base_link", "wheel", "arm"}  # Genesis merged body (and deco) into base_link
    out = merged_link_poses(kin, ("body", "deco", "arm"), known.__contains__)
    assert out["arm"][0] == "arm" and np.allclose(out["arm"][1], np.eye(4))
    a, off = out["body"]
    assert a == "base_link" and np.allclose(off, _T(z=1.0))
    a, off = out["deco"]
    assert a == "base_link" and np.allclose(off, _T(z=2.0))
    with pytest.raises(KeyError):  # wheel is behind a moving joint: never merged
        merged_link_poses(kin, ("wheel",), {"base_link"}.__contains__)


def test_points_helpers():
    from coaria.robots.clearance import boxes_from
    B = boxes_from([("a", (0, 0, 0), (2, 2, 2))])
    P = np.array([[0.5, 0, 0], [1.05, 0, 0], [1.2, 0, 0]])
    assert points_in_boxes(P, B).tolist() == [True, False, False]
    assert points_in_boxes(P, B, 0.1).tolist() == [True, True, False]
    assert points_min_gap(np.array([[0.0, 0, 0], [5, 0, 0]]),
                          np.array([[3.0, 4, 0], [5, 0.3, 0]])) == pytest.approx(0.3)
    assert points_min_gap(np.zeros((0, 3)), P) == float("inf")


def _two_machines(near=0.08):
    pos = {"b": 3.0}
    mon = ClashMonitor(near=near)
    mon.add_machine("a", _cube("tool_a"), lambda lk: _T(0.0, 0.0, 1.0))
    mon.add_body("a", _cube("body_a"), lambda lk: _T(0.0, 0.0, 1.0) if lk == "tool_a"
                 else _T(-1.0, 0.0, 1.0))
    mon.add_body("b", _cube("body_b"), lambda lk: _T(pos["b"], 0.0, 1.0))
    return mon, pos


def test_machine_machine_near_and_skip():
    mon, pos = _two_machines()
    mon.update(0.0)  # 2.5 m apart: no near tick, skipped a while
    s = mon.summary()
    assert "bodies" in s and s["bodies"]["machines"]["a/b"]["near_ticks"] == 0
    assert s["pairs"] == {}  # no truck: the work-link section stays as it was
    pos["b"] = 0.55  # faces 0.05 m apart (< near 0.08), boxes apart: a suspected contact
    mon.update(1.0)
    p = mon.summary()["bodies"]["machines"]["a/b"]
    assert p["near_ticks"] == 1 and p["episodes"] == 1 and p["box_overlap_ticks"] == 0
    assert p["min_gap_m"] == pytest.approx(0.05, abs=1e-6)
    assert p["worst"] == {"links": ["tool_a", "body_b"], "t": 1.0}
    pos["b"] = 0.45  # overlapping boxes: near and a box overlap
    mon.update(1.01)
    p = mon.summary()["bodies"]["machines"]["a/b"]
    assert p["near_ticks"] == 2 and p["box_overlap_ticks"] == 1 and p["episodes"] == 1
    pos["b"] = 0.65  # 0.15 m apart: clear again; a new approach is a second episode
    mon.update(1.02)
    pos["b"] = 0.52
    mon.update(1.03)
    p = mon.summary()["bodies"]["machines"]["a/b"]
    assert p["near_ticks"] == 3 and p["episodes"] == 2
    assert mon.summary()["bodies"]["near_ticks"] == 3


def test_body_truck_depth_and_truck_truck():
    mon = ClashMonitor()
    body = _cube("frame")
    pos = {"p": (0.0, 0.0, CAD_TRUCK.floor_plate_top_z - 0.03 + 0.25)}  # bottom 0.03 m in
    mon.add_body("loader", body, lambda lk: _T(*pos["p"]))
    ty = {"b": 10.0}
    mon.add_truck("ta", CAD_TRUCK, lambda: np.eye(4))
    mon.add_truck("tb", CAD_TRUCK, lambda: _T(0.0, ty["b"], 0.0))
    mon.update(0.0)
    s = mon.summary()["bodies"]
    p = s["pairs"]["loader/ta"]
    assert p["contact_ticks"] == 1 and p["max_depth_m"] == pytest.approx(0.03, abs=1e-6)
    assert p["worst"]["link"] == "frame"
    assert s["pairs"]["loader/tb"]["contact_ticks"] == 0
    assert s["trucks"]["ta/tb"]["contact_ticks"] == 0
    ty["b"] = 2.0  # side boards (half width about 1.3 m) overlap
    mon.reset()
    mon.update(0.0)
    t = mon.summary()["bodies"]["trucks"]["ta/tb"]
    assert t["contact_ticks"] == 1 and t["max_depth_m"] > 0.1 and len(t["worst"]["parts"]) == 2
    assert "box_overlap_ticks" not in t
    assert mon.summary()["bodies"]["contact_ticks"] == 2  # body / truck + truck / truck


def test_no_bodies_keeps_the_old_summary():
    mon = ClashMonitor()
    mon.add_machine("exc", _cube("tool"), lambda lk: _T(50.0))
    mon.add_truck("truck", CAD_TRUCK, lambda: np.eye(4))
    mon.update(0.0)
    s = mon.summary()
    assert "bodies" not in s and set(s["pairs"]) == {"exc/truck"}


def test_demo_check_bodies_are_notes_only():
    import importlib.util
    import sys
    from pathlib import Path
    path = Path(__file__).resolve().parents[1] / "scripts" / "demo_checks.py"
    spec = importlib.util.spec_from_file_location("demo_checks_bodies", path)
    dc = importlib.util.module_from_spec(spec)
    sys.modules["demo_checks_bodies"] = dc
    spec.loader.exec_module(dc)
    clear = {"contact_ticks": 0, "max_depth_m": 0.0, "worst": {}}
    r = {"machine_contacts": {"pairs": {}, "bodies": {
        "pairs": {"loader/truck_a": clear}, "trucks": {"truck_a/truck_b": clear},
        "machines": {"excavator/loader": {"near_ticks": 0, "min_gap_m": None, "worst": {}}},
        "near_m": 0.08}}}
    assert dc.check_report(r) == []
    bo = r["machine_contacts"]["bodies"]
    bo["pairs"]["loader/truck_a"] = {"contact_ticks": 4, "max_depth_m": 0.4,
                                     "worst": {"link": "front_frame", "part": "frame", "t": 3.0}}
    bo["trucks"]["truck_a/truck_b"] = {"contact_ticks": 2, "max_depth_m": 0.2,
                                       "worst": {"parts": ["cab", "tailgate"], "t": 5.0}}
    bo["machines"]["excavator/loader"] = {"near_ticks": 7, "min_gap_m": 0.01,
                                          "worst": {"links": ["bucket_link", "boom"], "t": 9.0}}
    out = dc.check_report(r)
    assert [lv for lv, _ in out] == ["注意", "注意", "注意"]  # no NG until measured
    assert "front_frame" in out[0][1] and "cab" in out[1][1] and "bucket_link" in out[2][1]
