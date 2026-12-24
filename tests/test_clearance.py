"""Clearance geometry, clash monitor, physical crawler work-link colliders and their contact
masks (CPU, no Genesis; docs/contacts.md)."""
import xml.etree.ElementTree as ET
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.robots.clearance import (
    TOOL_CONTACT_BIT,
    WORK_LINKS,
    ClashMonitor,
    LinkClashBoxes,
    _pose_T,
    boxes_from,
    fit_boxes,
    link_clash_boxes,
    link_collision_points,
    link_geometry,
    obb_depth,
    points_depth,
    truck_guard_box,
    truck_part_boxes,
    truck_wall_boxes,
)
from coaria.robots.dump_truck import CAD_TRUCK, truck_urdf


def _rot(yaw):
    return _pose_T(0.0, 0.0, yaw)


def test_obb_depth_overlap_separation_rotation():
    a = boxes_from([("a", (0, 0, 0), (2, 2, 2))])
    assert obb_depth(a, boxes_from([("b", (1.5, 0, 0), (2, 2, 2))]))[0, 0] == pytest.approx(0.5)
    assert obb_depth(a, boxes_from([("b", (2.5, 0, 0), (2, 2, 2))]))[0, 0] == pytest.approx(-0.5)
    # far apart: culled, still negative
    assert obb_depth(a, boxes_from([("b", (20, 0, 0), (2, 2, 2))]))[0, 0] < 0
    # a unit box turned 45 deg about z, its corner 0.2 m into the face x = 1 of `a`
    b = boxes_from([("b", (0, 0, 0), (1, 1, 1))]).transformed(_rot(np.pi / 4))
    c = 1.0 + np.sqrt(0.5) - 0.2
    b = boxes_from([("b", (0, 0, 0), (1, 1, 1))]).transformed(
        _pose_T(c, 0.0, np.pi / 4))
    assert obb_depth(a, b)[0, 0] == pytest.approx(0.2, abs=1e-9)
    # symmetric
    assert obb_depth(b, a)[0, 0] == pytest.approx(0.2, abs=1e-9)
    # a thin wall straddled by a box: depth is the smaller way out, not the wall thickness
    wall = boxes_from([("w", (0, 0, 0), (0.08, 4, 2))])
    blk = boxes_from([("k", (0.1, 0, 0.8), (1.0, 0.5, 0.6))])  # 0.5 m below the wall top
    assert obb_depth(blk, wall)[0, 0] == pytest.approx(min(0.5, 0.04 + 0.6, 0.04 + 0.4))


def test_truck_parts():
    tb = truck_part_boxes(CAD_TRUCK)
    assert tb.labels == ("frame", "tailgate", "front_guard", "side_left", "side_right", "cab")
    top = dict(zip(tb.labels, (tb.c + tb.h)[:, 2], strict=True))
    assert top["frame"] == pytest.approx(CAD_TRUCK.floor_z)
    assert top["tailgate"] == pytest.approx(CAD_TRUCK.rim_z)
    assert top["side_left"] == pytest.approx(CAD_TRUCK.rim_z)
    assert top["front_guard"] == pytest.approx(CAD_TRUCK.floor_z + CAD_TRUCK.guard_height)
    assert top["cab"] == pytest.approx(CAD_TRUCK.cab_z[1])
    side = dict(zip(tb.labels, (tb.c + tb.h)[:, 1], strict=True))
    assert side["side_left"] == pytest.approx(CAD_TRUCK.outer_half_width)
    assert len(truck_wall_boxes(CAD_TRUCK)) == 4
    (c, s) = truck_guard_box(CAD_TRUCK)
    assert c[2] - s[2] / 2 == pytest.approx(CAD_TRUCK.rim_z)
    assert c[2] + s[2] / 2 == pytest.approx(CAD_TRUCK.floor_z + CAD_TRUCK.guard_height)


def _urdf_boxes(urdf: str, hinge_z: float = 0.0) -> list[tuple[str, np.ndarray, np.ndarray]]:
    """(link, centre, size) of the URDF's collision boxes; the bed link's z shifted by hinge_z (its
    origin is the hinge, x of the hinge added too)."""
    from coaria.robots.dump_truck import TippingBed
    out = []
    for lk in ET.fromstring(urdf).findall("link"):
        for col in lk.findall("collision"):
            b = col.find("geometry/box")
            if b is None:
                continue
            c = np.array([float(v) for v in col.find("origin").get("xyz").split()])
            if lk.get("name") == "bed":
                c += (TippingBed().hinge[0], 0.0, TippingBed().hinge[1])
            out.append((lk.get("name"), c, np.array([float(v) for v in b.get("size").split()])))
    return out


def test_truck_urdf_has_a_hollow_bed():
    """truck_urdf: frame, the hollow bed (floor plate, tailgate, front guard from the floor to its
    top, side boards) and cab; nothing between the floor and the rim inside the walls. With the
    tipping bed, the floor and the walls are on the bed link. The monitor's parts
    (`truck_part_boxes(floor=True)`) are the same boxes."""
    from coaria.robots.dump_truck import (
        BED_FLOOR_THICKNESS,
        TippingBed,
        bed_collision_boxes,
        truck_collision_boxes,
    )
    s = CAD_TRUCK
    named = truck_collision_boxes(s)
    assert [n for n, _, _ in named] == ["frame", "floor", "tailgate", "front_guard", "side_left",
                                        "side_right", "cab"]
    for tb in (None, TippingBed()):
        got = _urdf_boxes(truck_urdf(s, tipping_bed=tb))
        assert len(got) == 7
        for (lk, c, sz), (n, c0, s0) in zip(sorted(got, key=lambda g: tuple(g[1])),
                                             sorted(named, key=lambda g: tuple(g[1])), strict=True):
            assert np.allclose(c, c0, atol=2e-3) and np.allclose(sz, s0, atol=2e-3), n
            if tb is not None:
                assert lk == ("bed" if n in {b for b, _, _ in bed_collision_boxes(s)} else "chassis")
        # bed interior (inner floor, above the floor up to the rim) is free of colliders
        P = np.array([[x, y, z] for x in np.linspace(s.bed_x[0] + 0.01, s.bed_x[1] - 0.01, 9)
                      for y in np.linspace(s.bed_y[0] + 0.01, s.bed_y[1] - 0.01, 5)
                      for z in np.linspace(s.floor_plate_top_z + 0.01, s.rim_z, 5)])
        for _, c, sz in got:
            assert not np.all(np.abs(P - c) < sz / 2, axis=1).any()
    tops = {n: c[2] + sz[2] / 2 for n, c, sz in named}
    bots = {n: c[2] - sz[2] / 2 for n, c, sz in named}
    assert tops["floor"] == pytest.approx(s.floor_plate_top_z)
    assert bots["floor"] == pytest.approx(s.floor_plate_top_z - BED_FLOOR_THICKNESS)
    assert CAD_TRUCK.floor_plate_top_z == pytest.approx(1.20)  # the drawn CAD floor top
    assert BED_FLOOR_THICKNESS >= 0.08
    # the floor plate is the inner floor; the outline is the earlier solid bed (walls outside)
    fl = next((c, sz) for n, c, sz in named if n == "floor")
    assert np.allclose(fl[1][:2], (s.bed_x[1] - s.bed_x[0], s.bed_y[1] - s.bed_y[0]))
    assert tops["front_guard"] == pytest.approx(s.floor_z + s.guard_height)
    assert bots["front_guard"] == pytest.approx(s.floor_z)
    for n in ("tailgate", "side_left", "side_right"):
        assert tops[n] == pytest.approx(s.rim_z) and bots[n] == pytest.approx(s.floor_z)
    mon = truck_part_boxes(s, floor=True)
    for n, c, sz in named:
        k = mon.labels.index(n)
        assert np.allclose(mon.c[k], c) and np.allclose(2 * mon.h[k], sz), n


def test_fit_boxes_covers_points_and_splits_long_links():
    rng = np.random.default_rng(0)
    p = rng.uniform([-2, -0.1, -0.2], [2, 0.1, 0.2], (2000, 3))
    bx = fit_boxes(p, max_boxes=3)
    assert len(bx) == 3
    inside = np.zeros(len(p), bool)
    for T, h in bx:
        loc = (p - T[:3, 3]) @ T[:3, :3]
        inside |= np.all(np.abs(loc) <= h + 1e-9, axis=1)
    assert inside.all()
    assert len(fit_boxes(rng.uniform(-0.5, 0.5, (500, 3)))) == 1


def _moving_box_monitor():
    lb = LinkClashBoxes(("tool",), np.eye(4)[None], np.array([[0.25, 0.25, 0.25]]))
    pos = {"x": 0.0}

    def link_T(_):
        T = np.eye(4)
        T[:3, 3] = (pos["x"], 0.0, 1.5)
        return T
    mon = ClashMonitor()
    mon.add_machine("exc", lb, link_T)
    mon.add_truck("truck", CAD_TRUCK, lambda: np.eye(4))
    return mon, pos


def test_clash_monitor_counts_depth_and_times():
    mon, pos = _moving_box_monitor()
    # the tool (0.5 m cube at z 1.5) passes through the side board (y = 1.17..1.315) along y?
    # here: along x through the tailgate (x = -2.725..-2.65, z 1.15..1.87) and back out
    xs = np.concatenate([np.linspace(-4.0, -2.69, 30), np.linspace(-2.69, -4.0, 30),
                         np.full(10, -4.0)])
    for k, x in enumerate(xs):
        pos["x"] = x
        mon.update(0.01 * k)
    s = mon.summary()
    p = s["pairs"]["exc/truck"]
    assert p["episodes"] == 1
    assert p["contact_ticks"] > 0
    # deepest at x = -2.69: the cube's face reached the bed side of the tailgate
    assert p["max_depth_m"] == pytest.approx(min(0.25 + 0.0375 + (-2.69 + 2.6875), 0.37),
                                             abs=0.02)
    assert p["worst"]["part"] == "tailgate"
    assert 0.0 < p["first_s"] < p["last_s"] < 0.69
    assert s["ticks"] == len(xs) and s["ms_per_tick"] >= 0
    mon.reset()
    assert mon.summary()["contact_ticks"] == 0


def test_clash_monitor_clear_run_reports_zero():
    mon, pos = _moving_box_monitor()
    for k in range(20):
        pos["x"] = -6.0 + 0.05 * k
        mon.update(0.01 * k)
    p = mon.summary()["pairs"]["exc/truck"]
    assert p["contact_ticks"] == 0 and p["max_depth_m"] == 0.0 and p["first_s"] is None


def _sample_tool_monitor(points):
    """A 0.5 m box tool whose collision samples are `points` (link frame)."""
    lb = LinkClashBoxes(("tool",), np.eye(4)[None], np.array([[0.25, 0.25, 0.25]]),
                        {"tool": np.asarray(points, float)})
    pos = {"p": (0.0, 0.0, 1.5)}

    def link_T(_):
        T = np.eye(4)
        T[:3, 3] = pos["p"]
        return T
    mon = ClashMonitor()
    mon.add_machine("exc", lb, link_T)
    mon.add_truck("truck", CAD_TRUCK, lambda: np.eye(4))
    return mon, pos


def test_clash_monitor_reports_sample_depth_not_box_overlap():
    """Second stage: a box overlap whose collision samples stay outside is no contact; a sample
    inside counts with its own depth."""
    x0 = CAD_TRUCK.bed_x[0] - CAD_TRUCK.wall  # outer face of the tailgate
    # samples on the -x face of the box only (the part far from the tailgate)
    face = np.array([[-0.25, y, z] for y in (-0.2, 0.0, 0.2) for z in (-0.2, 0.0, 0.2)])
    mon, pos = _sample_tool_monitor(face)
    pos["p"] = (x0 - 0.1, 0.0, 1.5)  # box 0.15 m into the tailgate, samples 0.35 m outside
    mon.update(0.0)
    p = mon.summary()["pairs"]["exc/truck"]
    assert p["box_overlap_ticks"] == 1 and p["max_box_depth_m"] > 0.1
    assert p["contact_ticks"] == 0 and p["max_depth_m"] == 0.0
    pos["p"] = (x0 + 0.25 + 0.02, 0.0, 1.5)  # samples 0.02 m into the tailgate
    mon.update(0.01)
    p = mon.summary()["pairs"]["exc/truck"]
    assert p["contact_ticks"] == 1
    assert p["max_depth_m"] == pytest.approx(0.02, abs=1e-6)
    assert p["worst"] == {"link": "tool", "part": "tailgate", "t": 0.01}


def test_clash_monitor_hollow_bed_floor():
    """A sample inside the bed below the rim is no contact (the bed is hollow, as the physical
    truck's colliders); a sample into the floor plate is one, with its depth."""
    z = CAD_TRUCK.rim_z - 0.1
    mon, pos = _sample_tool_monitor([[0.0, 0.0, 0.0]])
    pos["p"] = (0.0, 0.0, z)
    mon.update(0.0)
    assert mon.summary()["pairs"]["exc/truck"]["contact_ticks"] == 0
    mon, pos = _sample_tool_monitor([[0.0, 0.0, 0.0]])  # fresh: the clear pair is skipped a while
    pos["p"] = (0.0, 0.0, CAD_TRUCK.floor_plate_top_z - 0.03)
    mon.update(0.0)
    p = mon.summary()["pairs"]["exc/truck"]
    assert p["contact_ticks"] == 1
    assert p["worst"]["part"] in ("floor", "frame")
    assert p["max_depth_m"] == pytest.approx(0.03, abs=1e-6)


def test_clash_monitor_skips_pairs_that_cannot_meet_yet():
    mon, pos = _sample_tool_monitor([[0.0, 0.0, 0.0]])
    pos["p"] = (60.0, 0.0, 1.5)  # about 55 m away: next check after about 4.5 s at 12 m/s
    for k in range(300):
        mon.update(0.01 * k)
    s = mon.summary()
    assert s["ticks"] == 300 and s["pair_checks"] == 1
    mon.reset()
    pos["p"] = (CAD_TRUCK.bed_x[0] - CAD_TRUCK.wall - 0.1, 0.0, 1.5)  # box on the tailgate
    for k in range(10):
        mon.update(0.01 * k)
    assert mon.summary()["pair_checks"] == 10  # overlapping boxes: checked every tick
    pos["p"] = (2.0, 0.0, 3.0)  # box 0.63 m above the rim: checked every few ticks
    for k in range(10, 20):
        mon.update(0.01 * k)
    assert 10 < mon.summary()["pair_checks"] < 17


def test_points_depth_and_boom_coverage():
    b = boxes_from([("a", (0, 0, 0), (2, 2, 2)), ("b", (5, 0, 0), (1, 1, 1))])
    d, k = points_depth(np.array([[0.7, 0, 0], [5.1, 0, 0], [9, 9, 9]]), b)
    assert d == pytest.approx(0.4) and k == 1
    assert points_depth(np.array([[9.0, 9, 9]]), b)[0] <= 0
    # the decimated cad_backhoe boom collision mesh covers x 1.24..2.0 m only: the samples come
    # from the visual mesh (x -0.12..2.21 m, z -0.12..1.89 m)
    pytest.importorskip("trimesh")  # site_machine reads the bucket mesh
    from coaria.robots.site_machines import site_machine
    P = link_collision_points(site_machine("cad_backhoe").urdf_text(), "boom_link")
    assert P[:, 0].min() < 0.0 and P[:, 0].max() > 2.1 and P[:, 2].min() < 0.0
    lb = link_clash_boxes(site_machine("cad_backhoe").urdf_text(), ("boom_link",), spacing=0.04)
    Q = lb.points["boom_link"]  # thinned to one per 0.02 m cell, same extent within a cell
    assert len(Q) < len(P) and np.allclose(Q.min(axis=0), P.min(axis=0), atol=0.035)


# ---------------------------------------------------------------------------- crawler URDF
@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_backhoe20", "cad_dozer"])
def test_crawler_urdf_work_link_colliders(machine):
    from coaria.backends.site_physical import (
        crawler_params,
        crawler_urdf,
        lump_groups,
        parse_inertials,
        work_link_collisions,
    )
    from coaria.robots.kinematics import rpy_matrix
    from coaria.robots.site_machines import site_machine
    pytest.importorskip("trimesh")  # site_machine reads the tool mesh
    spec = site_machine(machine)
    kin = spec.kinematics()
    cad = spec.urdf_text()
    driven = [spec.joints[r] for r in spec.joints]
    group_of, props = lump_groups(kin, parse_inertials(cad), driven)
    p = crawler_params(machine)
    args = (machine, kin, driven, group_of, props, p, spec.track_length, spec.track_gauge)
    old = ET.fromstring(crawler_urdf(*args))
    work = [lk for lk in WORK_LINKS[machine] if lk in group_of]
    cols = work_link_collisions(kin, group_of, cad, work)
    new = ET.fromstring(crawler_urdf(*args, work_collisions=cols))
    n_new = {lk.get("name"): len(lk.findall("collision")) for lk in new.findall("link")}
    n_old = {lk.get("name"): len(lk.findall("collision")) for lk in old.findall("link")}
    groups = {group_of[lk] for lk in work}
    assert groups and set(cols) == groups
    assert all(n_new[g] > 0 for g in groups) and all(n_old.get(g, 0) == 0 for g in groups)
    # everything else unchanged
    assert {k: v for k, v in n_new.items() if k not in groups} == \
        {k: v for k, v in n_old.items() if k not in groups}
    # same meshes (`link_geometry`: the collision mesh, the visual one where the collision mesh
    # lost most of the link), same world pose at q = 0 as in the CAD URDF
    ref = sorted(((geo.get("filename"), kin.link_transform(lk, {}) @ Tc)
                  for lk in work for Tc, geo in link_geometry(cad, lk)[1]), key=lambda x: x[0])
    if machine == "cad_backhoe":  # decimated boom collision mesh: its visual mesh instead
        assert link_geometry(cad, "boom_link")[0] == "visual"
        assert link_geometry(cad, "bucket_link")[0] == "collision"
    else:
        assert all(link_geometry(cad, lk)[0] == "collision" for lk in work)

    def poses(root, names, T_of):
        out = []
        for lk in root.findall("link"):
            if lk.get("name") not in names:
                continue
            for c in lk.findall("collision"):
                o = c.find("origin")
                T = np.eye(4)
                T[:3, 3] = [float(v) for v in o.get("xyz").split()]
                T[:3, :3] = rpy_matrix(*[float(v) for v in o.get("rpy").split()])
                out.append((c.find("geometry/mesh").get("filename"), T_of(lk.get("name")) @ T))
        return sorted(out, key=lambda x: x[0])
    got = poses(new, groups, lambda n: kin.link_transform(n, {}))
    assert [f for f, _ in got] == [f for f, _ in ref]
    for (_, A), (_, B) in zip(got, ref, strict=True):
        assert np.allclose(A, B, atol=1e-5)


def _fake_entity(names):
    geoms = [SimpleNamespace(link=SimpleNamespace(name=n), desc=SimpleNamespace(
        contype=np.int32(1), conaffinity=np.int32(1))) for n in names]
    return SimpleNamespace(geoms=geoms)


def test_tool_masks():
    from coaria.backends.site_physical import add_tool_affinity, set_tool_masks
    e = _fake_entity(["base_link", "bucket_link", "arm_link", "roller_left_0"])
    assert set_tool_masks(e, ["bucket_link", "arm_link"]) == 2
    m = {g.link.name: (int(g.desc.contype), int(g.desc.conaffinity)) for g in e.geoms}
    B = TOOL_CONTACT_BIT
    assert m["bucket_link"] == (B, B) and m["arm_link"] == (B, B)
    assert m["base_link"] == (1, 1 | B) and m["roller_left_0"] == (1, 1 | B)

    def collide(a, b):
        return bool((a[0] & b[1]) | (b[0] & a[1]))
    plane, terrain, plate, grain, proxy = (0xFFFF, 0xFFFF), (1, 1), (0xFFFF, 0xFFFF), \
        (0xFFFF, 0xFFFF | (1 << 16)), (1 << 16, 0)
    tool = m["bucket_link"]
    for other in (plane, terrain, plate, grain, proxy):
        assert not collide(tool, other)
    t = _fake_entity(["chassis", "wheel_0_left"])
    add_tool_affinity(t)
    truck = (int(t.geoms[0].desc.contype), int(t.geoms[0].desc.conaffinity))
    assert collide(tool, truck)
    assert collide(truck, plane) and collide(truck, terrain) and collide(truck, grain)
    assert collide(m["base_link"], plane)  # chassis / rollers still stand on the ground


def test_demo_check_machine_contacts():
    import importlib.util
    import sys
    from pathlib import Path
    path = Path(__file__).resolve().parents[1] / "scripts" / "demo_checks.py"
    spec = importlib.util.spec_from_file_location("demo_checks_mc", path)
    dc = importlib.util.module_from_spec(spec)
    sys.modules["demo_checks_mc"] = dc
    spec.loader.exec_module(dc)

    def rep(d, n=3):
        return {"machine_contacts": {"pairs": {"excavator/truck_a": {
            "contact_ticks": n, "max_depth_m": d, "worst": {"link": "bucket_link",
                                                          "part": "cab", "t": 12.3}}}}}
    assert dc.check_report(rep(0.0, 0)) == []
    assert [lv for lv, _ in dc.check_report(rep(0.02))] == ["注意"]
    assert [lv for lv, _ in dc.check_report(rep(0.2))] == ["NG"]
    # a box overlap alone (conservative stage) is not reported
    r = rep(0.0, 0)
    r["machine_contacts"]["pairs"]["excavator/truck_a"].update(box_overlap_ticks=40,
                                                               max_box_depth_m=0.3)
    assert dc.check_report(r) == []
    # physics contacts on the physical excavator's work-link colliders
    r = rep(0.0, 0)
    r["machine_contacts"]["physics"] = {"ticks": 0, "max_N": 0.0}
    assert dc.check_report(r) == []
    r["machine_contacts"]["physics"] = {"ticks": 12, "episodes": 1, "max_N": 5300.0,
                                        "worst_link": "bucket_link", "worst_s": 31.2}
    out = dc.check_report(r)
    assert [lv for lv, _ in out] == ["NG"] and "bucket_link" in out[0][1]
