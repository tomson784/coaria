"""cad_backhoe20: the MJCF -> URDF conversion
(coaria.robots.mjcf_urdf), the CadModel conventions, the display four-bar and cylinders, and the
headless site cycle. Skips without assets/models."""
import hashlib
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.robots.cad_models import (
    CAD_MODELS,
    LinkageSolver,
    display_q,
    urdf_text,
)
from coaria.robots.kinematics import URDFKinematics
from coaria.robots.mjcf_urdf import BACKHOE20, connect_anchors, convert, frame

M = CAD_MODELS["cad_backhoe20"]
MJCF = M.package_dir / "mjcf" / "excavator.xml"
pytestmark = pytest.mark.skipif(not (M.available() and MJCF.is_file()),
                                reason="assets/models/backhoe20_description not present")


def _model():
    text = urdf_text(M)
    return text, URDFKinematics(text)


def test_committed_urdf_is_the_converter_output():
    assert M.source.read_text() == convert(MJCF, **BACKHOE20)


def test_tree_names_and_masses():
    root = ET.parse(M.source).getroot()
    links = {lk.get("name"): lk for lk in root.findall("link")}
    joints = {j.get("name"): j for j in root.findall("joint")}
    assert set(links) == {"base_link", *BACKHOE20["links"].values()}
    assert set(joints) == {"base_link_2_fixed", *BACKHOE20["joints"].values()}
    children = [j.find("child").get("link") for j in joints.values()]
    assert len(children) == len(set(children)) == len(links) - 1  # a tree, one root
    assert "base_link" not in children
    mass = sum(float(lk.find("inertial/mass").get("value")) for lk in links.values()
               if lk.find("inertial") is not None)
    assert mass == pytest.approx(19500.0)
    types = {n: j.get("type") for n, j in joints.items()}
    assert types["swing_joint"] == types["boom_joint"] == types["bucket_joint"] == "revolute"
    assert types["side_link_joint"] == types["h_link_joint"] == "continuous"
    assert types["boom_cyl_l_stroke_joint"] == "prismatic"
    # visual-only geoms (contype 0) have no collision; the arm mesh collides as in MuJoCo;
    # the group-3 boxes are collisions only
    assert links["arm_link"].find("collision/geometry/mesh") is not None
    assert links["side_link"].find("collision") is None
    assert len(links["base_link_2"].findall("collision/geometry/box")) == 3
    assert len(links["swing_link"].findall("collision/geometry/box")) == 5


def test_inertia_order_and_frames():
    """fullinertia is M(xx yy zz xy xz yz): the upper structure's off-diagonals land in the
    right URDF attributes; joint origins are the MJCF body frames."""
    root = ET.parse(M.source).getroot()
    ii = root.find("link[@name='swing_link']/inertial/inertia")
    full = [float(v) for v in ET.parse(MJCF).getroot().find(
        ".//body[@name='upper_structure']/inertial").get("fullinertia").split()]
    assert len(set(full)) == 6  # distinct values, so a swapped field is caught
    for k, v in zip(("ixx", "iyy", "izz", "ixy", "ixz", "iyz"), full):
        assert float(ii.get(k)) == pytest.approx(v), k
    kin = URDFKinematics(M.source.read_text())
    doc = ET.parse(MJCF).getroot()
    T = np.eye(4)
    for name in ("base_link_2", "upper_structure", "boom", "arm", "bucket"):
        T = T @ frame(doc.find(f".//body[@name='{name}']"))
        got = kin.link_transform(BACKHOE20["links"][name], {})
        assert np.allclose(got, T, atol=1e-9), name


def test_matches_mujoco_when_available():
    """Forward kinematics and inertia of the URDF equal MuJoCo's for the MJCF (random q)."""
    mujoco = pytest.importorskip("mujoco")
    from coaria.backends.site_physical import parse_inertials
    mm = mujoco.MjModel.from_xml_path(str(MJCF))
    d = mujoco.MjData(mm)
    kin = URDFKinematics(M.source.read_text())
    ins = parse_inertials(M.source.read_text())
    assert mm.body_mass.sum() == pytest.approx(19500.0)
    rng = np.random.default_rng(0)
    for _ in range(4):
        q = {}
        for j in range(mm.njnt):
            v = float(rng.uniform(-0.5, 0.5))
            d.qpos[mm.jnt_qposadr[j]] = v
            q[BACKHOE20["joints"][mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_JOINT, j)]] = v
        mujoco.mj_kinematics(mm, d)
        for b in range(1, mm.nbody):
            link = BACKHOE20["links"][mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_BODY, b)]
            T = kin.link_transform(link, q)
            assert np.allclose(T[:3, 3], d.xpos[b], atol=1e-8)
            assert np.allclose(T[:3, :3], d.xmat[b].reshape(3, 3), atol=1e-8)
    for b in range(1, mm.nbody):
        R = np.zeros(9)
        mujoco.mju_quat2Mat(R, mm.body_iquat[b])
        R = R.reshape(3, 3)
        _m, c, I = ins[BACKHOE20["links"][mujoco.mj_id2name(mm, mujoco.mjtObj.mjOBJ_BODY, b)]]
        assert np.allclose(c, mm.body_ipos[b], atol=1e-9)
        assert np.allclose(I, R @ np.diag(mm.body_inertia[b]) @ R.T, rtol=1e-6, atol=1e-6)


def test_coaria_conventions_and_limits():
    _, kin = _model()
    pin = lambda q, lk="bucket_link": kin.link_transform(lk, q)[:3, 3]
    assert pin({"boom_joint": 0.3}, "arm_link")[2] > pin({}, "arm_link")[2] + 1.0  # boom up +
    assert pin({"arm_joint": 0.3})[0] > pin({})[0] + 0.5  # arm out +
    edge = np.array([-0.90, 0.0, -1.40, 1.0])  # tooth tips (normalised bucket frame)
    e0 = (kin.link_transform("bucket_link", {}) @ edge)[:3]
    e1 = (kin.link_transform("bucket_link", {"bucket_joint": 0.5}) @ edge)[:3]
    assert e1[0] < e0[0] and e1[2] > e0[2]  # bucket curl +: the teeth turn in and up
    assert kin.limits("boom_joint") == pytest.approx((-0.8726646, 0.6108652))
    assert kin.limits("arm_joint") == pytest.approx((-0.8726646, 1.0471976))
    assert kin.limits("bucket_joint") == pytest.approx((-1.0471976, 1.5707963))  # flipped


def test_model_anchors_are_the_mjcf_closures():
    a = connect_anchors(MJCF, BACKHOE20["links"])
    tips = {lk.rod: lk.tip for lk in M.linkages}
    assert np.allclose(tips["boom_cyl_l_stroke_joint"], a["boom_cyl_l_tip_1"][1])
    assert np.allclose(tips["boom_cyl_r_stroke_joint"], a["boom_cyl_r_tip_1"][1])
    assert np.allclose(tips["arm_cyl_stroke_joint"], a["arm_cyl_tip_1"][1])
    assert np.allclose(tips["bucket_cyl_stroke_joint"], a["bucket_cyl_tip_1"][1])
    assert a["bucket_cyl_tip_1"][2] == "side_link"
    (fb,) = M.four_bars
    assert np.allclose(fb.pin, a["bucket_link_upper_1"][1])
    assert a["bucket_link_upper_1"][0] == "side_link" and a["bucket_link_upper_1"][2] == "h_link"


def _closures(kin, qq):
    """Base-frame positions of each MJCF closure's anchor on both of its links at qq."""
    text0 = M.source.read_text()
    kin_src = URDFKinematics(text0)
    out = {}
    for name, (l1, p, l2) in connect_anchors(MJCF, BACKHOE20["links"]).items():
        w0 = kin_src.link_transform(l1, {}) @ np.append(p, 1.0)  # source frames, zero pose
        p1 = np.linalg.solve(kin_src.link_transform(l1, {}), w0)  # = p
        p2 = np.linalg.solve(kin_src.link_transform(l2, {}), w0)
        # normalised frames keep the origins and turn to the world axes at q = 0
        n1 = np.linalg.solve(kin.link_transform(l1, {}), w0)
        n2 = np.linalg.solve(kin.link_transform(l2, {}), w0)
        assert np.allclose(p1[:3], p)
        out[name] = ((kin.link_transform(l1, qq) @ n1)[:3], (kin.link_transform(l2, qq) @ n2)[:3],
                     p2)
    return out


@pytest.mark.parametrize("boom,arm", [(0.0, 0.0), (0.5, -0.8), (-0.8, 1.0)])
def test_four_bar_and_cylinders_stay_closed(boom, arm):
    """Over the whole bucket range the side links and the H-link stay pinned together and every
    cylinder rod end stays on its pin (all MJCF closures within 1e-5 m; the anchors are
    rounded MJCF constants); the strokes stay in
    the MJCF slide ranges."""
    text, kin = _model()
    solver = LinkageSolver(M, kin)
    lo, hi = kin.limits("bucket_joint")
    for b in np.linspace(lo, hi, 41):
        qq = display_q(M, kin, text, {"boom_joint": boom, "arm_joint": arm, "bucket_joint": b},
                       solver)
        for name, (a1, a2, _) in _closures(kin, qq).items():
            assert np.linalg.norm(a1 - a2) < 1e-5, (name, b, np.linalg.norm(a1 - a2))
        for lk in M.linkages:
            lim = kin.limits(lk.rod)
            assert lim[0] <= qq[lk.rod] <= lim[1], (lk.rod, b, qq[lk.rod])


_MJCF_OK = """<mujoco>{compiler}{default}<asset><mesh name="m" file="m.stl"{mesh}/></asset>
<worldbody><body name="a"><inertial pos="0 0 0" mass="1" fullinertia="1 1 1 0 0 0"/>
<body name="b" pos="1 0 0"{cls}><joint name="j" type="hinge" axis="0 1 0"{joint}/>
<inertial pos="0 0 0" mass="1" fullinertia="1 1 1 0 0 0"/>
<geom type="box" size="0.1 0.1 0.1"{geom}/></body></body></worldbody></mujoco>"""
_RADIAN = '<compiler angle="radian" autolimits="true"/>'


def _load_script(name):
    import importlib.util
    path = Path(__file__).resolve().parents[1] / "scripts" / f"{name}.py"
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def test_upper_structure_mass_is_redistributed():
    """fix_backhoe20_mass.py: the MJCF holds the per-part inertia (same 8,200 kg), whose centre
    of mass is well behind the swing axis; the whole machine's at q = 0 moved back with it."""
    fix = _load_script("fix_backhoe20_mass")
    text = MJCF.read_text()
    assert fix.new_text(text) == text
    c, inertia, _ = fix.inertial()
    assert c[1] > 1.2  # +y is the rear in the upper_structure frame (export: 0.48 m)
    assert np.all(np.linalg.eigvalsh(inertia) > 0)
    from coaria.backends.site_physical import parse_inertials
    text_u, kin = _model()
    ins = parse_inertials(text_u)
    assert sum(m for m, _, _ in ins.values()) == pytest.approx(19500.0)
    com = sum(m * (kin.link_transform(lk, {})[:3, :3] @ cl + kin.link_transform(lk, {})[:3, 3])
              for lk, (m, cl, _) in ins.items()) / 19500.0
    assert 0.3 < com[0] < 0.55  # forward of the swing axis by 0.45 m (export: 0.77 m)


def test_cylinder_meshes_are_the_edited_ones():
    import importlib.util
    path = Path(__file__).resolve().parents[1] / "scripts" / "fix_backhoe20_cylinders.py"
    spec = importlib.util.spec_from_file_location("fix_bh20_cyl", path)
    fix = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(fix)
    for name, h in fix.EDITED_SHA256.items():
        assert hashlib.sha256((M.package_dir / "meshes" / name).read_bytes()).hexdigest() == h, name


def test_rods_stay_inside_their_barrels():
    """Over the joint range the rod's inner end stays in the barrel: no gap at the mouth
    (fix_backhoe20_cylinders.py) and no poke through the rear."""
    import trimesh

    from coaria.robots.cad_models import mesh_dir
    text, kin = _model()
    solver, md = LinkageSolver(M, kin), mesh_dir(M)
    lim = {j: (kin.joints[j].lower, kin.joints[j].upper)
           for j in ("boom_joint", "arm_joint", "bucket_joint")}
    for lk in M.linkages:
        jr = kin.joints[lk.rod]
        vb = trimesh.load(md / f"{jr.parent}_visual.stl").vertices
        vr = trimesh.load(md / f"{jr.child}_visual.stl").vertices
        worst_gap = worst_poke = -np.inf
        for bo in np.linspace(*lim["boom_joint"], 5):
            for ar in np.linspace(*lim["arm_joint"], 5):
                for bu in np.linspace(*lim["bucket_joint"], 7):
                    q = display_q(M, kin, text, {"boom_joint": bo, "arm_joint": ar,
                                                 "bucket_joint": bu}, solver)
                    Tj = kin.link_transform(jr.parent, q) @ jr.origin
                    d, o = Tj[:3, :3] @ jr.axis, Tj[:3, 3]
                    Tb, Tr = kin.link_transform(jr.parent, q), kin.link_transform(jr.child, q)
                    sb = (vb @ Tb[:3, :3].T + Tb[:3, 3] - o) @ d
                    sr = (vr @ Tr[:3, :3].T + Tr[:3, 3] - o) @ d
                    worst_gap = max(worst_gap, sr.min() - sb.max())
                    worst_poke = max(worst_poke, sb.min() - sr.min())
        assert worst_gap < -0.05, (jr.child, worst_gap)
        assert worst_poke < -0.1, (jr.child, worst_poke)


@pytest.mark.parametrize("kw", [
    {"default": "<default><joint axis='0 0 1'/></default>"},
    {"cls": ' childclass="x"'},
    {"geom": ' class="x"'},
    {"joint": ' ref="0.5"'},
    {"joint": ' limited="false" range="-1 1"'},
    {"mesh": ' scale="0.001 0.001 0.001"'},
    {"mesh": ' refpos="0 0 1"'},
    {"geom": ' fromto="0 0 0 1 0 0"'},
    {"geom": ' quat="1 0 0 0"'},
    {"compiler": '<compiler autolimits="true"/>'},  # angle defaults to degree in MJCF
    {"compiler": '<compiler angle="radian" coordinate="local"/>'},
])
def test_converter_refuses_unsupported_mjcf(tmp_path, kw):
    """Features outside the converter's subset raise instead of being dropped silently."""
    fields = {"compiler": _RADIAN, "default": "", "mesh": "", "cls": "", "joint": "",
              "geom": "", **kw}
    names = {"links": {"a": "a", "b": "b"}, "joints": {"j": "j"}}
    ok = tmp_path / "ok.xml"
    ok.write_text(_MJCF_OK.format(**{**fields, **{k: "" for k in kw}, "compiler": _RADIAN}))
    assert '<axis xyz="0 1 0"/>' in convert(ok, "t", "t", **names)
    f = tmp_path / "m.xml"
    f.write_text(_MJCF_OK.format(**fields))
    with pytest.raises(ValueError):
        convert(f, "t", "t", **names)


def test_existing_models_unchanged():
    """The cad_backhoe20 work (primitive collisions, Linkage.tip, FourBar) leaves the generated
    URDFs of the other models as they were (FORMAT 8). Update deliberately with a FORMAT bump."""
    want = {"cad_wl": "7505946e44396870", "cad_backhoe": "affd37431dd6296c",
            "cad_dozer": "2b6bf7cce8474949", "cad_truck": "782366153cdd41bb",
            "cad_conveyor": "e6353c2616a900ec"}
    for n, h in want.items():
        text = urdf_text(CAD_MODELS[n], meshes=Path("/MESH"))
        assert hashlib.sha256(text.encode()).hexdigest()[:16] == h, n


def test_site_cycle_headless_and_tables():
    from coaria.backends.genesis_site import SITE_GRANULAR_SCENES, SiteSimulator
    from coaria.backends.site_joint import drive_layout, site_joint_schema
    from coaria.backends.site_physical import PHYSICAL_CRAWLERS, crawler_params
    from coaria.backends.site_scenarios import build_scenario
    from coaria.robots.camera_mounts import ego_mount
    from coaria.robots.lidar_mounts import lidar_mount
    cfg, pol = build_scenario("cad_backhoe20", cycles=2, grain_pool=0, motion="kinematic")
    sim = SiteSimulator(cfg)
    s = sim.reset()
    v0 = sim.total_volume()
    best = 0.0
    while s.t < 60.0 and pol.phase != "done":
        sim.send(pol.act(s))
        s = sim.step(5)
        best = max(best, sim.gt.payload_volume)
    assert pol.phase == "done" and not pol.timeouts
    assert best > 0.3
    assert abs(sim.total_volume() - v0) < 1e-6 * v0
    assert "cad_backhoe20" in PHYSICAL_CRAWLERS and "cad_backhoe20" not in SITE_GRANULAR_SCENES
    p = crawler_params("cad_backhoe20")
    assert set(p.joint_torque) == {"swing", "boom", "arm", "bucket"}
    assert drive_layout("cad_backhoe20").names == ("track_left", "track_right")
    assert [c.name for c in site_joint_schema("cad_backhoe20").inputs][:4] == [
        "swing_joint", "boom_joint", "arm_joint", "bucket_joint"]
    assert ego_mount("cad_backhoe20").parent == lidar_mount("cad_backhoe20").parent == "swing_link"
    with pytest.raises(ValueError):
        build_scenario("cad_backhoe20", granular="mpm", motion="kinematic")


def test_drawing_does_not_reset_the_edge_velocity():
    """Drawing reads the tool pose without touching the velocity state (before 2026-12-15 the
    tick after each drawn frame of a physical crawler saw velocity 0 and spilled)."""
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, _ = build_scenario("cad_backhoe20", cycles=1, grain_pool=0, motion="kinematic")
    sim = SiteSimulator(cfg)
    sim.reset()
    prev = sim.unit._prev_edge.copy()
    sim.q["arm_joint"] += 0.05
    drawn = sim.unit.track_tool(track_velocity=False)
    assert np.all(drawn.velocity == 0) and np.array_equal(sim.unit._prev_edge, prev)
    assert np.array_equal(sim.gt.tool_edge, drawn.origin + drawn.rotation @ np.array(
        [sim.spec.tool.geometry.edge_xz[0], 0.0, sim.spec.tool.geometry.edge_xz[1]]))
    moved = sim.unit.track_tool()
    assert np.linalg.norm(moved.velocity) > 0.1  # the change since the last tracked call


def test_paint_scheme():
    """Simulator-copy paint (assets unchanged): bucket, linkage and
    barrels dark, cab shell charcoal with its six glass panes, rails / exhaust / counterweight
    dark, boom / arm / engine hood still the export's yellow."""
    import dataclasses

    import trimesh

    from coaria.robots.cad_models import (
        BH_BLACK,
        BH_CHARCOAL,
        BH_COUNTERWEIGHT,
        BH_STEEL,
        GLASS,
        mesh_dir,
    )
    text, _ = _model()
    root = ET.fromstring(text)
    src = {lk.get("name"): lk.find("visual/material/color").get("rgba")
           for lk in ET.parse(M.source).getroot().findall("link") if lk.find("visual") is not None}
    yellow = src["boom_link"]

    def cols(link):
        return [v.find("material/color").get("rgba")
                for v in root.find(f"link[@name='{link}']").findall("visual")]

    def dark(rgba):
        return max(float(c) for c in rgba.split()[:3]) < 0.4
    for link in ("boom_link", "arm_link"):
        assert cols(link)[0] == yellow, link
    assert cols("swing_link")[0] == yellow  # engine hood, tool box
    for link in ("bucket_link", "side_link", "h_link", "boom_cyl_l_barrel_link",
                 "boom_cyl_r_barrel_link", "arm_cyl_barrel_link", "bucket_cyl_barrel_link"):
        assert dark(cols(link)[0]), link
    # one bucket visual: the tool geometry (site_machines) reads bucket_link_visual.stl whole
    assert cols("bucket_link") == [BH_STEEL]
    assert cols("arm_cyl_barrel_link")[0] == BH_CHARCOAL
    for rgba in (BH_BLACK, BH_CHARCOAL, BH_COUNTERWEIGHT, BH_STEEL):
        assert dark(rgba) and rgba in cols("swing_link"), rgba
    assert GLASS in cols("swing_link")
    labels = {p.label: (k, p) for k, p in enumerate(M.paint) if p.link == "swing_link"}
    assert len(labels["glass"][1].bodies) == 6
    k = labels["glass"][0]
    glass = trimesh.load(mesh_dir(M) / f"swing_link_visual_paint{k}.stl", force="mesh")
    assert len(glass.split(only_watertight=False)) >= 6  # decimation may split a pane
    # the cab shell and the counterweight left the yellow mesh: what stays yellow on the upper
    # structure is the engine hood and the tool box (x -2.05 .. 1.9), none of it above the cab
    rest = trimesh.load(mesh_dir(M) / "swing_link_visual.stl", force="mesh")
    assert rest.bounds[0][0] > -2.06 and rest.bounds[1][2] < 1.25
    # a whole-link colour for a link the model does not have is refused
    with pytest.raises(ValueError):
        urdf_text(dataclasses.replace(M, colors={"no_such_link": BH_STEEL}))
