"""Machine models of assets/models (coaria.robots.cad_models); the tests skip when the
assets are absent (e.g. a checkout without them)."""
import pytest

np = pytest.importorskip("numpy")

trimesh = pytest.importorskip("trimesh")

from coaria.robots.cad_models import (
    CAD_MODELS,
    LinkageSolver,
    display_q,
    mesh_dir,
    urdf_text,
)
from coaria.robots.kinematics import URDFKinematics

pytestmark = pytest.mark.skipif(not all(m.available() for m in CAD_MODELS.values()),
                                reason="assets/models not present")


def _model(name):
    m = CAD_MODELS[name]
    text = urdf_text(m)
    return m, text, URDFKinematics(text)


def _world_vertices(m, kin, link, q):
    """All visual vertices of a link (the painted bodies included) at q, in the base frame."""
    files = [mesh_dir(m) / f"{link}_visual.stl"]
    files += [mesh_dir(m) / f"{link}_visual_paint{k}.stl" for k, p in enumerate(m.paint)
              if p.link == link]
    v = np.vstack([np.asarray(trimesh.load(f, force="mesh").vertices) for f in files])
    T = kin.link_transform(link, q)
    return v @ T[:3, :3].T + T[:3, 3]


def test_zero_pose_keeps_the_cad_geometry():
    """Normalised frames, same shape: at q = 0 every visual mesh sits where the CAD export put
    it (bounds within the decimation tolerance), shifted only by the new root origin."""
    import xml.etree.ElementTree as ET

    from coaria.robots.kinematics import rpy_matrix
    for name in CAD_MODELS:
        m, _, kin = _model(name)
        src = ET.parse(m.source).getroot()
        for lk in src.findall("link"):
            g = lk.find("visual/geometry/mesh")
            if g is None:
                continue
            raw = trimesh.load(m.package_dir / g.get("filename").split(f"{m.ros_package}/")[1],
                               force="mesh")
            # the CAD meshes are exported in the assembly frame, with the inverse link pose as
            # the visual origin: compose the original chain
            T = np.eye(4)
            chain, cur = [], lk.get("name")
            joints = {j.find("child").get("link"): j for j in src.findall("joint")}
            while cur in joints:
                chain.append(joints[cur])
                cur = joints[cur].find("parent").get("link")
            for j in reversed(chain):
                o = j.find("origin")
                J = np.eye(4)
                J[:3, :3] = rpy_matrix(*map(float, o.get("rpy").split()))
                J[:3, 3] = [float(v) for v in o.get("xyz").split()]
                T = T @ J
            o = lk.find("visual/origin")
            V = np.eye(4)
            V[:3, :3] = rpy_matrix(*map(float, o.get("rpy").split()))
            V[:3, 3] = [float(v) for v in o.get("xyz").split()]
            T = T @ V
            ref = np.asarray(raw.vertices) @ T[:3, :3].T + T[:3, 3] - np.asarray(m.root_origin)
            got = _world_vertices(m, kin, lk.get("name"), {})
            assert np.allclose(got.min(0), ref.min(0), atol=0.03), (name, lk.get("name"))
            assert np.allclose(got.max(0), ref.max(0), atol=0.03), (name, lk.get("name"))


def test_link_frames_are_world_aligned_and_wheels_roll_forward():
    for name in CAD_MODELS:
        m, _, kin = _model(name)
        for j in kin.joints.values():
            R = kin.link_transform(j.child, {})[:3, :3]
            if j.child in m.wheels:
                assert np.allclose(R[:, 2], [0, 1, 0], atol=1e-9)  # z along +y (axle)
                assert np.allclose(j.axis, [0, 0, 1])
            else:
                assert np.allclose(R, np.eye(3), atol=1e-9), (name, j.child)


def test_wheel_loader_conventions():
    m, text, kin = _model("cad_wl")
    pin = lambda q: kin.link_transform("bucket", q)[:3, 3]
    assert pin({"boom_joint": 0.5})[2] > pin({})[2] + 0.5  # boom raise +
    T0 = kin.link_transform("bucket", {})
    T1 = kin.link_transform("bucket", {"bucket_joint": 0.3})
    edge = np.array([1.70, 0.0, -0.43, 1.0])
    assert (T1 @ edge)[2] > (T0 @ edge)[2] + 0.2  # bucket curl + (edge goes up)
    assert pin({"articulation_joint": 0.3})[1] > 0.5  # articulation left +
    # base frame at the rear-axle centre: rear wheels at x 0, axle height = radius
    rear = kin.link_transform("wheel_rear_left", {})[:3, 3]
    assert np.allclose(rear, [0.0, 1.1, 0.0], atol=1e-6)
    # the widened bucket limit lets the bucket dump with the boom raised
    assert kin.limits("bucket_joint")[0] < -1.7
    q = display_q(m, kin, text, {"boom_joint": 0.6, "bucket_joint": -0.4})
    assert q["bellcrank_joint"] == pytest.approx(-0.4)  # mimic factor 1 (export)


def test_display_cylinders_stay_on_their_pins():
    """Backhoe / truck: barrel and rod of each cylinder stay aligned on the line between their
    pins for any pose; dozer: the rod end stays on the blade arm."""
    for name, q in (("cad_backhoe", {"boom_joint": 0.5, "arm_joint": -0.9, "bucket_joint": 1.2}),
                    ("cad_backhoe", {"boom_joint": -0.5, "arm_joint": 0.3, "bucket_joint": -0.5}),
                    ("cad_truck", {"bed_joint": -0.8}),
                    ("cad_dozer", {"blade_lift_joint": -0.3})):
        m, text, kin = _model(name)
        solver = LinkageSolver(m, kin)
        qq = display_q(m, kin, text, q, solver)
        for lk in m.linkages:
            jb, jr = kin.joints[lk.barrel], kin.joints[lk.rod]
            B = kin.link_transform(jb.child, qq)
            Rr = kin.link_transform(jr.child, qq)
            B0 = kin.link_transform(jb.child, {})
            R0 = kin.link_transform(jr.child, {})
            if jr.type == "prismatic":
                # rod end (attach point) fixed on the attach link: distance barrel pin -> attach
                # point changes by the solved stroke
                tip0 = solver.items[[i[0] for i in solver.items].index(lk)][2]
                tip = (kin.link_transform(lk.attach_link, qq) @ tip0)[:3]
                d = tip - B[:3, 3]
                axis_w = Rr[:3, :3] @ (jr.axis / np.linalg.norm(jr.axis))
                assert np.dot(d / np.linalg.norm(d), axis_w) == pytest.approx(1.0, abs=1e-6)
                continue
            # barrel pin -> rod pin direction, expressed in the barrel frame, is the same as
            # at the zero pose (the barrel points at the rod pin)
            v0 = B0[:3, :3].T @ (R0[:3, 3] - B0[:3, 3])
            v = B[:3, :3].T @ (Rr[:3, 3] - B[:3, 3])
            assert np.allclose(v0 / np.linalg.norm(v0), v / np.linalg.norm(v), atol=1e-6)
            w0 = R0[:3, :3].T @ (B0[:3, 3] - R0[:3, 3])
            w = Rr[:3, :3].T @ (B[:3, 3] - Rr[:3, 3])
            assert np.allclose(w0 / np.linalg.norm(w0), w / np.linalg.norm(w), atol=1e-6)


def test_registries_offer_the_cad_machines():
    from coaria.robots.dump_truck import TRUCKS
    from coaria.robots.site_machines import CAD_SITE_MACHINES, site_machine
    from coaria.robots.wheel_loader import MODELS
    assert MODELS["cad_wl"].cad == "cad_wl"
    for n in CAD_SITE_MACHINES:
        spec = site_machine(n)
        assert spec.cad == n and "<robot" in spec.urdf_text()
    t = TRUCKS["cad_truck"]
    # the spec's bed matches the model: floor and rim of the bed mesh in the truck frame
    m, _, kin = _model("cad_truck")
    v = _world_vertices(m, kin, "bed", {})
    assert v[:, 2].max() > t.rim_z  # front guard above the rim
    side = v[(np.abs(v[:, 1]) > 1.15) & (v[:, 0] > -2.0) & (v[:, 0] < 2.0)]
    assert side[:, 2].max() == pytest.approx(t.rim_z, abs=0.05)


def test_cad_site_machine_does_not_need_the_description_packages(monkeypatch):
    """site_machine('cad_*') uses only assets/models: it must work in a checkout (or
    container) without a local manifest (coaria.local_models is never read)."""
    from coaria import local_models
    from coaria.robots import site_machines as sm

    def _no_manifest(*a, **kw):
        raise AssertionError("local manifest read for a cad_* site machine")
    monkeypatch.setattr(local_models, "load_manifest", _no_manifest)
    monkeypatch.setattr(sm, "_CACHE", {})
    for n in sm.CAD_SITE_MACHINES:
        assert sm.site_machine(n).cad == n


def test_site_cycles_complete_headless():
    """The scripted cycles of the CAD site machines finish (no Genesis scene)."""
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    for name, limit, check in (("cad_backhoe", 60.0, "max_payload"),
                               ("cad_dozer", 80.0, "pushed"), ("cad_truck", 90.0, "vessel")):
        cfg, pol = build_scenario(name, cycles=2, motion="kinematic")
        sim = SiteSimulator(cfg)
        s = sim.reset()
        v0 = sim.total_volume()
        h0 = sim.terrain.height.copy()
        best = 0.0
        while s.t < limit and pol.phase != "done":
            sim.send(pol.act(s))
            s = sim.step(5)
            best = max(best, sim.gt.payload_volume if check == "max_payload"
                       else sim.gt.vessel_volume)
        assert pol.phase == "done", name
        if check == "pushed":
            # material deposited past the original windrow end (piles x 3.5..8.5, r 1.5);
            # 5.4 m3 on 2026-12-17, provisional scenario expectation
            t = sim.terrain
            x = t.x0 + (np.arange(t.height.shape[0]) + 0.5) * t.cell
            ahead = (t.height - h0)[x > 10.0].sum() * t.cell ** 2
            assert ahead > 1.0, (name, ahead)
        else:
            assert best > 0.05, name
        assert abs(sim.total_volume() - v0 - sim.gt.fed_volume) < 1e-6 * max(v0, 1.0), name


def test_cabs_are_painted():
    """The cab bodies get their own visual (colour) and leave the body link's main mesh."""
    import xml.etree.ElementTree as ET
    for name in ("cad_wl", "cad_backhoe", "cad_dozer", "cad_truck"):
        m, text, _ = _model(name)
        assert m.paint, name
        root = ET.fromstring(text)
        for k, p in enumerate(m.paint):
            lk = root.find(f"link[@name='{p.link}']")
            cols = [v.find("material/color").get("rgba") for v in lk.findall("visual")]
            assert p.rgba in cols, (name, k)
            part = trimesh.load(mesh_dir(m) / f"{p.link}_visual_paint{k}.stl", force="mesh")
            assert len(part.faces) > 0
