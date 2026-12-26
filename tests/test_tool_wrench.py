"""The force of a digging resistance other than "simple" on the tool of a dynamic machine
(coaria.backends.parts.tool_wrench). No Genesis."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.parts.tool_wrench import resisting_force, tool_wrench
from coaria.terrain.heightfield import StepReport

DT = 0.01
EDGE, CENTROID, ORIGIN = np.array([1.0, 0.0, 0.0]), np.array([0.5, 0.0, 0.2]), np.zeros(3)
X, Z = np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0])


def _report(size, v, weight=0.0):
    n = np.linalg.norm(v)
    cut = -size * np.asarray(v, float) / n if n > 0 else np.zeros(3)
    w = np.array([0.0, 0.0, -weight])
    return StepReport(force=cut + w, force_cut=cut, force_weight=w)


def _wrench(rep, v, direction=None, mass=4000.0, clamp=5e5, last=None, v_last=None, full_last=0.0,
            **kw):
    """At a steady speed under the resistance of the report, unless told otherwise."""
    last = float(np.linalg.norm(rep.force_cut)) if last is None else last
    return tool_wrench(rep, EDGE, CENTROID, ORIGIN, v, v if v_last is None else v_last,
                       v if direction is None else direction, last, full_last, mass, DT, clamp, **kw)


def test_the_parts_and_their_points():
    v = 0.5 * X
    w = _wrench(_report(9e3, v, 2e3), v)
    assert w.force == pytest.approx([-9e3, 0.0, -2e3])
    (p0, f0), (p1, f1) = w.loads
    assert p0 is EDGE and p1 is CENTROID
    assert f0 == pytest.approx([-9e3, 0, 0]) and f1 == pytest.approx([0, 0, -2e3])
    assert w.torque == pytest.approx(sum(np.cross(p - ORIGIN, f) for p, f in w.loads))
    assert w.resistance == pytest.approx(9e3) and not w.clamped


def test_the_limits_leave_the_weight_whole():
    v = 0.5 * X
    rep = _report(9e4, v, 2e4)
    w = _wrench(rep, v, clamp=5e4, last=9e4)
    assert w.clamped and w.force == pytest.approx([-5e4, 0.0, -2e4])
    w = _wrench(rep, v, clamp=5e4, rise=1e4)
    assert not w.clamped and w.force == pytest.approx([-1e4, 0.0, -2e4])
    assert _wrench(rep, v, clamp=0.0).resistance == pytest.approx(9e4)  # 0: no limit


@pytest.mark.parametrize("v, direction", [
    (0.0 * X, 0.3 * X),  # stands
    (-0.2 * X, 0.3 * X),  # turned back, the low-pass has not followed yet
    (0.3 * Z, 0.3 * X), (0.3 * X, 0.0 * X)])
def test_no_new_resistance_without_motion_along_the_direction(v, direction):
    w = _wrench(_report(3e4, v, 1e3), v, direction)
    assert w.resistance == 0.0 and w.force == pytest.approx([0, 0, -1e3])


def test_the_force_belongs_to_the_speed_after_the_tick():
    law = lambda full, v: full * v / np.hypot(v, 0.05)
    # steady: the resistance at that speed, whatever the mass
    for mass in (20.0, 200.0, 4000.0):
        assert resisting_force(6e4, 0.3, 0.3, law(6e4, 0.3), mass, DT) == pytest.approx(
            law(6e4, 0.3), rel=1e-6)
    rng = np.random.default_rng(0)
    for _ in range(300):
        full, v, v0, last = rng.uniform(0, 2e5), *rng.uniform(0, 1, 2), rng.uniform(0, 1e5)
        f = resisting_force(full, v, v0, last, 200.0, DT)
        after = 2 * v - v0 + (last - f) * DT / 200.0
        if after > 0:
            assert f == pytest.approx(law(full, after), rel=1e-3, abs=1.0)
        else:
            assert f == 0.0  # it moves back without a resistance
    assert resisting_force(0.0, 0.3, 0.3, 0.0, 200.0, DT) == 0.0


@pytest.mark.parametrize("share", [0.2, 0.5, 1.0])  # assumed mass / true mass
@pytest.mark.parametrize("drive", [2e4, 9e4])  # weaker and stronger than the soil
def test_a_light_tool_does_not_swing(drive, share):
    """A tool of 200 kg driven into soil of 60 kN: the force settles and does not turn it back."""
    mass, soil, v, v_last, d, last, full = 200.0, 6e4, 0.5, 0.5, 0.0, 0.0, 0.0
    forces, speeds = [], []
    for _ in range(1000):
        d += 0.1 * (v - d)
        size = soil * max(v, 0.0) / np.hypot(v, 0.05)  # none while it moves back
        w = _wrench(_report(size, v * X), v * X, d * X, mass=share * mass, last=last,
                    v_last=v_last * X, full_last=full)
        last, full, v_last = w.resistance, w.full, v
        v += DT / mass * (min(drive, 1.5e4 * (5.0 - v)) - last)  # a speed controller
        forces.append(last)
        speeds.append(v)
    assert min(speeds[200:]) > 0.0
    assert np.ptp(forces[-300:]) < 0.01 * soil and np.ptp(speeds[-300:]) < 1e-2
    if drive < soil:  # blocked: a slow creep, the resistance carries the drive
        assert speeds[-1] < 0.05 and forces[-1] == pytest.approx(drive, rel=1e-3)


def _body(resistance, applied, **p):
    from coaria.backends.site_physical import PhysicalSiteCrawler
    geometry = SimpleNamespace(profile_xz=((0.4, 0.1), (0.6, 0.3)))
    solver = SimpleNamespace(apply_links_external_wrench=lambda **kw: applied.append(kw))
    body = object.__new__(PhysicalSiteCrawler)
    body.sim = SimpleNamespace(
        cfg=SimpleNamespace(resistance=resistance),
        spec=SimpleNamespace(tool=SimpleNamespace(geometry=geometry)),
        scene=SimpleNamespace(sim=SimpleNamespace(rigid_solver=solver)))
    body.p = SimpleNamespace(**{"tool_reaction_mass": None, "reaction_tau": 0.0,
                                "reaction_clamp_w": 1.25, "reaction_rise_w": 0.0, **p})
    body.mass, body.tool_idx = 4000.0, 7
    body.v_edge_f, body.reaction_last, body.reaction_max = np.zeros(3), 0.0, 0.0
    body.resist_last, body.resist_full, body.resist_clamped, body.v_edge_last = 0.0, 0.0, False, None
    body._edge_mass = lambda edge, direction: 4000.0
    return body


def test_a_crawler_uses_it_with_the_wedge_only():
    v = 0.5 * X
    pose = SimpleNamespace(origin=ORIGIN, rotation=np.eye(3), velocity=v)
    rep = _report(2e5, v, 2e4)  # above 1.25 x weight
    clamp = 1.25 * 4000.0 * 9.81
    got = {}
    for name in ("simple", "wedge"):
        applied = []
        body = _body(name, applied)
        f = body.reaction(rep, pose, EDGE, DT)
        assert len(applied) == 1 and applied[0]["links_idx"] == [7]
        assert np.array_equal(applied[0]["force"][0], f)
        # the holding torques of the joints count the same loads
        assert sum(x for _, x in body.loads) == pytest.approx(f)
        assert body.reaction_last == body.reaction_max == pytest.approx(np.linalg.norm(f))
        got[name] = f
    assert np.linalg.norm(got["simple"]) == pytest.approx(clamp, rel=1e-3)  # with the weight
    assert got["wedge"] == pytest.approx([-clamp, 0.0, -2e4], rel=1e-3) and body.resist_clamped
    # the growth per tick limits the resistance
    body = _body("wedge", [], reaction_rise_w=0.1)
    sizes = [-body.reaction(rep, pose, EDGE, DT)[0] for _ in range(3)]
    assert sizes == pytest.approx([k * 0.1 * 4000.0 * 9.81 for k in (1, 2, 3)], rel=1e-3)
    # no force without a tool on the terrain (particles are the material there)
    applied = []
    assert not np.any(_body("wedge", applied).reaction(StepReport(), pose, EDGE, DT))
    assert applied == []


def test_the_mass_matrix_is_read_under_a_resistance_only():
    pose = SimpleNamespace(origin=ORIGIN, rotation=np.eye(3), velocity=0.5 * X)
    reads = []
    body = _body("wedge", [])
    body._edge_mass = lambda edge, direction: reads.append(1) or 200.0
    for size, last, n in ((0.0, 0.0, 0), (0.5, 0.0, 0), (2e4, 0.0, 1), (0.0, 2e4, 1)):
        reads.clear()
        body.resist_last = last
        body.reaction(_report(size, 0.5 * X, 2e3), pose, EDGE, DT)
        assert len(reads) == n, (size, last)
