"""The force of a digging resistance other than "simple" on the tool of a dynamic machine
(coaria.backends.parts.tool_wrench). No Genesis."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.parts.tool_wrench import resisting_force, tool_wrench
from coaria.terrain.heightfield import StepReport
from coaria.terrain.resistance import ResistanceParts

DT = 0.01
EDGE, CENTROID, ORIGIN = np.array([1.0, 0.0, 0.0]), np.array([0.5, 0.0, 0.2]), np.zeros(3)
X, Z = np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0])


LAW = lambda full, v: full * v / np.hypot(v, 0.05)


def _parts(push, lift=0.0):
    return ResistanceParts(push=push, lift=lift, forward=X)


def _wrench(parts, v, weight=0.0, direction=None, mass=4000.0, clamp=5e5, last=None, v_last=None,
            **kw):
    """At a steady speed under the resistance, unless told otherwise."""
    direction = v if direction is None else direction
    if last is None:
        full = parts.against(direction)
        n = np.linalg.norm(full)
        last = LAW(n, max(-v @ full / n, 0.0)) if n else 0.0
    return tool_wrench(parts, np.array([0.0, 0.0, -weight]), EDGE, CENTROID, ORIGIN, v,
                       v if v_last is None else v_last, direction, last, mass, DT, clamp, **kw)


def test_the_parts_and_their_points():
    f = LAW(9e3, 0.5)
    w = _wrench(_parts(9e3), 0.5 * X, 2e3)
    assert w.force == pytest.approx([-f, 0.0, -2e3])
    (p0, f0), (p1, f1) = w.loads
    assert p0 is EDGE and p1 is CENTROID
    assert f0 == pytest.approx([-f, 0, 0]) and f1 == pytest.approx([0, 0, -2e3])
    assert w.torque == pytest.approx(sum(np.cross(p - ORIGIN, f) for p, f in w.loads))
    assert w.resistance == pytest.approx(f) and not w.clamped
    off = _wrench(None, 0.5 * X, 2e3, last=9e3)  # no tool on the terrain
    assert off.force == pytest.approx([0, 0, -2e3]) and off.resistance == 0.0


def test_an_edge_that_turns_up_is_not_pressed_down_by_the_soil_ahead():
    """Horizontal and upward resistance keep their directions, whatever the slope of the motion."""
    for deg in (0, 30, 60, 85):
        c, s = np.cos(np.radians(deg)), np.sin(np.radians(deg))
        u = np.array([c, 0.0, s])
        full = _parts(4e5, 1.5e4).against(0.3 * u)
        assert full == pytest.approx([-4e5 * c, 0.0, -1.5e4 * s])
        f = _wrench(_parts(4e5, 1.5e4), 0.5 * u).force
        assert f / np.linalg.norm(f) == pytest.approx(full / np.linalg.norm(full))
        assert -1.5e4 <= f[2] <= 0.0
    for v in (-X, -Z, np.array([0.0, 1.0, 0.0]), 0.0 * X):  # back, down, along the edge, standing
        assert not _parts(4e5, 1.5e4).against(v).any()


def test_the_limits_leave_the_weight_whole():
    v = 0.5 * X
    p = _parts(9e4)
    w = _wrench(p, v, 2e4, clamp=5e4)
    assert w.clamped and w.force == pytest.approx([-5e4, 0.0, -2e4])
    w = _wrench(p, v, 2e4, clamp=5e4, last=0.0, rise=1e4)
    assert not w.clamped and w.force == pytest.approx([-1e4, 0.0, -2e4])
    assert _wrench(p, v, clamp=0.0).resistance == pytest.approx(LAW(9e4, 0.5))  # 0: no limit


@pytest.mark.parametrize("v, direction", [
    (0.0 * X, 0.3 * X),  # stands
    (-0.2 * X, 0.3 * X),  # turned back, the low-pass has not followed yet
    (0.3 * Z, 0.3 * X), (0.3 * X, 0.0 * X)])
def test_no_new_resistance_without_motion_along_the_direction(v, direction):
    w = _wrench(_parts(3e4), v, 1e3, direction)
    assert w.resistance == 0.0 and w.force == pytest.approx([0, 0, -1e3])


def test_the_force_belongs_to_the_speed_after_the_tick():
    # steady: the resistance at that speed, whatever the mass
    for mass in (20.0, 200.0, 4000.0):
        assert resisting_force(6e4, 0.3, 0.3, LAW(6e4, 0.3), mass, DT) == pytest.approx(
            LAW(6e4, 0.3), rel=1e-6)
    rng = np.random.default_rng(0)
    for _ in range(300):
        full, v, v0, last = rng.uniform(0, 2e5), *rng.uniform(0, 1, 2), rng.uniform(0, 1e5)
        f = resisting_force(full, v, v0, last, 200.0, DT)
        after = 2 * v - v0 + (last - f) * DT / 200.0
        if after > 0:
            assert f == pytest.approx(LAW(full, after), rel=1e-3, abs=1.0)
        else:
            assert f == 0.0  # it moves back without a resistance
    assert resisting_force(0.0, 0.3, 0.3, 0.0, 200.0, DT) == 0.0


@pytest.mark.parametrize("share", [0.2, 0.5, 1.0])  # assumed mass / true mass
@pytest.mark.parametrize("drive", [2e4, 9e4])  # weaker and stronger than the soil
def test_a_light_tool_does_not_swing(drive, share):
    """A tool of 200 kg driven into soil of 60 kN: the force settles and does not turn it back."""
    mass, soil, v, v_last, d, last = 200.0, 6e4, 0.5, 0.5, 0.0, 0.0
    forces, speeds = [], []
    for _ in range(1000):
        d += 0.1 * (v - d)
        w = _wrench(_parts(soil), v * X, direction=d * X, mass=share * mass, last=last,
                    v_last=v_last * X)
        last, v_last = w.resistance, v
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
    body.resist_last, body.resist_clamped, body.v_edge_last = 0.0, False, None
    body._edge_mass = lambda edge, direction: 4000.0
    return body


def test_a_crawler_uses_it_with_the_wedge_only():
    v = 0.5 * X
    pose = SimpleNamespace(origin=ORIGIN, rotation=np.eye(3), velocity=v)
    weight = np.array([0.0, 0.0, -2e4])
    cut = -2e5 * X  # above 1.25 x weight
    rep, parts = StepReport(force=cut + weight, force_cut=cut, force_weight=weight), _parts(2e5)
    clamp = 1.25 * 4000.0 * 9.81
    got = {}
    for name in ("simple", "wedge"):
        applied = []
        body = _body(name, applied)
        f = body.reaction(rep, pose, EDGE, DT, parts)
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
    sizes = [-body.reaction(rep, pose, EDGE, DT, parts)[0] for _ in range(3)]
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
    rep = StepReport(force_weight=np.array([0.0, 0.0, -2e3]))
    for size, last, n in ((0.0, 0.0, 0), (0.5, 0.0, 0), (2e4, 0.0, 1), (0.5, 2e4, 1)):
        reads.clear()
        body.resist_last = last
        body.reaction(rep, pose, EDGE, DT, _parts(size))
        assert len(reads) == n, (size, last)


def _loader():
    from coaria.backends.parts.loader_dynamics import DynamicLoader
    applied = []
    unit = object.__new__(DynamicLoader)
    unit.spec = SimpleNamespace(bucket=SimpleNamespace(profile_xz=((0.4, 0.1), (0.6, 0.3))))
    unit.apply_tool_wrench = lambda f, t: applied.append((f, t))
    unit._edge_mass = lambda pose, edge, direction: 1000.0
    unit.targets, unit.wheel_target = np.zeros(3), 0.0
    unit.reset()
    return unit, applied


def test_the_wheel_loader_uses_it():
    unit, applied = _loader()
    pose = SimpleNamespace(origin=ORIGIN, rotation=np.eye(3), velocity=0.5 * X)
    weight = np.array([0.0, 0.0, -2e4])
    for _ in range(200):
        unit.resist(_parts(4e5, 1.5e4), weight, pose, EDGE, DT, 2.5e5)
    f, torque = applied[-1]
    assert unit.resist_clamped and unit.resist_last == 2.5e5
    assert f == pytest.approx([-2.5e5, 0.0, -2e4])  # the weight is not limited
    assert torque == pytest.approx(np.cross(EDGE, [-2.5e5, 0, 0]) + np.cross(CENTROID, weight))
    unit.resist(None, np.zeros(3), pose, EDGE, DT, 2.5e5)  # out of the soil
    assert len(applied) == 200 and unit.resist_last == 0.0 and not unit.resist_clamped
    assert unit.reaction_last == 0.0
    unit.resist(_parts(4e5), weight, pose, EDGE, DT, 0.0)  # switched off: the weight only
    assert applied[-1][0] == pytest.approx(weight) and unit.reaction_last == 2e4
    unit.reset()
    assert not unit.v_edge_f.any() and unit.v_edge_last is None


def test_edge_mass_of_the_wheel_loader():
    """1 / (u J M^-1 J^T u), with the point in the frame of the bucket link."""
    from coaria.backends.parts.loader_dynamics import DynamicLoader
    R = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    seen = []
    J = np.zeros((6, 4))
    J[0, 0] = J[1, 1] = J[2, 2] = 1.0  # a free body ...
    J[2, 3] = 2.0  # ... with a joint that lifts the edge
    unit = object.__new__(DynamicLoader)
    unit.spec = SimpleNamespace(bucket_link="bucket")
    unit.entity = SimpleNamespace(get_link=lambda name: name,
                                  get_jacobian=lambda link, p: seen.append((link, p)) or J,
                                  get_mass_mat=lambda: np.diag([2e4, 2e4, 2e4, 400.0]))
    pose = SimpleNamespace(origin=np.array([1.0, 2.0, 0.0]), rotation=R)
    edge = pose.origin + R @ EDGE
    assert unit._edge_mass(pose, edge, X) == pytest.approx(2e4)
    assert unit._edge_mass(pose, edge, Z) == pytest.approx(1 / (1 / 2e4 + 4 / 400.0))
    assert seen[0][0] == "bucket" and seen[0][1] == pytest.approx(EDGE)


def test_cross_has_the_bits_of_numpy():
    from coaria.backends.parts.tool_wrench import _cross
    rng = np.random.default_rng(0)
    for a, b in rng.normal(size=(500, 2, 3)) * 10.0 ** rng.integers(-3, 6, (500, 2, 1)):
        assert np.array_equal(_cross(a, b), np.cross(a, b))
