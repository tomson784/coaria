"""Digging resistance models of the T0 heightfield (`coaria.terrain.resistance`): the wedge model
against theory and for plausible trends, and that a model changes forces only. NumPy only; the
cases of the built-in machines need their CAD assets."""
import dataclasses

import pytest

np = pytest.importorskip("numpy")

from coaria.backends.parts.tool import _ToolSlot, lift_tool, tool_pose, tool_step
from coaria.terrain.heightfield import (
    MATERIALS,
    BucketGeometry,
    BucketPose,
    HeightfieldTerrain,
    Material,
    StepReport,
)
from coaria.terrain.protocol import ledger_errors, validate_material
from coaria.terrain.resistance import (
    EDGE_DEPTH_MAX,
    EDGE_THICKNESS,
    RAKE_MIN,
    WEDGE_SUM_MAX,
    ResistanceParts,
    SimpleResistance,
    SoilAhead,
    SoilStrength,
    WedgeResistance,
    bearing_factors,
    resistance_model,
    soil_strength,
    solve_wedge,
    tool_shape,
)

DT = 0.01
G = 9.81
WEDGE = WedgeResistance()
# without assets: a loader bucket, a backhoe bucket (opens to -x) and a blade
OWN = {
    "bucket": BucketGeometry(((1.0, 0.0), (0.7, 1.0), (0.0, 1.0), (-0.1, 0.5), (0.0, 0.0)),
                             edge_xz=(1.0, 0.0), lip_xz=(0.7, 1.0), width=2.0),
    "hoe": BucketGeometry(((-0.8, 0.0), (0.0, 0.1), (0.2, 0.5), (0.1, 0.9), (-0.3, 1.0)),
                          edge_xz=(-0.8, 0.0), lip_xz=(-0.3, 1.0), width=0.8, mode="drive"),
    "blade": BucketGeometry(((-0.1, -0.3), (0.05, -0.3), (0.05, 0.8), (-0.1, 0.8)),
                            edge_xz=(0.05, -0.3), lip_xz=(0.0, 0.8), width=2.0,
                            side_spill_cost=10.0, mode="push"),
}
BUILT_IN = ("cad_wl", "cad_backhoe", "cad_backhoe20", "cad_dozer")
ALL = (*OWN, *BUILT_IN)


def _geom(name):
    if name in OWN:
        return OWN[name]
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS[name].available():
        pytest.skip(f"assets/models ({name}) not present")
    if name == "cad_wl":
        from coaria.robots.wheel_loader import MODELS
        return MODELS[name].bucket
    from coaria.robots.site_machines import site_machine
    return site_machine(name).tool.geometry


def _rot(pitch, yaw=0.0):
    """Nose down positive, about y; then the heading."""
    c, s, cz, sz = np.cos(pitch), np.sin(pitch), np.cos(yaw), np.sin(yaw)
    return np.array([[cz, -sz, 0], [sz, cz, 0], [0, 0, 1.0]]) \
        @ np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _sizes(g, mat, d, slope=0.0, nose_down=0.0, fill=0.0, v=0.5, model=WEDGE,
           into=True):
    """The formula alone, on a plane surface d above the edge that rises ahead, for an edge that
    moves straight into the opening (no breakout)."""
    x = np.linspace(0.0, min(max(5 * d, 1.0), 6.0), 16)
    h = np.repeat(np.maximum(d + x * np.tan(slope), 0.0)[None], 5, 0)
    m = MATERIALS[mat] if isinstance(mat, str) else mat
    s = model.sizes(g, _rot(nose_down * tool_shape(g).forward), m, SoilAhead(x, h, None),
                    fill * g.struck_capacity, v)
    return dataclasses.replace(s, breakout=0.0) if into else s


def _terrain(mat="soil", level=2.0, cell=0.1, resistance="wedge", size=(8.0, 6.0)):
    t = HeightfieldTerrain(*size, cell, (-size[0] / 2, -size[1] / 2), MATERIALS[mat],
                           resistance=resistance)
    t.height[:] = level
    return t


def _pose(g, edge, R=None, v=(0.0, 0.0, 0.0)):
    R = np.eye(3) if R is None else R
    return BucketPose(np.asarray(edge, float) - R @ [g.edge_xz[0], 0.0, g.edge_xz[1]], R,
                      np.asarray(v, float))


def _drag(g, d, cell=0.1, dt=DT, v=0.5, dist=1.0):
    """Mean size of the resistance over the second half of a level drag (cut face at x = 0)."""
    f = tool_shape(g).forward
    t = _terrain(cell=cell)
    t.height[t.xs * f < 0] = 2.0 - d
    prev, out = None, []
    for k in range(round(dist / (v * dt))):
        pose = _pose(g, (f * k * v * dt, 0.0, 2.0 - d))
        pose, prev = tool_pose(g, pose.origin, pose.rotation, prev, dt)
        tool_step(t, g, pose, prev, dt)
        out.append(t.last_resistance.total)
    return float(np.mean(out[len(out) // 2:]))


# ---------------------------------------------------------------- choosing a model, "simple"
def test_simple_is_the_default_and_follows_its_formula():
    t = HeightfieldTerrain(2.0, 2.0, 0.1, material=MATERIALS["crushed_stone"])
    assert type(t.resistance) is SimpleResistance and t.resistance.name == "simple"
    t.payload_volume, g, m = 0.3, OWN["bucket"], t.material
    v = np.array([0.4, 0.1, -0.2])
    rep = StepReport(contact_depth=0.2, surcharge_height=0.5)
    f = t._reaction(g, BucketPose(np.zeros(3), np.eye(3), v), rep, 0.02)  # filters: 0.02 / 0.1
    cut = -(m.cut_resistance * 2.0 * 0.04 + m.fill_resistance * 0.3) * v \
        / np.hypot(np.linalg.norm(v), 0.05)
    s = np.sin(np.radians(m.repose_angle_deg))
    vh = np.array([0.4, 0.1, 0.0])
    passive = -0.5 * (1 + s) / (1 - s) * m.density * G * 0.1 ** 2 * 2.0 * vh \
        / np.hypot(np.linalg.norm(vh), 0.05)
    np.testing.assert_allclose(rep.force_cut, cut, rtol=1e-12)
    np.testing.assert_allclose(rep.force_passive, passive, rtol=1e-12)
    np.testing.assert_allclose(rep.force_weight, [0, 0, -0.3 * m.density * G], rtol=1e-12)
    assert np.array_equal(f, rep.force_cut + rep.force_passive + rep.force_weight)
    assert t.last_resistance.cut is rep.force_cut and t.resistance_state is None


def test_model_by_name_or_own_object():
    assert resistance_model("wedge") == WedgeResistance(EDGE_THICKNESS, side_faces=False)
    with pytest.raises(ValueError, match="simple, wedge"):
        HeightfieldTerrain(1.0, 1.0, 0.1, resistance="fee")
    for bad in (WedgeResistance, object(), None):
        with pytest.raises(TypeError):
            HeightfieldTerrain(1.0, 1.0, 0.1, resistance=bad)

    class Own:
        name = "own"

        def new_state(self):
            return []

        def observe(self, terrain, geom, pose):
            return terrain.height.copy()

        def force(self, terrain, geom, pose, report, ahead, state, dt):
            state.append((ahead, report.cut_volume))
            return ResistanceParts(cut=np.array([-7.0, 0.0, 0.0]))

    t = _terrain(resistance=Own())
    before = t.height.copy()
    rep = t.interact(OWN["blade"], _pose(OWN["blade"], (0, 0, 1.8), v=(0.5, 0, 0)), DT)
    own = t.resistance_state
    assert rep.cut_volume > 0 and own[0][1] == rep.cut_volume
    assert np.array_equal(own[0][0], before) and not np.array_equal(t.height, before)
    assert np.array_equal(rep.force, [-7.0, 0.0, 0.0])


def test_soil_strength_of_the_materials():
    for m in MATERIALS.values():
        validate_material(m)
        assert m.strength.friction_deg == m.repose_angle_deg
    steep = Material("m", 1600.0, 36.0, 1e4, 1e3)
    assert soil_strength(steep) == SoilStrength(36.0, 24.0, 0.0, 0.0, 1.0)
    assert _sizes(OWN["bucket"], steep, 0.3).total > 0
    s = SoilStrength(35.0, 20.0, 1e3, 5e2)
    validate_material(dataclasses.replace(steep, strength=s))
    for bad in ({"friction_deg": 61.0}, {"friction_deg": float("nan")}, {"cohesion": -1.0},
                {"tool_friction_deg": 36.0}, {"adhesion": 2e3}, {"edge_factor": -0.1}):
        with pytest.raises(ValueError):
            validate_material(dataclasses.replace(steep, strength=dataclasses.replace(s, **bad)))
    with pytest.raises(TypeError):
        validate_material(dataclasses.replace(steep, strength=35.0))


# ---------------------------------------------------------------- trends
@pytest.mark.parametrize("name", ALL)
@pytest.mark.parametrize("mat", MATERIALS)
def test_rises_with_depth(name, mat):
    g = _geom(name)
    for fill in (0.0, 0.5, 1.0):
        f = [_sizes(g, mat, d, fill=fill).total for d in np.arange(0.05, 1.01, 0.05)]
        assert np.all(np.diff(f) > 0)
        up = [_sizes(g, mat, d, fill=fill, into=False).breakout for d in (0.05, 0.2, 0.5, 1.0)]
        assert np.all(np.diff(up) > 0)
    none = _sizes(g, mat, 0.0, fill=0.5, into=False)
    assert none.total == 0.0 and none.vertical == 0.0


@pytest.mark.parametrize("name", ALL)
def test_does_not_fall_with_speed(name):
    g = _geom(name)
    for mat in MATERIALS:
        for d in (0.1, 0.3):
            for fill in (0.0, 0.5, 1.0):
                f = [_sizes(g, mat, d, fill=fill, v=v).total for v in (0, 0.1, 0.5, 1, 2, 3)]
                assert np.all(np.diff(f) >= 0)
                assert f[-1] == _sizes(g, mat, d, fill=fill, v=9.0).total  # limited
    if name == "cad_dozer":
        assert _sizes(g, "soil", 0.3, v=2.0).total >= 1.1 * _sizes(g, "soil", 0.3, v=0.0).total


@pytest.mark.parametrize("name", ["cad_wl", "cad_dozer"])
def test_drag_does_not_fall_with_speed(name):
    slow, fast = (_drag(_geom(name), 0.2, v=v) for v in (0.25, 1.0))
    assert fast >= 0.95 * slow


@pytest.mark.parametrize(("name", "depth"), [("cad_wl", 0.35), ("cad_dozer", 0.35),
                                             ("cad_backhoe", 0.45), ("cad_backhoe20", 0.65)])
def test_materials_in_order(name, depth):
    """Coarse rock over crushed stone always; soil is below both from the depth where its assumed
    cohesion no longer decides (a guard of the present values, not evidence for them)."""
    g = _geom(name)
    for d in np.arange(0.05, 1.01, 0.05):
        soil, stone, rock = (_sizes(g, m, d).total for m in
                             ("soil", "crushed_stone", "coarse_rock"))
        assert stone < rock
        if d >= depth - 1e-9:
            assert soil < stone


@pytest.mark.parametrize(("name", "flat_to"), [("cad_wl", 0.25), ("cad_backhoe", 0.10),
                                               ("cad_backhoe20", -0.10), ("cad_dozer", -0.90)])
def test_tool_angle_changes_the_wedge_above_the_smallest_rake(name, flat_to):
    """An empty bucket's floor counts as 15 deg up to a nose-down pitch of `flat_to`."""
    g = _geom(name)
    held = [_sizes(g, "soil", 0.3, nose_down=p) for p in (flat_to - 0.5, flat_to - 0.05, flat_to)]
    assert {s.rake for s in held} == {float(RAKE_MIN)} and len({s.total for s in held}) == 1
    out = [_sizes(g, "soil", 0.3, nose_down=flat_to + p) for p in (0.1, 0.3, 0.5)]
    assert np.all(np.diff([RAKE_MIN] + [s.rake for s in out]) > 0)
    assert len({s.wedge for s in [held[0], *out]}) == 4
    assert out[-1].wedge > out[0].wedge


def test_filling_turns_the_plate_and_its_friction():
    g, m = OWN["bucket"], MATERIALS["soil"]
    empty, half, full = (_sizes(g, "soil", 0.3, fill=f) for f in (0.0, 0.5, 1.0))
    assert empty.rake < half.rake < full.rake < WEDGE_SUM_MAX
    assert empty.wedge < half.wedge < full.wedge
    assert empty.fill == full.fill == 0.0 < half.fill
    assert half.fill < np.tan(np.radians(m.strength.tool_friction_deg)) * m.density * G \
        * 0.5 * g.struck_capacity
    assert empty.edge == half.edge == full.edge


# ---------------------------------------------------------------- the single terms
def test_edge_term_counts_the_teeth_and_no_berm_of_a_blade():
    m = MATERIALS["soil"]
    nq, nc = bearing_factors(np.radians(m.strength.friction_deg))

    def edge(g, *profile):
        s = WEDGE.sizes(g, np.eye(3), m, SoilAhead(np.linspace(0, 2, len(profile)),
                                                   np.tile(profile, (5, 1)), None), 0.0, 0.5)
        return s.edge, s.depth, s.edge_depth

    def expected(width, d):
        return EDGE_THICKNESS * width * (
            m.density * G * d * nq + m.strength.cohesion * nc * min(d / 0.1, 1.0))

    blade = OWN["blade"]
    berm = edge(blade, 0.5, 0.6, 0.2, 0.2)
    assert berm[1:] == pytest.approx((0.5, 0.2))
    assert berm[0] == pytest.approx(expected(blade.width, 0.2))
    bucket = OWN["bucket"]  # in a pile that ends ahead: the soil above the edge counts
    pile = edge(bucket, 0.5, 0.6, 0.2, 0.0)
    assert pile[1:] == pytest.approx((0.5, 0.5))
    assert pile[0] == pytest.approx(expected(tool_shape(bucket).edge_width, 0.5))
    for d in (0.05, 0.3):
        assert edge(blade, d, d, 0.4)[0] == pytest.approx(expected(blade.width, d))
    teeth = dataclasses.replace(OWN["bucket"], tooth_plates_xz=(
        (((0.9, 0.0), (1.1, 0.0)), -0.8, -0.7), (((0.9, 0.0), (1.1, 0.0)), 0.5, 0.65)))
    assert edge(teeth, 0.3, 0.3)[0] == pytest.approx(expected(0.25, 0.3))
    for deep in (EDGE_DEPTH_MAX, EDGE_DEPTH_MAX + 1.0):
        assert edge(blade, deep, deep)[0] == pytest.approx(expected(blade.width, EDGE_DEPTH_MAX))


def test_soil_above_the_lip_slides_over_a_bucket():
    top = tool_shape(OWN["bucket"]).opening_height
    at, over = (_sizes(OWN["bucket"], "soil", d, into=False) for d in (top, top + 0.5))
    assert (over.wedge, over.speed, over.breakout) == pytest.approx(
        (at.wedge, at.speed, at.breakout), rel=0.01)
    at, over = (_sizes(OWN["blade"], "soil", d, into=False) for d in (top, top + 0.5))
    assert over.wedge > 1.5 * at.wedge and over.breakout > 1.5 * at.breakout


@pytest.mark.parametrize("d", [0.2, 0.9])
def test_soil_on_the_plate_of_a_bucket(d):
    """It is at most what the bucket holds; the payload in it is not counted again as fill; the
    breakout has two side faces of its length."""
    g, m = OWN["bucket"], MATERIALS["soil"]
    phi, delta = np.radians((m.strength.friction_deg, m.strength.tool_friction_deg))
    gamma, c, ca, w = m.density * G, m.strength.cohesion, m.strength.adhesion, g.width
    held = g.struck_capacity / w
    area = min(d * d / 2 / np.tan(RAKE_MIN), held)
    assert (area == held) == (d == 0.9)
    s = _sizes(g, m, d, v=0.0, into=False)
    x = np.linspace(0.0, max(5 * d, 1.0), 16)
    p, free = (solve_wedge(x, np.full((1, 16), d), RAKE_MIN, phi, delta, c, ca, gamma, a)[0][0]
               for a in (held, np.inf))
    assert s.wedge == pytest.approx(w * (p * np.sin(RAKE_MIN + delta) + ca * d / np.tan(RAKE_MIN)))
    assert (p < 0.95 * free) == (d == 0.9)
    assert s.breakout == pytest.approx(
        (w + 2 * min(d / np.tan(RAKE_MIN), held / d))
        * (c * d + 0.5 * (1 - np.sin(phi)) * gamma * d * d * np.tan(phi)))
    fill = 0.8
    a = 0.5 * d * d / np.tan(_sizes(g, m, d, fill=fill).rake)
    assert _sizes(g, m, d, fill=fill).fill == pytest.approx(
        (1 - fill) * np.tan(delta) * gamma * max(fill * g.struck_capacity - min(a, held) * w, 0))
    assert _sizes(g, m, 0.9, fill=0.05).fill == 0.0 < _sizes(g, m, 0.05, fill=0.05).fill


def test_vertical_part():
    """Down on a flat floor plate, up on a steep blade; adhesion pulls the plate up."""
    for name, sign in (("bucket", -1), ("blade", 1)):
        g = OWN[name]
        for mat in ("soil", "crushed_stone"):
            q, s = MATERIALS[mat].strength, _sizes(g, mat, 0.3)
            stick = q.adhesion * 0.3 * g.width
            normal = s.wedge + s.speed - stick / np.tan(s.rake)
            assert np.sign(s.vertical) == sign
            assert s.vertical == pytest.approx(
                stick - normal / np.tan(s.rake + np.radians(q.tool_friction_deg)))


def test_low_pass_of_every_part():
    """The parts, the vertical one too, and the speed they depend on: tau 0.1 s."""
    g, t = OWN["blade"], _terrain()
    pose = _pose(g, (0, 0, 1.8), v=(0.8, 0, 0))
    ahead, state = WEDGE.observe(t, g, pose), WEDGE.new_state()
    names = ("wedge", "speed", "edge", "vertical")
    expected = np.zeros(4)
    for k in range(1, 6):
        out = WEDGE.force(t, g, pose, StepReport(), ahead, state, DT)
        assert state.speed_in == pytest.approx(0.8 * (1 - 0.9 ** k))
        now = WEDGE.sizes(g, pose.rotation, t.material, ahead, 0.0, 0.8 * (1 - 0.9 ** k))
        expected += 0.1 * (np.array([getattr(now, n) for n in names]) - expected)
        assert [getattr(out, n) for n in names] == pytest.approx(expected)
        assert min(abs(expected)) > 0


@pytest.mark.parametrize("name", ["cad_wl", "cad_backhoe", "cad_backhoe20", "cad_dozer"])
def test_grid_and_time_step(name):
    g = _geom(name)
    ref = _drag(g, 0.2)
    for cell in (0.05, 0.2):
        assert _drag(g, 0.2, cell=cell) == pytest.approx(ref, rel=0.15)
    for dt in (0.005, 0.02):
        assert _drag(g, 0.2, dt=dt) == pytest.approx(ref, rel=0.05)


# ---------------------------------------------------------------- theory
def _closed_form(d, rake, phi, delta, gamma, c, ca):
    """Least force over the failure angle on level ground, N per m."""
    a = rake + delta + phi
    s, k, w, cot = np.sin(a), np.cos(a), gamma * d * d / 2, 1 / np.tan(rake)
    n2 = w * np.sin(phi) + c * d * np.cos(phi)
    n1 = w * (cot * np.sin(phi) + np.cos(phi)) - ca * d * np.cos(rake + phi) / np.sin(rake)
    n0 = w * cot * np.cos(phi) + c * d * np.cos(phi) + ca * d * np.sin(rake + phi) / np.sin(rake)
    qa, qb = n2 / s ** 2, (n1 * s - 2 * n2 * k) / s ** 2
    qc = (n2 * k * k - n1 * s * k + n0 * s * s) / s ** 2
    return qb + 2 * np.sqrt(qa * qc)


def test_level_ground_is_the_closed_form():
    worst = 0.0
    for d in (0.05, 0.3, 1.0):
        x = np.linspace(0.0, min(max(5 * d, 1.0), 6.0), 16)
        for phi, delta, c, ca in ((25, 15, 0, 0), (34, 22, 3e3, 1.5e3), (40, 26, 0, 0),
                                  (42, 28, 0, 0), (34, 34, 3e3, 3e3)):
            for rake in np.radians(range(15, 145 - phi - delta, 10)):
                q = (np.radians(phi), np.radians(delta))
                p, _ = solve_wedge(x, np.full((2, 16), d), rake, *q, c, ca, 1.6e4)
                assert p[0] == p[1]
                worst = max(worst, abs(p[0] / _closed_form(d, rake, *q, 1.6e4, c, ca) - 1))
    assert worst < 0.04


def test_smooth_vertical_wall_is_the_rankine_case():
    x = np.linspace(0.0, 5.0, 200)
    p, b = solve_wedge(x, np.ones((1, 200)), np.pi / 2, np.radians(30.0), 0.0, 0.0, 0.0, 1.0,
                       n_angles=400)
    assert p[0] == pytest.approx(3.0 / 2, rel=2e-3)  # Kp / 2
    assert np.degrees(b[0]) == pytest.approx(30.0, abs=1.5)


@pytest.mark.parametrize("name", ["bucket", "hoe", "blade"])
@pytest.mark.parametrize("cell", [0.05, 0.1, 0.2])
def test_a_slope_read_from_the_grid(name, cell):
    """A plane surface that rises ahead: the forces as on the exact profile, for any place of
    the edge between the cells and any heading."""
    g = OWN[name]
    for slope in np.radians((0.0, 20.0, 34.0)):
        for yaw, off in ((0.0, 0.0), (0.4, 0.3), (2.5, 0.8)):
            R = _rot(0.0, yaw)
            ahead = R[:2, 0] * tool_shape(g).forward
            t = HeightfieldTerrain(14.0, 14.0, cell, (-7.0, -7.0), base_height=-20.0)
            X, Y = np.meshgrid(t.xs - off * cell, t.ys, indexing="ij")
            t.height[:] = 0.2 + (X * ahead[0] + Y * ahead[1]) * np.tan(slope)
            got = WEDGE.observe(t, g, _pose(g, (off * cell, 0, 0), R))
            np.testing.assert_allclose(got.forward, ahead, atol=1e-12)
            h = np.repeat((0.2 + got.x * np.tan(slope))[None], 5, 0)
            a, b = (WEDGE.sizes(g, R, t.material, s, 0.0, 0.5)
                    for s in (got, SoilAhead(got.x, h, ahead)))
            for part in ("wedge", "speed", "edge", "breakout"):
                assert getattr(a, part) == pytest.approx(getattr(b, part), rel=0.05)


@pytest.mark.parametrize("name", ["bucket", "hoe", "blade"])
@pytest.mark.parametrize("cell", [0.05, 0.1, 0.2])
def test_a_higher_pile_read_from_the_grid_does_not_lower_the_force(name, cell):
    """A pile face at the angle of repose with a level top, raised by 1 cm at a time."""
    g, f = OWN[name], tool_shape(OWN[name]).forward
    t = _terrain("coarse_rock", cell=cell, size=(16.0, 4.0))
    rise = np.maximum(t.xs * f, 0.0) * np.tan(np.radians(t.material.repose_angle_deg))
    for top in (0.1, 0.4):
        read = []
        for a in np.arange(0.02, 1.3, 0.01):
            t.height[:] = np.where(t.xs * f < 0, 0.0, a + np.minimum(rise, top))[:, None]
            s = WEDGE.sizes(g, np.eye(3), t.material, WEDGE.observe(t, g, _pose(g, (0, 0, 0))),
                            0.0, 0.5)
            read.append((s.depth, s.wedge + s.speed + s.edge + s.fill))
        assert np.all(np.diff(read, axis=0) >= -1e-9 * np.abs(read[-1]))


def test_places_of_the_points_ahead():
    """The points near the edge do not move with the look-ahead, and one is where the slumped
    part ends; also on cells larger than that."""
    g = OWN["blade"]
    for cell in (0.05, 0.1, 0.2, 0.29, 0.3, 0.5):
        x = [WEDGE.observe(_terrain(cell=cell, level=h, size=(16.0, 6.0)), g,
                           _pose(g, (0, 0, 0))).x for h in (0.1, 0.5, 1.5)]
        for q in x:
            assert len(q) == 16 and q[0] == 0.0 and q[1] > cell and np.all(np.diff(q) > 0)
            assert np.array_equal(q[:9], x[0][:9])
            assert cell > 0.29 or 0.3 in q
        assert x[2][-1] > x[0][-1]
        assert x[2][-1] == pytest.approx(6.0)


@pytest.mark.parametrize(("cell", "low"), [(0.05, 0.9), (0.1, 0.8), (0.2, 0.6)])
def test_ground_that_falls_away_reads_too_low(cell, low):
    """The known limit of the slump correction: 10 deg down, 0.1 m deep. Never too high."""
    fall = np.tan(np.radians(10.0))
    for g in OWN.values():
        t = _terrain(cell=cell, size=(16.0, 4.0))
        t.height[:] = (0.1 - t.xs * tool_shape(g).forward * fall)[:, None]
        t.base = np.full(t.height.shape, -9.0)
        got = WEDGE.observe(t, g, _pose(g, (0, 0, 0)))
        exact = SoilAhead(got.x, np.tile(np.maximum(0.1 - got.x * fall, 0.0), (5, 1)), got.forward)
        a, b = (WEDGE.sizes(g, np.eye(3), t.material, s, 0.0, 0.5) for s in (got, exact))
        a, b = (s.wedge + s.speed + s.edge + s.fill for s in (a, b))
        assert low < a / b <= 1.0 + 1e-9


def test_side_faces_matter_for_narrow_tools_only():
    both = WedgeResistance(side_faces=True)
    gain = {}
    for w in (0.1, 4.0):
        g = dataclasses.replace(OWN["blade"], width=w)
        gain[w] = _sizes(g, "soil", 0.3, model=both).wedge / _sizes(g, "soil", 0.3).wedge
    assert gain[0.1] > 2.0 and 1.0 < gain[4.0] < 1.1


# ---------------------------------------------------------------- forces only
def _bucket_path(k):
    """Into the pile, then lift and turn down until the payload falls out."""
    up = max(k - 100, 0)
    return _pose(OWN["bucket"], (3.5 + 0.02 * min(k, 100), -0.8, 0.08 + 0.012 * up),
                 _rot(0.012 * up))


def _blade_path(k):
    return _pose(OWN["blade"], (9.5 - 0.02 * k, 1.3, 0.05), _rot(0.0, np.pi + 0.1))


def test_heights_and_ledger_do_not_depend_on_the_model():
    """Bucket and blade on one terrain: every height and volume the same, bit for bit."""
    runs = []
    for model in ("simple", "wedge", WedgeResistance(side_faces=True)):
        t = HeightfieldTerrain(12.0, 10.0, 0.1, (0.0, -5.0), MATERIALS["soil"], resistance=model)
        t.add_pile((7.0, 0.0), 2.5, 1.2)
        v0, log, force = t.total_volume(), [], 0.0
        tools = [(OWN["bucket"], _bucket_path, _ToolSlot(), [None]),
                 (OWN["blade"], _blade_path, _ToolSlot(), [None])]
        for k in range(200):
            for g, path, slot, prev in tools:
                p = path(k)
                pose, prev[0] = tool_pose(g, p.origin, p.rotation, prev[0], DT)
                rep = tool_step(t, g, pose, prev[0], DT, slot=slot)
                assert np.array_equal(rep.force,
                                      rep.force_cut + rep.force_passive + rep.force_weight)
                force += float(np.abs(rep.force_cut).sum())
                log.append((*(v for n, v in vars(rep).items() if not n.startswith("force")),
                            t.outside_volume, slot.payload_volume, slot.depth_filtered,
                            slot.surcharge_filtered, *rep.force_weight))
        carried = sum(slot.payload_volume for _, _, slot, _ in tools)
        assert ledger_errors(t, v0, extra_volume=carried) == []
        runs.append((t.height, t.revision, log, force))
    h, rev, log, force = runs[0]
    assert max(r[0] for r in log) > 0 and max(r[5] for r in log) > 0  # cut and spilled
    for other in runs[1:]:
        assert np.array_equal(h, other[0]) and (rev, log) == (other[1], other[2])
        assert other[3] != force


# ---------------------------------------------------------------- numbers are safe
@pytest.mark.parametrize("name", ALL)
def test_finite_and_not_negative_in_every_pose(name):
    g = _geom(name)
    for mat in MATERIALS:
        for nose_down in np.linspace(-np.pi, np.pi, 25):
            for d in (0.0, 1e-4, 0.3, 2.5):
                for slope in np.radians((-34.0, 0.0, 34.0)):
                    for fill in (0.0, 1.0):
                        s = _sizes(g, mat, d, slope, nose_down, fill, into=False)
                        parts = (s.wedge, s.speed, s.edge, s.fill, s.breakout)
                        assert np.all(np.isfinite([*parts, s.vertical])) and min(parts) >= 0


@pytest.mark.parametrize("name", ALL)
def test_does_not_fall_as_the_ground_rises(name):
    g = _geom(name)
    for m in MATERIALS.values():
        for nose_down in (-0.6, 0.0, 0.3, 0.6):
            for d in (0.1, 0.3, 1.0):
                f = [_sizes(g, m.name, d, np.radians(a), nose_down).total
                     for a in np.linspace(0.0, m.repose_angle_deg, 6)]
                assert np.all(np.diff(f) >= -1e-6)


@pytest.mark.parametrize("name", ALL)
@pytest.mark.parametrize("yaw", [0.0, 2.0])
def test_acts_on_the_side_of_the_opening_only(name, yaw):
    g, R = _geom(name), _rot(0.0, yaw)
    into = np.append(R[:2, 0], 0.0) * tool_shape(g).forward  # a backhoe digs along -x
    if g.mode == "drive":
        assert tool_shape(g).forward == -1.0
    pile = _terrain(level=0.0)
    X, Y = np.meshgrid(pile.xs, pile.ys, indexing="ij")

    def force(side, v):
        """Soil only on one side of the edge; the resistance after a second at `v`."""
        t = _terrain(level=0.0)
        t.height[:] = np.where((X * into[0] + Y * into[1]) * side > 0, 0.4, 0.0)
        ahead = WEDGE.observe(t, g, _pose(g, (0, 0, 0.1), R))
        state = WEDGE.new_state()
        for _ in range(100):
            out = WEDGE.force(t, g, _pose(g, (0, 0, 0.1), R, v), StepReport(), ahead, state, DT)
        return out

    push = force(1, 0.5 * into)
    assert push.total > 100.0 and push.breakout == 0.0
    np.testing.assert_allclose(push.cut, -push.total * push.low_speed * into, atol=1e-6)
    assert push.low_speed == pytest.approx(0.5 / np.hypot(0.5, 0.05))
    # both at once: each part keeps its own direction
    both = force(1, 0.4 * into + [0, 0, 0.3])
    assert both.cut @ into == pytest.approx(
        -both.low_speed * (both.wedge + both.speed + both.edge + both.fill))
    assert both.cut[2] == pytest.approx(-both.low_speed * both.breakout) and both.breakout > 0
    assert np.linalg.norm(both.cut) == pytest.approx(both.low_speed * both.total)
    np.testing.assert_allclose(both.forward, into, atol=1e-12)
    assert both.against(into) == pytest.approx(-both.push * into)
    lift = force(1, (0, 0, 0.5))
    assert 0 < lift.total == lift.breakout < push.total and lift.cut[2] < 0
    for side, v in ((1, -0.5 * into), (1, (0, 0, 0)), (1, (0, 0, -0.5)), (-1, 0.5 * into)):
        out = force(side, v)
        assert out.total == out.vertical == 0.0 and not out.cut.any()


def test_no_resistance_from_the_tick_the_tool_backs_away():
    g, t = OWN["bucket"], _terrain()
    for k in range(60):
        t.interact(g, _pose(g, (0.005 * k, 0, 1.8), v=(0.5, 0, 0)), DT)
    assert t.last_resistance.total > 1000.0
    rep = t.interact(g, _pose(g, (0.29, 0, 1.8), v=(-0.5, 0, 0)), DT)
    assert t.last_resistance.total == t.last_resistance.vertical == 0.0
    assert not rep.force_cut.any()


def test_grid_border_and_hard_ground():
    """The profile goes on level beyond the grid, and `base` is not soil."""
    g = OWN["bucket"]
    for level, base in ((1.0, 0.0), (1.0, -3.0), (1.0, 0.95)):
        t = _terrain(level=level)
        t.base = np.full(t.height.shape, base)
        inside = WEDGE.observe(t, g, _pose(g, (0, 0, 0.8)))
        border = WEDGE.observe(t, g, _pose(g, (3.8, 0, 0.8)))  # 0.2 m to the border at x = 4
        assert inside.h == pytest.approx(level - max(base, 0.8))
        np.testing.assert_allclose(border.h, inside.h)
    half = WEDGE.observe(t, g, _pose(g, (0, 3.0, 0.8)))  # half of the edge beside the grid
    assert set(half.h[:, 0] > 0) == {True, False}
    out = WEDGE.observe(t, g, _pose(g, (9.0, 0, 0.8)))
    assert not out.h.any() and WEDGE.sizes(g, np.eye(3), t.material, out, 0.0, 0.5).total == 0


def test_state_of_each_tool_and_a_new_one_after_reset():
    g, blade = OWN["bucket"], OWN["blade"]

    def tick(t, geom, x, y, slot):
        pose = _pose(geom, (x, y, 1.8), v=(0.5, 0, 0))
        tool_step(t, geom, pose, np.array([x, y, 1.8]), DT, slot=slot)

    alone, shared = _terrain(size=(12.0, 12.0)), _terrain(size=(12.0, 12.0))
    a, b, c = _ToolSlot(), _ToolSlot(), _ToolSlot()
    for k in range(40):
        tick(alone, g, 0.005 * k, -3.5, a)
        tick(shared, g, 0.005 * k, -3.5, b)
        tick(shared, blade, 0.005 * k, 3.5, c)
        assert shared.resistance_state is None
        assert shared.last_resistance is c.last_resistance
    assert b.last_resistance.total == a.last_resistance.total > 0
    assert np.array_equal(a.resistance_state.sizes, b.resistance_state.sizes)
    assert not np.array_equal(b.resistance_state.sizes, c.resistance_state.sizes)
    # a reset makes a new terrain and new slots: as the first tick of all
    first = []
    for _ in range(2):
        t, s = _terrain(size=(12.0, 12.0)), _ToolSlot()
        tick(t, g, 0.0, -3.5, s)
        first.append(s.last_resistance.total)
    assert first[0] == first[1] < 0.5 * b.last_resistance.total
    # a tool taken off the terrain starts again
    b.swap_in(shared)
    lift_tool(shared)
    assert shared.resistance_state is None and shared.last_resistance is None
