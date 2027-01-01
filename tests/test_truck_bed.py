"""Material into and out of a truck bed (`coaria.backends.parts.truck_bed`) against the steps
written out here, and what the wheel-loader scene and the fleet hand to it. NumPy only, no
Genesis scene."""
import pytest

np = pytest.importorskip("numpy")

from types import SimpleNamespace

from coaria.backends.parts.loader_kinematics import _calm_pose
from coaria.backends.parts.truck_bed import (
    Bed,
    HingedBed,
    grain_into_bed,
    pour_tipped,
    settle_bed,
    spill_into_beds,
)
from coaria.robots.dump_truck import CAD_TRUCK, pose_matrix
from coaria.terrain.heightfield import (
    MATERIALS,
    BucketGeometry,
    BucketPose,
    HeightfieldTerrain,
)
from coaria.terrain.vessel import VesselLoad

SOIL = MATERIALS["soil"]
BUCKET = BucketGeometry(((1.0, 0.0), (0.7, 1.0), (0.0, 1.0), (-0.1, 0.5), (0.0, 0.0)),
                        edge_xz=(1.0, 0.0), lip_xz=(0.7, 1.0), width=2.0)
FLOOR = CAD_TRUCK.floor_z
# truck poses: two beds side by side (centres 3.2 m apart) and one far from both
POSES = {"a": (2.0, 1.0, 0.0), "b": (2.0, 4.2, 0.0), "far": (-8.0, -8.0, 0.7)}


def _bed(name="a", vol=0.0):
    load = VesselLoad(CAD_TRUCK.bed_box, SOIL, wall_heights=CAD_TRUCK.wall_heights)
    if vol:  # against the y0 side board, over its top
        load.add_segment(np.array([-1.3, -0.95]), np.array([1.3, -0.95]), vol)
    return Bed(pose_matrix(*POSES[name]), load, CAD_TRUCK)


def _terrain():
    return HeightfieldTerrain(30.0, 30.0, 0.2, (-15.0, -15.0), SOIL)


def _spill_pose(x, y, yaw=0.0, z=3.0):
    """Tool with the middle of its cutting edge at (x, y, z), in a pose jump."""
    c, s = np.cos(yaw), np.sin(yaw)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return BucketPose(np.array([x, y, z]) - R @ [1.0, 0.0, 0.0], R, np.array([30.0, 0.0, 0.0]))


def _ref_spill(beds, out, pose):
    """(taken, missed volume, near any): 16 vertical fall lines across the edge, each of which ends
    in one bed or on the ground."""
    pts = []
    for k in range(16):
        y = -0.85 + (k + 0.5) / 16 * 1.7  # width / 2 - 0.15 on each side
        pts.append(pose.origin + pose.rotation @ np.array([1.0, y, 0.0]))
    hits, missed, near_any = [[] for _ in beds], 0.0, False
    for p in pts:
        fell, by_a_bed = False, False
        for hit, (T, _, spec) in zip(hits, beds, strict=True):
            q = np.linalg.solve(T, [*p, 1.0])[:3]
            over = (spec.bed_x[0] + 0.05 <= q[0] <= spec.bed_x[1] - 0.05
                    and spec.bed_y[0] + 0.05 <= q[1] <= spec.bed_y[1] - 0.05
                    and q[2] > spec.floor_z)
            near = abs(q[0]) < spec.bed_x[1] + 1.5 and abs(q[1]) < spec.bed_y[1] + 1.0
            by_a_bed |= near
            if over and not fell:
                hit.append(q[:2])
                fell = True
        near_any |= by_a_bed
        missed += out / 16 * (by_a_bed and not fell)
    for hit, (_, load, _) in zip(hits, beds, strict=True):
        if hit:
            load.add_segment(hit[0], hit[-1], out * len(hit) / 16)
    return out * sum(map(len, hits)) / 16, missed, near_any


def _ref_settle(bed, terrain, iterations, rate):
    T, load, spec = bed
    load.hf.relax(iterations=iterations, rate=rate)
    pts, vols = load.spill_over_rim(spec.wall + 0.07 + 0.5)
    for p, v in zip(pts, vols, strict=True):
        w = T @ np.array([*p, 0.0, 1.0])
        terrain.deposit_cone(w[0], w[1], v, radius=0.5)
    return float(sum(vols))


def _same_load(a, b):
    np.testing.assert_allclose(a.hf.height, b.hf.height, atol=1e-12)


# ---------------------------------------------------------------- the shared functions
@pytest.mark.parametrize(("names", "pose", "into", "misses"), [
    (("a",), _spill_pose(2.0, 1.0), {"a"}, 0),
    (("a",), _spill_pose(2.3, 2.0, 0.3), {"a"}, 1),  # partly over the side board
    (("a",), _spill_pose(2.0, 3.0), set(), 1),  # beside the bed
    (("a",), _spill_pose(2.0, 1.0, z=FLOOR - 0.1), set(), 1),  # edge below the bed floor
    (("a",), _spill_pose(6.1, 1.0), set(), 1),  # ahead of the bed, near
    (("a",), _spill_pose(6.2, 1.0), set(), 0),  # ahead of the bed, not near
    (("a",), _spill_pose(-6.0, 6.0), set(), 0),
    (("far", "a", "b"), _spill_pose(2.0, 3.95), {"b"}, 0),  # the one side also near bed a
    (("a", "b"), _spill_pose(2.0, 2.6), {"a", "b"}, 1),  # across both
    (("a", "b", "far"), _spill_pose(-7.5, -8.0, 0.7), {"far"}, 0),
])
def test_spill_goes_to_the_bed_below_the_edge(names, pose, into, misses):
    beds, ref = [_bed(n) for n in names], [_bed(n) for n in names]
    missed, offered = [], []

    def grains(out, g, p):
        offered.append((out, g, p))
        return 0.25 * out
    got = spill_into_beds(beds, 0.4, BUCKET, pose, missed.append, grains)
    taken, ref_missed, near = _ref_spill(ref, 0.4, pose)
    assert got == pytest.approx(taken + (0.0 if near else 0.1), abs=1e-14)
    assert sum(missed) == pytest.approx(ref_missed, abs=1e-14)
    assert len(missed) == misses
    assert offered == ([] if near else [(0.4, BUCKET, pose)])
    assert {n for n, b in zip(names, beds, strict=True) if b.load.volume > 0} == into
    assert sum(b.load.volume for b in beds) == pytest.approx(taken, abs=1e-12)
    for a, b in zip(beds, ref, strict=True):
        _same_load(a.load, b.load)
    assert spill_into_beds([_bed(n) for n in names], 0.4, BUCKET, pose, missed.append) \
        == pytest.approx(taken, abs=1e-14)  # without a grain hook


@pytest.mark.parametrize("order", [("a", "b"), ("b", "a")])
def test_a_spill_across_two_beds_is_shared_evenly(order):
    """In the middle between them: the same for both in any order, what is left was missed once."""
    beds, missed = [_bed(n) for n in order], []
    taken = spill_into_beds(beds, 1.0, BUCKET, _spill_pose(2.0, 2.6), missed.append)
    one, two = (b.load.volume for b in beds)
    assert one == pytest.approx(two, abs=1e-12) and one > 0
    assert taken + sum(missed) == pytest.approx(1.0, abs=1e-12) and len(missed) == 1


@pytest.mark.parametrize(("z", "joins"), [(0.3, True), (-0.04, True), (-0.06, False)])
def test_grain_joins_the_first_bed_it_lies_in(z, joins):
    beds, ref = [_bed("a"), _bed("far")], [_bed("a"), _bed("far")]
    p = POSES["far"][0] + 0.5, POSES["far"][1] + 0.4, FLOOR + z
    assert grain_into_bed(beds, p, 2e-3) is (beds[1] if joins else None)
    if joins:
        ref[1].load.add(np.linalg.solve(ref[1].T, [*p, 1.0])[:2], 2e-3)
        assert beds[1].load.volume == pytest.approx(2e-3, abs=1e-12)
    for a, b in zip(beds, ref, strict=True):
        _same_load(a.load, b.load)
    twins = [_bed("a"), _bed("a")]
    assert grain_into_bed(twins, (2.0, 1.0, FLOOR), 2e-3) is twins[0]
    assert grain_into_bed(beds, (2.0, 8.0, FLOOR), 2e-3) is None  # beside both
    assert grain_into_bed([], (2.0, 1.0, FLOOR), 2e-3) is None


@pytest.mark.parametrize("name", ["a", "far"])
def test_overflow_lands_outside_the_wall_and_the_volume_is_kept(name):
    bed, ref = _bed(name, 6.0), _bed(name, 6.0)
    t, tr = _terrain(), _terrain()
    ground0, total0 = t.ground_volume(), t.ground_volume() + bed.load.volume
    over = 0.0
    for _ in range(30):
        v = settle_bed(bed, t, iterations=2, rate=0.2)
        assert v == pytest.approx(_ref_settle(ref, tr, 2, 0.2), abs=1e-12)
        over += v
    _same_load(bed.load, ref.load)
    np.testing.assert_allclose(t.height, tr.height, atol=1e-12)
    assert over > 0.1 and t.outside_volume == 0.0
    assert t.ground_volume() - ground0 == pytest.approx(over, abs=1e-9)
    assert t.ground_volume() + bed.load.volume == pytest.approx(total0, abs=1e-9)
    # on the y0 side of the truck, clear of the bed
    i, j = np.nonzero(t.height > 1e-12)
    q = (np.stack([t.xs[i], t.ys[j]], 1) - bed.T[:2, 3]) @ bed.T[:2, :2]
    assert q[:, 1].max() < CAD_TRUCK.bed_y[0]


def test_a_load_below_the_walls_stays_in_the_bed():
    bed, t = _bed(), _terrain()
    bed.load.add(np.array([0.0, 0.0]), 0.2)
    assert settle_bed(bed, t, iterations=3, rate=0.3) == 0.0
    assert bed.load.volume == pytest.approx(0.2, abs=1e-12) and t.revision == 0


# ---------------------------------------------------------------- what the scenes hand over
def _settled(name, iterations, rate, n=3):
    """(bed, terrain, overflow) of the reference after `n` settle steps."""
    bed, t = _bed(name, 6.0), _terrain()
    return bed, t, sum(_ref_settle(bed, t, iterations, rate) for _ in range(n))


def _wl(bed, terrain, grains=None, kinematic=False):
    pytest.importorskip("trimesh")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GroundTruth
    be = object.__new__(GenesisWheelLoaderBackend)
    be.cfg = SimpleNamespace(truck=bed.spec)
    be.truck_T, be.truck_load, be.terrain = bed.T, bed.load, terrain
    be.grains, be.kinematic, be.gt = grains, kinematic, GroundTruth()
    return be


def test_the_bed_loads_relax_at_their_own_pace():
    two, three = _settled("far", 2, 0.3), _settled("far", 3, 0.3)
    assert abs(two[2] - three[2]) > 1e-3 and two[2] > 0.1  # the count matters here
    bed, t = _bed("far", 6.0), _terrain()
    be = _wl(bed, t)
    for _ in range(3):
        be._settle_truck_load()
    _same_load(bed.load, three[0].load)
    np.testing.assert_allclose(t.height, three[1].height, atol=1e-12)
    assert be.gt.truck_rim_overflow == pytest.approx(three[2], abs=1e-12)

    bed, ref, t, tr = _hinged(), _hinged(), _terrain(), _terrain()
    for b in (bed, ref):  # against a side board, over its top
        b.load.add_segment(np.array([1.0, -0.95]), np.array([3.6, -0.95]), 6.0)
    bed.settle_every, over = 5, 0.0
    for k in range(11):  # in ticks 0, 5 and 10
        bed.tick(0.01, t)
        if k % 5 == 0:
            over += settle_bed(ref, tr, iterations=2, rate=0.3)
        _same_load(bed.load, ref.load)
    np.testing.assert_allclose(t.height, tr.height, atol=1e-12)
    assert bed.overflow == pytest.approx(over, abs=1e-12) and over > 0.1


class _Pool:
    links = ()

    def __init__(self):
        self.offered = []

    def reset(self):
        pass

    def spill_sink(self, out, geom, pose):
        self.offered.append((out, pose))
        return 0.5 * out


@pytest.mark.parametrize("kinematic", [False, True])
def test_wheel_loader_spill_counts_and_grain_hook(kinematic):
    bed, pool = _bed(), _Pool()
    be = _wl(bed, _terrain(), pool, kinematic)
    beside = _spill_pose(2.3, 2.0, 0.3)
    taken, missed, _ = _ref_spill([_bed()], 0.4, beside)
    assert be._spill_sink(0.4, BUCKET, beside) == pytest.approx(taken, abs=1e-14)
    assert be._spill_sink(0.4, BUCKET, beside) == pytest.approx(taken, abs=1e-14)
    assert be.gt.truck_side_spill == pytest.approx(2 * missed, abs=1e-14) and missed > 0
    assert bed.load.volume == pytest.approx(2 * taken, abs=1e-12) and pool.offered == []
    away = _spill_pose(-6.0, 6.0)
    assert be._spill_sink(0.4, BUCKET, away) == pytest.approx(0.2)
    (out, pose), = pool.offered
    # a kinematic pose jump gives no grain velocity, a dynamic machine's velocity stays
    want = _calm_pose(away) if kinematic else away
    assert out == 0.4 and np.array_equal(pose.velocity, want.velocity)
    be.grains = None
    assert be._spill_sink(0.4, BUCKET, away) == 0.0
    assert be._grain_to_bed(np.array([2.0, 1.0, FLOOR + 0.1]), 2e-3) is True
    assert be._grain_to_bed(np.array([2.0, 8.0, FLOOR + 0.1]), 2e-3) is False
    assert bed.load.volume == pytest.approx(2 * taken + 2e-3, abs=1e-12)


def test_fleet_reset_hooks_both_trucks_to_the_terrain(tmp_path, monkeypatch):
    pytest.importorskip("trimesh")
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    from coaria.robots.cad_models import CAD_MODELS
    machines = {"excavator": "cad_backhoe", "loader": "cad_wl", "truck": "cad_truck"}
    if not all(CAD_MODELS[m].available() for m in machines.values()):
        pytest.skip("assets/models not present")
    monkeypatch.setattr(FleetSimulator, "_build", lambda self: None)
    sim = FleetSimulator(FleetConfig(grain_pool=0, scenery=False, out_dir=str(tmp_path),
                                     **{"motion": "kinematic", **machines}))
    for tr in sim.trucks:
        assert tr.bed.settle_every == 5  # at the rate of the slopes
        T = tr.T
        pose = _spill_pose(T[0, 3], T[1, 3], np.arctan2(T[1, 0], T[0, 0]))
        assert sim.terrain.spill_sink(0.4, BUCKET, pose) == pytest.approx(0.4)
        assert tr.load.volume == pytest.approx(0.4, abs=1e-12)
    assert "side_spill" not in sim.stats
    x, y, _ = T[:3, 3] + 2.0 * T[:3, 1]  # beside the last truck: counted by the simulator
    sim.terrain.spill_sink(0.4, BUCKET, _spill_pose(x, y, np.arctan2(T[1, 0], T[0, 0])))
    assert sim.stats["side_spill"] > 0.0


# ---------------------------------------------------------------- a bed that tips
def _hinged(tip=0.0, vol=0.0):
    from coaria.robots.site_machines import site_machine
    spec = site_machine("cad_truck")
    c, s = np.cos(tip), np.sin(tip)  # the front of the bed goes up
    T = np.array([[c, 0.0, -s, -2.3], [0.0, 1.0, 0.0, 0.0], [s, 0.0, c, 1.075],
                  [0.0, 0.0, 0.0, 1.0]])
    unit = SimpleNamespace(spec=spec, q={spec.joints["vessel"]: -tip}, vessel=None,
                           link_T=lambda link: T)
    bed = HingedBed(unit, SOIL)
    if vol:
        bed.load.add(np.array([2.3, 0.0]), vol)
    return bed


def test_a_hinged_bed_takes_a_spill_like_a_level_one():
    bed, level = _hinged(), Bed(np.eye(4), VesselLoad(CAD_TRUCK.bed_box, SOIL,
                                                     wall_heights=CAD_TRUCK.wall_heights),
                                CAD_TRUCK)
    for x, y in ((0.01, 0.02), (0.31, 1.02), (0.01, 2.52), (2.51, 0.02)):
        got = [spill_into_beds([b], 0.3, BUCKET, _spill_pose(x, y), lambda v: None)
               for b in (bed, level)]
        assert got[0] == pytest.approx(got[1], abs=1e-12)
    _same_load(SimpleNamespace(hf=SimpleNamespace(height=bed.load.hf.height + 1.075)),
               level.load)
    assert bed.unit.vessel is bed.load and bed.load.volume > 0.5
    bed.clear()
    assert bed.unit.vessel is bed.load and bed.load.volume == 0.0


@pytest.mark.parametrize(("x", "y", "near"), [
    (3.0, 0.0, True), (-4.0, 0.0, True), (-4.3, 0.0, False), (4.3, 0.0, False), (0.0, 2.9, True),
    (0.0, -3.2, False)])
def test_spill_beside_a_hinged_bed_is_near_on_every_side(x, y, near):
    """The frame of the load starts at the hinge, not in the middle of the bed."""
    offered = []
    spill_into_beds([_hinged()], 0.3, BUCKET, _spill_pose(x, y), lambda v: None,
                    lambda *a: offered.append(a) or 0.0)
    assert bool(offered) != near


def _tick(bed, t, n):
    for _ in range(n):
        bed.tick(0.01, t)


def test_a_tipped_bed_pours_behind_its_rear_edge():
    flat, t = _hinged(0.3, 1.0), _terrain()
    _tick(flat, t, 200)  # less steep than the friction on the floor
    assert flat.load.volume == pytest.approx(1.0) and t.ground_volume() == 0.0
    bed = _hinged(0.8, 1.0)
    _tick(bed, t, 60)
    assert 0.0 < bed.load.volume < 1.0 and bed.flow.speed.any()
    _tick(bed, t, 240)
    assert bed.load.volume < 1e-3
    assert t.ground_volume() + bed.load.volume == pytest.approx(1.0, abs=1e-9)
    lip = (bed.T @ [*bed.unit.spec.extra["vessel_lip"], 1.0])[:3]
    i, j = np.nonzero(t.height > 1e-9)
    w = t.height[i, j]
    x, y = w @ t.xs[i] / w.sum(), w @ t.ys[j] / w.sum()
    assert lip[0] - 1.5 < x < lip[0] - 0.1 and y == pytest.approx(lip[1], abs=0.1)


def test_the_load_of_a_lowered_bed_lies_still():
    bed, t = _hinged(0.8, 3.0), _terrain()
    _tick(bed, t, 60)
    level = _hinged(0.0)
    bed.unit.q, bed.unit.link_T = level.unit.q, level.unit.link_T
    v = bed.load.volume
    _tick(bed, t, 50)
    assert not bed.flow.speed.any() and bed.load.volume == pytest.approx(v, abs=1e-12)


def test_the_pour_lands_where_a_free_fall_meets_the_terrain():
    bed, t = _hinged(0.8, 1.0), _terrain()
    bed.flow.speed[:-1] = -2.0
    bed.load.hf.height[:4] = bed.load.floor + 0.2
    lip = bed.unit.spec.extra["vessel_lip"]
    p, R = (bed.T @ [*lip, 1.0])[:3], bed.T[:3, :3]
    t.relax_local = lambda *a, **k: 0.0
    assert pour_tipped(bed.flow, bed.T, lip, 0.8, 0.01, t) > 0.0
    v = bed.flow.speed[0] * R[:, 0]
    fall = (v[2] + np.sqrt(v[2] ** 2 + 2 * 9.81 * p[2])) / 9.81
    i = np.flatnonzero(t.height.sum(1) > 0.0)
    assert t.xs[i].mean() == pytest.approx(p[0] + v[0] * fall, abs=t.cell)


def test_the_pour_falls_across_the_bed_as_it_lies_in_it():
    """Over the width of the load, on the side it lies on, also from a truck that is turned."""
    bed, t = _hinged(0.8), _terrain()
    T = np.array([[0.0, -1.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0],
                  [0.0, 0.0, 0.0, 1.0]]) @ bed.T  # turned by 90 deg: the bed's y is -x
    hf = bed.load.hf
    hf.height[:4, hf.ys > 0.0] = bed.load.floor + 0.2
    bed.flow.speed[:-1] = -2.0
    t.relax_local = lambda *a, **k: 0.0
    pour_tipped(bed.flow, T, bed.unit.spec.extra["vessel_lip"], 0.8, 0.01, t)
    x = t.xs[t.height.sum(1) > 0.0]
    assert x.max() < 0.3 and x.min() == pytest.approx(-1.17, abs=0.3)


def test_a_tipped_bed_spills_over_its_side_boards_and_its_own_tailgate():
    bed, t = _hinged(0.3), _terrain()
    assert bed.flow.tailgate == bed.spec.side_height
    for x in (0.0, 2.3):
        bed.load.add(np.array([x, 0.0]), 6.0)
    v0, x1 = bed.load.volume, bed.T[0, 3]
    bed.flow.friction = 1e3  # nothing leaves under the tailgate
    _tick(bed, t, 100)
    behind = float(t.height[t.xs < x1 - 0.5].sum()) * t.cell_area
    assert bed.overflow > 0.0 and bed.load.volume + t.ground_volume() == pytest.approx(v0)
    assert t.ground_volume() > bed.overflow and behind > 0.0  # over the tailgate: not counted


def test_a_part_of_the_pour_may_leave_as_grains():
    bed, t, at = _hinged(0.8, 1.0), _terrain(), []
    bed.flow.speed[:-1] = -2.0
    bed.load.hf.height[:4] = bed.load.floor + 0.2
    v0, lip = bed.load.volume, bed.unit.spec.extra["vessel_lip"]

    def grains(out, p, v):
        at.append((p, v))
        return 0.25 * out
    out = pour_tipped(bed.flow, bed.T, lip, 0.8, 0.1, t, grains)
    assert out > 0.0 and bed.load.volume == pytest.approx(v0 - out, abs=1e-12)
    assert t.ground_volume() == pytest.approx(0.75 * out, abs=1e-12)
    (p, v), = at
    np.testing.assert_allclose(p, (bed.T @ [*lip, 1.0])[:3])
    np.testing.assert_allclose(v, bed.T[:3, 0] * bed.flow.speed[0])
    assert v[0] < 0.0 and v[2] < 0.0
