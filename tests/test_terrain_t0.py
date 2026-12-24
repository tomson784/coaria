"""T0 heightfield terrain: volume ledger, cutting, capacity, spill. NumPy only (no Genesis)."""
import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.robots.wheel_loader import MODELS, expand_xacro
from coaria.terrain.heightfield import (
    MATERIALS,
    BucketPose,
    HeightfieldTerrain,
    clip_below,
    polygon_area,
)


def _rot_y(pitch: float) -> np.ndarray:
    """Rotation of a link whose joint axis is -y by +pitch (curl/raise positive)."""
    c, s = np.cos(pitch), np.sin(pitch)
    return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


def _terrain(material="soil"):
    t = HeightfieldTerrain(10.0, 8.0, 0.1, (0.0, -4.0), MATERIALS[material])
    t.add_pile((7.0, 0.0), 3.0, 1.5, 0.5, 2.0)
    return t


GEOM = MODELS["cad_wl"].bucket


def test_polygon_helpers():
    sq = np.array([[0, 0], [1, 0], [1, 1], [0, 1]], float)
    assert polygon_area(sq) == pytest.approx(1.0)
    assert polygon_area(clip_below(sq, 0.25)) == pytest.approx(0.25)
    assert len(clip_below(sq, -1)) == 0


def test_bucket_profiles_are_ccw_convex_and_sized():
    for spec in MODELS.values():
        p = np.asarray(spec.bucket.profile_xz)
        assert polygon_area(p) > 0
        assert 2.5 < spec.bucket.struck_capacity < 6.0  # plausible m^3, provisional


def test_xacro_expander_rejects_unsupported():
    assert "0.5" in expand_xacro('<a v="${0.25*2}"/>')
    with pytest.raises(ValueError):
        expand_xacro('<a v="${__import__(1)}"/>')
    with pytest.raises(ValueError):
        expand_xacro('<xacro:macro name="m"/>')


def test_drive_bucket_through_pile_conserves_volume_and_fills():
    t = _terrain()
    v0 = t.total_volume()
    pose = BucketPose(np.array([2.0, 0.0, 0.85]), _rot_y(-0.05))
    dt = 0.01
    for k in range(400):  # 1 m/s for 4 s
        pose.origin = np.array([2.0 + k * dt, 0.0, 0.85])
        pose.velocity = np.array([1.0, 0.0, 0.0])
        rep = t.interact(GEOM, pose, dt)
        assert np.all(np.isfinite(rep.force))
        if k % 5 == 0:
            t.relax()
    assert t.payload_volume > 0.2
    assert t.total_volume() == pytest.approx(v0, rel=1e-9)
    assert np.all(t.height >= t.base - 1e-12)  # no negative volume


def test_payload_never_exceeds_capacity_and_spills_on_dump():
    t = _terrain("crushed_stone")
    v0 = t.total_volume()
    dt = 0.01
    pose = BucketPose(np.array([2.0, 0.0, 0.85]), _rot_y(-0.05))
    cap_max = 0.0
    held_over = 0  # steps buried and over capacity
    for k in range(500):
        pose.origin = np.array([2.0 + k * dt, 0.0, 0.85])
        pose.velocity = np.array([1.0, 0.0, 0.0])
        before = t.payload_volume
        rep = t.interact(GEOM, pose, dt)
        cap_max = max(cap_max, rep.capacity)
        # buried (confined capacity above the open one): the pile in front holds the payload
        # and nothing spills while the confined capacity fluctuates (the cad_wl bucket gets
        # buried in this pass), so the bound there is the largest capacity reached so far
        buried = rep.capacity > t.bucket_capacity(GEOM, pose, confined=False) + 1e-9
        assert t.payload_volume <= (cap_max if buried else rep.capacity) + 4.0 * dt + 1e-9
        if buried and before > rep.capacity:
            held_over += 1
            assert t.payload_volume <= before + 1e-12  # held, never filled further
    assert held_over > 0  # the buried, over-capacity case is exercised
    # curl inside the pile (fills as the bucket rotates), then lift out
    x_end = 2.0 + 499 * dt
    for k in range(100):
        pose = BucketPose(np.array([x_end, 0.0, 0.85]), _rot_y(-0.05 + 0.85 * k / 99))
        t.interact(GEOM, pose, dt)
    for k in range(100):
        pose = BucketPose(np.array([x_end - 2.0 * k / 99, 0.0, 0.85 + 1.65 * k / 99]),
                          _rot_y(0.8))
        t.interact(GEOM, pose, dt)
    held = t.payload_volume
    assert held > 0.5
    # dump: tilt opening downward -> capacity ~0 -> payload returns to the heightfield
    pose = BucketPose(np.array([2.0, 0.0, 2.5]), _rot_y(-0.9))
    for _ in range(300):
        t.interact(GEOM, pose, dt)
        t.relax()
    assert t.payload_volume < 0.05 * held
    assert t.total_volume() == pytest.approx(v0, rel=1e-9)


def test_relaxation_respects_repose_and_conserves():
    t = HeightfieldTerrain(4.0, 4.0, 0.1, material=MATERIALS["soil"])
    t.height[20, 20] += 3.0
    v0 = t.total_volume()
    for _ in range(300):
        t.relax(iterations=2)
    assert t.total_volume() == pytest.approx(v0, rel=1e-12)
    tan = np.tan(np.radians(MATERIALS["soil"].repose_angle_deg))
    assert np.abs(np.diff(t.height, axis=0)).max() <= tan * t.cell * 1.6


def test_deposit_outside_grid_is_ledgered():
    t = HeightfieldTerrain(2.0, 2.0, 0.1)
    t._deposit(50.0, 50.0, 1.0)
    assert t.outside_volume == pytest.approx(1.0)
    assert t.total_volume() == pytest.approx(1.0)


def test_fill_polygon_matches_volume_and_stays_inside():
    from coaria.terrain.heightfield import BucketPose as BP
    t = _terrain()
    pose = BP(np.zeros(3), _rot_y(0.8))
    cap = t.bucket_capacity(GEOM, pose)
    prof_area = polygon_area(np.asarray(GEOM.profile_xz))
    for vol in (0.2, 1.0, 0.9 * cap):
        poly = t.fill_polygon(GEOM, pose, vol)
        assert abs(polygon_area(poly)) * GEOM.width == pytest.approx(vol, rel=0.02)
        assert abs(polygon_area(poly)) <= prof_area * 1.5


def test_support_plane_under_wheel():
    t = HeightfieldTerrain(6.0, 6.0, 0.1, (0.0, -3.0))
    assert t.support_plane((3.0, 0.0), (1.0, 0.0), 0.9, 0.25)[2] == pytest.approx(0.0)
    t.height[:] = np.maximum(0.0, (t.xs[:, None] - 2.0) * 0.5)  # 26.6 deg ramp from x=2
    h0, slope, _ = t.support_plane((3.0, 0.0), (1.0, 0.0), 0.9, 0.25)
    assert slope == pytest.approx(0.5, abs=0.05)
    assert h0 >= t.heights_at(np.array([3.0]), np.array([0.0]))[0] - 1e-9
    _, slope_rev, _ = t.support_plane((3.0, 0.0), (-1.0, 0.0), 0.9, 0.25)
    assert slope_rev == pytest.approx(-0.5, abs=0.05)


def test_particle_sinks_keep_ledger_exact():
    """A particle layer takes part of cut and spilled volume via the hooks (dynamic_volume)."""
    t = _terrain("coarse_rock")
    v0 = t.total_volume()

    def sink(vol, geom, pose):
        take = 0.3 * vol
        t.dynamic_volume += take
        return take
    t.cut_sink = sink
    t.spill_sink = sink
    dt = 0.01
    for k in range(400):
        pose = BucketPose(np.array([2.0 + k * dt, 0.0, 0.85]), _rot_y(-0.05),
                          np.array([1.0, 0.0, 0.0]))
        t.interact(GEOM, pose, dt)
    assert t.dynamic_volume > 0
    for _ in range(200):
        t.interact(GEOM, BucketPose(np.array([4.0, 0.0, 2.5]), _rot_y(-1.0)), dt)
    assert t.total_volume() == pytest.approx(v0, rel=1e-9)
    # particles merging back conserve volume as well
    t.deposit(5.0, 0.0, t.dynamic_volume)
    t.dynamic_volume = 0.0
    assert t.total_volume() == pytest.approx(v0, rel=1e-9)


def test_hollow_bucket_urdf_has_open_plates():
    import re
    import tempfile
    from pathlib import Path
    for spec in MODELS.values():
        with tempfile.TemporaryDirectory() as d:
            text = spec.urdf_path(Path(d), hollow_bucket=True).read_text()
        body = re.search(rf'<link name="{spec.bucket_link}">(.*?)</link>', text, re.DOTALL).group(1)
        n = body.count("<collision>")
        assert 5 <= n <= 12 and "<mesh" not in body.split("<visual>")[0]


def test_confined_capacity_exceeds_free_capacity_inside_pile():
    t = _terrain()
    pose = BucketPose(np.array([5.5, 0.0, 0.85]), _rot_y(-0.05))  # edge inside the pile
    free = t.bucket_capacity(GEOM, pose, confined=False)
    conf = t.bucket_capacity(GEOM, pose)
    assert conf > 2 * free
    assert conf <= GEOM.struck_capacity + 1e-9
    out = BucketPose(np.array([-2.0, 0.0, 0.85]), _rot_y(-0.05))  # far from the pile
    assert t.bucket_capacity(GEOM, out) == pytest.approx(t.bucket_capacity(GEOM, out, False))


@pytest.mark.parametrize("material", ["soil", "coarse_rock"])
def test_pushing_into_pile_does_not_grow_columns(material):
    """Regression: surplus pushed ahead of a full bucket used to pile up as a vertical column
    (peak +0.7..0.9 m, slopes above repose) because it was dumped in a box and relaxed slowly."""
    t = _terrain(material)
    peak0 = t.height.max()
    v0 = t.total_volume()
    dt = 0.01
    tan = np.tan(np.radians(MATERIALS[material].repose_angle_deg))
    for k in range(280):  # edge from 3.2 m to 6.0 m: 2 m past the toe (as in the dig cycle)
        pose = BucketPose(np.array([2.0 + k * dt, 0.0, 0.85]), _rot_y(-0.05),
                          np.array([1.0, 0.0, 0.0]))
        rep = t.interact(GEOM, pose, dt)
        if rep.cut_volume or rep.pushed or rep.spilled:
            e = pose.origin + pose.rotation @ np.array([GEOM.edge_xz[0], 0, GEOM.edge_xz[1]])
            t.relax_local(e)
        if k % 5 == 0:
            t.relax()
    assert t.total_volume() == pytest.approx(v0, rel=1e-9)
    assert t.height.max() <= peak0 + 0.15
    # away from the bucket (whose walls hold a vertical cut face), slopes stay near repose
    assert t.blocked is not None  # buried bucket: no flux into its footprint
    near = t.blocked.copy()
    for _ in range(2):  # dilate by 2 cells
        near[1:] |= near[:-1]
        near[:-1] |= near[1:]
        near[:, 1:] |= near[:, :-1]
        near[:, :-1] |= near[:, 1:]
    for axis in (0, 1):
        d = np.abs(np.diff(t.height, axis=axis)) / t.cell
        far = ~(near[1:] | near[:-1]) if axis == 0 else ~(near[:, 1:] | near[:, :-1])
        assert d[far].max() <= tan * 1.6
