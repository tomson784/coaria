"""Granular patch <-> T0 ledger exchange. Pure NumPy: no Genesis, no Torch."""
import subprocess
import sys
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.terrain.granular import (
    GranularPatchSpec,
    NullPatch,
    OverlayTerrainView,
    columns_to_particles,
    display_height,
    particles_to_columns,
    surface_proxy,
)
from coaria.terrain.heightfield import HeightfieldTerrain
from coaria.terrain.protocol import ledger_errors

PS = 0.05


def _terrain():
    t = HeightfieldTerrain(8.0, 6.0, 0.1, (-1.0, -3.0))
    t.add_pile((3.0, 0.0), 1.4, 0.7, 0.3)
    return t


def _spec(**kw):
    d = {"kind": "mpm", "region": (1.0, -2.0, 5.0, 2.0), "psize": PS, "budget": 60000}
    d.update(kw)
    return GranularPatchSpec(**d)


def test_round_trip_conserves_volume_exactly():
    t = _terrain()
    v0 = t.total_volume()
    h0 = t.height.copy()
    spec = _spec()
    conv = columns_to_particles(t, spec)
    n = len(conv.pos)
    assert n > 1000
    assert conv.volume == pytest.approx(n * PS ** 3, rel=1e-12)
    t.dynamic_volume += conv.volume  # particles active: their volume is dynamic
    assert ledger_errors(t, v0) == []
    # remainder below one particle per column, and only in the region
    si, sj = spec.cells(t)
    rem = (t.height[si, sj] - t.base[si, sj]) * t.cell ** 2
    assert rem.max() < PS ** 3 * (1 + 1e-9)
    assert conv.remainder == pytest.approx(rem.sum(), rel=1e-12)
    outside = np.ones_like(t.height, bool)
    outside[si, sj] = False
    assert np.array_equal(t.height[outside], h0[outside])
    # all particles inside their column footprints, above base, on the lattice
    assert (conv.pos[:, 2] > 0).all()
    assert conv.pos[:, 0].min() >= spec.region[0] and conv.pos[:, 0].max() <= spec.region[2]
    # hand back the particles where they are: heights come back exactly (to float rounding)
    rel = particles_to_columns(t, conv.pos, PS)
    t.dynamic_volume -= rel.volume
    assert rel.n_ground == n and rel.n_outside == 0 and rel.n_payload == 0
    assert ledger_errors(t, v0) == []
    assert np.allclose(t.height, h0, atol=1e-12)
    assert abs(t.dynamic_volume) < 1e-12


def test_budget_overflow_raises_without_touching_terrain():
    t = _terrain()
    h0, rev = t.height.copy(), t.revision
    spec = _spec(budget=100)
    with pytest.raises(ValueError, match="budget"):
        columns_to_particles(t, spec)
    assert np.array_equal(t.height, h0) and t.revision == rev


def test_validation():
    t = _terrain()
    with pytest.raises(ValueError):
        _spec(kind="sph").validate()  # SPH / FEM are not used by COARIA
    with pytest.raises(ValueError, match="inside the terrain"):
        _spec(region=(-5.0, -2.0, 1.0, 2.0)).validate(t)
    with pytest.raises(ValueError, match="multiple"):
        _spec(psize=0.03).validate(t)
    with pytest.raises(ValueError):
        _spec(budget=0).validate()


def test_lost_and_payload_particles_are_ledgered():
    t = _terrain()
    v0 = t.total_volume()
    conv = columns_to_particles(t, _spec())
    t.dynamic_volume += conv.volume
    pos = conv.pos.copy()
    n = len(pos)
    pos[0] = np.nan  # non-finite
    pos[1] = (100.0, 0.0, 1.0)  # off the grid
    pos[2, 2] = -1.0  # fell through the floor
    inb = np.zeros(n, bool)
    inb[10:110] = True
    rel = particles_to_columns(t, pos, PS, in_bucket=inb)
    t.dynamic_volume -= rel.volume
    assert rel.n_outside == 3 and rel.n_payload == 100 and rel.count == n
    assert t.outside_volume == pytest.approx(3 * PS ** 3)
    assert t.payload_volume == pytest.approx(100 * PS ** 3)
    assert ledger_errors(t, v0) == []


def test_surface_proxy_and_overlay():
    t = _terrain()
    spec = _spec()
    h_before = t.height.copy()
    conv = columns_to_particles(t, spec)
    prox = surface_proxy(conv.pos, t, spec)
    si, sj = spec.cells(t)
    assert prox.shape == t.height[si, sj].shape
    assert np.isfinite(prox).all()
    assert (prox >= t.height[si, sj] - 1e-12).all()
    # the lattice top + psize/2 is close to the original surface (one layer of rounding)
    peak = np.unravel_index(np.argmax(h_before[si, sj]), prox.shape)
    assert abs(prox[peak] - h_before[si, sj][peak]) < 2 * PS

    class P(NullPatch):
        def __init__(self):
            super().__init__(spec)
            self.surface_revision = 3

        def surface_heights(self):
            return prox

    v = OverlayTerrainView(t, P())
    assert v.revision == t.revision + 3
    assert np.array_equal(v.height[si, sj], prox)
    assert v.cell == t.cell and v.ground_volume() == t.ground_volume()  # delegated
    assert display_height(t, NullPatch()) is t.height
    assert v.heights_at(np.array([3.0]), np.array([0.0]))[0] == pytest.approx(
        prox[int((3.0 - t.x0) / t.cell) - si.start, int((0.0 - t.y0) / t.cell) - sj.start])


def test_core_module_imports_without_simulators():
    code = ("import sys, coaria.terrain.granular; "
            "bad = [m for m in ('genesis', 'torch', 'rclpy') if m in sys.modules]; "
            "assert not bad, bad")
    subprocess.run([sys.executable, "-c", code], check=True)


# ---------------------------------------------------------------- backend config (no Genesis build)
def test_wl_config_validation_without_genesis():
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    be = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu"))
    c = be.cfg
    assert c.granular_scene == "small_pile" and c.granular_region is not None
    assert be.particle_config.spec.budget == 32768
    t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin)
    t.add_pile(c.pile_center, c.pile_radius, c.pile_height, c.pile_top_radius, c.pile_length)
    assert 0 < be.particle_config.spec.required(t) <= 32768
    # all pile material inside the region (the small pile converts completely)
    si, sj = be.particle_config.spec.cells(t)
    mask = np.ones_like(t.height, bool)
    mask[si, sj] = False
    assert np.all(t.height[mask] == t.base[mask])
    for kw, msg in [({"granular": "mpm"}, "gpu"), ({"granular": "sph"}, "granular must be"),
                    ({"granular": "mpm", "device": "gpu", "material": "coarse_rock"}, "rocky"),
                    ({"granular": "mpm", "device": "gpu", "particle_budget": 1000}, "budget"),
                    ({"granular": "dem"}, "granular must be")]:
        with pytest.raises(ValueError, match=msg):
            GenesisWheelLoaderBackend(GenesisWLConfig(**kw))
    # T0 default untouched; the t0 small_pile baseline uses the same pile
    assert GenesisWheelLoaderBackend(GenesisWLConfig()).patch is None
    t0 = GenesisWheelLoaderBackend(GenesisWLConfig(granular_scene="small_pile")).cfg
    assert t0.pile_center == c.pile_center and t0.pile_radius == c.pile_radius
    face = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu",
                                                     granular_scene="face")).cfg
    assert face.granular_region[0] < face.pile_center[0] - face.pile_radius  # starts at the toe


# ---------------------------------------------------------------- in-bucket classifier (heap)
def _cad_wl_mouth():
    from coaria.robots.wheel_loader import MODELS
    g = MODELS["cad_wl"].bucket
    a, b = np.asarray(g.edge_xz, float), np.asarray(g.lip_xz, float)
    t_hat = (b - a) / np.linalg.norm(b - a)
    n = np.array([t_hat[1], -t_hat[0]])
    if np.dot(np.asarray(g.profile_xz).mean(0) - a, n) > 0:
        n = -n
    return g, a, b, t_hat, n


def test_bucket_hold_mask_counts_heap_above_mouth():
    from coaria.backends.genesis_wl import _inside_profile
    from coaria.terrain.granular import bucket_hold_mask
    g, a, b, t_hat, n = _cad_wl_mouth()
    L = float(np.linalg.norm(b - a))
    up_face = np.array([n[0], 0.0, n[1]])  # mouth faces straight up (curled, carrying)
    ys = np.linspace(-g.width / 2 + 0.1, g.width / 2 - 0.1, 7)
    # heaped lattice over the middle of the mouth, below the repose ridge (35 deg -> 0.7 * L/2)
    pts = []
    for s in np.linspace(0.3 * L, 0.7 * L, 5):
        for d in (0.05, 0.15, 0.25):
            xz = a + s * t_hat + d * n
            pts += [[xz[0], y, xz[1]] for y in ys]
    heap = np.array(pts)
    m = bucket_hold_mask(heap, g, PS, 35.0, up_face)
    assert m.all()
    # the old test (profile shrunk by psize at the mouth) dropped every heaped particle
    assert not _inside_profile(heap, g, margin=-PS).any()
    # far above the ridge, beyond the mouth ends, or outside the width: not held
    xz_hi = a + 0.5 * L * t_hat + (L * np.tan(np.radians(35.0)) + 0.5) * n
    xz_end = a - 0.3 * t_hat + 0.05 * n
    outside = np.array([[xz_hi[0], 0.0, xz_hi[1]], [xz_end[0], 0.0, xz_end[1]],
                        [heap[0, 0], g.width / 2 + 3 * PS, heap[0, 2]]])
    assert not bucket_hold_mask(outside, g, PS, 35.0, up_face).any()
    # opening facing the pile (mouth normal horizontal): no heap allowance
    side = np.array([-n[1], 0.0, n[0]])
    assert not bucket_hold_mask(heap, g, PS, 35.0, side).any()
    # interior points are held in any attitude
    c = np.asarray(g.profile_xz).mean(0)
    inner = np.array([[c[0], y, c[1]] for y in ys])
    assert bucket_hold_mask(inner, g, PS, 35.0, side).all()
    assert bucket_hold_mask(inner, g, PS, 35.0, up_face).all()
    # a particle resting against the outside of the floor (centre psize/2 outside) is not held
    p0, p1 = np.asarray(g.profile_xz[3]), np.asarray(g.profile_xz[4])
    d = (p1 - p0) / np.linalg.norm(p1 - p0)
    out_n = np.array([d[1], -d[0]])  # CCW profile: right-hand normal points outward
    q = (p0 + p1) / 2 + 0.5 * PS * out_n
    assert not bucket_hold_mask(np.array([[q[0], 0.0, q[1]]]), g, PS, 35.0, side).any()


def test_what_the_bucket_holds_follows_its_pose_and_heap():
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.backends.wl_scene import LoaderScene
    from coaria.terrain.granular import bucket_hold_mask
    be = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu"))
    g, a, b, t_hat, n = _cad_wl_mouth()
    # rotation about the bucket y axis that turns the mouth normal to world up
    ang = np.arctan2(n[0], n[1])  # angle of n from +z in the x-z plane
    c_, s_ = np.cos(ang), np.sin(ang)
    R = np.array([[c_, 0.0, -s_], [0.0, 1.0, 0.0], [s_, 0.0, c_]])
    assert np.allclose(R @ np.array([n[0], 0.0, n[1]]), [0.0, 0.0, 1.0])
    o = np.array([5.0, 0.2, 1.5])
    mid = a + 0.5 * np.linalg.norm(b - a) * t_hat + 0.1 * n
    pb = np.array([[mid[0], 0.0, mid[1]], [mid[0], 0.0, mid[1] + 5.0]])
    world = pb @ R.T + o
    parts = LoaderScene(be).particles
    T = np.eye(4)
    T[:3, :3], T[:3, 3] = R, o
    got = parts._hold(parts.tools[0], {"bucket": T})(world)
    assert got.tolist() == [True, False]
    assert np.array_equal(got, bucket_hold_mask(pb, g, be.cfg.granular_psize,
                                                be.material.repose_angle_deg, R[2, :]))


# ---------------------------------------------------------------- patch lifecycle (fake patch)
class _FakePatch:
    def __init__(self, spec):
        self.spec = spec
        self.state = "idle"
        self.calls = []
        self.n_active, self.nonfinite, self.in_bucket_volume = 0, 0, 0.0
        self.stats = {"release_ms": [0.5], "n_outside": 0}

    def free_slots(self):
        return self.spec.budget

    def reset(self):
        self.state = "idle"

    def held_volume(self):
        return 0.0

    def activate(self, t):
        self.state = "active"
        self.calls.append("activate")
        return 1.5

    def release(self, t, fn, held_sink=None):
        assert callable(fn)
        self.state = "idle"
        self.calls.append("release")
        return SimpleNamespace(to_payload=0.0, to_ground=0.0, to_outside=0.0)

    def update(self, t, fn):
        self.calls.append("update")


def test_granular_tick_lifecycle():
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.backends.wl_scene import LoaderScene
    from coaria.terrain.heightfield import BucketPose
    be = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu"))
    parts = LoaderScene(be).particles
    pt = parts.patch = _FakePatch(be.particle_config.spec)
    t = HeightfieldTerrain(40.0, 20.0, 0.1, (-15.0, -10.0), be.material)
    c = be.cfg
    t.add_pile(c.pile_center, c.pile_radius, c.pile_height, c.pile_top_radius, c.pile_length)
    parts.terrain, life = t, parts.tools[0].life
    x0, y0, x1, y1 = pt.spec.region
    pose = BucketPose(np.zeros(3), np.eye(3))
    inside = np.array([(x0 + x1) / 2, (y0 + y1) / 2, 0.3])
    outside = np.array([x0 - 1.0, (y0 + y1) / 2, 0.3])
    dt = 0.01

    def tick(e, refresh=False):
        be.gt.edge_pos = np.asarray(e, float)
        before = len(pt.calls)
        parts.tick(pose, refresh)
        return pt.calls[before:]

    assert tick(outside) == [] and pt.state == "idle"
    # payload guard: no activation while T0 holds a payload
    t.payload_volume = 0.1
    assert tick(inside) == []
    t.payload_volume = 0.0
    assert tick(inside) == ["activate"] and be.gt.activation_ms == 1.5
    assert tick(inside) == [] and tick(inside, refresh=True) == ["update"]
    # edge leaves the region after having entered it -> release, 2 s cooldown
    assert tick(outside) == ["release"] and life.cooldown == 2.0
    assert tick(inside) == []  # cooldown
    for _ in range(int(2.0 / dt) + 1):
        if tick(inside) == ["activate"]:
            break
    assert pt.state == "active" and life.cooldown == 0.0
    # ceiling: edge near the top of the particle domain -> release even inside the region
    assert tick(inside + [0.0, 0.0, pt.spec.z_hi]) == ["release"]
    # no activation at the ceiling, nor while the region holds no material
    life.cooldown = 0.0
    assert tick(inside + [0.0, 0.0, pt.spec.z_hi]) == []
    si, sj = pt.spec.cells(t)
    t.height[si, sj] = t.base[si, sj]
    assert tick(inside) == []


# ---------------------------------------------------------------- overlay ignores airborne particles
def test_surface_proxy_ignores_airborne_particles():
    t = _terrain()
    spec = _spec()
    conv = columns_to_particles(t, spec)
    base = surface_proxy(conv.pos, t, spec)
    # a falling clump 1 m above the pile top and a lone particle floating over flat ground
    top = conv.pos[np.argmax(conv.pos[:, 2])]
    clump = top + np.array([[0.0, 0.0, 1.0], [PS, 0.0, 1.0], [0.0, PS, 1.05]])
    lone = np.array([[1.25, 1.75, 0.8]])
    prox = surface_proxy(np.vstack([conv.pos, clump, lone]), t, spec)
    assert np.allclose(prox, base)
    # a particle resting on a stack (gap <= 3 psize) still counts
    rest = top + np.array([[0.0, 0.0, 2 * PS]])
    b0 = surface_proxy(conv.pos, t, spec, smooth=0)
    prox2 = surface_proxy(np.vstack([conv.pos, rest]), t, spec, smooth=0)
    assert prox2.max() == pytest.approx(b0.max() + 2 * PS)
