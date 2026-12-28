"""Tool-agnostic patch lifecycle and vessel <-> particle exchange. Pure NumPy: no
Genesis, no Torch (the wheel-loader backend is only constructed, never built)."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from coaria.terrain.granular import particles_to_columns
from coaria.terrain.granular_lifecycle import (
    PatchLifecycle,
    PatchTrigger,
    classify_none,
    particles_to_vessel,
    to_frame,
    to_world,
    vessel_hold_mask,
    vessel_to_particles,
)
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain
from coaria.terrain.protocol import ledger_errors
from coaria.terrain.vessel import VesselLoad

PS = 0.05


# ---------------------------------------------------------------- wl timeline equality
class _FakePatch:
    def __init__(self, spec):
        self.spec = spec
        self.state = "idle"
        self.calls = []
        self.n = self.n_active = self.nonfinite = 0
        self.in_bucket_volume, self.stats = 0.0, {"release_ms": [0.5], "n_outside": 0}

    def free_slots(self):
        return self.spec.budget

    def held_volume(self):
        return 0.0

    def activate(self, t):
        self.state = "active"
        self.n += 1
        self.calls.append("activate")
        return float(self.n)

    def release(self, t, fn, held_sink=None):
        assert callable(fn)
        self.state = "idle"
        self.calls.append("release")
        return SimpleNamespace(to_payload=0.0, to_ground=0.0, to_outside=0.0)

    def update(self, t, fn):
        self.calls.append("update")


class _OldWL:
    """genesis_wl._granular_tick before the lifecycle was extracted (verbatim logic)."""

    def __init__(self, patch, terrain):
        self.patch, self.terrain = patch, terrain
        self.edge_pos = np.zeros(3)
        self.activation_ms = 0.0
        self._patch_entered = False
        self._patch_cooldown = 0.0

    def _granular_tick(self, dt, refresh):
        pt, t = self.patch, self.terrain
        x0, y0, x1, y1 = pt.spec.region
        e = self.edge_pos
        inside = x0 <= e[0] <= x1 and y0 <= e[1] <= y1
        ceiling = e[2] > pt.spec.z_hi - 0.3
        self._patch_cooldown = max(0.0, self._patch_cooldown - dt)
        if pt.state == "active":
            self._patch_entered |= inside
            if (self._patch_entered and not inside) or ceiling:
                pt.release(t, lambda p: p)
                self._patch_entered = False
                self._patch_cooldown = 2.0
        elif (inside and not ceiling and self._patch_cooldown == 0.0 and t.payload_volume < 1e-9
              and pt.spec.required(t) > 0):
            self.activation_ms = pt.activate(t)
            self._patch_entered = True
        if refresh and pt.state == "active":  # an idle patch has nothing to update
            pt.update(t, lambda p: p)


def _edge_timeline(spec, n=9000, seed=3):
    """Dig-cycle-like cutting-edge path around the patch region: approach, enter, dig, lift
    (some cycles above the ceiling), back out sideways or backwards, exact boundary hits; plus
    the T0 payload / emptied-region events the gate sees."""
    rng = np.random.default_rng(seed)
    x0, y0, x1, y1 = spec.region
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    ceil = spec.z_hi - 0.3
    pts, payload = [], []
    k = 0
    while len(pts) < n:
        L = int(rng.integers(150, 600))
        s = np.linspace(0.0, 1.0, L)
        kind = k % 5
        if kind == 0:  # in from the front, out backwards
            x = x0 - 1.5 + (cx - x0 + 1.5) * np.sin(np.pi * s)
            y = np.full(L, cy)
            z = 0.3 + 0.2 * s
        elif kind == 1:  # in, lift above the ceiling, back out
            x = x0 - 1.0 + (cx - x0 + 1.0) * np.minimum(1.0, 3 * s)
            y = np.full(L, cy + 0.3)
            z = 0.3 + (ceil + 0.5 - 0.3) * np.clip(3 * s - 1.5, 0.0, 1.0)
        elif kind == 2:  # sideways through the region
            x = np.full(L, cx)
            y = y0 - 1.0 + (y1 - y0 + 2.0) * s
            z = np.full(L, 0.4)
        elif kind == 3:  # sit exactly on the boundary, then inside
            x = np.where(s < 0.5, x0, x0 + 0.2)
            y = np.full(L, y1)
            z = np.full(L, 0.5)
        else:  # random walk around the region
            x = cx + np.cumsum(rng.normal(0, 0.08, L))
            y = cy + np.cumsum(rng.normal(0, 0.05, L))
            z = np.clip(0.3 + np.cumsum(rng.normal(0, 0.05, L)), 0.0, ceil + 1.0)
        pts.append(np.c_[x, y, z])
        payload.append(np.full(L, 0.1 if k % 7 == 3 else 0.0))
        k += 1
    return np.concatenate(pts)[:n], np.concatenate(payload)[:n]


def test_wl_lifecycle_timeline_unchanged():
    """The wheel loader re-wired to PatchLifecycle makes the same decisions, tick for tick, as
    the old inline logic (calls, entered flag, cooldown, activation result)."""
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.backends.wl_scene import LoaderScene
    from coaria.terrain.heightfield import BucketPose
    be = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu"))
    c = be.cfg

    def terrain():
        t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin,
                               be.material)
        t.add_pile(c.pile_center, c.pile_radius, c.pile_height, c.pile_top_radius,
                   c.pile_length)
        return t
    parts, spec = LoaderScene(be).particles, be.particle_config.spec
    parts.terrain = t_new = terrain()
    pt_new = parts.patch = _FakePatch(spec)
    life = parts.tools[0].life
    ref = _OldWL(_FakePatch(spec), terrain())
    pose = BucketPose(np.zeros(3), np.eye(3))
    edges, payload = _edge_timeline(spec)
    n = len(edges)
    si, sj = spec.cells(t_new)
    dt = 0.01
    counts = {"activate": 0, "release": 0}
    for k in range(n):
        if k == n - 1500:  # region emptied: the gate must close (no material to convert)
            for t in (t_new, ref.terrain):
                t.height[si, sj] = t.base[si, sj]
        for t in (t_new, ref.terrain):
            t.payload_volume = float(payload[k])
        refresh = k % 5 == 0
        be.gt.edge_pos = edges[k].copy()
        ref.edge_pos = edges[k].copy()
        a0, b0 = len(pt_new.calls), len(ref.patch.calls)
        parts.tick(pose, refresh)
        ref._granular_tick(dt, refresh)
        got, want = pt_new.calls[a0:], ref.patch.calls[b0:]
        assert got == want, f"tick {k}: {got} != {want}"
        assert life.entered == ref._patch_entered, k
        assert life.cooldown == ref._patch_cooldown, k
        assert be.gt.activation_ms == ref.activation_ms, k
        for name in counts:
            counts[name] += want.count(name)
    # the timeline exercises the interesting transitions
    assert counts["activate"] >= 5 and counts["release"] >= 5
    assert pt_new.state == ref.patch.state


# ---------------------------------------------------------------- trigger modes
def _trig(**kw):
    d = {"region": (0.0, -1.0, 2.0, 1.0), "ceiling_z": 2.0, "cooldown_s": 0.5}
    d.update(kw)
    return PatchTrigger(**d)


IN = np.array([1.0, 0.0, 0.5])
OUT = np.array([-1.0, 0.0, 0.5])
HIGH = np.array([1.0, 0.0, 2.5])


def test_trigger_validation():
    with pytest.raises(ValueError):
        _trig(mode="nope")
    with pytest.raises(ValueError):
        _trig(region=(1.0, 0.0, 0.0, 1.0))
    with pytest.raises(ValueError):
        _trig(cooldown_s=-1.0)
    with pytest.raises(ValueError):
        PatchLifecycle(_trig()).tick(0.01, IN, False, event="go")


def test_edge_mode_gate_is_lazy_and_cooldown():
    lc = PatchLifecycle(_trig())
    calls = []

    def gate():
        calls.append(1)
        return True
    assert lc.tick(0.1, OUT, False, gate) is None and calls == []  # not evaluated outside
    assert lc.tick(0.1, HIGH, False, gate) is None and calls == []  # nor above the ceiling
    assert lc.tick(0.1, IN, False, gate) == "activate" and lc.entered and calls == [1]
    assert lc.tick(0.1, IN, True) is None
    assert lc.tick(0.1, OUT, True) == "release" and lc.cooldown == 0.5 and not lc.entered
    assert lc.tick(0.1, IN, False, gate) is None and len(calls) == 1  # cooling down
    for _ in range(3):
        lc.tick(0.1, OUT, False)
    assert lc.tick(0.1, IN, False, False) is None  # gate closed
    assert lc.tick(0.1, IN, False) == "activate"
    assert lc.tick(0.1, HIGH, True) == "release"  # ceiling inside the region
    lc.reset()
    assert lc.cooldown == 0.0 and not lc.entered


def test_at_reset_mode_never_activates():
    lc = PatchLifecycle(_trig(mode="at_reset"))
    assert lc.tick(0.1, IN, False) is None
    # the caller activated at reset with the tool outside: no release until it has entered
    assert lc.tick(0.1, OUT, True) is None
    assert lc.tick(0.1, IN, True) is None
    assert lc.tick(0.1, OUT, True) == "release"
    assert lc.tick(1.0, IN, False) is None


def test_event_mode():
    lc = PatchLifecycle(_trig(mode="event", ceiling_z=None, region=(-50.0, -50.0, 50.0, 50.0)))
    assert lc.tick(0.1, IN, False) is None
    assert lc.tick(0.1, IN, False, event="activate") == "activate" and not lc.entered
    assert lc.tick(0.1, OUT, True) is None  # moving does not release
    assert lc.tick(0.1, IN, True, event="release") == "release"
    assert lc.tick(0.1, IN, False, event="activate") is None  # cooldown
    lc.tick(1.0, IN, False)
    assert lc.tick(0.1, IN, False, gate=lambda: False, event="activate") is None
    assert lc.tick(0.1, IN, False, event="activate") == "activate"
    lc2 = PatchLifecycle(_trig(mode="event"))
    assert lc2.tick(0.1, IN, False, event="activate") == "activate"
    assert lc2.tick(0.1, HIGH, True) == "release"  # ceiling still releases


def test_classify_none():
    assert classify_none(np.zeros((4, 3))).tolist() == [False] * 4
    assert classify_none(np.zeros((0, 3))).shape == (0,)


# ---------------------------------------------------------------- frames and vessel
def _pose(yaw=0.4, pitch=-0.6, t=(10.0, 1.0, 1.2)):
    cy, sy, cp, sp = np.cos(yaw), np.sin(yaw), np.cos(pitch), np.sin(pitch)
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1.0]])
    Ry = np.array([[cp, 0, sp], [0, 1.0, 0], [-sp, 0, cp]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Ry
    T[:3, 3] = t
    return T


def test_frames_round_trip():
    rng = np.random.default_rng(0)
    p = rng.normal(size=(50, 3))
    T = _pose()
    assert np.allclose(to_frame(to_world(p, T), T), p)
    assert np.allclose(to_world(np.zeros((1, 3)), T)[0], T[:3, 3])


BOX = ((-0.35, 4.95), (-1.17, 1.17), 0.075)


def _vessel(volume=3.0):
    v = VesselLoad(BOX, MATERIALS["soil"])
    v.hf.deposit(2.3, 0.0, volume, radius=1.0)
    return v


def test_vessel_hold_mask():
    T = _pose()
    pb = np.array([[1.0, 0.0, 0.5],  # inside
                   [-0.5, 0.0, 0.5],  # behind the tailgate
                   [1.0, 1.3, 0.5],  # beside
                   [1.0, 0.0, 0.0],  # below the floor
                   [1.0, 0.0, 2.0],  # above `height`
                   [np.nan, 0.0, 0.5]])
    got = vessel_hold_mask(to_world(pb, T), T, BOX, height=1.5)
    assert got.tolist() == [True, False, False, False, False, False]
    assert vessel_hold_mask(to_world(pb, T), T, BOX).tolist()[4]  # no height limit
    # tol widens every side (0.075 m below the floor is within 0.2 m, 0.2 m below is not)
    assert vessel_hold_mask(to_world(pb[:4], T), T, BOX, height=1.5, tol=0.2).tolist() == \
        [True, True, True, True]
    assert not vessel_hold_mask(to_world([[1.0, 0.0, -0.2]], T), T, BOX, tol=0.2)[0]


def test_vessel_particles_round_trip_exact():
    v = _vessel()
    v0 = v.volume
    conv = vessel_to_particles(v, PS, 10 ** 6)
    assert conv.volume == pytest.approx(len(conv.pos) * PS ** 3, rel=1e-12)
    assert abs(v.volume + conv.volume - v0) <= 1e-9 * v0
    assert conv.remainder == pytest.approx(v.volume, rel=1e-9, abs=1e-12)
    # positions inside the box, above the floor
    assert vessel_hold_mask(conv.pos, np.eye(4), BOX).all()
    back = particles_to_vessel(v, conv.pos, PS)
    assert back == pytest.approx(conv.volume, rel=1e-12)
    assert abs(v.volume - v0) <= 1e-9 * v0
    # a particle on a wall (clamped into the grid) still counts
    v1 = v.volume
    assert particles_to_vessel(v, np.array([[5.2, 1.3, 0.3]]), PS) == pytest.approx(PS ** 3)
    assert v.volume == pytest.approx(v1 + PS ** 3, rel=1e-12)
    with pytest.raises(ValueError):
        particles_to_vessel(v, np.array([[np.inf, 0.0, 0.0]]), PS)
    assert particles_to_vessel(v, np.zeros((0, 3)), PS) == 0.0


def test_vessel_budget_leaves_vessel_untouched():
    v = _vessel()
    h0 = v.hf.height.copy()
    with pytest.raises(ValueError):
        vessel_to_particles(v, PS, 10)
    assert np.array_equal(v.hf.height, h0)


def test_dump_ledger_vessel_particles_ground():
    """Tip: vessel -> particles (world) -> split between the bed and the ground; the total
    (terrain incl. dynamic + vessel) stays exact."""
    t = HeightfieldTerrain(30.0, 10.0, 0.1, (-5.0, -5.0))
    v = _vessel(2.5)
    T = _pose(yaw=0.2, pitch=-0.5, t=(8.0, 0.5, 1.4))

    def total():
        return t.total_volume() + v.volume
    tot0 = total()
    conv = vessel_to_particles(v, PS, 10 ** 6)
    t.dynamic_volume += conv.volume
    assert abs(total() - tot0) <= 1e-9 * tot0
    pos = to_world(conv.pos, T)
    # pretend part of the load slid out over the tailgate and lies on the ground behind it
    out = to_frame(pos, T)[:, 0] < 1.0
    pos[out] = np.c_[pos[out, :2] - [3.0, 0.0], np.full(out.sum(), 0.05)]
    pos[:7] = np.nan  # a few lost (non-finite)
    held = vessel_hold_mask(pos, T, BOX)
    assert 0 < held.sum() < len(pos)
    added = particles_to_vessel(v, to_frame(pos[held], T), PS)
    rel = particles_to_columns(t, pos[~held], PS)
    t.dynamic_volume -= added + rel.volume
    assert rel.n_outside >= 7
    assert abs(added + rel.volume - conv.volume) <= 1e-9 * conv.volume
    assert abs(total() - tot0) <= 1e-9 * tot0
    assert abs(t.dynamic_volume) <= 1e-9 * tot0
    assert ledger_errors(t, tot0, extra_volume=v.volume) == []
