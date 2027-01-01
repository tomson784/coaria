"""Rigid grain pool and tool proxies in a scene (`coaria.backends.parts.pool_scene`): the shared
steps, and what each scene passes to them. Stub scenes; the last test builds a small wheel-loader
scene in Genesis (host CPU backend; skipped without Genesis)."""
import sys
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends import genesis_wl, scene_grains
from coaria.backends.fleet_scene import GRAIN_WARMUP_XY, FleetGrains
from coaria.backends.genesis_tool_proxy import PROXY_MASK
from coaria.backends.machine_scene import MachineSceneConfig
from coaria.backends.parts import pool_scene as PS
from coaria.backends.scene_grains import SceneGrains
from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.site_machines import site_machine
from coaria.robots.wheel_loader import MODELS
from coaria.terrain import tool_plates as TP
from coaria.terrain.heightfield import MATERIALS, BucketPose

FAST = np.array([10.0, 0.0, 0.0])  # faster than POOL_JUMP_SPEED
DT = 0.01


def _T(x=0.0, y=0.0, z=0.0):
    T = np.eye(4)
    T[:3, 3] = [x, y, z]
    return T


class _Proxy:
    """Records its calls (`log`, may be shared to see the order)."""

    def __init__(self, name="p", errors=(), log=None):
        self.name, self.errors = name, list(errors)
        self.log = [] if log is None else log
        self.stats = {"drives": 5, "drive_ms": 3.0, "checks": 2}
        self._cmd_next = np.eye(4)

    def post_build(self):
        self.log.append(f"{self.name}.post_build")

    def drive(self, T_a, T_b, dt):
        self.log.append((T_a, T_b, dt))

    def check(self):
        return self.errors.pop(0)


class _Pool:
    """Pool without a scene; grain 0 and 1 active at the given positions."""

    def __init__(self, n=12, log=None, pos=None):
        self.n, self.log = n, [] if log is None else log
        self.links = np.arange(n)
        self.active = np.zeros(n, bool)
        self.pos = np.zeros((n, 3))
        if pos is not None:
            self.active[:len(pos)] = True
            self.pos[:len(pos)] = pos
        self.cuts, self.spills, self.placed = [], [], []
        self.active_volume = 0.0
        self.vessel_sink = self.payload_sink = "unset"
        self.solver = SimpleNamespace(get_links_pos=lambda i: self.pos[i],
                                      set_base_links_pos=self._move)
        self.scene = SimpleNamespace(sim=SimpleNamespace(rigid_solver=self.solver),
                                     step=lambda: self.log.append("step"),
                                     reset=lambda: self.log.append("scene.reset"))

    def _move(self, p, links):
        self.pos[links] = p

    def post_build(self):
        self.log.append("pool.post_build")

    def reset(self):
        self.log.append("pool.reset")

    def _set(self, idx, pos, vel):
        self.log.append("place")
        self.placed.append((idx, pos, vel))

    def apply_cohesion(self, dt):
        self.log.append(("cohesion", dt))

    def update_tools(self, tools, dt):
        self.log.append(("update", dt))

    def set_owner(self, owner):
        self.log.append(("owner", owner))

    def cut_sink(self, dv, geom, pose):
        self.cuts.append((dv, pose.velocity))
        return 0.25 * dv

    def spill_sink(self, out, geom, pose):
        self.spills.append((out, pose.velocity))
        return 0.5 * out


def _inside(geom):
    """A point in the bucket `geom` (tool frame)."""
    from coaria.backends.parts.grain_pool import opening_inward
    n_in, _ = opening_inward(geom)
    p = (np.asarray(geom.edge_xz) + np.asarray(geom.lip_xz)) / 2 + 0.4 * n_in
    return np.array([p[0], 0.0, p[1]])


def _needs(*machines):
    for m in machines:
        if not CAD_MODELS[m].available():
            pytest.skip(f"assets/models ({m}) not present")


def _member(name, kind, T=None, dynamic=False, bed=None):
    """A machine of a scene as its grains see it. The tool is at `T`, which can be changed."""
    model = {"excavator": "cad_backhoe", "dozer": "cad_dozer", "wheel_loader": "cad_wl"}.get(kind)
    if model:
        _needs(model)
    geom = (None if model is None else MODELS[model].bucket if kind == "wheel_loader"
            else site_machine(model).tool.geometry)
    m = SimpleNamespace(name=name, kind=kind, dynamic=dynamic, bed=bed, T=_T() if T is None else T,
                        slot=SimpleNamespace(payload_volume=0.0))
    m.unit = SimpleNamespace(tool_geometry=geom, tool_T=lambda: m.T, spec=SimpleNamespace(
        extra={"vessel_box": ((0.0, 4.0), (-1.0, 1.0), 0.0)}))
    return m


def _grains(*members, pool=None, cls=SceneGrains, n=7):
    """The grains of a scene with `members`; with a `pool` attached to a terrain."""
    g = cls(MachineSceneConfig(terrain_origin=(-10.0, -15.0)), n, members, MATERIALS["soil"])
    if pool is not None:
        g.pool, g.scene = pool, pool.scene
        g.proxies = {m.name: _Proxy(log=pool.log) for m in members
                     if m.kind != "dump_truck" and not m.dynamic}
        g.restart(SimpleNamespace(cut_sink="old", spill_sink="spill", dynamic_volume=0.0))
        pool.log.clear()
    return g


# ---------------------------------------------------------------- shared steps
@pytest.mark.parametrize("step, jump", [(0.039, False), (0.04, False), (0.041, True)])
def test_a_pose_jump_is_faster_than_the_jump_speed(step, jump):
    px, carried = _Proxy(), []
    a, b = _T(), _T(step)
    PS.drive_proxy(px, a, b, 0.01, jump_speed=4.0, carry=lambda *T: carried.append(T))
    (T_a, T_b, dt), = px.log
    assert T_b is b and dt == 0.01 and T_a is (b if jump else a)
    assert carried == ([(a, b)] if jump else [])


def test_without_carry_every_motion_is_driven():
    px, a, b = _Proxy(), _T(), _T(1.0)
    PS.drive_proxy(px, a, b, 0.01, jump_speed=4.0, carry=None)
    assert px.log[0][0] is a and px.log[0][1] is b


def test_tracking_errors_the_largest_and_the_first_large_ones():
    pxs = {"x": _Proxy(errors=[(0.05, 1.0)] + [(0.0612345, 2.34567)] * 30),
           "y": _Proxy(errors=[(0.01, 0.0)] * 31)}
    log = {"proxy_err_max_m": 0.0, "proxy_jumps": []}
    PS.check_proxies(pxs, log, 1.0)
    assert log == {"proxy_err_max_m": 0.05, "proxy_jumps": []}  # above 0.05 only
    for k in range(30):
        PS.check_proxies(pxs, log, 2.123 + k)
    assert log["proxy_err_max_m"] == 0.0612345 and len(log["proxy_jumps"]) == 20
    assert log["proxy_jumps"][0] == (2.12, "x", 0.0612, 2.35)


def test_warm_up_order_and_grain_places():
    log = []
    pool, a, b = _Pool(12, log), _Proxy("a", log=log), _Proxy("b", log=log)
    PS.warm_up_pool(pool.scene, {"a": a, "b": b}.values(), pool, x=3.0, y=-12.0)
    assert log == ["a.post_build", "b.post_build", "pool.post_build", "place",
                   *["step"] * 40, "scene.reset"]
    (idx, pos, vel), = pool.placed
    assert idx.tolist() == list(range(8)) and np.all(vel == 0) and vel.shape == (8, 3)
    k = np.arange(8)
    np.testing.assert_array_equal(pos, np.stack([3.0 + 0.05 * k, np.full(8, -12.0),
                                                 0.3 + 0.25 * k], 1))
    for px in (a, b):  # the warm-up is not in the statistics, the rest of them stays
        assert px.stats == {"drives": 0, "drive_ms": 0.0, "checks": 2} and px._cmd_next is None
    small = _Pool(3)
    PS.place_warmup_grains(small, 0.0, 0.0)
    assert small.placed[0][0].tolist() == [0, 1, 2]


# ---------------------------------------------------------------- entities
@pytest.fixture
def scene_log(monkeypatch):
    """Records what is added to the scene instead of adding it: proxies, pools, other bodies."""
    log = []

    def proxy(scene, plates, name):
        log.append(("proxy", name, repr(list(plates))))
        return _Proxy(name)

    def pool(host, n, conaffinity=None):
        log.append(("pool", host, n, conaffinity))
        return SimpleNamespace(generic_opening=None)
    monkeypatch.setattr(PS, "ToolProxy", proxy)
    monkeypatch.setattr(PS, "GrainPool", pool)
    gs = SimpleNamespace(morphs=SimpleNamespace(Box=lambda **kw: kw))
    monkeypatch.setitem(sys.modules, "genesis", gs)
    return log


@pytest.mark.parametrize("dynamic", [False, True])
def test_a_scene_adds_a_proxy_for_every_tool_then_the_pool(scene_log, dynamic):
    kinds = {"digger": "excavator", "pusher": "dozer", "loader": "wheel_loader",
             "truck": "dump_truck"}
    g = _grains(*(_member(n, k, dynamic=dynamic) for n, k in kinds.items()))
    g.add_entities(None)
    tools = ["digger", "pusher"] + ["loader"] * (not dynamic)  # dynamic: its bucket is hollow
    plates = {"digger": TP.bucket_plates(site_machine("cad_backhoe").tool.geometry),
              "pusher": PS.proxy_plates("dozer", site_machine("cad_dozer").tool.geometry),
              "loader": TP.bucket_plates(MODELS["cad_wl"].bucket)}
    assert list(g.proxies) == tools
    assert scene_log == [*(("proxy", f"{n}_tool_proxy", repr(list(plates[n]))) for n in tools),
                         ("pool", g, 7, 0xFFFF | PROXY_MASK)]
    assert g.pool.generic_opening is True


@pytest.mark.parametrize("scenery", [True, False])
def test_the_ground_of_the_fleet_is_the_quarry_floor_or_a_plane(monkeypatch, scenery):
    from coaria.backends import fleet_scene
    added, floor = [], []
    monkeypatch.setattr(fleet_scene, "add_quarry_collision", lambda *a, **k: floor.append(a))
    gs = SimpleNamespace(morphs=SimpleNamespace(Plane=lambda **kw: "plane"))
    physics = object.__new__(fleet_scene.FleetPhysics)
    physics.scene, physics.particles = SimpleNamespace(add_entity=added.append), None
    physics._add_ground(gs, MachineSceneConfig(scenery=scenery))
    assert (added, len(floor)) == (([], 1) if scenery else (["plane"], 0))


# ---------------------------------------------------------------- warm-up of each scene
def _warm_xy(pool):
    return tuple(pool.placed[0][1][0, :2])


def test_the_warm_up_grains_fall_clear_of_each_scene():
    for cls, xy in ((SceneGrains, (-30.0, -35.0)), (FleetGrains, GRAIN_WARMUP_XY)):
        pool = _Pool()
        g = _grains(_member("digger", "excavator"), pool=pool, cls=cls)
        g.post_build()
        assert _warm_xy(pool) == xy and pool.log[-1] == "scene.reset"
        assert pool.log[0] == "p.post_build" and g.proxies["digger"].stats["drives"] == 0

    pool = _Pool()
    be = object.__new__(genesis_wl.GenesisWheelLoaderBackend)
    be.scene, be.grains, be.patches, be.patch, be.kinematic = pool.scene, pool, [], None, True
    be._warmup()
    assert _warm_xy(pool) == (3.0, 0.0)
    assert pool.log == ["place", *["step"] * 40, "scene.reset", "pool.reset"]


# ---------------------------------------------------------------- sinks of each scene
def test_sinks_of_a_scene_follow_the_machine_at_work(monkeypatch):
    monkeypatch.setattr(scene_grains, "blade_grains", lambda pool, dv, g, pose: (dv, pose.velocity))
    ms = [_member("digger", "excavator"), _member("pusher", "dozer"),
          _member("loader", "wheel_loader"), _member("truck", "dump_truck")]
    pool = _Pool()
    g = _grains(*ms, pool=pool)
    t = g.terrain
    assert t.cut_sink is None and t.spill_sink == "spill"  # the hook of the scene stays
    pose = BucketPose(np.zeros(3), np.eye(3), FAST)
    for k, m in enumerate(ms):
        g.source(m)
        assert pool.log.pop() == ("owner", k)
        geom = m.unit.tool_geometry
        if m.kind in ("excavator", "wheel_loader"):
            assert t.cut_sink(0.4, geom, pose) == 0.1 and g.spill(0.3, geom, pose) == 0.15
            (dv, v), (out, w) = pool.cuts.pop(), pool.spills.pop()
            # the pose of the kinematic wheel loader jumps, a fast excavator swings
            want = 0 * FAST if m.kind == "wheel_loader" else FAST
            assert (dv, out) == (0.4, 0.3) and np.all(v == want) and np.all(w == want)
        else:
            assert g.spill(0.3, geom, pose) == 0.0 and pool.spills == []
            if m.kind == "dozer":
                dv, v = t.cut_sink(0.4, geom, pose)
                assert dv == 0.4 and np.all(v == FAST)
            else:
                assert t.cut_sink is None
    g.source(None)  # between the tools
    assert t.cut_sink is None and g.spill(0.3, None, pose) == 0.0 and pool.log == []
    pool.payload_sink(2, 0.2)
    pool.payload_sink(0, 0.1)
    assert [m.slot.payload_volume for m in ms] == [0.1, 0.0, 0.2, 0.0]
    assert pool.vessel_sink(np.zeros(3), 0.1) is False  # no bed


def test_grains_of_a_pour_leave_with_the_velocity_of_the_lip(monkeypatch):
    got = []
    monkeypatch.setattr(scene_grains, "pour_grains", lambda *a: got.append(a) or 0.25)
    bed = SimpleNamespace(T=_T(1.0))
    truck, pool = _member("truck", "dump_truck", bed=bed), _Pool()
    g = _grains(_member("digger", "excavator"), truck, pool=pool)
    hook, lip = g.pour(truck), np.array([1.0, 2.0, 3.0])
    want = {0: 0.0, 1: 2.0, 2: 0.0, 4: 0.0}  # tick -> speed [m/s] of the lip, 2 a jump, 3 no pour
    for tick, x in ((0, 0.0), (1, 0.02), (2, 0.5), (4, 0.51)):
        g._tick = tick
        assert hook(0.1, lip + [x, 0.0, 0.0], np.array([-1.0, 0.0, -0.5])) == 0.25
        p, out, R, at, v, y = got.pop()
        assert p is pool and out == 0.1 and at[0] == 1.0 + x and y == (-1.0, 1.0)
        np.testing.assert_array_equal(R, bed.T[:3, :3])
        np.testing.assert_allclose(v, [want[tick] - 1.0, 0.0, -0.5], atol=1e-9)
    assert pool.log == [("owner", 1)] * 4


# ---------------------------------------------------------------- drives of each scene
def test_a_scene_drives_its_proxies_and_carries_the_grains_over_a_jump():
    """Whoever the grains in the bucket belong to."""
    a, b = _member("digger", "excavator", _T(40.0)), _member("loader", "wheel_loader")
    pool = _Pool()
    g = _grains(a, b, pool=pool)
    geom = b.unit.tool_geometry
    pool.active[:3] = True
    pool.pos[:4] = [_inside(geom), _inside(geom) + [0.0, 0.1, 0.0], [5.0, 5.0, 5.0], _inside(geom)]
    a0, b0 = a.T, b.T
    a.T, b.T = _T(40.03), _T(0.03)
    g.before_step()
    (T_a, T_b, dt), (T_c, T_d, _), cohesion = pool.log
    assert T_a is a0 and T_b is a.T and T_c is b0 and T_d is b.T and dt == g.dt == DT
    assert cohesion == ("cohesion", DT) and g.log["tool_jumps"] == 0
    pool.pos[:4, 0] += 0.03
    before = pool.pos.copy()
    a.T, b.T = _T(40.06), _T(0.03, 0.0, 0.13)
    g.before_step()
    assert pool.log[3][1] is a.T and pool.log[4][0] is pool.log[4][1] is b.T
    moved = pool.pos - before
    np.testing.assert_allclose(moved[:2], [[0, 0, 0.13]] * 2, atol=1e-12)
    assert np.all(moved[2:] == 0)  # outside, and parked
    assert (g.log["tool_jumps"], g.log["carried"]) == (1, 2)


def test_a_fast_swing_is_driven_and_carries_nothing():
    """The bucket of a 20 t excavator swings at 6 m/s: its proxy pushes the grains it holds."""
    m = _member("digger", "excavator")
    pool = _Pool(pos=[_inside(m.unit.tool_geometry)])
    g = _grains(m, pool=pool)
    a, before = m.T, pool.pos.copy()
    m.T = _T(0.0, 0.06)
    g.before_step()
    assert pool.log[0][0] is a and pool.log[0][1] is m.T
    assert np.all(pool.pos == before) and g.log["tool_jumps"] == g.log["carried"] == 0


def test_a_simulated_wheel_loader_has_no_pose_jump():
    pool = _Pool()
    m = _member("loader", "wheel_loader", dynamic=True)
    g = _grains(m, pool=pool)
    g.source(m)
    g.terrain.cut_sink(0.4, m.unit.tool_geometry, BucketPose(np.zeros(3), np.eye(3), FAST))
    assert np.all(pool.cuts.pop()[1] == FAST)


@pytest.mark.parametrize("grains, patch", [(True, False), (False, True), (False, False)])
def test_wheel_loader_carries_the_grains_or_the_particles(grains, patch):
    be = object.__new__(genesis_wl.GenesisWheelLoaderBackend)
    be.spec = MODELS["cad_wl"]
    pool, moved = _Pool(pos=[_inside(be.spec.bucket)]), []
    be.scene, be.grains, be.proxy = pool.scene, pool if grains else None, _Proxy()
    be.particles = patch
    be._host = SimpleNamespace(particles=SimpleNamespace(
        carry=lambda a, b: moved.append((a, b)) or 6))
    be.proxy_log = {"tool_jumps": 0, "carried": 0}
    start, a, b = _T(), _T(0.03), _T(0.03, 0.0, 0.13)
    be._T_prev = start
    be._bucket_T = lambda: a
    be._drive_proxy(DT)
    assert be.proxy.log[0][0] is start and be.proxy.log[0][1:] == (a, DT)
    assert be.proxy_log["tool_jumps"] == 0 and be._T_prev is a
    be._bucket_T = lambda: b
    z0 = pool.pos[0, 2]
    be._drive_proxy(DT)
    assert be.proxy.log[1] == (b, b, DT)
    assert pool.pos[0, 2] - z0 == pytest.approx(0.13 * grains)
    want = {"tool_jumps": 1, "carried": int(grains)}
    if patch:
        want["carried_particles"] = 6
        (T_a, T_b), = moved
        assert T_a is a and T_b is b
    assert be.proxy_log == want


def test_a_scene_logs_the_tracking_errors_of_its_proxies():
    """At the rate of the grain update, with the time of the tick."""
    g = _grains(_member("pusher", "dozer"), pool=_Pool())
    g.proxies["pusher"].errors = [(0.2, 3.0), (0.3, 4.0)]
    for _ in range(g.every + 1):
        g.after_step()
    assert g.log["proxy_err_max_m"] == 0.3
    assert g.log["proxy_jumps"] == [(0.0, "pusher", 0.2, 3.0), (0.05, "pusher", 0.3, 4.0)]


# ---------------------------------------------------------------- Genesis (host CPU)
@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
def test_wheel_loader_pool_in_a_scene(motion, tmp_path):
    pytest.importorskip("genesis")
    _needs("cad_wl")
    be = genesis_wl.GenesisWheelLoaderBackend(genesis_wl.GenesisWLConfig(
        model="cad_wl", motion=motion, grain_pool=3, scenery=False, cameras=(),
        out_dir=str(tmp_path)))
    be.connect()
    try:
        g, t = be.grains, be.terrain
        assert g.n == 3 and g.generic_opening is False  # placed as the wheel loader's rule
        assert g.vessel_sink is None and g.payload_sink is None
        mask = {geom.conaffinity for e in g.entities for geom in e.geoms}
        if motion == "kinematic":
            assert mask == {0xFFFF | PROXY_MASK}
            assert (t.cut_sink, t.spill_sink) == (be._calm_cut_sink, be._calm_spill_sink)
            assert be.proxy.name == "bucket_proxy"
            assert be.proxy.stats["drives"] == 1  # the reset's: the warm-up is not counted
        else:  # its own hollow bucket carries the grains
            assert mask == {0xFFFF} and be.proxy is None
            assert (t.cut_sink, t.spill_sink) == (g.cut_sink, g.spill_sink)
    finally:
        be.disconnect()
