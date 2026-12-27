"""Rigid grain pool and tool proxies in a scene (`coaria.backends.parts.pool_scene`): the shared
steps, and what each scene passes to them. Stub scenes; the last test builds a small wheel-loader
scene in Genesis (host CPU backend; skipped without Genesis)."""
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends import fleet_own_scene, genesis_fleet, genesis_wl, wl_own_scene
from coaria.backends.genesis_tool_proxy import PROXY_MASK
from coaria.backends.parts import pool_scene as PS
from coaria.backends.parts.loader_kinematics import POOL_JUMP_SPEED
from coaria.backends.site_own_scene import OwnSceneSite
from coaria.backends.site_scenarios import build_scenario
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


def _site(machine, **kw):
    _needs(machine)
    return OwnSceneSite(build_scenario(machine, grain_pool=0,
                                       **{"motion": "kinematic", **kw})[0])


def _fleet(physical=False, **kw):
    sim = object.__new__(fleet_own_scene.OwnSceneFleet)
    sim.cfg = genesis_fleet.FleetConfig(excavator="cad_backhoe", loader="cad_wl",
                                        motion="kinematic")
    sim.physical, sim.proxies, sim.pool = physical, {}, None
    sim.dt = DT
    sim.__dict__.update(kw)
    return sim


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


def test_only_the_tool_that_jumped_carries():
    pxs = {"x": _Proxy(), "y": _Proxy()}
    prev, now = {"x": _T(), "y": _T()}, {"x": _T(0.01), "y": _T(0.5)}
    got = []
    PS.drive_proxies(pxs, prev, now, 0.01, jump_speed=4.0, carry=lambda *a: got.append(a))
    assert got == [("y", prev["y"], now["y"])]
    assert pxs["x"].log[0][0] is prev["x"] and pxs["y"].log[0][0] is now["y"]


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

    def proxy(scene, plates, name, out_dir, **kw):
        log.append(("proxy", name, repr(list(plates)), Path(out_dir), kw))
        return _Proxy(name)

    def pool(host, n, conaffinity=None):
        log.append(("pool", host, n, conaffinity))
        return SimpleNamespace(generic_opening=None)
    monkeypatch.setattr(PS, "ToolProxy", proxy)
    monkeypatch.setattr(PS, "GrainPool", pool)
    gs = SimpleNamespace(morphs=SimpleNamespace(Box=lambda **kw: kw))
    monkeypatch.setitem(sys.modules, "genesis", gs)
    return log


PROXY_KW = {"visible": False, "body": "meshset"}


@pytest.mark.parametrize("physical", [False, True])
def test_fleet_adds_its_proxies_then_the_pool_then_the_shelf(scene_log, tmp_path, physical):
    _needs("cad_backhoe", "cad_wl")
    sim = _fleet(physical, out=tmp_path, n_grains=7,
                 exc=SimpleNamespace(tool_geometry=site_machine("cad_backhoe").tool.geometry),
                 loader=SimpleNamespace(tool_geometry=MODELS["cad_wl"].bucket),
                 scene=SimpleNamespace(add_entity=lambda m: scene_log.append(("body", m))))
    sim._add_pool_entities()
    plates = {"excavator": TP.bucket_plates(site_machine("cad_backhoe").tool.geometry),
              "loader": TP.bucket_plates(MODELS["cad_wl"].bucket)}
    tools = ["excavator"] if physical else ["excavator", "loader"]  # its bucket is hollow
    assert list(sim.proxies) == tools
    assert scene_log[:-2] == [("proxy", f"{n}_proxy", repr(list(plates[n])),
                               tmp_path / "proxy", PROXY_KW) for n in tools]
    assert scene_log[-2] == ("pool", sim, 7, 0xFFFF | PROXY_MASK)
    assert sim.pool.generic_opening is True
    assert scene_log[-1][0] == "body" and scene_log[-1][1]["pos"] == genesis_fleet.POOL_SHELF[0]


@pytest.mark.parametrize("machine, proxy", [("cad_backhoe", "bucket_proxy"),
                                            ("cad_dozer", "blade_proxy"), ("cad_truck", None)])
def test_site_adds_its_proxies_then_the_pool(scene_log, tmp_path, machine, proxy):
    sim = _site(machine, out_dir=str(tmp_path))
    sim.scene, sim.n_grains = None, 9
    sim._add_pool_entities()
    want = []
    if proxy:
        plates = repr(list(sim._proxy_plates()[proxy][0]))
        want = [("proxy", proxy, plates, tmp_path / "proxy" / machine, PROXY_KW)]
    assert list(sim.proxies) == ([proxy] if proxy else [])
    assert scene_log == [*want, ("pool", sim, 9, 0xFFFF | PROXY_MASK)]
    assert sim.pool.generic_opening is True


# ---------------------------------------------------------------- warm-up of each scene
def _warm_xy(pool):
    return tuple(pool.placed[0][1][0, :2])


def test_the_warm_up_grains_fall_clear_of_each_scene():
    pool = _Pool()
    sim = _fleet(pool=pool, scene=pool.scene, proxies={"loader": _Proxy(log=pool.log)})
    sim._pool_attach = lambda: pool.log.append("attach")
    sim._pool_post_build()
    assert _warm_xy(pool) == (3.0, -12.0) and pool.log[-2:] == ["scene.reset", "attach"]
    assert pool.log[0] == "p.post_build" and sim.proxies["loader"].stats["drives"] == 0

    pool = _Pool()
    sim = _site("cad_backhoe")
    sim.pool, sim.scene, sim.proxies = pool, pool.scene, {"bucket_proxy": _Proxy(log=pool.log)}
    sim._pool_attach = lambda: pool.log.append("attach")
    sim._pool_post_build()
    assert _warm_xy(pool) == (-60.0, -60.0) and pool.log[-2:] == ["scene.reset", "attach"]
    assert pool.log[0] == "p.post_build" and sim.proxies["bucket_proxy"].stats["drives"] == 0

    pool = _Pool()
    be = object.__new__(genesis_wl.GenesisWheelLoaderBackend)
    be.scene, be.grains, be.patches, be.patch, be.kinematic = pool.scene, pool, [], None, True
    be._warmup()
    assert _warm_xy(pool) == (3.0, 0.0)
    assert pool.log == ["place", *["step"] * 40, "scene.reset", "pool.reset"]


# ---------------------------------------------------------------- sinks of each scene
@pytest.mark.parametrize("machine", ["cad_backhoe", "cad_dozer", "cad_truck"])
def test_site_sinks_by_machine_kind(machine):
    sim, pool = _site(machine), _Pool()
    sim.pool, sim._proxy_def, t = pool, {}, sim.terrain
    sim._blade_sink = lambda *a: "blade"
    sim._pool_attach()
    assert pool.log == ["pool.reset"]
    assert pool.vessel_sink is None and pool.payload_sink is None
    geom, pose = sim.spec.tool and sim.spec.tool.geometry, BucketPose(np.zeros(3), np.eye(3), FAST)
    if machine == "cad_backhoe":
        assert t.cut_sink(0.4, geom, pose) == 0.1 and t.spill_sink(0.3, geom, pose) == 0.15
        (dv, v), (out, w) = pool.cuts[0], pool.spills[0]
        assert (dv, out) == (0.4, 0.3) and np.all(v == 0) and np.all(w == 0)
    else:
        assert t.spill_sink is None
        assert t.cut_sink is None if machine == "cad_truck" else t.cut_sink() == "blade"


def test_fleet_sinks():
    pool, own = _Pool(), object()
    t = SimpleNamespace(cut_sink=own, spill_sink=None)
    loader = SimpleNamespace(slot=SimpleNamespace(payload_volume=0.0))
    sim = _fleet(pool=pool, terrain=t, trucks=[], material=MATERIALS["soil"], stats={},
                 loader=loader, exc_slot=SimpleNamespace(payload_volume=0.0),
                 _proxy_targets=dict)
    sim._pool_attach()
    assert pool.log == ["pool.reset"] and t.cut_sink is own  # set per tool by _hook
    pool.payload_sink(1, 0.2)
    pool.payload_sink(0, 0.1)
    assert (loader.slot.payload_volume, sim.exc_slot.payload_volume) == (0.2, 0.1)
    assert pool.vessel_sink(np.zeros(3), 0.1) is False  # no truck
    pose = BucketPose(np.zeros(3), np.eye(3), FAST)
    assert t.spill_sink(0.4, MODELS["cad_wl"].bucket, pose) == 0.2
    assert np.all(pool.spills[0][1] == 0) and pool.cuts == []


# ---------------------------------------------------------------- drives of each scene
def test_site_pool_tick_carries_over_a_jump_and_drives_the_proxy():
    sim = _site("cad_backhoe")
    g = sim.spec.tool.geometry
    pool = _Pool(pos=[_inside(g), [5.0, 5.0, 5.0]])
    cur = {"bucket_proxy": _T(0.03)}
    sim.pool, sim.scene, sim._proxy_targets = pool, pool.scene, lambda: cur
    sim.proxies = {"bucket_proxy": _Proxy(log=pool.log)}
    sim._jump_speed, sim._T_prev, sim.pool_log = POOL_JUMP_SPEED, {"bucket_proxy": _T()}, \
        sim._new_pool_log()
    sim._tick = 1  # no terrain-rate update
    prev = sim._T_prev["bucket_proxy"]
    sim._pool_tick(DT)
    (T_a, T_b, dt), cohesion, step = pool.log
    assert T_a is prev and T_b is cur["bucket_proxy"] and dt == DT
    assert cohesion == ("cohesion", DT) and step == "step" and sim._T_prev is cur
    assert sim.pool_log["tool_jumps"] == 0
    cur = {"bucket_proxy": _T(0.03, 0.0, 0.13)}
    pool.pos[0] += [0.03, 0.0, 0.0]
    before = pool.pos.copy()
    sim._pool_tick(DT)
    assert pool.log[3][0] is cur["bucket_proxy"]
    np.testing.assert_allclose(pool.pos - before, [[0, 0, 0.13]] + [[0, 0, 0]] * 11, atol=1e-12)
    assert (sim.pool_log["tool_jumps"], sim.pool_log["carried"]) == (1, 1)
    cur = {"bucket_proxy": _T(0.06, 0.0, 0.13)}  # as far as the first, driven step
    sim._jump_speed = 0.5 * 0.03 / DT
    sim._pool_tick(DT)
    assert pool.log[6][0] is cur["bucket_proxy"] and sim.pool_log["tool_jumps"] == 2


@pytest.mark.parametrize("with_pool", [True, False])
def test_fleet_drives_carry_only_with_the_pool(with_pool):
    geoms = {"excavator": site_machine("cad_backhoe").tool.geometry,
             "loader": MODELS["cad_wl"].bucket}
    pool = _Pool(pos=[_inside(geoms["loader"])])
    prev = {"excavator": _T(40.0), "loader": _T()}
    now = {"excavator": _T(40.01), "loader": _T(0.0, 0.0, 0.13)}
    sim = _fleet(pool=pool if with_pool else None, scene=pool.scene, _T_prev=prev,
                 proxies={n: _Proxy() for n in prev}, _tool_T=now.get,
                 _tool_geom=geoms.get, pool_log=fleet_own_scene._new_pool_log())
    sim._drive_proxies()
    (ea, eb, dt), = sim.proxies["excavator"].log
    assert ea is prev["excavator"] and eb is now["excavator"] and dt == DT
    (la, lb, _), = sim.proxies["loader"].log
    assert la is (now if with_pool else prev)["loader"] and lb is now["loader"]
    assert sim.pool_log["carried"] == sim.pool_log["tool_jumps"] == int(with_pool)
    assert pool.pos[0, 2] - _inside(geoms["loader"])[2] == pytest.approx(0.13 * with_pool)
    assert sim._T_prev == now


@pytest.mark.parametrize("grains, patch", [(True, False), (False, True), (False, False)])
def test_wheel_loader_carries_the_grains_or_the_particles(grains, patch):
    be = object.__new__(wl_own_scene.OwnSceneLoader)
    be.spec = MODELS["cad_wl"]
    pool, moved = _Pool(pos=[_inside(be.spec.bucket)]), []
    be.scene, be.grains, be.proxy = pool.scene, pool if grains else None, _Proxy()
    be.patch = SimpleNamespace(carry=lambda fn, a, b: moved.append((fn, a, b)) or 6) \
        if patch else None
    be._in_bucket_fn = lambda pose: pose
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
        (pose, T_a, T_b), = moved
        assert T_a is a and T_b is b and np.array_equal(pose.origin, a[:3, 3])
    assert be.proxy_log == want


# ---------------------------------------------------------------- checks of each scene
def test_pool_updates_log_the_tracking_errors():
    sim = _site("cad_dozer")
    sim.pool, sim.proxies = _Pool(), {"blade_proxy": _Proxy(errors=[(0.2, 3.0)])}
    sim.pool_log, sim.t = sim._new_pool_log(), 1.234
    sim._pool_update(0.05)
    assert sim.pool_log["proxy_err_max_m"] == 0.2
    assert sim.pool_log["proxy_jumps"] == [(1.23, "blade_proxy", 0.2, 3.0)]

    sim = SimpleNamespace(pool=_Pool(), pool_log=fleet_own_scene._new_pool_log(), t=7.0,
                          proxies={"loader": _Proxy(errors=[(0.3, 4.0)])}, _tool_prev={},
                          terrain=SimpleNamespace(dynamic_volume=0.0), _tool_T=lambda n: _T(),
                          _tool_geom=lambda n: MODELS["cad_wl"].bucket)
    fleet_own_scene.OwnSceneFleet._pool_update(sim, 0.05)
    assert sim.pool_log["proxy_err_max_m"] == 0.3
    assert sim.pool_log["proxy_jumps"] == [(7.0, "loader", 0.3, 4.0)]


def test_fleet_particle_refresh_logs_the_tracking_errors():
    nothing = lambda *a, **k: None
    patch = SimpleNamespace(state="active", _pos=None, merge=nothing, update=nothing,
                            read_positions=lambda: np.empty((0, 3)))
    sim = SimpleNamespace(patch=patch, terrain=None, _gspec=SimpleNamespace(psize=0.1),
                          _gtool_targets=dict, _gtools={}, _region_active={}, trucks=[],
                          feeders={}, t=9.0, _ledger_check=nothing,
                          proxies={"excavator": _Proxy(errors=[(0.4, 5.0)])},
                          granular_log={"proxy_err_max_m": 0.1, "proxy_jumps": []})
    fleet_own_scene.OwnSceneFleet._granular_refresh(sim)
    assert sim.granular_log == {"proxy_err_max_m": 0.4,
                                "proxy_jumps": [(9.0, "excavator", 0.4, 5.0)]}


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
            assert be.proxy.name == "bucket_proxy" and be.proxy.body == "meshset"
            assert be.proxy.stats["drives"] == 1  # the reset's: the warm-up is not counted
        else:  # its own hollow bucket carries the grains
            assert mask == {0xFFFF} and be.proxy is None
            assert (t.cut_sink, t.spill_sink) == (g.cut_sink, g.spill_sink)
    finally:
        be.disconnect()
