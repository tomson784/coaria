"""Rigid grain pool in the fleet demo.

CPU, no Genesis scene (stub pools / solvers): pool-size resolution, the generic spawn placement
inside every fleet bucket, per-tool ownership (spawn-rate remainder, in-bucket cap, settled
grains to the owner's payload), the spill hook chained after the truck beds, grains at rest in
a truck bed. The last test runs a short fleet episode in Genesis (host CPU backend; skipped
without Genesis or assets/models).
"""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.genesis_wl import (
    BucketPose,
    GenesisWLConfig,
    GrainPool,
    _inside_profile,
    new_pool_stats,
    opening_inward,
)
from coaria.robots.wheel_loader import MODELS
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain
from coaria.terrain.protocol import ledger_errors


def _tool_geoms() -> dict:
    """Bucket geometries of the fleet tools."""
    from coaria.robots.site_machines import site_machine
    return {"cad_wl": MODELS["cad_wl"].bucket,
            "cad_backhoe": site_machine("cad_backhoe").tool.geometry}


def _pool(n=24, rate=1000.0, bucket_max=12, terrain=None, solver=None, tick=0):
    """GrainPool without a scene (the attributes __init__ / post_build would set)."""
    cfg = GenesisWLConfig(grain_spawn_rate=rate, grain_bucket_max=bucket_max)
    terrain = terrain if terrain is not None else SimpleNamespace(dynamic_volume=0.0)
    be = SimpleNamespace(cfg=cfg, _tick=tick, terrain=terrain,
                         scene=SimpleNamespace(sim=SimpleNamespace(rigid_solver=solver)))
    p = object.__new__(GrainPool)
    p.be, p.n, p.grain = be, n, MATERIALS["crushed_stone"].grain
    p.radius = np.linspace(0.03, 0.05, n)
    p.vol = np.full(n, 1e-3)
    p.links = np.arange(n)
    p.park = np.zeros((n, 3))
    p.active = np.zeros(n, bool)
    p.t_spawn, p.t_rest, p.t_in = np.zeros(n), np.zeros(n), np.zeros(n)
    p.in_bucket_count, p._rate_acc = 0, 0.0
    p.owner = np.zeros(n, int)
    p.owner_stats = {}
    p.stats = new_pool_stats()
    p.generic_opening = True
    p.placed = []
    p._set = lambda idx, pos, vel: p.placed.append((np.asarray(idx), np.asarray(pos)))
    return p


# ---------------------------------------------------------------- pool size
def test_fleet_pool_size_follows_the_genesis_wl_rule():
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator

    def resolve(particles=False, **kw):
        sim = FleetSimulator.__new__(FleetSimulator)
        sim.cfg = FleetConfig(**{"motion": "kinematic", **kw})
        sim.material = MATERIALS[sim.cfg.material]
        sim.particles = particles
        sim._init_pool()
        return sim
    for m in MATERIALS:  # every built-in material has a GrainSpec: 60 by default
        s = resolve(material=m)
        assert s.n_grains == 60 and s.dynamic_layer == "rigid_pool"
    assert resolve(grain_pool=0).n_grains == 0  # opt-out
    assert resolve(grain_pool=0).dynamic_layer == "t0"
    assert resolve(grain_pool=25).n_grains == 25
    s = resolve(particles=True)  # a tool cuts into particles: no pool (auto)
    assert s.n_grains == 0 and s.dynamic_layer == "mpm"
    for m in ("crushed_stone", "coarse_rock"):  # explicit pool + particles: error, any material
        with pytest.raises(ValueError, match="particle"):
            resolve(particles=True, grain_pool=10, material=m)
    with pytest.raises(ValueError, match=">= 0"):
        resolve(grain_pool=-1)
    with pytest.raises(ValueError, match="grain_cohesion"):
        resolve(grain_cohesion=-0.5)


# ---------------------------------------------------------------- placement
@pytest.mark.parametrize("name", ["cad_backhoe", "cad_wl"])
def test_generic_cut_spawn_starts_inside_every_fleet_bucket(name):
    """cut_sink with `generic_opening`: the new grains (centres and the radius around them,
    across the width) start inside the bucket profile, whatever axis the bucket opens along;
    the inward velocity points into the bucket."""
    geom = _tool_geoms()[name]
    n_in, depth = opening_inward(geom)
    assert depth > 0.2 and abs(np.linalg.norm(n_in) - 1) < 1e-12
    th = 0.7  # tool frame rotated and moved: the placement is in the tool frame
    R = np.array([[np.cos(th), 0, np.sin(th)], [0, 1, 0], [-np.sin(th), 0, np.cos(th)]])
    pose = BucketPose(np.array([3.0, -2.0, 1.5]), R, np.array([0.5, 0.0, 0.2]))
    p = _pool(rate=1200.0)  # 12 per call: up to the cap
    for tick in range(3):
        p.be._tick = tick
        p.cut_sink(1.0, geom, pose)
    assert int(p.active.sum()) == 12 == p.in_bucket_count
    idx = np.concatenate([i for i, _ in p.placed])
    pos = np.concatenate([q for _, q in p.placed])
    pb = (pos - pose.origin) @ pose.rotation
    assert _inside_profile(pb, geom).all()
    # the whole grain inside the x-z profile (a negative margin shrinks it by the radius)
    xz = np.column_stack([pb[:, 0], np.zeros(len(pb)), pb[:, 2]])
    assert all(_inside_profile(xz[k:k + 1], geom, margin=-p.radius[i])[0]
               for k, i in enumerate(idx))
    # the grain itself (radius) clears the opening chord
    mid = (np.asarray(geom.edge_xz) + np.asarray(geom.lip_xz)) / 2
    assert ((pb[:, [0, 2]] - mid) @ n_in > p.radius[idx]).all()
    assert (np.abs(pb[:, 1]) <= geom.width / 2).all()


def test_generic_spill_spawns_outside_the_opening():
    geom = MODELS["cad_wl"].bucket
    p = _pool()
    pose = BucketPose(np.zeros(3), np.eye(3), np.zeros(3))
    p.spill_sink(1.0, geom, pose)
    assert int(p.active.sum()) == 4  # at most 4 per spill
    pb = np.concatenate([q for _, q in p.placed])
    n_in, _ = opening_inward(geom)
    mid = (np.asarray(geom.edge_xz) + np.asarray(geom.lip_xz)) / 2
    assert ((pb[:, [0, 2]] - mid) @ n_in < 0).all()  # outside the opening chord


# ---------------------------------------------------------------- owners
def test_spawn_remainder_and_bucket_cap_are_kept_per_tool():
    geom = MODELS["cad_wl"].bucket
    pose = BucketPose(np.zeros(3), np.eye(3), np.zeros(3))
    p = _pool(rate=30.0, bucket_max=2)  # 0.3 grain per physics tick
    p.cut_sink(1.0, geom, pose)
    p.cut_sink(1.0, geom, pose)
    assert p._rate_acc == pytest.approx(0.6) and not p.active.any()
    p.set_owner(1)  # the other tool starts from its own (empty) remainder
    assert p._rate_acc == 0.0 and p.in_bucket_count == 0
    for _ in range(4):
        p.cut_sink(1.0, geom, pose)
    assert int(p.active.sum()) == 1 and p.owner[p.active].tolist() == [1]
    p.set_owner(0)
    assert p._rate_acc == pytest.approx(0.6)
    p.cut_sink(1.0, geom, pose)  # 0.9
    p.cut_sink(1.0, geom, pose)  # 1.2 -> one grain for tool 0
    assert sorted(p.owner[p.active].tolist()) == [0, 1]
    assert p.owner_stats == {1: {"spawned": 1, "to_payload": 0},
                             0: {"spawned": 1, "to_payload": 0}}
    # the in-bucket cap counts this tool's grains only
    p.set_owner(1)
    assert p.in_bucket_count == 1


def test_settled_grains_go_to_their_owners_payload():
    """update_tools: each grain is tested against its own tool's bucket; settled grains go to
    payload_sink(owner, volume); a grain inside the other tool's bucket stays a grain."""
    geom = MODELS["cad_wl"].bucket
    # bucket 0 at the origin, bucket 1 10 m away; grain inside = 0.3 m inside the opening
    n_in, _ = opening_inward(geom)
    mid = (np.asarray(geom.edge_xz) + np.asarray(geom.lip_xz)) / 2
    inside = mid + 0.5 * n_in
    pin = np.array([inside[0], 0.0, inside[1]])
    off = np.array([10.0, 0.0, 0.0])
    pos = np.array([pin, pin, pin + off, [5.0, 5.0, 3.0]])
    vel = np.zeros((4, 3))
    solver = SimpleNamespace(get_links_pos=lambda links: pos[links],
                             get_links_vel=lambda links: vel[links])
    t = HeightfieldTerrain(30.0, 30.0, 0.1, (-10.0, -10.0), MATERIALS["crushed_stone"])
    p = _pool(n=4, terrain=t, solver=solver, tick=500)
    p.owner[:] = [0, 1, 1, 0]  # grain 1 sits in bucket 0 but belongs to tool 1
    p.active[:] = True
    p.t_spawn[:] = 0.0  # age 5 s
    p.t_in[:] = [1.0, 1.0, 1.0, 0.0]
    t.dynamic_volume = float(p.vol.sum())
    got = []
    p.payload_sink = lambda o, v: got.append((o, v))
    tools = {0: (geom, BucketPose(np.zeros(3), np.eye(3), np.zeros(3))),
             1: (geom, BucketPose(off, np.eye(3), np.zeros(3)))}
    p.update_tools(tools, 0.05)
    assert sorted(got) == [(0, 1e-3), (1, 1e-3)]
    assert p.active.tolist() == [False, True, False, True]
    assert p.owner_stats[0]["to_payload"] == 1 and p.owner_stats[1]["to_payload"] == 1
    assert p.stats["to_payload"] == 2
    assert t.payload_volume == 0.0  # payload_sink set: the terrain's own payload untouched
    assert t.dynamic_volume == pytest.approx(2e-3)


# ---------------------------------------------------------------- trucks
def _trucks():
    from coaria.backends.genesis_fleet import DumpTruck, TruckRoute
    from coaria.robots.dump_truck import TRUCKS, pose_matrix
    spec = TRUCKS["cad_truck"]
    mat = MATERIALS["crushed_stone"]
    a = DumpTruck("truck_a", spec, TruckRoute((0.0, 5.0), 0.0), mat)
    b = DumpTruck("truck_b", spec, TruckRoute((0.0, -20.0), 0.0), mat)
    a._T, b._T = pose_matrix(0.0, 5.0, 0.0), pose_matrix(0.0, -20.0, 0.0)
    return [a, b]


def test_spill_offers_grains_only_away_from_the_trucks():
    from coaria.backends.genesis_fleet import truck_spill_sink
    trucks = _trucks()
    calls = []

    def grains(out, geom, pose):
        calls.append(out)
        return 0.25 * out
    stats = {}
    sink = truck_spill_sink(trucks, MATERIALS["crushed_stone"], stats, grains=grains)
    geom = MODELS["cad_wl"].bucket
    far = BucketPose(np.array([10.0, -8.0, 2.0]), np.eye(3))
    assert sink(0.4, geom, far) == pytest.approx(0.1) and calls == [0.4]
    # over truck A's bed, the bucket width along the bed (the cad_wl bucket, 2.75 m, is wider
    # than the bed): the bed takes it, no grains (genesis_wl._spill_sink rule)
    sp = trucks[0].spec
    Rz = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    e = Rz @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
    over = BucketPose(np.array([0.0, 5.0, sp.rim_z + 1.0]) - e, Rz)
    taken = sink(0.4, geom, over)
    assert taken == pytest.approx(0.4) and len(calls) == 1
    assert trucks[0].load.volume == pytest.approx(0.4)
    # without a grain hook: the hook of before (nothing offered)
    assert truck_spill_sink(trucks, MATERIALS["crushed_stone"], {})(0.4, geom, far) == 0.0


def test_grain_at_rest_in_a_bed_joins_that_truck():
    from coaria.backends.genesis_fleet import FleetSimulator, _new_pool_log
    trucks = _trucks()
    sim = SimpleNamespace(trucks=trucks, pool_log=_new_pool_log())
    sp = trucks[1].spec
    in_b = np.array([0.0, -20.0, sp.floor_z + 0.1])
    assert FleetSimulator._grain_to_bed(sim, in_b, 2e-3)
    assert trucks[1].load.volume == pytest.approx(2e-3) and trucks[0].load.volume == 0.0
    assert sim.pool_log["to_bed"] == {"truck_b": 1}
    assert not FleetSimulator._grain_to_bed(sim, np.array([0.0, -12.0, 0.2]), 2e-3)
    below = np.array([0.0, -20.0, sp.floor_z - 0.5])  # under the floor (fell through)
    assert not FleetSimulator._grain_to_bed(sim, below, 2e-3)


# ---------------------------------------------------------------- Genesis (host CPU)
def test_fleet_episode_with_the_grain_pool_keeps_the_ledger(tmp_path):
    """Short fleet episode with the default pool: both tools spawn grains and settle some into
    their own payload, the volume ledger (terrain incl. grains in flight + payloads + beds) is
    exact every control step, the pool's dynamic volume matches its active grains, no grain fell
    through, the proxies follow their tools."""
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    sim = FleetSimulator(FleetConfig(excavator="cad_backhoe", loader="cad_wl", truck="cad_truck",
                                     plant="cad", excavator_cycles=2, out_dir=str(tmp_path),
                                     motion="kinematic"))
    assert sim.n_grains == 60 and sim.pool is not None and sorted(sim.proxies) == \
        ["excavator", "loader"]
    v0 = sim.total_volume()
    while sim.t < 16.0:
        sim.step()
        tot = sim.total_volume()
        assert ledger_errors(sim.terrain, v0, extra_volume=tot - sim.terrain.total_volume()) == []
    s = sim.pool_summary()
    assert s["by_tool"]["excavator"]["spawned"] > 0 and s["by_tool"]["loader"]["spawned"] > 0
    assert s["by_tool"]["loader"]["to_payload"] > 0
    assert s["stats"]["lost_fell"] == 0
    assert s["dynamic_err_max_m3"] < 1e-12
    assert s["proxy_err_max_m"] < 0.005


def test_spawn_hooks_drop_a_pose_jump_velocity():
    """The kinematic loader's pitch steps move its bucket 0.1 m in one tick (about 10 m/s): the
    fleet's spawn hooks give the new grains the tool velocity 0 then, normal motion unchanged."""
    from coaria.backends.genesis_fleet import POOL_JUMP_SPEED, _calm_pose
    slow = BucketPose(np.ones(3), np.eye(3), np.array([1.0, -2.0, 0.5]))
    assert _calm_pose(slow) is slow
    jump = BucketPose(np.ones(3), np.eye(3), np.array([2.7, 0.0, -10.0]))
    calm = _calm_pose(jump)
    assert np.all(calm.velocity == 0) and np.all(calm.origin == jump.origin)
    assert np.linalg.norm(jump.velocity) > POOL_JUMP_SPEED


def _in_bucket_point(geom) -> np.ndarray:
    n_in, _ = opening_inward(geom)
    mid = (np.asarray(geom.edge_xz) + np.asarray(geom.lip_xz)) / 2
    p = mid + 0.5 * n_in
    return np.array([p[0], 0.0, p[1]])


def test_pose_jump_carries_every_grain_in_that_bucket_whoever_spawned_it():
    """_carry_grains: the jumping tool's proxy is re-posed through whatever its bucket holds,
    so every active grain inside it moves along, the other tool's grains included; grains
    outside the bucket and parked grains stay."""
    from coaria.backends.genesis_fleet import FleetSimulator, _new_pool_log
    geom = MODELS["cad_wl"].bucket
    pin = _in_bucket_point(geom)
    pos = np.array([pin, pin + [0.0, 0.1, 0.0], [5.0, 5.0, 3.0], pin])
    moved = {}

    def set_pos(p, links):
        moved.update({int(k): np.asarray(v) for k, v in zip(links, p)})
    solver = SimpleNamespace(get_links_pos=lambda links: pos[links], set_base_links_pos=set_pos)
    pool = SimpleNamespace(active=np.array([True, True, True, False]),
                           owner=np.array([1, 0, 1, 1]), links=np.arange(4))
    sim = SimpleNamespace(pool=pool, pool_log=_new_pool_log(), _tool_geom=lambda name: geom,
                          scene=SimpleNamespace(sim=SimpleNamespace(rigid_solver=solver)))
    T_a, T_b = np.eye(4), np.eye(4)
    T_b[:3, 3] = [0.0, 0.0, 0.13]
    assert FleetSimulator._carry_grains(sim, "loader", T_a, T_b) is T_b
    assert sorted(moved) == [0, 1]  # loader grain 0 and excavator grain 1; not 2 (outside), 3
    np.testing.assert_allclose(moved[1], pos[1] + [0.0, 0.0, 0.13])
    assert sim.pool_log["tool_jumps"] == 1 and sim.pool_log["carried"] == 2


def test_pool_update_gives_the_cutting_edge_velocity():
    """_pool_update hands update_tools each bucket's cutting-edge velocity (as genesis_wl and
    the terrain's spawn hooks do), not the link origin's: a pure rotation about the origin."""
    from coaria.backends.genesis_fleet import FleetSimulator, _new_pool_log
    geom = MODELS["cad_wl"].bucket
    e = np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])

    def rot_y(a):
        c, s = np.cos(a), np.sin(a)
        T = np.eye(4)
        T[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]
        return T
    got = []
    pool = SimpleNamespace(update_tools=lambda tools, dt: got.append(tools), active_volume=0.0)
    cur = [rot_y(0.0)]
    sim = SimpleNamespace(pool=pool, pool_log=_new_pool_log(), proxies={}, t=0.0,
                          terrain=SimpleNamespace(dynamic_volume=0.0), _tool_prev={},
                          _tool_geom=lambda name: geom, _tool_T=lambda name: cur[0])
    FleetSimulator._pool_update(sim, 0.05)
    cur[0] = rot_y(0.05)
    FleetSimulator._pool_update(sim, 0.05)
    want = (rot_y(0.05)[:3, :3] @ e - e) / 0.05
    for o in (0, 1):
        assert np.all(got[0][o][1].velocity == 0)
        np.testing.assert_allclose(got[1][o][1].velocity, want, atol=1e-12)
    assert np.linalg.norm(want) > 0.1  # the origin did not move: the old rule gave 0
