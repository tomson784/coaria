"""Site machines' particle mode: option validation, the particle
scenes and the T0 path, without building a Genesis scene (CPU, no GPU needed)."""
from itertools import pairwise

import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("trimesh")

from coaria.backends.genesis_site import SITE_GRANULAR_SCENES, SiteSimulator
from coaria.backends.site_scenarios import build_scenario
from coaria.robots.cad_models import CAD_MODELS

pytestmark = pytest.mark.skipif(not all(m.available() for m in CAD_MODELS.values()),
                                reason="assets/models machines not present")

GPU = {"granular": "mpm", "device": "gpu"}


@pytest.mark.parametrize("kw, msg", [
    ({"granular": "pbd", "device": "gpu"}, "MPM only"),
    ({"granular": "sph", "device": "gpu"}, "SPH / FEM"),
    ({"granular": "mpm", "device": "cpu"}, "needs device='gpu'"),
    ({**GPU, "granular_scene": "small_pile"}, "not available for cad_dozer"),
])
def test_invalid_particle_options_raise(kw, msg):
    with pytest.raises(ValueError, match=msg):
        cfg, _ = build_scenario("cad_dozer", **{"motion": "kinematic", **kw})
        SiteSimulator(cfg)


def test_particle_mode_only_for_the_machines_with_a_particle_scene():
    with pytest.raises(ValueError, match="no particle scene"):
        build_scenario("cad_backhoe20",
                       **{"motion": "kinematic", **GPU})  # 20 t class: no particle scene


@pytest.mark.parametrize("machine", sorted(SITE_GRANULAR_SCENES))
def test_particle_scene_fits_budget_and_terrain(machine):
    cfg, _ = build_scenario(machine, **{"motion": "kinematic", **GPU})
    assert cfg.granular_scene == SITE_GRANULAR_SCENES[machine][0]
    sim = SiteSimulator(cfg)  # validates the region against the terrain and the budget
    sp = sim.particle_config.spec
    assert sp.kind == "mpm" and sp.budget > 0
    if machine != "cad_truck":  # at reset the region becomes particles
        assert 0 < sp.required(sim.terrain) <= sp.budget
    else:  # the planned truck load (conveyor flow x load time) fits the budget
        assert 0.25 * 16.0 / sp.psize ** 3 < sp.budget
    assert not sim._built  # no Genesis scene in __init__


def test_t0_default_unchanged():
    """Without --granular the scenes and options are the T0 ones."""
    cfg, pol = build_scenario("cad_dozer", motion="kinematic")
    assert cfg.granular == "t0" and cfg.granular_scene == "" and cfg.granular_region is None
    assert len(cfg.piles) == 6 and len(pol.sc.passes) == 2
    sim = SiteSimulator(cfg)
    assert not sim.particles and sim.patch is None and sim.granular_summary() is None


def test_t0_baseline_on_the_particle_scene_conserves_volume():
    cfg, pol = build_scenario("cad_dozer", granular_scene="small_windrow", motion="kinematic")
    sim = SiteSimulator(cfg)
    assert not sim.particles
    v0 = sim.v0
    st = sim.state()
    for _ in range(200):  # 10 s headless
        sim.send(pol.act(st))
        st = sim.step(5)
    assert abs(sim.total_volume() - v0) <= 1e-9 * v0


def test_tailgate_hangs_plumb():
    from coaria.terrain.tool_plates import tailgate_T
    cfg, _ = build_scenario("cad_truck", **{"motion": "kinematic", **GPU})
    sim = SiteSimulator(cfg)
    box = sim.spec.extra["vessel_box"]
    V = sim.vessel_T()
    assert np.allclose(tailgate_T(V, box)[:3, :3], V[:3, :3], atol=1e-9)  # level bed: closed
    sim.q[sim.spec.joints["vessel"]] = -0.6  # tipped
    V = sim.vessel_T()
    down = tailgate_T(V, box)[:3, :3] @ np.array([0.0, 0.0, -1.0])
    assert down[2] == pytest.approx(-1.0, abs=1e-6)  # the gate plate hangs straight down
    # and it opened outwards (towards the rear, -x of the bed)
    assert (V[:3, :3].T @ down)[0] < -0.3


# ------------------------------------------------- site particle-mode logic without Genesis
# The scene step is replaced by a no-op and the particle entity by NumPy arrays, so these check
# the bookkeeping of `scene_particles` (lifecycle, T0 suppression, truck bed <-> particles, ledger),
# not the particle physics (tests/test_granular_site_genesis.py, GPU).
class _NpEntity:
    def __init__(self, n):
        self.pos = np.zeros((n, 3))
        self.vel = np.zeros((n, 3))
        self.active = np.zeros(n, bool)

    def set_particles_pos(self, p, idx):
        self.pos[np.asarray(idx)] = np.asarray(p)

    def set_particles_vel(self, v, idx):
        self.vel[np.asarray(idx)] = np.asarray(v)

    def set_particles_active(self, flags):
        self.active[:] = np.asarray(flags)

    def get_particles_pos(self):
        return self.pos

    def get_particles_active(self):
        return self.active


def _np_patch(spec):
    from coaria.backends.genesis_granular import GenesisParticlePatch

    class NpPatch(GenesisParticlePatch):
        def __init__(self):  # no Genesis: the attributes of GenesisParticlePatch.__init__
            self.spec, self.state, self.surface_revision, self.n_active = spec, "idle", 0, 0
            self._surface = self._pos = None
            self.in_bucket_volume, self.nonfinite, self.want_overlay = 0.0, 0, False
            self.entity = _NpEntity(spec.budget)
            self.stats = {k: 0.0 for k in ("read_ms", "to_payload_m3", "to_ground_m3",
                                            "to_outside_m3", "converted_m3", "converted_last_m3",
                                            "remainder_m3", "to_held_m3")}
            self.stats.update(activations=0, releases=0, reads=0, n_outside=0,
                              active_mismatch=0, activate_ms=[], release_ms=[])

        def _t(self, a, dtype=None):
            return np.asarray(a)

        def _idx(self, n):
            return np.arange(n)

        def _idx_of(self, idx):
            return np.asarray(idx)

        def _upload_flags(self, mask):
            self.entity.active[:] = mask

    return NpPatch()


class _Drives:
    """Tool proxy that keeps where it was driven from and to."""

    def __init__(self):
        self.log, self.drive_ms = [], 0.0

    def drive(self, T_a, T_b, dt):
        self.log.append((T_a, T_b))

    def clear_stats(self):
        pass

    def check(self):
        return 0.01, 0.0

    def pose(self):
        return self.log[-1][1]

    def summary(self):
        return {}


def _sim_without_genesis(machine, **kw):
    from types import SimpleNamespace
    cfg, pol = build_scenario(machine, **{"motion": "kinematic", **GPU, **kw})
    sim = SiteSimulator(cfg)
    host = sim._host
    parts, host._physics = host.particles, SimpleNamespace(step=lambda: None, apply_reactions=lambda: None,
                                                           drop_reactions=lambda: None,
                                                           restart=lambda: None, scene=None,
                                                           grip=None, ground_grip="fixed")
    parts.patch = _np_patch(sim.particle_config.spec)
    for t in parts.tools:
        t.proxies = {part: _Drives() for part in parts._plates(t)}
        if t.spec.scheme == "cut":
            t.feeder = parts._feeder(t)
    sim._built, sim._built_resistance = True, cfg.resistance  # no cameras: step() draws nothing
    sim.reset()  # backhoe: the small pile becomes particles
    return sim, pol


def test_backhoe_t0_suppressed_in_patch_and_ledger_exact():
    from coaria.terrain.protocol import ledger_errors
    sim, pol = _sim_without_genesis("cad_backhoe")
    t, pt = sim.terrain, sim.patch
    assert pt.state == "active" and t.dynamic_volume == pytest.approx(pt.held_volume(), rel=1e-12)
    assert sim.gt.patch_state == "active" and sim.gt.particles_active == pt.n_active
    h0 = t.height.copy()
    st = sim.state()
    for _ in range(160):  # 8 s: the bucket digs into the (now empty) pile region
        sim.send(pol.act(st))
        st = sim.step(5)
    log = sim._host.particles.tools[0].proxies["bucket"].log
    assert len(log) == 800 and sim.gt.proxy_err_m == 0.01  # every tick, from where it was left
    assert all(a[1] is b[0] for a, b in pairwise(log))
    assert np.allclose(log[-1][1], sim.unit.tool_T())
    assert sim.granular_log["t0_suppressed_ticks"] > 0
    assert t.payload_volume == 0.0  # T0 interact was off inside the region
    assert np.isfinite(t.height).all()
    assert sim.granular_log["ledger_checks"] > 0 and sim.granular_log["ledger_errors"] == 0
    sim.release_patch()  # the (unmoved) particles go back to the ground cells
    assert pt.state == "idle" and t.dynamic_volume == 0.0 and sim.gt.patch_state == "idle"
    assert ledger_errors(t, sim.v0) == [] and sim.granular_log["ledger_errors"] == 0
    assert np.abs(t.height - h0).max() < 1.0  # back on the pile cells, nothing lost


def test_the_proxy_of_a_simulated_tool_starts_at_its_pose_of_now():
    from types import SimpleNamespace

    from coaria.terrain.tool_plates import extrapolate_pose
    sim, _ = _sim_without_genesis("cad_backhoe")
    parts, px = sim._host.particles, _Drives()
    a, b = np.eye(4), np.eye(4)
    b[0, 3] = 0.01
    parts._drive(SimpleNamespace(proxies={"bucket": px}, T_prev={"bucket": a},
                                 member=SimpleNamespace(dynamic=True, kind="excavator")),
                 {"bucket": b})
    (now, nxt), = px.log
    assert np.allclose(now, b) and np.allclose(nxt, extrapolate_pose(a, b))
    assert nxt[0, 3] == pytest.approx(0.02)


def test_the_look_and_the_lidars_can_change_until_the_build():
    cfg, _ = build_scenario("cad_backhoe", motion="kinematic", **GPU)
    sim = SiteSimulator(cfg)
    parts = sim._host.particles
    assert not parts.overlay and not parts.pc.show_proxy
    sim.cfg.granular_show_proxy, sim.cfg.granular_vis = True, "levelset"
    sim.cfg.lidars = ("roof",)
    sim._host._take_config()
    assert parts.overlay and parts.pc.show_proxy and parts.pc.opts.vis == "levelset"
    assert sim.particle_config is parts.pc


def _two_machines(digger, pose, tool):
    from coaria.backends.genesis_granular import GranularOptions
    from coaria.backends.genesis_site import Pile
    from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
    from coaria.backends.scene_particles import ParticleConfig, ParticleTool
    from coaria.terrain.granular import GranularPatchSpec
    pc = ParticleConfig({"digger": ParticleTool(tool, start="reset")},
                        GranularPatchSpec("mpm", (3.0, -2.0, 7.0, 2.0), 0.0, 6.0, 0.05, 40000),
                        GranularOptions(kind="mpm", margin=0.0))
    sc = MachineScene(MachineSceneConfig(
        machines=(MachineEntry("digger", digger, pose, motion="kinematic"),
                  MachineEntry("truck", "cad_truck", (5.0, 8.0, 0.0), motion="kinematic")),
        piles=(Pile((5.0, 0.0), 1.2, 0.8),), grain_pool=0, device="gpu", particles=pc))
    parts = sc._particles
    parts.patch = _np_patch(pc.spec)
    return sc, parts


def test_particles_that_fall_into_the_bed_of_another_machine_join_its_load():
    from coaria.terrain.granular_lifecycle import to_world
    sc, parts = _two_machines("cad_backhoe", (0.0, 0.0, 0.0), "region")
    parts.restart(sc.terrain, sc._volumes)
    truck = sc.machines["truck"]
    n, total = parts.patch.n_active, sc.terrain.total_volume()
    (x0, x1), (y0, y1), fz = truck.unit.spec.extra["vessel_box"]
    k = 50
    parts.patch.entity.pos[:k] = to_world(np.array([[(x0 + x1) / 2, (y0 + y1) / 2, fz + 0.3]]),
                                          truck.bed.T)
    parts.after_step(sc._volumes)
    assert parts.patch.n_active == n - k
    assert truck.bed.load.volume == pytest.approx(k * 0.05 ** 3)
    assert sc.terrain.total_volume() + truck.bed.load.volume == pytest.approx(total)
    assert parts.log["captured_m3"] == {"truck": pytest.approx(k * 0.05 ** 3)}
    assert parts.log["ledger_checks"] == 1 and parts.log["ledger_errors"] == 0


def test_a_jump_of_a_kinematic_wheel_loader_throws_no_particles():
    _, parts = _two_machines("cad_wl", (-3.0, 0.0, 0.0), "cut")
    (t,), px, got = parts.tools, _Drives(), []
    t.proxies, a, b = {"bucket": px}, np.eye(4), np.eye(4)
    b[2, 3] = 0.13  # in one tick
    parts.patch.carry = lambda sel, *T: got.append((sel, *T)) or 3
    t.T_prev = {"bucket": a}
    parts._drive(t, {"bucket": b})
    assert px.log[0][0] is b and px.log[0][1] is b
    (sel, T_a, T_b), = got
    assert T_a is a and T_b is b
    prof = np.asarray(t.member.unit.tool_geometry.profile_xz)
    p = np.array([[prof[:, 0].mean(), 0.0, prof[:, 1].min() + 0.02]])
    far = p + [[0.0, 0.0, 50.0]]
    assert sel(p)[0] and not sel(far)[0]  # those in the bucket where it was
    from coaria.backends.parts.loader_kinematics import _calm_pose
    assert parts._feeder(t).calm is _calm_pose


def test_a_released_patch_keeps_what_the_bucket_held_before():
    """The T0 payload stays in the tool beside the particles it holds, and the total volume."""
    sim, _ = _sim_without_genesis("cad_backhoe")
    t, pt = sim.terrain, sim.patch
    t.payload_volume = 0.01
    sim._host.particles._v0 += 0.01
    total = sim.total_volume()
    T, g = sim.unit.tool_T(), sim.spec.tool.geometry
    prof = np.asarray(g.profile_xz)
    k = 20  # these are in the bucket
    pt.entity.pos[:k] = T[:3, 3] + T[:3, :3] @ np.array([prof[:, 0].mean(), 0.0,
                                                         prof[:, 1].mean()])
    sim.release_patch()
    assert sim.granular_log["events"][-1][-1]["held_m3"] == pytest.approx(k * 0.05 ** 3, abs=1e-4)
    assert t.payload_volume == pytest.approx(0.01 + k * 0.05 ** 3)
    assert sim.total_volume() == pytest.approx(total, rel=1e-12)
    assert sim.granular_log["ledger_errors"] == 0


@pytest.mark.parametrize("machine, spawn", [("cad_backhoe", "cut"), ("cad_dozer", "bucket")])
def test_what_a_tool_cuts_becomes_particles(machine, spawn):
    sim, pol = _sim_without_genesis(machine, granular_scheme="cut", granular_spawn=spawn)
    assert sim.patch.n_active == 0
    st, most = sim.state(), 0
    for _ in range(200):
        sim.send(pol.act(st))
        st = sim.step(5)
        most = max(most, sim.patch.n_active)
    assert most > 0 and sim.granular_log["ledger_errors"] == 0
    assert sim.terrain.cut_sink is None  # only while its machine works
    sim.patch.opts = sim.particle_config.opts
    s = sim.granular_summary()
    assert s["spawn"] == ("front" if machine == "cad_dozer" else spawn) and s["scheme"] == "cut"
    sim.release_patch()
    assert sim.total_volume() == pytest.approx(sim.v0, rel=1e-9)


def test_truck_dump_vessel_particles_bed_ground_ledger():
    from coaria.terrain.granular_lifecycle import to_frame, to_world
    from coaria.terrain.protocol import ledger_errors
    sim, pol = _sim_without_genesis("cad_truck")
    t, pt, ves = sim.terrain, sim.patch, sim.vessel
    host = sim._host
    parts, bed = host.particles, host.member.bed
    (tool,) = parts.tools
    jv = sim.spec.joints["vessel"]
    assert pt.state == "idle"
    sim.x = pol.sc.dump_x  # base at the dump spot: the bed is inside the particle domain
    sim.unit.place_base(sim.terrain)
    (bx0, bx1), _, fz = sim.spec.extra["vessel_box"]
    ves.add_segment(np.array([bx0 + 0.8, 0.0, fz]), np.array([bx1 - 0.8, 0.0, fz]), 2.0)
    parts._v0 = sim.v0 = sim.total_volume()
    v_load = ves.volume

    def tick():
        parts.before_step()
        parts.after_step(host._volumes)

    # bed down: nothing happens; a stale failed attempt is cleared
    tool.failed = True
    tick()
    assert pt.state == "idle" and not tool.failed
    # tip start (0.10 rad/s): the load becomes particles with the rigid bed velocity
    sim.q[jv] = -0.049
    tool.T_prev = tool.targets()
    sim.q[jv] = -0.050 - 1e-3
    Va, Vb = tool.T_prev["bed"], tool.targets()["bed"]
    tick()
    assert pt.state == "active" and pt.n_active > 1000
    n = pt.n_active
    assert ves.volume == pytest.approx(v_load - n * 0.05 ** 3, abs=1e-9)
    assert t.dynamic_volume == pytest.approx(n * 0.05 ** 3, rel=1e-12)
    pos, vel = pt.entity.pos[:n], pt.entity.vel[:n]
    expect = (to_world(to_frame(pos, Va), Vb) - pos) / sim.dt
    assert np.abs(vel - expect).max() < 1e-3 * max(1.0, np.abs(expect).max())
    assert np.abs(expect).max() > 0.01  # the bed really moves
    # while the load is particles the T0 pour is off, even fully tipped
    sim.q[jv] = -0.6
    vb = ves.volume
    bed.pours = parts.pours(host.member)
    bed.tick(sim.dt, t)
    assert not bed.pours and ves.volume == vb
    # the load "slid": the rear half lies on the ground behind the bed, a few are lost
    V = tool.targets()["bed"]
    p = to_frame(pos, Va)
    rear = p[:, 0] < np.median(p[:, 0])
    w = to_world(p, V)
    w[rear] = np.c_[w[rear, 0] - 2.0, w[rear, 1], np.full(rear.sum(), 0.05)]
    w[:3] = np.nan
    pt.entity.pos[:n] = w
    sim.q[jv] = -0.01  # bed down again: release (held -> vessel, others -> ground)
    tick()
    assert pt.state == "idle" and t.dynamic_volume == 0.0 and parts.pours(host.member)
    ev = sim.granular_log["events"][-1]
    assert ev[0] == "release" and ev[3]["held_m3"] > 0 and ev[3]["ground_m3"] > 0
    assert pt.stats["n_outside"] == 3  # the non-finite ones, counted, not dropped
    assert ledger_errors(t, sim.v0, extra_volume=ves.volume) == []
    assert sim.granular_log["ledger_errors"] == 0
