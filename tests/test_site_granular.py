"""Site machines' particle mode: option validation, the particle
scenes and the T0 path, without building a Genesis scene (CPU, no GPU needed)."""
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
    sp = sim._gspec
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
    cfg, _ = build_scenario("cad_truck", **{"motion": "kinematic", **GPU})
    sim = SiteSimulator(cfg)
    V = sim.vessel_T()
    G = sim._gate_T(V)
    assert np.allclose(G[:3, :3], V[:3, :3], atol=1e-9)  # level bed: closed
    sim.q[sim.spec.joints["vessel"]] = -0.6  # tipped
    V = sim.vessel_T()
    G = sim._gate_T(V)
    down = G[:3, :3] @ np.array([0.0, 0.0, -1.0])
    assert down[2] == pytest.approx(-1.0, abs=1e-6)  # the gate plate hangs straight down
    # and it opened outwards (towards the rear, -x of the bed)
    assert (V[:3, :3].T @ down)[0] < -0.3


# ------------------------------------------------- site particle-mode logic without Genesis
# The scene step is replaced by a no-op and the particle entity by NumPy arrays, so these check
# the genesis_site bookkeeping (lifecycle, T0 suppression, truck vessel <-> particles, ledger),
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

        def _set_active(self, n):
            self.entity.active[:] = False
            self.entity.active[:n] = True

    return NpPatch()


class _NoProxy:
    def drive(self, *a):
        pass

    def check(self):
        return 0.0, 0.0


def _sim_without_genesis(machine):
    from types import SimpleNamespace
    cfg, pol = build_scenario(machine, **{"motion": "kinematic", **GPU})
    sim = SiteSimulator(cfg)
    sim._proxy_def = sim._proxy_plates()
    sim.proxies = {n: _NoProxy() for n in sim._proxy_def}
    sim.patch = _np_patch(sim._gspec)
    sim.scene = SimpleNamespace(step=lambda: None)
    sim._built = True  # no cameras in these configs: step() renders nothing
    sim.reset()  # _granular_reset (backhoe: the small pile becomes particles)
    return sim, pol


def test_backhoe_t0_suppressed_in_patch_and_ledger_exact():
    from coaria.terrain.protocol import ledger_errors
    sim, pol = _sim_without_genesis("cad_backhoe")
    t, pt = sim.terrain, sim.patch
    assert pt.state == "active" and t.dynamic_volume == pytest.approx(pt.held_volume(), rel=1e-12)
    h0 = t.height.copy()
    st = sim.state()
    for _ in range(160):  # 8 s: the bucket digs into the (now empty) pile region
        sim.send(pol.act(st))
        st = sim.step(5)
    assert sim.granular_log["t0_suppressed_ticks"] > 0
    assert t.payload_volume == 0.0  # T0 interact was off inside the region
    assert np.isfinite(t.height).all()
    assert sim.granular_log["ledger_checks"] > 0 and sim.granular_log["ledger_errors"] == 0
    sim.release_patch()  # the (unmoved) particles go back to the ground cells
    assert pt.state == "idle" and t.dynamic_volume == 0.0
    assert ledger_errors(t, sim.v0) == [] and sim.granular_log["ledger_errors"] == 0
    assert np.abs(t.height - h0).max() < 1.0  # back on the pile cells, nothing lost


def test_truck_dump_vessel_particles_bed_ground_ledger():
    from coaria.terrain.granular_lifecycle import to_frame, to_world
    from coaria.terrain.protocol import ledger_errors
    sim, pol = _sim_without_genesis("cad_truck")
    t, pt, ves = sim.terrain, sim.patch, sim.vessel
    jv = sim.spec.joints["vessel"]
    assert pt.state == "idle"
    sim.x = pol.sc.dump_x  # base at the dump spot: the bed is inside the particle domain
    sim._place_base()
    (bx0, bx1), _, fz = sim.spec.extra["vessel_box"]
    ves.add_segment(np.array([bx0 + 0.8, 0.0, fz]), np.array([bx1 - 0.8, 0.0, fz]), 2.0)
    sim.v0 = sim.total_volume()
    v_load = ves.volume
    # bed down: nothing happens; a stale failed attempt is cleared
    sim._truck_failed = True
    sim._granular_tick(sim.dt)
    assert pt.state == "idle" and not sim._truck_failed
    # tip start (0.10 rad/s): the load becomes particles with the rigid bed velocity
    sim.q[jv] = -0.049
    sim._T_prev = sim._proxy_targets()
    sim.q[jv] = -0.050 - 1e-3
    Va, Vb = sim._T_prev["bed_proxy"], sim._proxy_targets()["bed_proxy"]
    sim._granular_tick(sim.dt)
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
    sim._dump_truck_tick(sim.dt)
    assert ves.volume == vb
    # the load "slid": the rear half lies on the ground behind the bed, a few are lost
    V = sim._proxy_targets()["bed_proxy"]
    p = to_frame(pos, Va)
    rear = p[:, 0] < np.median(p[:, 0])
    w = to_world(p, V)
    w[rear] = np.c_[w[rear, 0] - 2.0, w[rear, 1], np.full(rear.sum(), 0.05)]
    w[:3] = np.nan
    pt.entity.pos[:n] = w
    sim.q[jv] = -0.01  # bed down again: release (held -> vessel, others -> ground)
    sim._granular_tick(sim.dt)
    assert pt.state == "idle" and t.dynamic_volume == 0.0
    ev = sim.granular_log["events"][-1]
    assert ev[0] == "release" and ev[3]["held_m3"] > 0 and ev[3]["ground_m3"] > 0
    assert pt.stats["n_outside"] == 3  # the non-finite ones, counted, not dropped
    assert ledger_errors(t, sim.v0, extra_volume=ves.volume) == []
    assert sim.granular_log["ledger_errors"] == 0
