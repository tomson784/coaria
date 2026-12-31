"""Integration: Genesis + T0 terrain scoop cycle. Skipped when Genesis is not installed."""
import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("genesis")
pytest.importorskip("torch")

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig, _np
from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy


def test_cad_wl_scoop_cycle_fills_bucket_climbs_pile_and_conserves_volume():
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", material="soil"))
    ticks = be.cfg.physics_hz // 20
    pol = WheelLoaderDigPolicy(ticks * be.tick_ns,
                               DigParams(dig_boom=0.02, approach_distance=5.23, dump=False))
    be.connect()
    try:
        obs = be.reset()
        v0 = be.terrain.total_volume()
        peak = support = 0.0
        for _ in range(20 * 14):
            be.send_action(pol.act(obs))
            obs = be.step(ticks)
            peak = max(peak, be.ground_truth().payload_mass)
            support = max(support, float(be.ground_truth().wheel_support_h.max()))
            if pol.phase == "done":
                break
        assert pol.phase == "done", pol.log
        assert peak > 2000.0  # kg, provisional scenario expectation
        assert support > 0.05  # front wheels were carried by the pile support patches
        assert be.terrain.total_volume() == pytest.approx(v0, rel=1e-9)
        # observation carries no ground truth
        assert obs.sensors == ()
        # stale action is rejected
        with pytest.raises(ValueError):
            be.send_action(pol.act(obs).__class__(obs.stamp, obs.stamp.ns + 1, 0))
    finally:
        be.disconnect()


def test_coarse_rock_pool_keeps_ledger():
    cfg = GenesisWLConfig(model="cad_wl", material="coarse_rock", grain_pool=24)
    be = GenesisWheelLoaderBackend(cfg)
    ticks = be.cfg.physics_hz // 20
    pol = WheelLoaderDigPolicy(ticks * be.tick_ns,
                               DigParams(dig_boom=0.02, approach_distance=5.23, dump=True))
    be.connect()
    try:
        obs = be.reset()
        v0 = be.terrain.total_volume()
        for _ in range(20 * 20):
            be.send_action(pol.act(obs))
            obs = be.step(ticks)
            if pol.phase == "done":
                break
        assert pol.phase == "done", pol.log
        assert be.grains.stats["spawned"] > 0
        # wheel support on the pile is checked in the soil test: in coarse rock the machine stops
        # before its front wheels reach the pile toe
        assert be.terrain.total_volume() == pytest.approx(v0, rel=1e-9)
    finally:
        be.disconnect()


def test_rock_pool_opt_out_is_t0_only_with_a_solid_bucket():
    """grain_pool=0: no grain pool, the closed bucket hull as before."""
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", material="soil", grain_pool=0))
    be.connect()
    try:
        be.reset()
        assert be.grains is None and not be.hollow_bucket
        assert be.terrain.cut_sink is None and be.terrain.dynamic_volume == 0.0
    finally:
        be.disconnect()


@pytest.mark.parametrize("cohesion", [1.0, 0.0], ids=["bonded", "dry"])
def test_soil_grains_attract_each_other_in_the_scene(cohesion):
    """Soil grain bonds (GrainSpec cohesion, applied as external forces): two clods released
    side by side in the air close their horizontal gap while falling; dry grains
    (grain_cohesion=0, same release) keep it."""
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", material="soil", grain_pool=4,
                                                   scenery=False, grain_cohesion=cohesion))
    be.connect()
    try:
        be.reset()
        rk = be.grains
        assert rk.cohesive == (cohesion > 0) and be.hollow_bucket
        idx = np.array([0, 1])
        gap0 = 0.01
        x1 = rk.r_eq[0] + rk.r_eq[1] + gap0
        pos = np.array([[-40.0, 30.0, 6.0], [-40.0 + x1, 30.0, 6.0]])
        rk._set(idx, pos, np.zeros((2, 3)))
        rk.active[idx] = True
        solver = be.scene.sim.rigid_solver
        solver.set_dofs_velocity(np.zeros(12), rk.dofs[:12])  # no spin
        for _ in range(20):  # 0.2 s, apply_cohesion every tick as in step()
            rk.apply_cohesion(1.0 / be.cfg.physics_hz)
            be.scene.step()
        p = _np(solver.get_links_pos(rk.links[idx]))
        dx = p[1, 0] - p[0, 0]
        if cohesion > 0:
            assert dx < x1 - 0.005  # pulled together (bond ~ clod weight)
            assert rk.cohesion_wall_s > 0
        else:
            assert abs(dx - x1) < 0.001  # no drift without bonds
    finally:
        rk.active[:] = False
        be.disconnect()


def test_parked_rocks_are_hidden_from_cameras_only():
    """Parked pool rocks are not drawn (display only); the physics and the ledger are unchanged."""
    cfg = GenesisWLConfig(model="cad_wl", material="coarse_rock", grain_pool=8, cameras=("chase",),
                          camera_res=(64, 36), scenery=False, shadow=False)
    be = GenesisWheelLoaderBackend(cfg)
    be.connect()
    try:
        be.reset()
        rocks = be.grains
        rocks.active[:3] = True  # as if three rocks had been spawned
        be._render_cameras()
        be._render_cameras()  # nodes exist after the first render
        vis = be._host.view.grain_visibility
        assert vis.shown is not None and list(vis.shown) == [True] * 3 + [False] * 5
        nodes = vis._nodes()
        # hidden: draw count zero in the renderer's table (prim_cull), no table rebuild
        jit = be.vis.scene.visualizer.context.jit
        drawn = [all(jit.n_indices[jit._primitive_index[p]] != 0
                     for g in gs_ for p in nodes[g].mesh.primitives) for gs_ in vis.vgeoms]
        assert drawn == [True] * 3 + [False] * 5
        rocks.active[3] = True  # shown again: its full draw count back
        be._render_cameras()
        drawn = [all(jit.n_indices[jit._primitive_index[p]] != 0
                     for g in gs_ for p in nodes[g].mesh.primitives) for gs_ in vis.vgeoms]
        assert drawn == [True] * 4 + [False] * 4
    finally:
        rocks.active[:] = False
        be.disconnect()


def test_photo_quality_frames_keep_the_configured_resolution():
    """The photo preset renders at 2x (supersampling) with depth (sky / haze); the frame handed
    to the Observation is still camera_res, uint8."""
    cfg = GenesisWLConfig(model="cad_wl", cameras=("chase",), camera_res=(64, 36), scenery=False,
                          render_quality="camera", render_randomize=True, grain_pool=0)
    be = GenesisWheelLoaderBackend(cfg)
    be.connect()
    try:
        be.reset()
        be._render_cameras()
        rgb, _ = be._frames["chase"]
        assert rgb.shape == (36, 64, 3) and rgb.dtype == np.uint8
        assert be.vis.cams["chase"].res == (128, 72)
        assert be.vis.pipe.models["chase"].p is not None
    finally:
        be.disconnect()


def test_reconnect_reset_and_prepare_reproduce_the_first_dig_with_the_grain_pool():
    """Rigid grain pool on (the default): a second episode on the same backend, after
    disconnect / connect, and a third after reset with prepare_next_tick between the steps (as
    the lockstep ROS 2 bridge does), give bit-identical machine commands and pool state.
    Two things would break this: the pool's spawn-rate remainder (0.2 grain) surviving the
    reset, and the grains spawned by a prepared tick being written to the solver before the
    command. Either moves the curl switch 4.80 -> 4.82 s (the ROS 2 lockstep-vs-direct tests)."""
    from coaria.control import TargetTracker, observation_from_feedback
    be = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", material="soil",
                                                   control_mode="machine"))
    period = 20_000_000

    def episode(prepare=False):
        obs, tr, pol = be.observe(), TargetTracker(), WheelLoaderDigPolicy(period)
        cmds = []
        for k in range(300):  # 6 s: past the first grain spawns and the curl switch (4.8 s)
            cmd = tr.command(obs.machine, pol.act(observation_from_feedback(obs.machine)))
            cmds.append((cmd.stamp.ns, cmd.sequence, cmd.values))
            be.send_command(cmd)
            obs = be.step(period // be.tick_ns)
            if prepare and k < 299:  # (a prepared last tick would already be in the stats)
                assert be.prepare_next_tick()
        rk = be.grains
        pos = _np(be.scene.sim.rigid_solver.get_links_pos(rk.links))
        return cmds, pol.log, dict(rk.stats), rk.active.copy(), pos, rk._rate_acc

    assert be.cfg.grain_pool > 0
    be.connect()
    try:
        first = episode()
        assert first[2]["spawned"] > 0 and "curl" in [ph for _, ph in first[1]]
        be.disconnect()
        be.connect()
        second = episode()
        be.reset()
        third = episode(prepare=True)
    finally:
        be.disconnect()
    for other in (second, third):
        assert other[0] == first[0] and other[1] == first[1] and other[2] == first[2]
        assert np.array_equal(other[3], first[3]) and np.array_equal(other[4], first[4])
        assert other[5] == first[5]
