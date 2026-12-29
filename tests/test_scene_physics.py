"""`MachineScene` with machines in the dynamic motion model: against the single-machine simulator,
and simulated machines that meet. Genesis on the CPU."""
import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")
pytest.importorskip("genesis")

from scene_haul import check_haul, haul_config, run_haul

from coaria.backends.genesis_site import Pile, SiteSimulator
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
from coaria.backends.site_joint import SiteJointBackend
from coaria.backends.site_scenarios import build_scenario
from coaria.robots.cad_models import CAD_MODELS
from coaria.robots.registry import list_machines

PILE = Pile((6.0, 0.0), 2.0, 1.1, 0.5)
STEPS, TICKS = 60, 5


@pytest.fixture(autouse=True)
def _models_present():
    if not all(CAD_MODELS[m].available() for m in list_machines()):
        pytest.skip("assets/models not present")


def _command(schema, obs, k):
    """Scripted inputs by step: none first, dig and drive, a gap in which the command expires,
    back off."""
    if k < 3 or 35 <= k < 42:
        return None
    work, drive = (0.4, 0.3) if k < 35 else (-0.3, -0.3)
    f = {c.name: work if f"{c.name}_position" in schema._out_index else drive
         for c in schema.inputs}
    return schema.command(obs.stamp, obs.stamp.ns + 100_000_000, k,
                          **{c.name: f[c.name] * (c.hi if f[c.name] > 0 else -c.lo)
                             for c in schema.inputs})


def _record(schema, obs, send, step, terrain):
    out = []
    for k in range(STEPS):
        if (cmd := _command(schema, obs, k)) is not None:
            send(cmd)
        obs = step()
        out.append((np.array(obs.machine.values), terrain().height.copy()))
    return out


def _same(a, b):
    return all((x == y).all() and (h == g).all() for (x, h), (y, g) in zip(a, b, strict=True))


def _scene(tmp_path, *machines, piles=(PILE,), **kw):
    scene = MachineScene(MachineSceneConfig(machines=machines, piles=piles,
                                            out_dir=str(tmp_path / "scene"), **kw))
    scene.connect()
    return scene


def _episode(scene, name="m"):
    m = scene.machines[name]
    return _record(m.schema, scene.reset()[name], m.send_command,
                   lambda: scene.step(TICKS)[name], lambda: scene.terrain)


@pytest.mark.parametrize("model, resistance", [
    ("cad_backhoe", "simple"), ("cad_dozer", "simple"), ("cad_truck", "simple"),
    ("cad_backhoe", "wedge"), ("cad_backhoe20", "wedge"), ("cad_dozer", "wedge")])
def test_alone_as_in_the_single_machine_simulator(model, resistance, tmp_path):
    scene = _scene(tmp_path, MachineEntry("m", model, motion="dynamic"), resistance=resistance)
    v0 = scene.total_volume()
    assert scene._physics.scene.visualizer.rasterizer._renderer is None  # no GL context of its own
    first = _episode(scene)
    assert scene.total_volume() == pytest.approx(v0, rel=1e-9)
    assert _same(first, _episode(scene))  # a reset leaves nothing of the episode before
    assert max(np.abs(v).max() for v, _ in first) > 0.1

    cfg, _ = build_scenario(model, grain_pool=0, motion="dynamic", material=scene.cfg.material,
                            out_dir=str(tmp_path / "alone"))
    cfg.start, cfg.conveyor, cfg.resistance = (0.0, 0.0, 0.0), None, resistance
    cfg.piles, cfg.cell = [PILE], scene.cfg.cell
    cfg.terrain_origin, cfg.terrain_size = scene.cfg.terrain_origin, scene.cfg.terrain_size
    alone = SiteJointBackend(SiteSimulator(cfg))
    alone.connect()
    assert _same(first, _record(alone.schema, alone.reset(seed=0), alone.send_command,
                                lambda: alone.step(TICKS), lambda: alone.sim.terrain))


def test_sensors_of_simulated_machines(tmp_path):
    """A suite and a LiDAR measure as on the single machine; those of a wheel loader match its
    simulated body."""
    pytest.importorskip("yaml")
    from coaria.machine_io import SensorSuiteBackend, find_suite, load_suite
    entry = MachineEntry("m", "cad_backhoe", motion="dynamic", lidars=("roof",),
                         sensor_suite="cad_backhoe_basic")
    loader = MachineEntry("w", "cad_wl", (-8.0, 9.0, 0.0), "dynamic",
                          sensor_suite="cad_wl_basic")
    scene = _scene(tmp_path, entry, loader)
    c = scene.cfg
    cfg, _ = build_scenario("cad_backhoe", grain_pool=0, motion="dynamic", material=c.material,
                            out_dir=str(tmp_path / "alone"))
    cfg.start, cfg.conveyor, cfg.piles, cfg.cell = (0.0, 0.0, 0.0), None, [PILE], c.cell
    cfg.terrain_origin, cfg.terrain_size = c.terrain_origin, c.terrain_size
    cfg.lidars, cfg.lidar_wait = ("roof",), True
    sim = SiteJointBackend(SiteSimulator(cfg))
    sim.enable_lidar_drain()
    alone = SensorSuiteBackend(sim, load_suite(find_suite("cad_backhoe_basic")))
    alone.connect()
    obs, ref = scene.reset(), alone.reset()
    assert len(obs["m"].sensors) == 0
    m, w = scene.machines["m"], scene.machines["w"]
    speed = []
    for k in range(20):
        if (cmd := _command(m.schema, obs["m"], k)) is not None:
            m.send_command(cmd)
            alone.send_command(_command(m.schema, ref, k))
        st = obs["w"].stamp
        w.send_command(w.schema.command(st, st.ns + 100_000_000, k, **dict.fromkeys(
            w.drives, 1.0 / w.unit.spec.wheel_radius)))
        obs, ref = scene.step(TICKS), alone.step(TICKS)
        got = [f for f in obs["m"].sensors if f.name != "lidar_roof"]
        assert [(f.name, f.stamp.ns) for f in got] == [(f.name, f.stamp.ns) for f in ref.sensors]
        for a, b in zip(got, ref.sensors, strict=True):  # another body in the solver: round-off
            assert a.payload == pytest.approx(b.payload, rel=1e-3, abs=2e-2), a.name
        clouds = [f.payload for f in obs["m"].sensors if f.name == "lidar_roof"]
        assert len(clouds) == len(sim.drain_lidar()) == (k % 2)
        speed += [f.payload[0] for f in obs["w"].sensors if f.name == "wheel_speed"]
    assert np.mean(speed[-10:]) == pytest.approx(1.0, abs=0.1)
    rear = scene._sensors.by_name["w"].taps(scene.stamp()).links["rear_body"]
    r = w.unit.entity
    from coaria.backends.parts.taps import rear_offset
    base = w.unit.base_T()
    assert rear.pos == pytest.approx(base[:3, 3] + base[:3, :3] @ rear_offset(
        w.unit.kin, w.unit.spec))
    assert rear.lin_vel[0] == pytest.approx(float(r.get_vel()[0]), abs=0.05)


def test_wheel_loader_digs_and_a_camera_changes_nothing(tmp_path):
    entry = MachineEntry("m", "cad_wl", motion="dynamic")
    scene = _scene(tmp_path, entry)
    v0 = scene.total_volume()
    first = _episode(scene)
    obs = scene.observe()["m"]
    values = scene.machines["m"].schema.named(obs.machine.values, outputs=True)
    assert values["boom_joint_position"] > 0.02
    assert scene.total_volume() == pytest.approx(v0, rel=1e-9)
    assert _same(first, _episode(scene))
    seen = _scene(tmp_path, entry, cameras=("follow_m",), camera_res=(160, 90))
    assert _same(first, _episode(seen))
    assert seen.frames["follow_m"].std() > 5.0


def test_two_machines_dig_one_pile_against_the_wedge(tmp_path):
    """Both feel the soil, without sudden losses of the force, and none of it is lost."""
    pile = Pile((7.0, 0.0), 3.0, 1.5, 0.5)
    scene = _scene(tmp_path, MachineEntry("a", "cad_wl", (-3.0, 0.0, 0.0), "dynamic"),
                   MachineEntry("b", "cad_wl", (17.0, 0.0, np.pi), "dynamic"), piles=(pile,),
                   resistance="wedge")
    v0, obs = scene.total_volume(), scene.observe()
    force = {n: [] for n in scene.machines}
    tick = scene._tick

    def logged():
        tick()
        for n, m in scene.machines.items():
            force[n].append(m.unit.reaction_last)
    scene._tick = logged
    for k in range(100):
        for n, m in scene.machines.items():
            st = obs[n].stamp
            m.send_command(m.schema.command(st, st.ns + 100_000_000, k, **dict.fromkeys(
                m.drives, (0.8 if k < 50 else 0.0) / m.unit.spec.wheel_radius), boom_joint=0.0,
                bucket_joint=0.3 if k > 45 else 0.0))
        obs = scene.step(TICKS)
    assert scene.total_volume() == pytest.approx(v0, rel=1e-9)
    for n, m in scene.machines.items():
        f = np.array(force[n])
        assert m.payload_volume > 0.3 and f.max() > 3e4
        assert np.diff(f).min() > -5e4
        assert abs(m.unit.pitch_max) < np.radians(3.0)


def test_simulated_machines_push_each_other_and_pass_a_kinematic_one(tmp_path):
    ms = (MachineEntry("dozer", "cad_dozer", (0.0, 0.0, 0.0), "dynamic"),
          MachineEntry("digger", "cad_backhoe", (7.5, 0.0, 0.0), "dynamic"),
          MachineEntry("loader", "cad_wl", (0.0, 8.0, 0.0), "dynamic"),
          MachineEntry("ghost", "cad_backhoe", (9.0, 8.0, 0.0), "kinematic"))
    scene = _scene(tmp_path, *ms, piles=())
    start = {n: g["pose"][0] for n, g in scene.ground_truth().items()}
    obs = scene.observe()
    for k in range(160):
        for n in ("dozer", "loader"):
            m, st = scene.machines[n], obs[n].stamp
            hi = {c.name: c.hi for c in m.schema.inputs}
            m.send_command(m.schema.command(st, st.ns + 100_000_000, k,
                                            **{d: 0.5 * hi[d] for d in m.drives}))
        obs = scene.step(TICKS)
    moved = {n: g["pose"][0] - start[n] for n, g in scene.ground_truth().items()}
    assert moved["dozer"] > 4.0 and moved["loader"] > 6.0
    assert moved["digger"] > 1.0  # pushed: it got no command
    assert moved["ghost"] == 0.0
    met = scene.machine_contacts()
    assert {"dozer/digger", "loader/ghost"} <= set(met)


def test_a_simulated_truck_is_filled_and_tips(tmp_path):
    scene = MachineScene(haul_config("dynamic", out_dir=str(tmp_path)))
    scene.connect()
    check_haul(run_haul(scene), scene.total_volume(), scene.terrain.xs)


@pytest.mark.parametrize("left", [0.02, 3.0])
def test_a_simulated_truck_carries_the_mass_until_the_reset(left, tmp_path):
    scene = _scene(tmp_path, MachineEntry("t", "cad_truck", motion="dynamic"), piles=())
    t = scene.machines["t"]
    empty = [scene.step(TICKS)["t"].machine.values for _ in range(20)]
    z0 = t.unit.base_T()[2, 3]
    scene.reset()
    t.bed.load.add(np.array([2.3, 0.0]), 3.0)
    for _ in range(20):
        scene.step(TICKS)
    density = scene.material.density
    assert t.unit.phys.truck._payload_mass == pytest.approx(3.0 * density, abs=50.0)
    assert t.unit.base_T()[2, 3] < z0 - 0.005  # on its springs
    hf = t.bed.load.hf
    hf.height = hf.base + (hf.height - hf.base) * left / 3.0  # 0.02 m3: less than the change of mass that is passed on
    scene.step(TICKS)
    scene.reset()
    assert [scene.step(TICKS)["t"].machine.values for _ in range(20)] == empty
    assert t.unit.phys.truck._payload_mass == 1.0
