"""Friction of wheels and tracks from the soil under them (`ground_grip`, `coaria.terrain.grip`):
values, configurations, run scripts, configuration files, ROS bridge; in Genesis on the CPU a machine
that is pushed holds up to the friction of its soil and slides above it."""
from types import SimpleNamespace

import pytest

np = pytest.importorskip("numpy")

from test_resistance_option import _needs, _refused, _script

from coaria import sim_config as S
from coaria.backends.parts.util import _np
from coaria.core.naming import check_ground_grip
from coaria.terrain.grip import LOOSE_LAYER, grip_report, loose_share, scene_grip
from coaria.terrain.heightfield import MATERIALS, GripValues, HeightfieldTerrain, Material

SOIL = MATERIALS["soil"]
MACHINES = {S.DIG: ("cad_wl",), S.SITE: ("cad_backhoe",), S.TRUCK: ("cad_wl", "cad_truck"),
            S.FLEET: ("cad_wl", "cad_backhoe", "cad_truck")}
KINEMATIC = "'soil' needs a machine in the dynamic motion model"


def ground():
    """Level firm ground with 20 cm of loose soil at x > 0."""
    t = HeightfieldTerrain(8.0, 8.0, 0.1, (-4.0, -4.0), SOIL)
    t.height = t.base.copy()
    t.height[t.nx // 2:] += 0.2
    return t


# ----------------------------------------------------------------------------------- values
def test_values_of_the_materials():
    for name, m in MATERIALS.items():
        assert scene_grip(m, "fixed") is None
        if m.grip is None:
            with pytest.raises(ValueError, match=f"{name}.*has no grip values.*soil, crushed_stone"):
                scene_grip(m, "soil")
        else:
            g = scene_grip(m, "soil")
            assert g.tire_loose < g.tire_firm and g.track_loose < g.track_firm
    with pytest.raises(ValueError, match="'own' has no grip values"):
        scene_grip(Material("own", 1600.0, 34.0, 1.0, 1.0), "soil")
    with pytest.raises(ValueError, match="unknown ground grip 'ice' .*fixed, soil"):
        scene_grip(SOIL, "ice")
    with pytest.raises(ValueError, match="tire_loose must be between 0.05 and 2"):
        GripValues(0.6, 0.0, 0.9, 0.6)
    check_ground_grip("fixed", motion="kinematic")
    with pytest.raises(ValueError, match=f"^ground_grip {KINEMATIC}"):
        check_ground_grip("soil", motion="kinematic")


def test_share_of_loose_soil():
    t = ground()
    x = np.array([-2.0, 0.0, 2.0, 2.0, 50.0, -4.0])
    y = np.array([0.0, 0.0, 0.0, -1.0, 0.0, 0.0])
    share = loose_share(t, x, y)
    assert share[[0, 2, 3, 4, 5]].tolist() == [0.0, 1.0, 1.0, 0.0, 0.0]
    assert 0.0 < share[1] < 1.0  # half on it
    t.height = t.base + LOOSE_LAYER * 0.9  # a thin layer does not count
    assert not loose_share(t, x, y).any()
    # soil that has not been dug counts as firm, however high it is
    t.height = t.base + 0.5
    t.firm = t.base + 0.5
    assert not loose_share(t, x, y).any()
    t.height = t.height + 0.1
    assert loose_share(t, x, y)[0] == 1.0


def test_what_a_run_records():
    assert grip_report(None, {}) is None
    r = grip_report(SOIL.grip, {"a": {"on_loose": 0.5}})
    assert r["tire"] == {"firm": 0.6, "loose": 0.45} and r["track"] == {"firm": 0.9, "loose": 0.6}
    assert r["machines"] == {"a": {"on_loose": 0.5}}


# --------------------------------------------------------------------------------- settings
@pytest.mark.parametrize("script", MACHINES)
def test_option_of_the_run_scripts(monkeypatch, tmp_path, capsys, script):
    _needs(*MACHINES[script])
    cfg, settings = _script(monkeypatch, tmp_path, script)
    assert cfg.ground_grip == "fixed" and "ground_grip" not in settings["method"]
    cfg, settings = _script(monkeypatch, tmp_path, script, "--ground-grip", "soil")
    assert cfg.ground_grip == settings["method"]["ground_grip"] == "soil"
    for argv, reason in ((("--ground-grip", "ice"), "invalid choice: 'ice'"),
                         (("--ground-grip", "soil", "--material", "coarse_rock"),
                          "'coarse_rock' has no grip values")):
        assert reason in _refused(monkeypatch, tmp_path, capsys, script, *argv).splitlines()[-1]
    if script == S.FLEET:  # its dump trucks are simulated in both motion models
        cfg, _ = _script(monkeypatch, tmp_path, script, "--ground-grip", "soil", "--motion",
                         "kinematic")
        assert (cfg.motion, cfg.ground_grip) == ("kinematic", "soil")
    if script == S.SITE:
        err = _refused(monkeypatch, tmp_path, capsys, script, "--ground-grip", "soil", "--motion",
                       "kinematic")
        assert KINEMATIC in err.splitlines()[-1]


def test_a_file_and_a_typed_option(monkeypatch, tmp_path, capsys):
    _needs("cad_wl")
    path = tmp_path / "a.toml"
    path.write_text(f'format = "{S.FORMAT}"\n[world]\nlayout = "free"\nmaterial = "soil"\n[method]\n'
                    'ground_grip = "soil"\n[[machines]]\nname = "a"\nmodel = "cad_wl"\n'
                    "pose = { x = 0, y = 0 }\n")
    script, args = S.script_for(str(path), [])
    cfg, settings = _script(monkeypatch, tmp_path, script, *args)
    assert cfg.ground_grip == settings["method"]["ground_grip"] == "soil"
    assert _script(monkeypatch, tmp_path, script, *args, "--ground-grip", "fixed")[0].ground_grip \
        == "fixed"
    from coaria.adapters.ros2.scene_config import describe, parse_args, scene_from_args
    a = parse_args(["--config", str(path)])
    scene = scene_from_args(a)
    assert scene.cfg.ground_grip == "soil" and "ground_grip=soil" in describe(a, scene)[0]
    path.write_text(path.read_text().replace('"soil"\n[[', '"ice"\n[['))
    err = _refused(monkeypatch, tmp_path, capsys, script, *args)
    assert 'method.ground_grip = "ice": choose from fixed, soil' in err


def test_the_ros_bridge(monkeypatch):
    _needs("cad_backhoe")
    from coaria.adapters.ros2 import backend as B
    from coaria.adapters.ros2.config import BridgeConfig, config_from_mapping
    assert config_from_mapping({"ground_grip": "soil"}).ground_grip == "soil"
    with pytest.raises(ValueError, match="unknown ground grip 'ice'"):
        BridgeConfig(ground_grip="ice")
    with pytest.raises(ValueError, match="make_backend: ground_grip: unknown"):
        B.make_backend("mock", B.GENESIS_TICK_NS, ground_grip="ice")
    B.make_backend("mock", B.GENESIS_TICK_NS, ground_grip="soil")  # it has no friction
    kw = {"model": "cad_backhoe", "control_mode": "joint", "ground_grip": "soil"}
    # refused before Genesis is looked for
    monkeypatch.setattr(B, "importlib", SimpleNamespace(
        util=SimpleNamespace(find_spec=lambda name: None)))
    with pytest.raises(ValueError, match=KINEMATIC):
        B.make_backend("genesis", B.GENESIS_TICK_NS, material="soil", motion="kinematic", **kw)
    with pytest.raises(ValueError, match="'coarse_rock' has no grip values"):
        B.make_backend("genesis", B.GENESIS_TICK_NS, material="coarse_rock", **kw)
    monkeypatch.setattr(B, "importlib", SimpleNamespace(
        util=SimpleNamespace(find_spec=lambda name: object())))
    be = B.make_backend("genesis", B.GENESIS_TICK_NS, material="soil", **kw)
    assert (be.sim.cfg.ground_grip, be.sim.material.name) == ("soil", "soil")


def test_the_shared_memory_host(monkeypatch):
    from coaria.adapters.ros2 import shm_host
    seen = []
    monkeypatch.setattr(shm_host, "run", lambda cfg, spin: seen.append(cfg) or 0)
    assert shm_host.main(["--backend", "mock", "--ground-grip", "soil"]) == 0
    assert seen[0].ground_grip == "soil"


# ------------------------------------------------------------------------------ simulation
def scene(tmp_path, model, **kw):
    pytest.importorskip("trimesh")
    pytest.importorskip("genesis")
    _needs(model)
    from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
    s = MachineScene(MachineSceneConfig(
        machines=(MachineEntry("a", model, motion="dynamic"),), material="soil", cell=0.1,
        contacts=False, terrain_origin=(-10.0, -10.0), terrain_size=(20.0, 20.0),
        out_dir=str(tmp_path), **{"ground_grip": "soil", **kw}))
    s.connect()
    return s


def push(s, k, ticks=60):
    """Distance (m) that the machine moves sideways, pushed with k times its weight. Each link is
    pushed by its share, as on a slope, so no wheel gets more than its part."""
    unit, solver = s.machines["a"].unit, s._physics.scene.sim.rigid_solver
    links = getattr(unit, "phys", unit).entity.links
    force = np.zeros((len(links), 3), np.float32)
    force[:, 1] = [k * 9.81 * float(lk.get_mass()) for lk in links]
    y0 = unit.base_T()[1, 3]
    for _ in range(ticks):
        solver.apply_links_external_wrench(force=force, torque=np.zeros_like(force),
                                           links_idx=[lk.idx for lk in links])
        s.step(1)
    return abs(float(unit.base_T()[1, 3] - y0))


@pytest.mark.parametrize("model, firm, loose", [("cad_wl", 0.6, 0.45), ("cad_dozer", 0.9, 0.6)])
def test_it_holds_up_to_the_friction_of_the_soil(tmp_path, model, firm, loose):
    s = scene(tmp_path, model)
    grip = s._physics.grip
    for height, mu in ((0.0, firm), (0.2, loose)):
        s.reset()
        s.terrain.height[:] = s.terrain.base + height
        s.step(150)
        assert np.allclose(grip.mu, mu)
        assert push(s, 0.95 * mu) < 0.05
        s.step(60)
        assert push(s, 1.1 * mu) > 0.08
        report = s.grip_report()["machines"]["a"]
        assert report["on_loose"] == (height > 0) and report["slid_m"] > 0.05
    # a reset sets the friction again, and the record starts anew
    s.reset()
    assert np.isnan(grip.mu).all()
    s.step(1)
    assert np.allclose(grip.mu, firm)
    ratio = _np(s._physics.scene.sim.rigid_solver.get_geoms_friction_ratio(grip.geoms))
    assert np.allclose(ratio * grip._built, firm)
    assert s.grip_report()["machines"]["a"]["slid_m"] < 0.01


def test_each_wheel_has_its_own_soil(tmp_path):
    s = scene(tmp_path, "cad_wl")
    t = s.terrain
    t.height[:, t.ny // 2:] += 0.1  # loose soil under the left wheels
    s.step(1)
    assert sorted(np.round(s._physics.grip.mu, 3)) == [0.45, 0.45, 0.6, 0.6]


def test_fixed_changes_nothing(tmp_path):
    s = scene(tmp_path, "cad_wl", ground_grip="fixed")
    assert s._physics.grip is None and s.grip_report() is None
    s.step(5)
    solver = s._physics.scene.sim.rigid_solver
    assert (_np(solver.get_geoms_friction_ratio()) == 1.0).all()
    assert (_np(solver.get_geoms_friction()) >= 0.8).all()  # also ground and boxes


@pytest.mark.parametrize("machine, mu", [("cad_truck", 0.6), ("cad_backhoe", 0.9)])
def test_a_reset_of_the_single_machine_simulator(tmp_path, machine, mu):
    pytest.importorskip("genesis")
    _needs(machine)
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    sim = SiteSimulator(build_scenario(machine, material="soil", motion="dynamic", grain_pool=0,
                                       ground_grip="soil", out_dir=str(tmp_path))[0])
    sim.ensure_built()
    sim.step(20)
    grip = sim._host._physics.grip
    assert grip.looks == 4 and np.allclose(grip.mu, mu)
    sim.reset()
    assert grip.looks == 0 and np.isnan(grip.mu).all()
    sim.step(1)
    assert np.allclose(grip.mu, mu)
    sim.cfg.ground_grip = "fixed"
    with pytest.raises(ValueError, match="built for 'soil'; 'fixed' needs a new simulator"):
        sim.reset()


@pytest.mark.parametrize("locomotion, track", [(None, True), ("tracks", True), ("wheels", False),
                                               ("articulated", False)])
def test_rollers_that_stand_in_for_wheels(locomotion, track):
    from coaria.backends.parts.ground_grip import _running_gear
    extra = {} if locomotion is None else {"locomotion": {"type": locomotion}}
    body = SimpleNamespace(entity=SimpleNamespace(link_start=5), roller_links=[1, 2], plates=[],
                           p=SimpleNamespace(roller_radius=0.3),
                           sim=SimpleNamespace(spec=SimpleNamespace(kind="custom", extra=extra)))
    gear = _running_gear(SimpleNamespace(phys=body))
    assert gear[1] == [6, 7] and gear[4] is track
