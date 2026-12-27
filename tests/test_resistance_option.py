"""The option that chooses the digging resistance (`resistance`: "simple" | "wedge") in the
simulators, run scripts, ROS bridge and machine packages: "wedge" changes logged forces only with the
kinematic motion model, and is refused with the dynamic one except for cad_wl, cad_backhoe,
cad_backhoe20 and cad_dozer. No Genesis scene, no ROS."""
import dataclasses
import math
import runpy
import sys
from importlib.util import find_spec
from pathlib import Path
from types import SimpleNamespace

import pytest

from coaria import sim_config as S
from coaria.core.naming import DIGGING_RESISTANCES, check_resistance, resolve_resistance
from coaria.machines import package as P

ROOT = Path(__file__).resolve().parents[1]
REFUSED = "'wedge' needs the kinematic motion model, not 'dynamic'"
SITE = ("cad_backhoe", "cad_backhoe20", "cad_dozer")


def _needs(*machines):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import CAD_MODELS
    for m in machines:
        if not CAD_MODELS[m].available():
            pytest.skip(f"assets/models ({m}) not present")


# -------------------------------------------------------------------------------- one check
def test_auto():
    def auto(motion, *machines, **kw):
        return resolve_resistance("auto", motion, machines, **kw)
    for machine in ("cad_wl", *SITE):
        assert auto("dynamic", machine) == "wedge" and auto("kinematic", machine) == "simple"
    assert auto("dynamic", "cad_wl", "cad_dozer") == "wedge"
    assert auto("dynamic", "cad_wl", "own_machine") == auto("dynamic", "own_machine") == "simple"
    assert auto("dynamic") == auto("dynamic", "cad_wl", particles=True) == "simple"
    for r in DIGGING_RESISTANCES:
        assert resolve_resistance(r, "kinematic", ()) == r
    for motion in ("kinematic", "dynamic"):
        check_resistance("auto", motion, machine="cad_truck")


def test_auto_in_the_simulators(tmp_path):
    """The configuration of a simulator names the resistance that it uses, also after a reset."""
    _needs("cad_wl", *SITE, "cad_truck")
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    from coaria.backends.genesis_site import SiteConfig, SiteSimulator
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
    out = {"out_dir": str(tmp_path)}
    for motion, want in (("dynamic", "wedge"), ("kinematic", "simple")):
        hosts = [SiteSimulator(SiteConfig(machine=m, motion=motion, **out)) for m in SITE]
        if find_spec("genesis"):  # the fleet needs it at creation
            hosts.append(fleet := FleetSimulator(FleetConfig(motion=motion, **out)))
            assert fleet.exc_cfg.resistance == want
        hosts += [MachineScene(MachineSceneConfig(machines=(
            MachineEntry("a", "cad_wl", motion=motion), MachineEntry(
                "b", "cad_truck", (0.0, 9.0, 0.0), motion=motion)), **out))]
        for h in hosts:
            assert h.cfg.resistance == h.terrain.resistance.name == want
            if isinstance(h, MachineScene):  # its reset needs the Genesis scene
                continue
            h.reset()
            assert h.cfg.resistance == h.terrain.resistance.name == want
        wl = GenesisWheelLoaderBackend(GenesisWLConfig(motion=motion, **out))
        assert wl.cfg.resistance == want
    truck = SiteSimulator(SiteConfig(machine="cad_truck", motion="dynamic", **out))
    assert truck.cfg.resistance == "simple"
    wl = GenesisWheelLoaderBackend(GenesisWLConfig(granular="mpm", device="gpu", material="soil",
                                                   **out))
    assert wl.cfg.resistance == "simple"  # the particles resist the bucket


def test_the_check():
    for motion in ("kinematic", "dynamic"):
        check_resistance("simple", motion)
    check_resistance("wedge", "kinematic")
    with pytest.raises(ValueError, match=f"^here: {REFUSED}"):
        check_resistance("wedge", "dynamic", "here")
    for machine in ("cad_wl", *SITE):
        check_resistance("wedge", "dynamic", "here", machine)
    for machine in ("cad_truck", "conveyor"):
        check_resistance("wedge", "kinematic", "here", machine)
        with pytest.raises(ValueError, match=f"^here: {REFUSED}.* only for "
                           "cad_wl, cad_backhoe, cad_backhoe20 or cad_dozer"):
            check_resistance("wedge", "dynamic", "here", machine)
    for bad in ("Wedge", "", None):
        with pytest.raises(ValueError, match="unknown digging resistance .*simple, wedge"):
            check_resistance(bad, "kinematic")


def test_names_are_those_of_the_terrain():
    pytest.importorskip("numpy")
    from coaria.terrain.resistance import RESISTANCE_MODELS
    assert tuple(RESISTANCE_MODELS) == DIGGING_RESISTANCES


# ------------------------------------------------------------------------------- simulators
def _wl(tmp_path, **kw):
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    return GenesisWheelLoaderBackend(GenesisWLConfig(
        grain_pool=0, scenery=False, out_dir=str(tmp_path), **kw))


def _site(tmp_path, machine="cad_backhoe", **kw):
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, policy = build_scenario(machine, grain_pool=0, out_dir=str(tmp_path),
                                 **{"motion": "kinematic", **kw})
    return SiteSimulator(cfg), policy


def _truck(tmp_path, **kw):
    return _site(tmp_path, "cad_truck", **kw)


def _fleet(tmp_path, **kw):
    from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
    return FleetSimulator(FleetConfig(grain_pool=0, scenery=False, out_dir=str(tmp_path),
                                      **{"motion": "kinematic", **kw}))


def test_simulators_refuse_before_a_build(tmp_path):
    _needs("cad_truck")
    make = _truck
    with pytest.raises(ValueError, match=REFUSED):
        make(tmp_path, motion="dynamic", resistance="wedge")
    with pytest.warns(DeprecationWarning), pytest.raises(ValueError, match=REFUSED):
        make(tmp_path, motion="physical", resistance="wedge")  # the old name
    with pytest.raises(ValueError, match="unknown digging resistance 'hard'"):
        make(tmp_path, motion="kinematic", resistance="hard")


def test_the_dynamic_fleet_takes_the_wedge(monkeypatch, tmp_path):
    _needs("cad_wl", "cad_backhoe", "cad_truck")
    from coaria.backends.genesis_fleet import FleetSimulator
    monkeypatch.setattr(FleetSimulator, "_build", lambda self: None)
    sim = _fleet(tmp_path, motion="dynamic", resistance="wedge")
    assert sim.physical and sim.exc.cfg.resistance == "wedge"
    with pytest.raises(ValueError, match="unknown digging resistance 'hard'"):
        _fleet(tmp_path, resistance="hard")
    sim.cfg.resistance = "simple"  # the excavator was made for the other one
    with pytest.raises(ValueError, match="made for 'wedge'; 'simple' needs a new simulator"):
        sim.reset()
    from coaria.terrain.granular_profile import GranularProfile, MachineGranular
    region = GranularProfile(solver="mpm", machines={"loader": MachineGranular(tool="region")})
    with pytest.raises(ValueError, match="'wedge' .*tool 'region': the particles"):
        _fleet(tmp_path, motion="dynamic", resistance="wedge", device="gpu", granular=region)


def _named(tmp_path, *machines, **kw):
    from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
    return MachineScene(MachineSceneConfig(out_dir=str(tmp_path), machines=tuple(
        MachineEntry(f"m{i}", m, (12.0 * i - 6.0, 0.0, 0.0), motion)
        for i, (m, motion) in enumerate(machines)), **kw))


def test_a_scene_of_named_machines(monkeypatch, tmp_path):
    _needs("cad_wl", "cad_backhoe20", "cad_truck")
    from coaria.robots.wheel_loader import MODELS
    scene = _named(tmp_path, ("cad_wl", "dynamic"), ("cad_backhoe20", "dynamic"),
                   ("cad_truck", "dynamic"), resistance="wedge")  # a truck has no tool
    assert scene.machines["m1"].unit.cfg.resistance == "wedge"
    with pytest.raises(ValueError, match="unknown digging resistance 'hard'"):
        _named(tmp_path, ("cad_wl", "dynamic"), resistance="hard")
    monkeypatch.setitem(MODELS, "other_wl", dataclasses.replace(MODELS["cad_wl"], name="other_wl"))
    monkeypatch.setattr("coaria.backends.machine_scene.machine_kind", lambda m: "wheel_loader")
    _named(tmp_path, ("other_wl", "kinematic"), resistance="wedge")
    with pytest.raises(ValueError, match=f"machine 'm1': resistance: {REFUSED}"):
        _named(tmp_path, ("cad_wl", "dynamic"), ("other_wl", "dynamic"), resistance="wedge")


def test_reset_refuses_a_changed_configuration(tmp_path):
    _needs("cad_truck")
    sim = _truck(tmp_path, motion="dynamic")[0]
    terrain = getattr(sim, "terrain", None)
    # a legal pair for a new simulator, but this one keeps its dynamic machine
    sim.cfg.motion, sim.cfg.resistance = "kinematic", "wedge"
    with pytest.raises(ValueError, match=REFUSED):
        sim.reset()
    assert getattr(sim, "terrain", None) is terrain  # unchanged


def test_the_dynamic_wheel_loader_takes_the_wedge(monkeypatch, tmp_path):
    _needs("cad_wl")
    be = _wl(tmp_path, motion="dynamic", resistance="wedge")
    assert not be.kinematic and be.cfg.max_terrain_force == 250e3
    from coaria.robots.wheel_loader import MODELS
    monkeypatch.setitem(MODELS, "other_wl", dataclasses.replace(MODELS["cad_wl"], name="other_wl"))
    with pytest.raises(ValueError, match=REFUSED):
        _wl(tmp_path, motion="dynamic", resistance="wedge", model="other_wl")
    be = _wl(tmp_path, motion="dynamic", model="other_wl")
    be._connected, be.scene = True, SimpleNamespace(reset=lambda: pytest.fail("reset"))
    be.cfg.resistance = "wedge"
    with pytest.raises(ValueError, match=REFUSED):
        be.reset()


@pytest.mark.parametrize("motion, scheme, refused", [
    ("dynamic", "region", True), ("dynamic", "cut", False), ("kinematic", "region", False)])
def test_the_soil_is_not_counted_twice(tmp_path, motion, scheme, refused):
    """In a region patch the particles already resist the bucket of a dynamic wheel loader."""
    _needs("cad_wl")
    kw = {"motion": motion, "granular": "mpm", "granular_scene": "face", "device": "gpu",
          "granular_scheme": scheme}
    be = _wl(tmp_path, **kw)
    if not refused:
        assert _wl(tmp_path, **kw, resistance="wedge").particles
        return
    with pytest.raises(ValueError, match="'wedge' .*granular_scheme='region': the particles"):
        _wl(tmp_path, **kw, resistance="wedge")
    be._connected, be.scene = True, SimpleNamespace(reset=lambda: pytest.fail("reset"))
    be.cfg.resistance = "wedge"
    with pytest.raises(ValueError, match="granular_scheme='region'"):
        be.reset()


@pytest.mark.parametrize("machine", SITE)
def test_a_single_dynamic_machine_takes_the_wedge(tmp_path, machine):
    _needs(machine)
    sim, _ = _site(tmp_path, machine, motion="dynamic", resistance="wedge")
    assert sim.physical and sim.terrain.resistance.name == "wedge"
    sim.cfg.machine = "cad_truck"
    with pytest.raises(ValueError, match=REFUSED):
        sim.reset()


@pytest.mark.parametrize("machine", ["cad_backhoe20", "cad_dozer"])
def test_a_built_scene_keeps_its_resistance(tmp_path, machine):
    """The contacts or the torque limits of these machines belong to the resistance their scene
    was built for."""
    _needs(machine)
    sim, _ = _site(tmp_path, machine, motion="dynamic", resistance="simple")
    sim.cfg.resistance = "wedge"
    sim.reset()  # nothing is built yet
    sim._built, sim._built_resistance = True, "simple"
    terrain = sim.terrain
    with pytest.raises(ValueError, match="was built for 'simple'; 'wedge' needs a new simulator"):
        sim.reset()
    assert sim.terrain is terrain  # unchanged
    from coaria.backends.site_physical import built_for_resistance
    assert not built_for_resistance("cad_backhoe")


def test_torque_limits_of_the_large_backhoe():
    from coaria.backends.site_physical import crawler_params
    simple = crawler_params("cad_backhoe20").joint_torque
    assert simple == {"swing": 2.0e5, "boom": 3.2e5, "arm": 2.6e5, "bucket": 1.3e5}
    assert crawler_params("cad_backhoe20", "simple").joint_torque == simple
    assert crawler_params("cad_backhoe20", "wedge").joint_torque == {
        **simple, "arm": 3.9e5, "bucket": 1.95e5}
    for machine in ("cad_backhoe", "cad_dozer"):
        assert crawler_params(machine, "wedge") == crawler_params(machine)


def _report(rep) -> dict:
    """What a tool did in a tick, without its force."""
    return {f.name: getattr(rep, f.name) for f in dataclasses.fields(rep)
            if not f.name.startswith("force")}


def _same(a, b, where=""):
    import numpy as np
    if isinstance(a, dict):
        assert a.keys() == b.keys(), where
        for k in a:
            _same(a[k], b[k], f"{where}.{k}")
    else:
        assert np.array_equal(a, b), where  # bit for bit


def _run_wl(tmp_path, resistance):
    from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy
    be = _wl(tmp_path, motion="kinematic", resistance=resistance)
    be._built, be.patches = True, None
    be.scene = SimpleNamespace(reset=lambda: None)
    be.connect()
    c = be.cfg
    pol = WheelLoaderDigPolicy(5 * be.tick_ns, DigParams(
        dig_boom=be.spec.dig_boom,
        approach_distance=c.pile_center[0] - c.pile_radius + 3.0 - be.spec.edge_x0))
    out = []
    for _ in range(2):  # the second episode has the model too
        obs = be.reset()
        pol.reset()
        for _ in range(240):
            be.send_action(pol.act(obs))
            obs = be.step(5)
            out.append((dataclasses.asdict(obs.state)
                        | {"base": be.gt.base_pos, "payload": be.gt.payload_mass,
                           "volume": be.gt.total_volume, **_report(be.gt.last)},
                        [(be.gt.last.force_cut.copy(), be.terrain.last_resistance)]))
        out.append(({"height": be.terrain.height.copy()}, []))
        assert be.terrain.resistance.name == resistance
    return out


def _run_site(tmp_path, resistance, machine):
    sim, pol = _site(tmp_path, machine, motion="kinematic", resistance=resistance)
    out = []
    for episode in range(2):
        st = sim.state()
        if episode:
            st = sim.reset()
            pol = _site(tmp_path, machine, motion="kinematic")[1]
        for _ in range(240):
            sim.send(pol.act(st))
            st = sim.step(5)
            out.append(({"x": st.x, "y": st.y, "yaw": st.yaw, "v": st.v, "q": dict(st.joints),
                         "payload": sim.gt.payload_volume, "volume": sim.total_volume(),
                         **_report(sim.gt.last)},
                        [(sim.gt.last.force_cut.copy(), sim.terrain.last_resistance)]))
        out.append(({"height": sim.terrain.height.copy()}, []))
        assert sim.terrain.resistance.name == resistance
    return out


def _run_fleet(tmp_path, resistance):
    from coaria.backends.fleet_telemetry import COLUMNS, RESISTANCE_COLUMNS, FleetTelemetry
    sim = _fleet(tmp_path, motion="kinematic", resistance=resistance)
    assert sim.exc_cfg.resistance == resistance
    tel = FleetTelemetry(sim)
    sim.on_tick = tel.on_tick
    out = []
    for episode in range(2):
        if episode:
            sim.reset()
        for _ in range(160):
            sim.step()
            row = tel.sample(sim, 0.05)
            assert set(row) == set(COLUMNS) | (set() if resistance == "simple"
                                               else set(RESISTANCE_COLUMNS))
            tools = ((sim.exc.gt.last, sim.exc_slot), (sim.loader.last, sim.loader.slot))
            out.append(({"exc": dict(sim.exc.q), "wl": dict(sim.loader.q),
                         "pose": (sim.loader.x, sim.loader.y, sim.loader.yaw, sim.loader.base_z),
                         "payload": [s.payload_volume for _, s in tools],
                         "volume": sim.total_volume(),
                         **{f"rep{i}": _report(r) for i, (r, _) in enumerate(tools)}},
                        [(r.force_cut.copy(), s.last_resistance) for r, s in tools]))
            if resistance == "wedge":
                for m, (r, _) in zip(("exc", "wl"), tools, strict=True):
                    ahead = sum(row[f"{m}_R_{p}_kN"]
                                for p in ("wedge", "speed", "edge", "fill"))
                    size = math.hypot(ahead, row[f"{m}_R_breakout_kN"])
                    assert size * row[f"{m}_R_low_speed"] == pytest.approx(
                        row[f"{m}_F_cut_kN"], abs=1e-9)
        out.append(({"height": sim.terrain.height.copy()}, []))
        assert sim.terrain.resistance.name == resistance
    tel.save(tmp_path)
    return out


def _check_only_forces_differ(run, tools=1):
    import numpy as np
    simple, wedge = run("simple"), run("wedge")
    assert len(simple) == len(wedge)
    differ, sizes = np.zeros(tools, int), np.zeros(tools)
    for i, ((a, fa), (b, fb)) in enumerate(zip(simple, wedge, strict=True)):
        _same(a, b, f"step {i}")
        for k, ((f0, p0), (f1, p1)) in enumerate(zip(fa, fb, strict=True)):
            assert p0 is None or p0.total == 0.0  # no parts with "simple"
            differ[k] += not np.array_equal(f0, f1)
            sizes[k] = max(sizes[k], p1.total if p1 else 0.0)
    assert np.all(differ > 20) and np.all(sizes > 50.0), (differ, sizes)


def test_wheel_loader_wedge_changes_logged_forces_only(tmp_path):
    _needs("cad_wl")
    _check_only_forces_differ(lambda r: _run_wl(tmp_path, r))


@pytest.mark.parametrize("machine", SITE)
def test_site_wedge_changes_logged_forces_only(tmp_path, machine):
    _needs(machine)
    _check_only_forces_differ(lambda r: _run_site(tmp_path, r, machine))


def test_fleet_wedge_changes_logged_forces_only(monkeypatch, tmp_path):
    _needs("cad_wl", "cad_backhoe", "cad_truck")
    from coaria.backends.genesis_fleet import DumpTruck, FleetSimulator

    def build(sim):
        sim.scene, sim._built = SimpleNamespace(step=lambda: None), True

    monkeypatch.setattr(FleetSimulator, "_build", build)
    # the trucks are simulated bodies: here they stand at their start
    monkeypatch.setattr(DumpTruck, "tick", lambda self, dt, t: None)
    monkeypatch.setattr(DumpTruck, "sync", lambda self: None)
    _check_only_forces_differ(lambda r: _run_fleet(tmp_path, r), tools=2)
    head = (tmp_path / "telemetry.csv").read_text().splitlines()[0].split(",")  # of "wedge"
    assert {"exc_R_wedge_kN", "wl_R_rake_deg"} <= set(head)


# ------------------------------------------------------------------------------ run scripts
class _Stop(BaseException):
    pass


SCRIPTS = {S.DIG: ("cad_wl",), S.SITE: ("cad_backhoe",), S.TRUCK: ("cad_wl", "cad_truck"),
           S.FLEET: ("cad_wl", "cad_backhoe", "cad_truck")}


def _script(monkeypatch, tmp_path, script, *argv):
    """The simulator configuration and the written settings of a run, up to its scene."""
    path = str(ROOT / "scripts" / script)
    write = S.save_config

    def save(ap, args, out):
        e = _Stop()
        e.settings = write(ap, args, out)["settings"]
        raise e

    monkeypatch.chdir(ROOT)
    monkeypatch.setenv(P.ENV_VAR, "")
    monkeypatch.setattr(S, "save_config", save)
    monkeypatch.setattr(sys, "argv", [path, *argv, "--out", str(tmp_path / "out")])
    with pytest.raises(_Stop) as e:
        runpy.run_path(path, run_name="__main__")
    tb = e.value.__traceback__
    while tb.tb_frame.f_code.co_filename != path:
        tb = tb.tb_next
    monkeypatch.setattr(S, "save_config", write)
    return tb.tb_frame.f_globals["cfg"], e.value.settings


def _refused(monkeypatch, tmp_path, capsys, script, *argv) -> str:
    path = str(ROOT / "scripts" / script)
    monkeypatch.chdir(ROOT)
    monkeypatch.setenv(P.ENV_VAR, "")
    monkeypatch.setattr(sys, "argv", [path, *argv, "--out", str(tmp_path / "no")])
    capsys.readouterr()
    with pytest.raises(SystemExit) as e:
        runpy.run_path(path, run_name="__main__")
    assert e.value.code == 2 and not (tmp_path / "no").exists()
    return capsys.readouterr().err


@pytest.mark.parametrize("script", SCRIPTS)
def test_option_of_the_run_scripts(monkeypatch, tmp_path, capsys, script):
    _needs(*SCRIPTS[script])
    cfg, settings = _script(monkeypatch, tmp_path, script, "--motion", "kinematic",
                            "--resistance", "wedge", "--relaxation", "axis")
    assert cfg.resistance == "wedge" and settings["method"]["resistance"] == "wedge"
    assert cfg.relaxation == settings["method"]["relaxation"] == "axis"
    cfg, settings = _script(monkeypatch, tmp_path, script)
    assert cfg.resistance in ("auto", "wedge") and "resistance" not in settings["method"]
    assert cfg.relaxation == "isotropic" and "relaxation" not in settings["method"]
    dynamic = ("--motion", "dynamic", "--resistance", "wedge")
    assert _script(monkeypatch, tmp_path, script, *dynamic)[0].resistance == "wedge"
    if script == S.SITE:
        dynamic += ("--machine", "cad_truck")
        err = _refused(monkeypatch, tmp_path, capsys, script, *dynamic)
        assert err.splitlines()[-1].startswith(f"{script}: error: --resistance: {REFUSED}")
    report = (ROOT / "scripts" / script).read_text(encoding="utf-8")
    assert 'cfg.resistance,' in report


@pytest.mark.parametrize("script", SCRIPTS)
def test_key_of_the_configuration_file(monkeypatch, tmp_path, capsys, script):
    _needs(*SCRIPTS[script])
    layout, machines = {
        S.DIG: ("single_machine", {"a": "cad_wl"}), S.SITE: ("single_machine", {"a": "cad_backhoe"}),
        S.TRUCK: ("truck_loading", {"a": "cad_wl", "b": "cad_truck"}),
        S.FLEET: ("fleet", S.FLEET_MACHINES)}[script]

    def file(method: str) -> str:
        p = tmp_path / "a.toml"
        p.write_text(f'format = "{S.FORMAT}"\n[world]\nlayout = "{layout}"\n' + "".join(
            f'[[machines]]\nname = "{n}"\nmodel = "{m}"\n' for n, m in machines.items())
            + f"[method]\n{method}\n")
        got, args = S.script_for(str(p), [])
        assert got == script
        return args

    args = file('motion = "kinematic"\nresistance = "wedge"')
    assert _script(monkeypatch, tmp_path, script, *args)[0].resistance == "wedge"
    cfg, _ = _script(monkeypatch, tmp_path, script, *args, "--resistance", "simple")
    assert cfg.resistance == "simple"
    path = str(tmp_path / "a.toml")
    args = file('motion = "dynamic"\nresistance = "wedge"')
    assert _script(monkeypatch, tmp_path, script, *args)[0].resistance == "wedge"
    if script == S.SITE:
        machines["a"] = "cad_truck"
        err = _refused(monkeypatch, tmp_path, capsys, script,
                       *file('motion = "dynamic"\nresistance = "wedge"'))
        assert err.startswith(f"{path} (with the typed arguments): --resistance: {REFUSED}")
        assert err.count("\n") == 1
    err = _refused(monkeypatch, tmp_path, capsys, script, *file('resistance = "hard"'))
    assert err == f'{path}: method.resistance = "hard": choose from auto, simple, wedge\n'


def test_file_of_a_scene_of_named_machines(monkeypatch, tmp_path):
    _needs("cad_wl")
    path = tmp_path / "a.toml"
    path.write_text(f'format = "{S.FORMAT}"\n[world]\nlayout = "free"\n[method]\n'
                    'resistance = "wedge"\nrelaxation = "axis"\n[[machines]]\nname = "a"\n'
                    'model = "cad_wl"\npose = { x = 0, y = 0 }\n')
    script, args = S.script_for(str(path), [])
    cfg, _ = _script(monkeypatch, tmp_path, script, *args)
    assert (cfg.resistance, cfg.relaxation) == ("wedge", "axis")
    from coaria.adapters.ros2.scene_config import describe, parse_args, scene_from_args
    a = parse_args(["--config", str(path)])
    scene = scene_from_args(a)
    assert (scene.cfg.resistance, scene.cfg.relaxation) == ("wedge", "axis")
    assert "resistance=wedge relaxation=axis" in describe(a, scene)[0]
    a = parse_args(["--config", str(path), "--resistance", "simple", "--relaxation", "isotropic"])
    assert (a.resistance, a.relaxation) == ("simple", "isotropic")


# ------------------------------------------------------------------------------- ROS bridge
SITE_BRIDGE = {"backend": "genesis", "model": "cad_backhoe", "joint_converter": "sample_skid_drive"}


def test_bridge_configuration():
    from coaria.adapters.ros2.config import BridgeConfig, config_from_mapping
    assert BridgeConfig().resistance == "auto"
    assert BridgeConfig(**SITE_BRIDGE, resistance="wedge").resistance == "wedge"  # kinematic
    got = config_from_mapping({**SITE_BRIDGE, "motion": "kinematic", "resistance": "wedge"})
    assert got.resistance == "wedge"
    assert BridgeConfig(**SITE_BRIDGE, motion="dynamic", resistance="wedge").motion == "dynamic"
    truck = {**SITE_BRIDGE, "model": "cad_truck", "motion": "dynamic"}
    assert BridgeConfig(**truck, resistance="simple")
    with pytest.raises(ValueError, match=REFUSED):
        BridgeConfig(**truck, resistance="wedge")
    assert BridgeConfig(backend="genesis", model="cad_wl", resistance="wedge")  # dynamic
    with pytest.raises(ValueError, match="unknown digging resistance"):
        BridgeConfig(resistance="hard")
    # the Mock takes the same pairs
    for motion in (None, "dynamic"):
        c = BridgeConfig(model="cad_backhoe", motion=motion, resistance="wedge")
        assert c.backend == "mock"
    for kw in ({}, {"motion": "dynamic"}):
        assert BridgeConfig(**kw, resistance="wedge").model == "cad_wl"
    with pytest.raises(ValueError, match=REFUSED):
        BridgeConfig(model="cad_truck", motion="dynamic", resistance="wedge")


def test_bridge_backend(monkeypatch):
    _needs("cad_backhoe", "cad_truck", "cad_wl")
    from coaria.adapters.ros2 import backend as B
    monkeypatch.setattr(B, "importlib", SimpleNamespace(
        util=SimpleNamespace(find_spec=lambda name: object())))
    site = {"model": "cad_backhoe", "control_mode": "joint"}
    for resistance in DIGGING_RESISTANCES:
        be = B.make_backend("genesis", B.GENESIS_TICK_NS, resistance=resistance, **site)
        assert be.sim.cfg.resistance == be.sim.terrain.resistance.name == resistance
    be = B.make_backend("genesis", B.GENESIS_TICK_NS, resistance="wedge", motion="dynamic", **site)
    assert be.sim.physical and be.sim.terrain.resistance.name == "wedge"
    with pytest.raises(ValueError, match=REFUSED):
        B.make_backend("genesis", B.GENESIS_TICK_NS, resistance="wedge",
                       **{**site, "model": "cad_truck", "motion": "dynamic"})
    be = B.make_backend("genesis", B.GENESIS_TICK_NS, resistance="wedge", model="cad_wl")
    assert be.cfg.resistance == "wedge" and not be.kinematic
    for motion in (None, "dynamic"):
        B.make_backend("mock", B.GENESIS_TICK_NS, model="cad_backhoe", motion=motion,
                       resistance="wedge")
    B.make_backend("mock", B.GENESIS_TICK_NS, resistance="wedge")  # cad_wl
    with pytest.raises(ValueError, match=REFUSED):
        B.make_backend("mock", B.GENESIS_TICK_NS, resistance="wedge", model="cad_truck",
                       motion="dynamic")


def test_host_of_the_cpp_front_end(monkeypatch, capsys):
    from coaria.adapters.ros2 import shm_host
    got = []
    monkeypatch.setattr(shm_host, "run", lambda cfg, spin_us: got.append(cfg) or 0)
    argv = ["--backend", "genesis", "--model", "cad_backhoe", "--joint-converter",
            "sample_skid_drive"]
    assert shm_host.main(argv) == shm_host.main([*argv, "--resistance", "wedge"]) == 0
    assert [c.resistance for c in got] == ["auto", "wedge"]
    other = [a.replace("cad_backhoe", "cad_truck") for a in argv]
    assert shm_host.main([*other, "--motion", "dynamic", "--resistance", "wedge"]) == 2
    err = capsys.readouterr().err
    assert REFUSED in err and err.count("\n") == 1
    assert len(got) == 2
    # the host hands it to the backend

    def make(name, tick_ns, **kw):
        got.append(kw["resistance"])
        raise _Stop

    monkeypatch.setattr(shm_host, "make_backend", make)
    with pytest.raises(_Stop):
        shm_host.ShmHost(got[1], env={"ROS_DOMAIN_ID": "42"}, frontend=Path("none"))
    assert got[-1] == "wedge"


# -------------------------------------------------------------------------- machine packages
SAMPLE = ROOT / "examples" / "machine_package" / "sample_excavator"
KEYS = ("edge_thickness", "rake_deg", "edge_width")


def _package(monkeypatch, tmp_path, tool: str = "") -> Path:
    import shutil
    d = tmp_path / f"pkg{len(list(tmp_path.iterdir()))}"
    shutil.copytree(SAMPLE, d, ignore=shutil.ignore_patterns("__pycache__"))
    m = d / P.MANIFEST
    m.write_text(m.read_text().replace("[tool]", f"[tool]\n{tool}", 1))
    monkeypatch.setenv(P.ENV_VAR, str(d))
    return d


def test_package_keys(monkeypatch, tmp_path):
    tool = P.load_package(_package(monkeypatch, tmp_path)).tool
    assert [tool[k] for k in KEYS] == [None] * 3
    d = _package(monkeypatch, tmp_path, "edge_thickness = 0.02\nrake_deg = -5\nedge_width = 0.4")
    assert [P.load_package(d).tool[k] for k in KEYS] == [0.02, -5.0, 0.4]


@pytest.mark.parametrize("line, message", [
    ("edge_thickness = 0", "tool.edge_thickness must be > 0"),
    ("edge_thickness = 30", "tool.edge_thickness must be in"),
    ('edge_thickness = "thin"', "tool.edge_thickness must be a finite number"),
    ("rake_deg = 181", "tool.rake_deg must be in [-180.0, 180.0]"),
    ("rake_deg = nan", "tool.rake_deg must be a finite number"),
    ("edge_width = -0.4", "tool.edge_width must be > 0"),
])
def test_package_values_out_of_range(monkeypatch, tmp_path, line, message):
    d = _package(monkeypatch, tmp_path, line)
    with pytest.raises(P.PackageError) as e:
        P.load_package(d)
    assert message in str(e.value) and str(d / P.MANIFEST) in str(e.value)


def test_package_values_reach_the_wedge(monkeypatch, tmp_path):
    np = pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    from coaria.robots.site_machines import site_machine
    from coaria.terrain.heightfield import MATERIALS
    from coaria.terrain.resistance import EDGE_THICKNESS, SoilAhead, WedgeResistance, tool_shape

    def geometry(tool=""):
        _package(monkeypatch, tmp_path, tool)
        return site_machine("sample_excavator").tool.geometry

    def sizes(g, payload=0.0):
        x = np.linspace(0.0, 2.0, 16)
        return WedgeResistance().sizes(g, np.eye(3), MATERIALS["soil"],
                                       SoilAhead(x, np.full((5, 16), 0.3), np.array([-1.0, 0.0])),
                                       payload, 0.5)

    plain = geometry()
    assert [getattr(plain, k) for k in KEYS] == [None] * 3
    base, shape = sizes(plain), tool_shape(plain)
    # the default values written out give the same force
    same = geometry(f"edge_thickness = {EDGE_THICKNESS}\nedge_width = {shape.edge_width!r}\n"
                    f"rake_deg = {float(np.degrees(shape.floor_angle))!r}")
    assert sizes(same).total == pytest.approx(base.total, rel=1e-12)
    got = sizes(geometry(f"edge_thickness = {2 * EDGE_THICKNESS}\n"
                         f"edge_width = {shape.edge_width / 4!r}"))
    assert got.edge == pytest.approx(base.edge / 2) and got.wedge == base.wedge
    g = geometry("rake_deg = 40")
    assert np.degrees(sizes(g).rake) == pytest.approx(40.0) and sizes(g).wedge != base.wedge
    # a full bucket digs with its opening plane, whatever the floor
    assert sizes(g, g.struck_capacity).rake == sizes(plain, plain.struck_capacity).rake
    blade = dataclasses.replace(g, mode="push")
    assert sizes(blade, 1.0).rake == pytest.approx(np.radians(40.0))
    with pytest.raises(ValueError, match=r"tool.edge_width 9 is wider than the tool \("):
        geometry("edge_width = 9")
    for wrong in (90, 170, -60):  # e.g. measured from the other side
        with pytest.raises(ValueError, match=rf"tool.rake_deg {wrong} is more than 45 deg from"):
            geometry(f"rake_deg = {wrong}")


def test_check_tool_prints_the_values(monkeypatch, tmp_path, capsys):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    from coaria.machines import check
    d = _package(monkeypatch, tmp_path, "rake_deg = -5\nedge_width = 0.4")
    assert check.main([str(d), "--no-figure"]) == 0
    line = next(s for s in capsys.readouterr().out.splitlines() if "wedge digging" in s)
    assert "rake_deg -5, edge_width 0.4, plate angle of the outline 3.1 deg" in line
