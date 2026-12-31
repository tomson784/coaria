"""`--config FILE` of the ROS bridge: the real option parser up to the bridge configuration and
the simulator configuration (no Genesis scene, no ROS node). Where rclpy is not installed, empty
stand-ins are imported for the ROS packages."""
from __future__ import annotations

import importlib
import importlib.util
import re
import sys
import types
from pathlib import Path

import pytest

pytest.importorskip("numpy")

from coaria import sim_config as S
from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
from coaria.machines import package as P
from coaria.robots.cad_models import CAD_MODELS

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "configs" / "sim"
SAMPLES = ROOT / "examples" / "machine_package"
BRIDGE_MODULE = "coaria.adapters.ros2.bridge"
SKID = ("--joint-converter", "sample_skid_drive")
CONVERTER = {"cad_wl": (), "cad_backhoe": SKID, "cad_dozer": SKID, "cad_truck": SKID}

needs_genesis = pytest.mark.skipif(
    importlib.util.find_spec("genesis") is None
    or not all(CAD_MODELS[m].available() for m in CONVERTER),
    reason="Genesis or the public CAD models are not installed")


class _Constants(type):
    def __getattr__(cls, name: str):
        if not name.isupper():  # e.g. QoS policies
            raise AttributeError(name)
        return name


class _Stub(types.ModuleType):
    """A ROS package: every name is an empty class that takes any argument."""

    def __init__(self, name: str) -> None:
        super().__init__(name)
        self.__path__ = []

    def __getattr__(self, name: str):
        if name.startswith("__"):
            raise AttributeError(name)
        cls = _Constants(name, (), {"__init__": lambda self, *a, **k: None})
        setattr(self, name, cls)
        return cls


@pytest.fixture
def bridge(monkeypatch):
    monkeypatch.setenv(P.ENV_VAR, "")  # also restores what a test registers
    monkeypatch.setenv("ROS_DOMAIN_ID", "42")
    monkeypatch.setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST")
    monkeypatch.chdir(ROOT)
    if importlib.util.find_spec("rclpy") is not None:
        yield importlib.import_module(BRIDGE_MODULE)
        return
    for name in ("rclpy", "rclpy.callback_groups", "rclpy.clock", "rclpy.context",
                 "rclpy.executors", "rclpy.node", "rclpy.qos", "rclpy.signals", "rclpy.task",
                 "coaria_msgs", "coaria_msgs.msg", "coaria_msgs.srv", "diagnostic_msgs",
                 "diagnostic_msgs.msg", "rosgraph_msgs", "rosgraph_msgs.msg", "sensor_msgs",
                 "sensor_msgs.msg", "builtin_interfaces", "builtin_interfaces.msg"):
        monkeypatch.setitem(sys.modules, name, _Stub(name))
    package = importlib.import_module("coaria.adapters.ros2")
    before = {n for n in sys.modules if n.startswith("coaria.adapters.ros2.")}
    yield importlib.import_module(BRIDGE_MODULE)
    for n in {n for n in sys.modules if n.startswith("coaria.adapters.ros2.")} - before:
        del sys.modules[n]  # made with the stand-ins
        if hasattr(package, n.rpartition(".")[2]):
            delattr(package, n.rpartition(".")[2])


class _Stop(BaseException):
    pass


def config(bridge, monkeypatch, *argv: str) -> BridgeConfig:
    """The BridgeConfig that `main` gives to SimBridge."""
    got = []

    def stop(cfg, **kw):
        got.append(cfg)
        raise _Stop

    with monkeypatch.context() as m:
        m.setattr(bridge, "SimBridge", stop)
        with pytest.raises(_Stop):
            bridge.main(list(argv))
    return got[0]


def host(bridge, monkeypatch, capsys, *argv: str):
    """(simulator configuration, printed lines) of a bridge that is built but not started."""
    got = []

    def start(self):
        got.append(self.inner)
        raise _Stop

    monkeypatch.setattr(bridge.SimBridge, "start", start)
    monkeypatch.setattr(bridge.signal, "signal", lambda *a: None)
    capsys.readouterr()
    with pytest.raises(_Stop):
        bridge.main(["--backend", "genesis", *argv])
    inner = got[0]
    return (inner.sim if hasattr(inner, "sim") else inner).cfg, capsys.readouterr().out


def error(bridge, capsys, *argv: str) -> str:
    """The one error line of a refused start."""
    capsys.readouterr()
    try:
        code = bridge.main(list(argv))
    except SystemExit as e:
        code = e.code
    err = capsys.readouterr().err
    assert code == 2 and err.count("\n") == 1 and "Traceback" not in err, err
    return err.strip()


def write(tmp_path, content: str) -> str:
    p = tmp_path / "a.toml"
    p.write_text(content, encoding="utf-8")
    return str(p)


def text(layout="single_machine", models=("cad_wl",), names=("m0", "m1"), top="", world="",
         demo="", rest="") -> str:
    out = [f'format = "{S.FORMAT}"', top, "[world]", f'layout = "{layout}"', world]
    for i, (n, m) in enumerate(zip(names, models, strict=False)):
        out += ["[[machines]]", f'name = "{n}"', f'model = "{m}"', demo if i == 0 else ""]
    return "\n".join([*out, rest, ""])


# ------------------------------------------------------------------------------- key table

# label -> (TOML value, field of BridgeConfig, its value)
MAPPED = {
    "world.field": ('"river"', "scenery_field", "river"),
    "world.scenery": ("false", "scenery", False),
    "world.plant": ('"cad"', "plant", "cad"),
    "world.material": ('"coarse_rock"', "material", "coarse_rock"),
    "method.motion": ('"dynamic"', "motion", "dynamic"),
    "method.resistance": ('"wedge"', "resistance", "wedge"),
    "method.relaxation": ('"axis"', "relaxation", "axis"),
    "method.pile_soil": ('"firm"', "pile_soil", "firm"),
    "method.ground_grip": ('"soil"', "ground_grip", "soil"),
    "method.swell": ("1.3", "firm_soil", {"swell": 1.3}),
    "method.firm_cohesion": ("9.0", "firm_soil", {"cohesion": 9e3}),
    "method.firm_angle": ("70.0", "firm_soil", {"angle_deg": 70.0}),
    "method.cell": ("0.2", "cell", 0.2),
    "method.grains": ("7", "grain_pool", 7),
    "render.cameras": ('["ego", "side"]', "cameras", ("ego", "side")),
    "render.resolution": ("[320, 180]", "camera_res", (320, 180)),
    "render.camera_hz": ("10", "camera_hz", 10),
    "render.renderer": ('"raytracer"', "renderer", "raytracer"),
    "render.quality": ('"balanced"', "render_quality", "balanced"),
    "run.device": ('"gpu"', "device", "gpu"),
}
SKIPPED = {"run.policy": '"idle"', "run.seconds": "5.0"}
REFUSED = {"method.particles"}
# mapped; test_trench_loading.py, test_pit_entry.py
DIG = {"world.dig_area", "method.ground_soil", "world.dig_ramp", "method.pit_entry",
       "method.track_support"}


def one_key(label: str, value: str, **kw) -> str:
    section, name = label.split(".")
    line = f"{name} = {value}"
    return text(world=line, **kw) if section == "world" else text(rest=f"[{section}]\n{line}", **kw)


def test_every_key_is_mapped_skipped_or_refused():
    skipped = {*SKIPPED, "machines[].demo.cycles", "machines[].demo.passes"}
    for k in S.KEYS:
        want = (S.SKIPPED if k.label in skipped else S.REFUSED if k.label in REFUSED
                else None)
        assert k.bridge == want if want else k.bridge.startswith("--") or not k.bridge, k.label
    # [lidar] is only for layout free, which has a bridge of its own (test_ros2_scene_config.py)
    assert {k.label for k in S.KEYS if k.section != "lidar"} == {
        *MAPPED, *skipped, *REFUSED, *DIG, "machine_files"}


@pytest.mark.parametrize("label", MAPPED)
def test_mapped_key(bridge, monkeypatch, tmp_path, label):
    value, field, want = MAPPED[label]
    base = config(bridge, monkeypatch, "--config", write(tmp_path, text()))
    got = config(bridge, monkeypatch, "--config", write(tmp_path, one_key(label, value)))
    assert getattr(got, field) == want != getattr(base, field)
    changed = {f for f in vars(got) if getattr(got, f) != getattr(base, f)}
    assert changed - {field} <= {"apply_material", "render_quality"}, changed


def test_resistance_reaches_the_backend(bridge, monkeypatch, tmp_path):
    got = []

    def make(name, tick_ns, **kw):
        got.append((kw["model"], kw["resistance"]))
        raise _Stop

    monkeypatch.setattr(bridge, "make_backend", make)
    argv = ("--backend", "genesis", "--joint-converter", "sample_skid_drive")
    f = write(tmp_path, one_key("method.resistance", '"wedge"', models=("cad_backhoe",)))
    for more in (("--model", "cad_backhoe"), ("--model", "cad_backhoe", "--resistance", "wedge"),
                 ("--config", f)):
        with pytest.raises(_Stop):
            bridge.main([*argv, *more])
    assert got == [("cad_backhoe", r) for r in ("auto", "wedge", "wedge")]


def test_machine_keys(bridge, monkeypatch, tmp_path):
    c = config(bridge, monkeypatch, "--config", write(tmp_path, text(names=("loader_1",))))
    assert (c.model, c.machine, c.scenario, c.truck) == ("cad_wl", "loader_1", "pile", "")
    # the wheel loader receives the commands, also when the truck is written first
    f = write(tmp_path, text("truck_loading", ("cad_truck", "cad_wl"), ("hauler", "loader")))
    c = config(bridge, monkeypatch, "--config", f)
    assert (c.model, c.machine, c.scenario, c.truck) == (
        "cad_wl", "loader", "truck_loading", "cad_truck")
    c = config(bridge, monkeypatch, "--config", f, "--scenario", "pile")  # typed: no truck
    assert (c.scenario, c.truck) == ("pile", "")


def test_machine_files(bridge, monkeypatch, tmp_path):
    f = write(tmp_path, text(models=("sample_excavator",),
                             top=f'machine_files = ["{SAMPLES / "sample_excavator"}"]'))
    c = config(bridge, monkeypatch, "--backend", "genesis", "--config", f,
               "--joint-converter", "package")
    assert c.model == "sample_excavator"


def test_skipped_settings_are_one_line(bridge, monkeypatch, capsys, tmp_path):
    rest = "[run]\n" + "\n".join(f"{k.split('.')[1]} = {v}" for k, v in SKIPPED.items())
    f = write(tmp_path, text("truck_loading", ("cad_wl", "cad_truck"),
                             top='args = ["--substeps", "4"]', demo="demo = { passes = 3 }",
                             rest=rest))
    sim = S.read(f)
    assert S.not_in_bridge(sim) == ["run.policy", "run.seconds", "machines[0].demo.passes",
                                    'args ["--substeps", "4"]']
    from coaria.adapters.ros2.config import config_file_lines
    plain = config(bridge, monkeypatch, "--config", f)
    lines = config_file_lines(sim, {}, plain, None)
    assert lines[0] == "not used by the ROS bridge: " + ", ".join(S.not_in_bridge(sim))
    assert len(lines) == 2 and "mock backend has no scene" in lines[1]
    assert plain == config(bridge, monkeypatch, "--config", write(
        tmp_path, text("truck_loading", ("cad_wl", "cad_truck"))))


# ------------------------------------------------------------------------------- precedence


def test_typed_arguments_win(bridge, monkeypatch, tmp_path):
    f = write(tmp_path, text(
        models=("cad_backhoe",), world='field = "river"\nscenery = false\nmaterial = "coarse_rock"',
        rest='[method]\nmotion = "dynamic"\ncell = 0.2\ngrains = 9\n'
             '[render]\ncameras = ["side"]\nresolution = [320, 180]\ncamera_hz = 10\n'
             'quality = "balanced"\n[run]\ndevice = "gpu"'))

    def get(*argv):
        return config(bridge, monkeypatch, "--backend", "genesis", *SKID, "--config", f, *argv)

    c = get()
    assert (c.motion, c.cell, c.grain_pool, c.material) == ("dynamic", 0.2, 9, "coarse_rock")
    # values equal to the defaults of the bridge
    c = get("--field", "pit", "--scenery", "--material", "soil", "--motion", "kinematic",
            "--cell", "0.1", "--grains", "0", "--cameras", "", "--camera-res", "640x360",
            "--camera-hz", "20", "--render-quality", "fast", "--device", "cpu",
            "--machine", "wheel_loader")
    assert (c.scenery_field, c.scenery, c.material, c.motion, c.cell, c.grain_pool) == (
        "pit", True, "soil", "kinematic", 0.1, 0)
    assert (c.cameras, c.camera_res, c.camera_hz, c.render_quality, c.device, c.machine) == (
        (), (640, 360), 20, "fast", "cpu", "wheel_loader")
    # old spellings
    assert get("--rocks", "3").grain_pool == 3
    assert get("--site-motion", "kinematic").motion == "kinematic"
    assert get("--site-dynamics", "kinematic").motion == "kinematic"
    assert get("--model", "cad_dozer").model == "cad_dozer"
    assert get("--model", "cad_dozer").machine == "m0"  # --model changes the model only


def test_typed_model_of_another_kind_ignores_the_demo_of_the_file(bridge, monkeypatch, capsys,
                                                                  tmp_path):
    f = str(SIM / "backhoe.toml")
    assert "machines[0].demo.cycles" in S.not_in_bridge(S.read(f))
    for model in ("cad_dozer", "cad_truck", "cad_wl", "cad_backhoe20"):
        c = config(bridge, monkeypatch, "--backend", "genesis", "--config", f, "--model", model,
                   *(CONVERTER.get(model, SKID)), "--motion", "dynamic")
        assert (c.model, c.machine) == (model, "backhoe")
    # a run script would use the key
    with pytest.raises(S.ConfigError, match="demo.cycles is not used for cad_dozer"):
        S.script_for(f, ["--machine", "cad_dozer"])
    # a file that does not fit itself
    f = write(tmp_path, text(demo="demo = { cycles = 3 }"))
    assert "demo.cycles is not used for cad_wl" in error(bridge, capsys, "--config", f)


def test_abbreviations_with_a_file(bridge, monkeypatch, tmp_path):
    f = write(tmp_path, text(world="scenery = false"))
    for short in ("--sc", "--sce", "--scen", "--scena"):
        assert config(bridge, monkeypatch, "--config", f, short, "flat").scenario == "flat"
        assert config(bridge, monkeypatch, "--config", f, f"{short}=flat").scenario == "flat"
    for option in ("--co", "--con", "--conf", "--confi", "--config"):
        for given in ([option, f], [f"{option}={f}"]):
            assert config(bridge, monkeypatch, *given).scenery is False
            assert config(bridge, monkeypatch, *given, "--scenery").scenery is True


def test_ignored_old_motion_flag_keeps_the_value_of_the_file(bridge, monkeypatch, capsys, tmp_path):
    for value in ("dynamic", "kinematic"):
        f = write(tmp_path, one_key("method.motion", f'"{value}"'))
        c = config(bridge, monkeypatch, "--config", f, "--site-motion", "kinematic")
        assert c.motion == value
        assert "--site-motion is ignored for the wheel loader" in capsys.readouterr().err


def test_typed_renderer_drops_the_quality_of_the_file(bridge, monkeypatch, capsys, tmp_path):
    f = write(tmp_path, one_key("render.quality", '"balanced"'))
    c = config(bridge, monkeypatch, "--config", f, "--renderer", "raytracer")
    assert (c.renderer, c.render_quality) == ("raytracer", "camera")
    assert capsys.readouterr().err == (
        f'{f}: render.quality = "balanced" is not used with --renderer raytracer\n')
    f = write(tmp_path, one_key("render.renderer", '"raytracer"'))
    c = config(bridge, monkeypatch, "--config", f, "--render-quality", "fast")
    assert (c.renderer, c.render_quality) == ("rasterizer", "fast")
    assert "is not used with --render-quality fast" in capsys.readouterr().err


@pytest.mark.parametrize("argv, want", [
    ([], {}),
    (["--backend", "genesis"], {"backend": "genesis"}),
    (["--backend", "genesis", "--scenario", "truck_loading", "--truck", "cad_truck"],
     {"backend": "genesis", "scenario": "truck_loading", "truck": "cad_truck"}),
    (["--backend", "genesis", "--model", "cad_backhoe", *SKID, "--material", "soil",
      "--machine", "backhoe"],
     {"backend": "genesis", "model": "cad_backhoe", "joint_converter": "sample_skid_drive",
      "machine": "backhoe"}),
    (["--backend", "genesis", "--model", "cad_dozer", *SKID, "--site-dynamics", "physical"],
     {"backend": "genesis", "model": "cad_dozer", "joint_converter": "sample_skid_drive",
      "motion": "dynamic"}),
    (["--backend", "genesis", "--site-motion", "kinematic", "--rocks", "4"],
     {"backend": "genesis", "grain_pool": 4}),
    (["--mode", "ros2_lockstep", "--cameras", "ego,side", "--camera-res", "64x48",
      "--render-mode", "async", "--render-quality", "photo", "--seed", "3"],
     {"mode": BridgeMode.LOCKSTEP, "cameras": ("ego", "side"), "camera_res": (64, 48),
      "render_quality": "camera", "seed": 3}),
    (["--f", "python", "--sc", "flat"], {"scenario": "flat"}),  # abbreviations
    (["--config", ""], {}),
])
def test_no_file_gives_the_configuration_of_the_arguments(bridge, monkeypatch, argv, want):
    got = config(bridge, monkeypatch, *argv)
    assert got == BridgeConfig(**want)
    assert (got.scenery_field, got.scenery, got.plant, got.cell, got.apply_material) == (
        None, True, None, None, False)


# ---------------------------------------------------------------------------------- errors


def test_refusals_are_one_line(bridge, capsys, tmp_path):
    genesis = ("--backend", "genesis", "--config")

    def refused(content: str, *argv: str) -> str:
        f = write(tmp_path, content)
        line = error(bridge, capsys, *genesis, f, *argv)
        assert f in line
        return line

    for layout, name in ("fleet", "fleet"), ("free", "free_scene"):  # free: the scene bridge
        assert f"layout {layout} cannot be used with the ROS bridge" in error(
            bridge, capsys, *genesis, str(SIM / f"{name}.toml"))
    area = "dig_area = [3, 0, 5, 3, 2]"
    assert "world.dig_area is not used" in refused(text(world=area))
    assert "dig_area is only for excavators, and with pit_entry for bulldozers, not 'cad_dozer'" in refused(
        text(models=("cad_dozer",), world=area), "--joint-converter", "sample_skid_drive")
    assert "--ground-soil: there is no --dig-area" in refused(
        text(models=("cad_backhoe",), rest='[method]\nground_soil = "loose"'),
        "--joint-converter", "sample_skid_drive")
    (tmp_path / "p.yaml").write_text("{}")
    assert "method.particles cannot be used with the ROS bridge" in refused(
        text(rest='[method]\nparticles = "p.yaml"'))
    assert "needs joint_converter" in refused(text(models=("cad_backhoe",)))
    assert "4-value Action only" in refused(one_key("method.motion", '"kinematic"'))
    assert "world.plant is not used for cad_dozer" in refused(
        one_key("world.plant", '"cad"'), "--model", "cad_dozer")
    assert "plant is not used for 'cad_dozer'" in refused(
        text(models=("cad_dozer",)), *SKID, "--plant", "cad")
    assert "--model 'cad_x': unknown machine" in refused(text(), "--model", "cad_x")
    assert "--model 'cad_dozer' is not a wheel loader" in refused(
        text("truck_loading", ("cad_wl", "cad_truck")), "--model", "cad_dozer")
    assert "unknown machine" in refused(text(models=("local_test_a",)))  # not public
    assert "--material 'mud'" in refused(text(), "--material", "mud")
    assert "cell must be a positive number" in refused(text(), "--cell", "0")
    assert 'world.field = "moon": choose from pit, river' in refused(
        one_key("world.field", '"moon"'))
    assert "cannot be a ROS namespace" in refused(text(names=("1wl",)))
    assert "unknown key 'materal'" in refused(text(world='materal = "soil"'))
    assert "cannot read the file" in error(bridge, capsys, *genesis, str(tmp_path / "no.toml"))
    for f in (write(tmp_path, text()), str(SIM / "wheel_loader.toml"),  # the latter has cameras
              str(SIM / "truck_loading.toml")):
        assert "--frontend cpp does not take --config" in error(
            bridge, capsys, "--config", f, "--frontend", "cpp")
    for argv in (["--field", "pit"], ["--no-scenery"], ["--plant", "cad"], ["--cell", "0.2"]):
        assert "--frontend cpp has no --field" in error(bridge, capsys, "--frontend", "cpp", *argv)


def test_ros_domain_error_does_not_name_the_file(bridge, monkeypatch, capsys, tmp_path):
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")
    line = error(bridge, capsys, "--config", write(tmp_path, text()))
    assert "denied" in line and "a.toml" not in line


def test_start_failure_prints_a_traceback_without_a_file_only(bridge, monkeypatch, capsys, tmp_path):
    def start(self):
        raise ValueError("bad\nsetting")

    monkeypatch.setattr(bridge.SimBridge, "start", start)
    monkeypatch.setattr(bridge.SimBridge, "stop", lambda self: None)
    monkeypatch.setattr(bridge.signal, "signal", lambda *a: None)
    f = write(tmp_path, text())
    assert bridge.main(["--config", f]) == 1
    err = capsys.readouterr().err
    assert err == (f"coaria sim bridge failed to start: {f} (with the typed arguments): "
                   "ValueError: bad setting\n")
    assert bridge.main([]) == 1
    assert "Traceback" in capsys.readouterr().err


# -------------------------------------------------------------------- simulator configuration


@needs_genesis
@pytest.mark.parametrize("name", sorted(p.stem for p in SIM.glob("*.toml")
                                        if p.stem not in ("fleet", "free_scene",
                                                          "trench_loading", "pit_entry",
                                                          "loader_cut")))
def test_shipped_file_reaches_the_simulator(bridge, monkeypatch, capsys, name):
    path = str(SIM / f"{name}.toml")
    sim = S.read(path)
    host_machine = sim.machines[0]
    model = host_machine["model"]
    cfg, out = host(bridge, monkeypatch, capsys, "--config", path, *CONVERTER[model])
    values = {k.label: v for k, v in sim.values.items()}
    assert getattr(cfg, "model", None) == model or cfg.machine == model
    assert (cfg.material, cfg.scenery_field, cfg.scenery, cfg.motion, cfg.cell) == (
        values["world.material"], values["world.field"], True, values["method.motion"],
        values["method.cell"])
    assert ",".join(cfg.cameras) == values["render.cameras"]
    assert f"model={model} namespace=/{host_machine['name']} " in out
    assert f"material={cfg.material} field=pit scenery=on" in out
    assert "not used by the ROS bridge: run.policy" in out
    if model == "cad_wl":
        assert cfg.plant == "field" and "world.plant is not set: field in the ROS bridge, cad" in out
        assert (cfg.truck is not None) == (name == "truck_loading")
        assert "method.grains is not set" not in out and cfg.grain_pool == 60
    else:
        assert ("method.grains is not set: 0 in the ROS bridge, 60 in scripts/run_site.py"
                in out) == (name != "dig_area")
        assert cfg.grain_pool == 0
    # the namespaces of the teleop sample
    teleop = (ROOT / "scripts" / "ros2_simple_teleop.sh").read_text()
    assert re.search(rf"^\s*{model}(\|\w+)?\) echo {host_machine['name']} ;;", teleop,
                     re.MULTILINE)


@needs_genesis
def test_pit_settings_reach_the_simulator(bridge, monkeypatch, capsys, tmp_path):
    f = write(tmp_path, text(
        models=("cad_dozer",), world="material = \"soil\"\ndig_area = [9, 0, 12, 5, 1]\ndig_ramp = 4.0",
        rest='[method]\nmotion = "kinematic"\npit_entry = true\ntrack_support = "firm"'))
    argv = ("--config", f, *CONVERTER["cad_dozer"])
    for typed, want in (((), (True, 4.0, "firm")),
                        (("--dig-ramp", "5", "--track-support", "surface"), (True, 5.0, "surface"))):
        cfg = config(bridge, monkeypatch, "--backend", "genesis", *argv, *typed)
        assert (cfg.pit_entry, cfg.dig_ramp, cfg.track_support) == want
        cfg, out = host(bridge, monkeypatch, capsys, *argv, *typed)
        assert (cfg.pit_entry, cfg.dig_ramp, cfg.track_support) == want
        assert f"pit_entry=on dig_ramp={want[1]:g} track_support={want[2]}" in out


@needs_genesis
def test_scene_settings_reach_the_simulator(bridge, monkeypatch, capsys, tmp_path):
    world = 'field = "river"\nscenery = false'
    rest = "[method]\ncell = 0.2\ngrains = 5"
    for model, converter in CONVERTER.items():
        plant = '\nplant = "cad"' if model == "cad_wl" else ""
        cfg, out = host(bridge, monkeypatch, capsys, *converter, "--config", write(
            tmp_path, text(models=(model,), world=world + plant, rest=rest)))
        assert (cfg.scenery_field, cfg.scenery, cfg.cell, cfg.grain_pool) == ("river", False, 0.2, 5)
        assert "is not set" not in out
        if plant:
            assert cfg.plant == "cad"
        # the options without a file
        typed, out = host(bridge, monkeypatch, capsys, *converter, "--model", model,
                          "--field", "river", "--no-scenery", "--cell", "0.2", "--grains", "5",
                          *(("--plant", "cad") if plant else ()))
        assert repr(typed) == repr(cfg) and "a.toml" not in out


@needs_genesis
def test_material_of_site_machines_applies_with_a_file_only(bridge, monkeypatch, capsys, tmp_path):
    for model in ("cad_backhoe", "cad_dozer", "cad_truck"):
        plain = ["--model", model, *SKID]
        f = write(tmp_path, text(models=(model,)))
        soil = str(tmp_path / "soil.toml")
        Path(soil).write_text(text(models=(model,), world='material = "soil"'))
        for argv, want in ((plain, "crushed_stone"),
                           ([*plain, "--material", "soil"], "crushed_stone"),
                           (["--config", f, *SKID], "crushed_stone"),  # not set
                           (["--config", f, *SKID, "--material", "soil"], "soil"),
                           (["--config", soil, *SKID], "soil"),
                           (["--config", soil, *SKID, "--material", "coarse_rock"],
                            "coarse_rock")):
            assert host(bridge, monkeypatch, capsys, *argv)[0].material == want, argv


@needs_genesis
def test_omitted_material_of_truck_loading_and_unknown_camera(bridge, monkeypatch, capsys, tmp_path):
    f = write(tmp_path, text("truck_loading", ("cad_wl", "cad_truck")))
    cfg, out = host(bridge, monkeypatch, capsys, "--config", f)
    assert cfg.material == "soil"
    assert ("world.material is not set: soil in the ROS bridge, crushed_stone in "
            "scripts/run_truck_loading.py") in out
    for model in ("cad_wl", "cad_backhoe"):
        f = write(tmp_path, text(models=(model,), rest='[render]\ncameras = ["moon"]'))
        capsys.readouterr()
        assert bridge.main(["--backend", "genesis", "--config", f, *CONVERTER[model]]) == 2
        err = capsys.readouterr().err
        assert "unknown camera" in err and f in err and "Traceback" not in err


@needs_genesis
def test_actuators_of_the_file_and_typed(bridge, monkeypatch, tmp_path, capsys):
    lag = 'actuators = { channels = { default = { tau_s = 0.25 } } }'
    path = write(tmp_path, text(models=("cad_backhoe",)).replace(
        'model = "cad_backhoe"', f'model = "cad_backhoe"\n{lag}', 1))
    assert lag in Path(path).read_text()
    cfg, out = host(bridge, monkeypatch, capsys, "--config", path, *SKID)
    assert cfg.actuators.channels["default"].tau_s == 0.25 and "actuators=per_joint" in out
    cfg, out = host(bridge, monkeypatch, capsys, "--config", path, *SKID, "--actuators", "none")
    assert cfg.actuators.model == "none" and "actuators=" not in out
    # the lever commands of the wheel loader have their own response
    err = error(bridge, capsys, "--backend", "genesis", "--actuators", "0.1,0.1")
    assert "has its own response" in err
