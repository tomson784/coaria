"""ROS-free parts of the ROS 2 adapter: SIM domain guard, config, hand-over buffers,
backend factory. Runs without rclpy."""
import importlib.util
import os
import re
from pathlib import Path

import pytest

from coaria.adapters.ros2.backend import CommandSimBackend, make_backend
from coaria.adapters.ros2.buffers import CommandFifo, LatestSlot
from coaria.adapters.ros2.config import (
    BridgeConfig,
    BridgeMode,
    DomainError,
    check_sim_domain,
    config_from_mapping,
    parse_id_set,
)


def test_parse_id_set():
    assert parse_id_set("42") == {42}
    assert parse_id_set("40-42, 50") == {40, 41, 42, 50}
    for bad in ("x", "5-3", "300", "-1"):
        with pytest.raises(ValueError):
            parse_id_set(bad)


@pytest.mark.parametrize("env", [
    {},  # unset: no implicit default domain 0
    {"ROS_DOMAIN_ID": ""},
    {"ROS_DOMAIN_ID": "0"},  # denied (real robots usually use the default)
    {"ROS_DOMAIN_ID": "0", "COARIA_SIM_DOMAIN_IDS": "0-50"},  # denied wins over allowed
    {"ROS_DOMAIN_ID": "7"},  # not an allowed SIM domain
    {"ROS_DOMAIN_ID": "abc"},
    {"ROS_DOMAIN_ID": "42", "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"},
    {"ROS_DOMAIN_ID": "42", "ROS_STATIC_PEERS": "192.168.0.10"},
])
def test_non_sim_domain_is_refused(env):
    with pytest.raises(DomainError):
        check_sim_domain(dict(env))


def test_sim_domain_accepted_and_localhost_discovery_set():
    env = {"ROS_DOMAIN_ID": "42"}
    assert check_sim_domain(env) == 42
    assert env["ROS_AUTOMATIC_DISCOVERY_RANGE"] == "LOCALHOST"
    env = {"ROS_DOMAIN_ID": "45", "COARIA_SIM_DOMAIN_IDS": "40-49",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "localhost"}
    assert check_sim_domain(env) == 45


def test_config():
    c = config_from_mapping({"mode": "ros2_lockstep", "tick_ns": "5000000",
                             "publish_clock": "false"})
    assert c.mode is BridgeMode.LOCKSTEP and c.tick_ns == 5_000_000 and not c.publish_clock
    assert BridgeConfig(machine="wl0").topic("command") == "/wl0/command"
    assert BridgeConfig().lockstep_prepare  # default on
    assert not config_from_mapping({"lockstep_prepare": "false"}).lockstep_prepare
    assert not BridgeConfig().tick_profile  # measurement only, opt-in (docs/ros2_internals.md §16.7.2)
    assert config_from_mapping({"tick_profile": "true"}).tick_profile
    assert config_from_mapping({"tick_profile": True}).tick_profile
    for bad in ({"tick_ns": "0"}, {"machine": "a/b"}, {"foo": 1},
                {"mode": "realtime"}):
        with pytest.raises(ValueError):
            config_from_mapping(bad)


def test_latest_slot_counts_overwrites():
    s: LatestSlot[int] = LatestSlot()
    assert s.take() is None
    s.put(1)
    s.put(2)
    s.put(3)
    assert s.take() == 3 and s.take() is None and s.overwritten == 2


def test_command_fifo_refuses_when_full():
    q: CommandFifo[str] = CommandFifo(2)
    assert q.put(0, "a") and q.put(1, "b")
    assert not q.put(2, "c")  # refused, not dropping "a"
    assert q.max_sequence == 2 and len(q) == 2
    assert q.drain() == ["a", "b"] and len(q) == 0
    q.mark_seen(5)
    assert q.max_sequence == 5 and len(q) == 0


def test_backend_factory():
    b = make_backend("mock", 10_000_000)
    assert isinstance(b, CommandSimBackend) and b.schema.id == "wheel_loader/0.1"
    with pytest.raises(ValueError):
        make_backend("real_machine", 10_000_000)


@pytest.mark.parametrize("tick_ns, kw, match", [
    (10_000_000, {"model": "local_test_a"}, "non-public"),  # private descriptions are never hosted
    (10_000_000, {"model": "local_test_b"}, "non-public"),
    (10_000_000, {"model": "wl99"}, "unknown Genesis model"),
    (5_000_000, {}, "100 Hz"),  # Genesis physics dt is 10 ms
    (20_000_000, {}, "100 Hz"),
    (10_000_000, {"material": "mud"}, "material"),
    (10_000_000, {"scenario": "hill"}, "scenario"),
    (10_000_000, {"device": "tpu"}, "device"),
])
def test_genesis_backend_refuses_bad_options(tick_ns, kw, match):
    # checked before Genesis is imported (also where Genesis is not installed)
    if "material" in kw:  # the material table lives in coaria.terrain.heightfield (numpy)
        pytest.importorskip("numpy")
    with pytest.raises(ValueError, match=match):
        make_backend("genesis", tick_ns, **kw)


def test_genesis_backend_build_options():
    pytest.importorskip("numpy")
    if importlib.util.find_spec("genesis") is None:
        from coaria.robots.cad_models import CAD_MODELS
        if CAD_MODELS["cad_wl"].available():
            with pytest.raises(RuntimeError, match="not installed"):
                make_backend("genesis", 10_000_000)
        else:  # Mock image: assets/ hidden, the model check comes before the Genesis import
            with pytest.raises(ValueError, match="not present here"):
                make_backend("genesis", 10_000_000)
        return
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend
    b = make_backend("genesis", 10_000_000)  # built lazily: no scene until connect
    assert isinstance(b, GenesisWheelLoaderBackend) and isinstance(b, CommandSimBackend)
    c = b.cfg
    assert (c.model, c.material, c.device, c.control_mode) == ("cad_wl", "soil", "cpu", "machine")
    assert c.cameras == () and not c.show_viewer and b.tick_ns == 10_000_000
    assert c.pile_center == (13.0, 0.0)
    flat = make_backend("genesis", 10_000_000, model="cad_wl", scenario="flat", seed=3)
    assert flat.cfg.model == "cad_wl" and flat.cfg.pile_center[0] > 50 and flat.cfg.seed == 3
    # rigid grain pool: material default (60 for soil) unless --grains is given
    assert c.grain_pool == 60
    assert make_backend("genesis", 10_000_000, grain_pool=0).cfg.grain_pool == 0
    assert make_backend("genesis", 10_000_000, grain_pool=12).cfg.grain_pool == 12


def test_genesis_options_in_config():
    c = config_from_mapping({"backend": "genesis", "model": "cad_wl", "material": "crushed_stone",
                             "scenario": "flat", "device": "cpu", "seed": "2",
                             "status_period_s": "0.5"})
    assert (c.model, c.material, c.scenario, c.seed, c.status_period_s) == \
        ("cad_wl", "crushed_stone", "flat", 2, 0.5)
    with pytest.raises(ValueError):
        BridgeConfig(status_period_s=0)


def test_truck_loading_scenario_options():
    """Scenario "truck_loading": static truck (default cad_truck), wheel loaders only; --truck
    is refused with the other scenarios (config and make_backend, before Genesis is imported)."""
    c = config_from_mapping({"backend": "genesis", "model": "cad_wl",
                             "scenario": "truck_loading"})
    assert (c.truck, c.resolved_truck) == ("", "cad_truck")
    c = config_from_mapping({"scenario": "truck_loading", "truck": "cad_truck"})
    assert c.resolved_truck == "cad_truck"
    assert config_from_mapping({}).resolved_truck == ""  # other scenarios: no truck
    for bad in ({"truck": "cad_truck"}, {"scenario": "flat", "truck": "cad_truck"},
                {"scenario": "truck_loading", "truck": "tipper"},
                {"backend": "genesis", "model": "cad_truck", "joint_converter": "identity",
                 "scenario": "truck_loading"}):
        with pytest.raises(ValueError):
            config_from_mapping(bad)
    with pytest.raises(ValueError, match="truck scenario"):
        make_backend("genesis", 10_000_000, truck="cad_truck")
    with pytest.raises(ValueError, match="unknown truck"):
        make_backend("genesis", 10_000_000, scenario="truck_loading", truck="tipper")
    with pytest.raises(ValueError, match="site machine"):
        make_backend("genesis", 10_000_000, model="cad_dozer", scenario="truck_loading",
                     control_mode="joint")
    root = Path(__file__).resolve().parents[1]
    for mod in ("bridge.py", "shm_host.py"):
        src = (root / "src/coaria/adapters/ros2" / mod).read_text()
        assert '"--truck"' in src and '"truck": a.truck' in src, mod


def test_truck_loading_scenario_matches_the_direct_layout():
    if importlib.util.find_spec("genesis") is None:
        pytest.skip("Genesis not installed")
    from coaria.backends.truck_scenario import truck_loading_config
    from coaria.robots.cad_models import CAD_MODELS
    cases = []
    if CAD_MODELS["cad_wl"].available() and CAD_MODELS["cad_truck"].available():
        cases += [("cad_wl", ""), ("cad_wl", "cad_truck")]  # default truck: cad_truck
    for model, truck in cases:
        b = make_backend("genesis", 10_000_000, model=model, material="crushed_stone",
                         scenario="truck_loading", truck=truck)
        ref, _ = truck_loading_config(model, "crushed_stone", truck=truck or "cad_truck")
        for f in ("terrain_origin", "terrain_size", "truck", "truck_pose", "camera_fixed",
                  "pile_center", "pile_radius", "motion"):
            assert getattr(b.cfg, f) == getattr(ref, f), (model, f)
    # the other scenarios: no truck (unchanged)
    assert make_backend("genesis", 10_000_000).cfg.truck is None


def test_grain_pool_option():
    """--grains pass-through (None = material default, 0 = T0 only): config, the
    bridge and shm_host command lines, and the bench's backend arguments. The old spellings
    (`rock_pool`, `--rocks`) still work."""
    assert config_from_mapping({}).grain_pool is None
    assert config_from_mapping({"grain_pool": ""}).grain_pool is None
    assert config_from_mapping({"grain_pool": "0"}).grain_pool == 0
    with pytest.raises(ValueError):
        config_from_mapping({"grain_pool": "-1"})
    with pytest.warns(DeprecationWarning, match="'rock_pool' is deprecated"):
        assert config_from_mapping({"rock_pool": "0"}).grain_pool == 0
    with pytest.raises(ValueError, match="both"):
        config_from_mapping({"rock_pool": "0", "grain_pool": "0"})
    with pytest.warns(DeprecationWarning):
        assert config_from_mapping({"grain_pool": "4"}).rock_pool == 4  # read alias
    root = Path(__file__).resolve().parents[1]
    for mod in ("bridge.py", "shm_host.py"):
        src = (root / "src/coaria/adapters/ros2" / mod).read_text()
        assert ('add_renamed_option(g, "--grains", "--rocks"' in src
                and '"grain_pool": a.grains' in src), mod
    import argparse
    import importlib.util as iu
    spec = iu.spec_from_file_location("bench_rtf", root / "scripts/bench_ros2_genesis_rtf.py")
    bench = iu.module_from_spec(spec)
    spec.loader.exec_module(bench)
    ns = argparse.Namespace(grains=None, cameras="", machine_io_profile="")
    assert bench.sensor_args(ns) == []  # default: nothing extra (older bridge code still runs)
    ns.grains = 0
    assert bench.sensor_args(ns) == ["--grains", "0"]
    pytest.importorskip("numpy")  # resolved_grain_pool imports the Genesis backend config
    assert bench.resolved_grain_pool(None) == 60 and bench.resolved_grain_pool(0) == 0


def _site_models_available() -> bool:
    try:
        from coaria.robots.cad_models import CAD_MODELS
    except ImportError:  # numpy / trimesh missing (Core-only venv)
        return False
    return all(CAD_MODELS[m].available() for m in ("cad_backhoe", "cad_backhoe20", "cad_dozer",
                                                    "cad_truck"))


@pytest.mark.skipif(not _site_models_available(), reason="assets/models (site machines) absent")
def test_bench_site_machine_signal():
    """Site machines in the ROS 2 bridge benches: the command schema the
    bridge exposes with sample_skid_drive, the fixed test signal, the feedback read-out, and no
    extra arguments for the wheel loader (its command lines stay as before)."""
    import argparse
    import importlib.util as iu
    root = Path(__file__).resolve().parents[1]
    spec = iu.spec_from_file_location("bench_rtf", root / "scripts/bench_ros2_genesis_rtf.py")
    bench = iu.module_from_spec(spec)
    spec.loader.exec_module(bench)
    import bench_site_signals as bs  # scripts/ put on sys.path by the bench module
    assert bs.default_namespace("cad_wl") == "wheel_loader"
    assert bs.default_namespace("cad_backhoe") == "backhoe"
    assert bs.default_namespace("cad_backhoe20") == "backhoe"
    wl = argparse.Namespace(model="cad_wl", grains=None, cameras="", machine_io_profile="",
                            machine="wheel_loader")
    assert bench.site_args(wl) == [] and bench.sensor_args(wl) == []
    site = argparse.Namespace(model="cad_dozer", machine="dozer", grains=None, cameras="",
                              machine_io_profile="", joint_converter="sample_skid_drive",
                              site_motion="dynamic", lidars="roof", lidar_hz=10,
                              lidar_pattern="generic16")
    assert bench.site_args(site) == ["--machine", "dozer", "--joint-converter",
                                     "sample_skid_drive", "--motion", "dynamic"]
    assert bench.sensor_args(site) == ["--lidars", "roof", "--lidar-hz", "10",
                                       "--lidar-pattern", "generic16"]
    for model, work in (("cad_backhoe", ["swing_joint", "boom_joint", "arm_joint",
                                         "bucket_joint"]),
                        ("cad_backhoe20", ["swing_joint", "boom_joint", "arm_joint",
                                           "bucket_joint"]),
                        ("cad_dozer", ["blade_lift_joint", "blade_tilt_joint"]),
                        ("cad_truck", ["bed_joint"])):
        s = bs.site_command_schema(model)
        assert s.id == "sample_skid_drive/0.1"
        assert [c.name for c in s.inputs] == ["vehicle_speed", "yaw_rate",
                                              *[f"{j}_rate" for j in work]]
        hi = {c.name: c.hi for c in s.inputs}
        v0, v100 = bs.site_values(0, s), bs.site_values(100, s)
        assert v0["vehicle_speed"] == 0.0 and v0["yaw_rate"] == 0.0
        assert v0[f"{work[0]}_rate"] == -0.25 * hi[f"{work[0]}_rate"] == -v100[f"{work[0]}_rate"]
        if len(work) > 1:
            assert v0[f"{work[1]}_rate"] == 0.25 * hi[f"{work[1]}_rate"]
            assert bs.site_values(50, s)[f"{work[1]}_rate"] == -v0[f"{work[1]}_rate"]
        assert set(v0) == {"vehicle_speed", "yaw_rate", *[f"{j}_rate" for j in work[:2]]}
        assert all(abs(v) <= hi[k] for k, v in v0.items())
        names = [c.name for c in s.outputs]
        vals = [0.1 * i for i in range(len(names))]
        a, b = bs.site_outputs(s, names, vals)
        assert a == round(vals[names.index(f"{work[0]}_position")], 4)
        assert b == (round(vals[names.index(f"{work[1]}_position")], 4) if len(work) > 1
                     else "")
    with pytest.raises(ValueError):
        bs.site_command_schema("cad_backhoe", "identity")


def test_injected_backend_guards():
    """A backend built outside make_backend (injected into the bridge) gets the same model and
    tick guards: no non-public model, only the verified 100 Hz Genesis tick."""
    from types import SimpleNamespace

    from coaria.adapters.ros2.backend import GENESIS_TICK_NS, check_hosted_backend
    from coaria.backends.mock_machine import MockMachineBackend

    check_hosted_backend(MockMachineBackend(tick_ns=1_000_000))  # no cfg.model: not checked
    check_hosted_backend(SimpleNamespace(cfg=SimpleNamespace(model="cad_wl"),
                                         tick_ns=GENESIS_TICK_NS))
    for model, tick in (("local_test_a", GENESIS_TICK_NS), ("local_test_b", GENESIS_TICK_NS),
                        ("other", GENESIS_TICK_NS), ("old_loader", GENESIS_TICK_NS),
                        ("cad_wl", 5_000_000)):
        with pytest.raises(ValueError):
            check_hosted_backend(SimpleNamespace(cfg=SimpleNamespace(model=model), tick_ns=tick))


def test_a_backend_as_a_scene_of_one_machine():
    from coaria.adapters.ros2.backend import OneMachineScene
    from coaria.backends.mock_machine import MockMachineBackend

    be = MockMachineBackend(tick_ns=10_000_000)
    scene = OneMachineScene("loader", be)
    scene.connect()
    assert (scene.tick_ns, list(scene.machines)) == (be.tick_ns, ["loader"])
    port = scene.machines["loader"]
    assert (port.name, port.schema) == ("loader", be.schema)
    obs = scene.step(3)
    assert list(obs) == ["loader"] and obs["loader"].stamp == scene.stamp()
    assert scene.stamp().ns == 3 * be.tick_ns
    again = scene.reset(seed=1)["loader"].stamp
    assert again.epoch == obs["loader"].stamp.epoch + 1
    assert scene.observe()["loader"].stamp == again
    scene.disconnect()
    scene.disconnect()  # a second time does nothing


@pytest.mark.skipif(not os.path.exists("/opt/coaria_entrypoint.sh"),
                    reason="only inside the coaria ROS 2 containers")
def test_container_hides_private_files():
    """In the ROS containers assets/, outputs/ and configs/local/ are hidden (tmpfs): no
    non-public machine description, nothing generated from it and no local manifest is
    visible."""
    root = Path("/workspace")
    if os.environ.get("COARIA_PRIVATE_MODELS_MOUNTED") == "1":
        pytest.skip("private-model opt-in container (docker/compose.local-models.yaml)")
    # the external-topic / machine I/O / Genesis containers show only the public assets/models
    # (read-only; the Genesis one: cad_wl and the site machines)
    assert {p.name for p in (root / "assets").iterdir()} <= {"models"}
    hits = [p for d in ("assets", "outputs") for p in (root / d).rglob("*")
            if re.search(r"^wheel_loader$|^local($|_)|\.xacro$|local_models\.toml", p.name,
                         re.IGNORECASE)]
    assert hits == []
    # the gitignored configs/local (local manifest, local profiles) is a tmpfs
    assert {p.name for p in (root / "configs" / "local").iterdir()} <= {".gitignore"}


@pytest.mark.skipif(os.environ.get("COARIA_PRIVATE_MODELS_MOUNTED") != "1",
                    reason="only in a --private-models container (docker/compose.local-models*)")
def test_container_private_models_mount_is_read_only():
    """--private-models (ros2_docker.sh genesis, ros2_ext_topics.sh, ros2_machine_io.sh): the
    descriptions show over the assets/ tmpfs, read-only, and the opt-in variable is set."""
    root = Path("/workspace/assets")
    wl = Path("/workspace") / os.environ.get("COARIA_LOCAL_ASSETS", "assets/local")
    assert wl.is_dir() and any(wl.iterdir())
    assert not os.access(wl, os.W_OK)
    opts = {}
    with open("/proc/self/mountinfo") as f:
        for line in f:
            fields = line.split(" - ", 1)[0].split()
            opts[fields[4]] = fields[5].split(",")
    assert "ro" in opts[str(wl)]
    shown = {"models", "wheel_loader"} if (os.environ.get("COARIA_EXT_TOPICS_CONTAINER") == "1"
                                           or os.environ.get("COARIA_MIO_CONTAINER") == "1") \
        else {"wheel_loader"}
    assert {p.name for p in root.iterdir()} <= shown


def test_truck_loading_bridge_default_model_matches_the_nodes():
    """--scenario truck_loading without --model simulates cad_wl, the planner/tracker default;
    the other scenarios too (the bridge default); an explicit model is kept."""
    from coaria.adapters.ros2.config import config_from_mapping
    assert config_from_mapping({"scenario": "truck_loading"}).model == "cad_wl"
    assert config_from_mapping({"scenario": "truck_loading", "model": None}).model == "cad_wl"
    assert config_from_mapping({"scenario": "pile"}).model == "cad_wl"
    assert config_from_mapping({"scenario": "truck_loading", "model": "cad_wl"}).model == "cad_wl"


def test_unknown_models_are_refused_with_the_known_ones_named():
    """An unknown loader (make_backend, before Genesis is imported) or truck (the bridge
    config too) fails with ValueError naming the known models."""
    from coaria.adapters.ros2.config import config_from_mapping
    with pytest.raises(ValueError, match="unknown Genesis model 'old_loader'.*'cad_wl'"):
        make_backend("genesis", 10_000_000, model="old_loader")
    opts = {"scenario": "truck_loading", "truck": "old_truck"}
    with pytest.raises(ValueError, match="unknown truck 'old_truck'.*'cad_truck'"):
        config_from_mapping(opts)
    with pytest.raises(ValueError, match="unknown truck 'old_truck'.*'cad_truck'"):
        make_backend("genesis", 10_000_000, **opts)


def test_truck_loading_node_options_cli():
    """The nodes' truck_loading options: motion model dynamic only (the bridge's wheel loader is
    always dynamic), unknown trucks refused by argparse, unset options left to the factory."""
    import argparse

    pytest.importorskip("rclpy")
    from coaria.adapters.ros2.tracker import add_truck_loading_args, truck_loading_options
    p = argparse.ArgumentParser()
    add_truck_loading_args(p)
    assert truck_loading_options(p.parse_args([])) == {}
    assert truck_loading_options(p.parse_args(["--passes", "1", "--truck", "cad_truck"])) == {
        "passes": 1, "truck": "cad_truck"}
    for bad in (["--motion", "kinematic"], ["--truck", "local_test_a"]):
        with pytest.raises(SystemExit):
            p.parse_args(bad)


# ------------------------------------------------------------------ render mode async -> auto
def test_render_mode_auto_is_the_default_and_async_its_old_name():
    from coaria.adapters.ros2.backend import _site_render_mode
    assert BridgeConfig().render_mode == "auto"
    assert config_from_mapping({}).render_mode == "auto"
    with pytest.warns(DeprecationWarning, match="render_mode=async"):
        assert config_from_mapping({"render_mode": "async"}).render_mode == "auto"
    with pytest.warns(DeprecationWarning, match="render_mode=async"):
        assert BridgeConfig(render_mode="async").render_mode == "auto"
    with pytest.raises(ValueError, match="'auto'"):
        BridgeConfig(render_mode="worker")
    assert _site_render_mode("auto", True) == "deferred"
    assert _site_render_mode("auto", False) == "split"
    assert _site_render_mode("async", False) == "split"
    assert _site_render_mode("async", True) == "deferred"


@pytest.mark.skipif(importlib.util.find_spec("numpy") is None, reason="the Genesis option check needs numpy")
def test_make_backend_maps_bridge_auto_to_the_wheel_loader_worker(monkeypatch):
    """Bridge "auto" (and the old "async") -> GenesisWLConfig.render_mode "async" (the render
    worker keeps its own value set); site machines get their own mode."""
    from coaria.adapters.ros2 import backend as backend_mod
    from coaria.adapters.ros2.backend import WL_RENDER_MODES, bridge_render_mode
    assert WL_RENDER_MODES == {"auto": "async", "sync": "sync", "deferred": "deferred"}
    assert bridge_render_mode("auto") == "auto" and bridge_render_mode("split") == "split"
    with pytest.warns(DeprecationWarning):
        assert bridge_render_mode("async") == "auto"
    seen = []
    monkeypatch.setattr(backend_mod, "_site_backend", lambda *a: seen.append(a[-1]) or "site")
    monkeypatch.setattr(backend_mod, "importlib", type("I", (), {"util": type(
        "U", (), {"find_spec": staticmethod(lambda name: object())})}))
    with pytest.warns(DeprecationWarning):
        make_backend("genesis", 10_000_000, model="cad_backhoe", control_mode="joint",
                     cameras=("ego",), render_mode="async", render_wait=False)
    assert seen[-1]["render_mode"] == "split"


def test_bridge_render_mode_cli_registration():
    """The bridge's --render-mode renames only its value (async -> auto) through
    add_renamed_option; the bench scripts' plain-argparse copy accepts async as well."""
    import argparse
    import ast
    import sys

    from coaria.cli_compat import RENAMED_FLAGS, add_renamed_option, canonical_argv, check_renamed
    from coaria.core.naming import BRIDGE_RENDER_MODE_LEGACY, BRIDGE_RENDER_MODES
    root = Path(__file__).resolve().parents[1]
    src = (root / "src/coaria/adapters/ros2/bridge.py").read_text()
    calls = [n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.Call)
             and any(isinstance(a, ast.Constant) and a.value == "--render-mode"
                     for a in n.args)]
    assert len(calls) == 1
    c = calls[0]
    assert getattr(c.func, "id", "") == "add_renamed_option"
    assert c.args[2].value is None and c.args[3].id == "BRIDGE_RENDER_MODE_LEGACY"
    kw = {k.arg: k.value for k in c.keywords}
    assert ast.literal_eval(kw["default"]) == "auto"
    # same registration on a plain parser: async accepted, mapped, warned; hidden from help
    p = argparse.ArgumentParser()
    add_renamed_option(p, "--render-mode", None, BRIDGE_RENDER_MODE_LEGACY, default="auto",
                       choices=list(BRIDGE_RENDER_MODES))
    assert "async" not in p.format_help()
    a = p.parse_args(["--render-mode", "async"])
    import io
    err = io.StringIO()
    check_renamed(p, a, file=err)
    assert a.render_mode == "auto" and "async -> auto" in err.getvalue()
    assert p.parse_args([]).render_mode == "auto"
    assert RENAMED_FLAGS["--render-mode"] == ("--render-mode", {"async": "auto"})
    assert canonical_argv(["--render-mode", "async"]) == ["--render-mode", "auto"]
    assert canonical_argv(["--render", "async"]) == ["--render", "async"]  # run_* unchanged
    sys.path.insert(0, str(root / "scripts"))
    try:
        import bench_site_signals as bss
    finally:
        sys.path.pop(0)
    q = argparse.ArgumentParser()
    bss.add_render_mode_arg(q, "x")
    assert "async" not in q.format_help()
    b = q.parse_args(["--render-mode", "async"])
    bss.resolve_render_mode(b)
    assert b.render_mode == "auto" and q.parse_args([]).render_mode == "auto"


def test_bridge_cli_accepts_the_old_render_mode_value(capsys):
    pytest.importorskip("rclpy")
    from coaria.adapters.ros2.bridge import main
    # refused later (photo distorts the CameraInfo): the parser itself accepted async
    rc = main(["--backend", "genesis", "--model", "cad_wl", "--cameras", "ego",
               "--render-quality", "photo", "--render-mode", "async"])
    assert rc == 2
    err = capsys.readouterr().err
    assert "deprecated value for --render-mode (async -> auto)" in err
    assert "lens distortion" in err


@pytest.mark.skipif(importlib.util.find_spec("numpy") is None, reason="the camera check needs numpy")
def test_viewer_option_is_opt_in_and_refused_where_it_cannot_work():
    """--viewer (docs/ros2.md §19): off by default; Genesis backend only; not with cameras."""
    assert not BridgeConfig().viewer
    c = config_from_mapping({"backend": "genesis", "model": "cad_backhoe",
                             "joint_converter": "sample_skid_drive", "viewer": "true"})
    assert c.viewer
    assert config_from_mapping({"backend": "genesis", "viewer": True}).viewer
    assert not config_from_mapping({"backend": "genesis", "viewer": "false"}).viewer
    with pytest.raises(ValueError, match="viewer needs the Genesis backend"):
        BridgeConfig(viewer=True)  # Mock (default backend)
    with pytest.raises(ValueError, match="viewer is not supported together with cameras"):
        BridgeConfig(backend="genesis", viewer=True, cameras=("ego",))
    # lockstep is allowed (the viewer draws inside the step)
    assert BridgeConfig(backend="genesis", viewer=True, mode=BridgeMode.LOCKSTEP).viewer
    with pytest.raises(ValueError, match="needs the Genesis backend"):
        make_backend("mock", 10_000_000, show_viewer=True)
    with pytest.raises(ValueError, match="not supported together with cameras"):
        make_backend("genesis", 10_000_000, show_viewer=True, cameras=("ego",))


def test_viewer_backend_options():
    """show_viewer reaches the Genesis configs, with Genesis' own viewer pacing off (the bridge
    paces the physics); nothing is built (no scene, no window)."""
    if importlib.util.find_spec("genesis") is None:
        pytest.skip("Genesis not installed")
    from coaria.robots.cad_models import CAD_MODELS
    if not (CAD_MODELS["cad_wl"].available() and CAD_MODELS["cad_backhoe"].available()):
        pytest.skip("public CAD models not present")
    wl = make_backend("genesis", 10_000_000, show_viewer=True)
    assert wl.cfg.show_viewer and wl.cfg.viewer_realtime_factor is None
    assert not make_backend("genesis", 10_000_000).cfg.show_viewer
    site = make_backend("genesis", 10_000_000, model="cad_backhoe", control_mode="joint",
                        show_viewer=True)
    assert site.sim.cfg.show_viewer and site.sim.cfg.viewer_realtime_factor is None
    assert site.sim.cfg.render_mode == "sync"  # the viewer needs it (no cameras here)


# ------------------------------------------- machines as peers: --motion for every machine
def test_resolve_motion_per_machine_default_and_wheel_loader_refusal():
    """`motion` None = the machine's default (dynamic); the wheel loader takes dynamic only."""
    from coaria.adapters.ros2.backend import WL_KINEMATIC_REFUSED, resolve_motion
    assert resolve_motion("cad_backhoe", None) == "dynamic"
    assert resolve_motion("cad_dozer", "dynamic") == "dynamic"
    assert resolve_motion("cad_truck", "kinematic") == "kinematic"
    assert resolve_motion("cad_backhoe", "physical") == "dynamic"  # old value
    assert resolve_motion("cad_wl", None) == "dynamic"
    assert resolve_motion("cad_wl", "dynamic") == "dynamic"
    with pytest.raises(ValueError, match="4-value Action only") as e:
        resolve_motion("cad_wl", "kinematic")
    assert WL_KINEMATIC_REFUSED in str(e.value)
    with pytest.raises(ValueError, match="must be one of"):
        resolve_motion("cad_backhoe", "mpm")


def test_bridge_config_motion_for_every_machine():
    with warnings_as_errors():
        assert BridgeConfig().motion is None
        site = BridgeConfig(backend="genesis", model="cad_dozer",
                            joint_converter="sample_skid_drive", motion="dynamic")
        assert site.motion == "dynamic"
        assert BridgeConfig(backend="genesis", model="cad_wl", motion="dynamic").motion \
            == "dynamic"
        assert BridgeConfig(backend="genesis", model="cad_wl").motion is None
        # the Mock ignores the Genesis options (as before)
        assert BridgeConfig(backend="mock", motion="kinematic").motion == "kinematic"
    with pytest.raises(ValueError, match="4-value Action only"):
        BridgeConfig(backend="genesis", model="cad_wl", motion="kinematic")
    with pytest.warns(DeprecationWarning, match="'site_motion' is deprecated, use 'motion'"):
        old = BridgeConfig(backend="genesis", model="cad_dozer",
                           joint_converter="sample_skid_drive", site_motion="dynamic")
    assert old.motion == "dynamic"
    # the wheel loader: an old key is ignored as before (it stays dynamic), one note;
    # the new key keeps the refusal of kinematic (above)
    for name, v in (("site_motion", "kinematic"), ("site_motion", "dynamic"),
                    ("site_dynamics", "physical"), ("site_dynamics", "kinematic")):
        with pytest.warns(UserWarning, match=f"{name} is ignored for the wheel loader") as rec:
            wl = BridgeConfig(backend="genesis", model="cad_wl", **{name: v})
        assert any(w.category is DeprecationWarning
                   and f"'{name}' is deprecated, use 'motion'" in str(w.message) for w in rec)
        assert wl.motion is None
    # `model` given by position: a site machine keeps the old key's value
    from coaria.adapters.ros2.config import BridgeMode
    with pytest.warns(DeprecationWarning, match="'site_motion' is deprecated"):
        pos = BridgeConfig("dozer", BridgeMode.REALTIME, "genesis", 10_000_000,
                           "cad_dozer", joint_converter="sample_skid_drive",
                           site_motion="dynamic")
    assert pos.model == "cad_dozer" and pos.motion == "dynamic"
    with pytest.warns(DeprecationWarning), pytest.raises(ValueError, match="must be one of"):
        BridgeConfig(backend="genesis", model="cad_wl", site_motion="mpm")  # not a model
    with pytest.raises(TypeError, match="both"):
        BridgeConfig(motion="dynamic", site_motion="dynamic")
    with pytest.raises(TypeError, match="both"):
        BridgeConfig(motion="dynamic", site_motion="kinematic")  # the wheel loader too
    # two old names: the message names those two (not 'motion')
    with pytest.raises(TypeError, match="both 'site_motion' and 'site_dynamics' given"):
        BridgeConfig(site_motion="dynamic", site_dynamics="physical")
    with pytest.raises(ValueError, match="both 'site_motion' and 'site_dynamics' given"):
        config_from_mapping({"site_motion": "dynamic", "site_dynamics": "physical"})
    # the old read aliases give the default "dynamic" (never None)
    for name in ("site_motion", "site_dynamics"):
        with pytest.warns(DeprecationWarning, match=f"'{name}' is deprecated, use 'motion'"):
            assert getattr(BridgeConfig(), name) == "dynamic"
        with pytest.warns(DeprecationWarning):
            assert getattr(BridgeConfig(motion="dynamic"), name) == "dynamic"


def test_make_backend_motion_reaches_the_site_machine(monkeypatch):
    from coaria.adapters.ros2 import backend as backend_mod
    seen = []
    monkeypatch.setattr(backend_mod, "_site_backend", lambda *a: seen.append(a[2]) or "site")
    monkeypatch.setattr(backend_mod, "importlib", type("I", (), {"util": type(
        "U", (), {"find_spec": staticmethod(lambda name: object())})}))
    # the option checks need numpy (materials); not what is tested here
    monkeypatch.setattr(backend_mod, "check_genesis_options", lambda *a: None)
    kw = {"model": "cad_backhoe", "control_mode": "joint"}
    with warnings_as_errors():
        make_backend("genesis", 10_000_000, **kw)
        make_backend("genesis", 10_000_000, motion="dynamic", **kw)
        make_backend("genesis", 10_000_000, motion="kinematic", **kw)
    with pytest.warns(DeprecationWarning, match="'site_motion' is deprecated"):
        make_backend("genesis", 10_000_000, site_motion="dynamic", **kw)
    with pytest.warns(DeprecationWarning, match="'site_dynamics' is deprecated"):
        make_backend("genesis", 10_000_000, site_dynamics="physical", **kw)
    assert seen == ["dynamic", "dynamic", "kinematic", "dynamic", "dynamic"]
    # the wheel loader: kinematic refused before anything is built
    with pytest.raises(ValueError, match="4-value Action only"):
        make_backend("genesis", 10_000_000, model="cad_wl", motion="kinematic")
    # an old keyword with the wheel loader: ignored (as before), one note; the motion
    # check gets None (the machine's default "dynamic"); stopped there (no build)
    class Stop(Exception):
        pass

    got = []

    def stop(model, motion, where=""):
        got.append(motion)
        raise Stop

    monkeypatch.setattr(backend_mod, "resolve_motion", stop)
    for name, v in (("site_motion", "kinematic"), ("site_dynamics", "physical")):
        with pytest.warns(UserWarning, match=f"{name} is ignored for the wheel loader") as rec, \
                pytest.raises(Stop):
            make_backend("genesis", 10_000_000, model="cad_wl", **{name: v})
        assert any(w.category is DeprecationWarning
                   and f"'{name}' is deprecated" in str(w.message) for w in rec)
    assert got == [None, None]


def _host_cli(monkeypatch, argv):
    """(exit code, BridgeConfig or None) of the shm host's CLI without running it."""
    from coaria.adapters.ros2 import shm_host
    got = []
    monkeypatch.setattr(shm_host, "run", lambda cfg, spin_us: got.append(cfg) or 0)
    try:
        rc = shm_host.main(argv)
    except SystemExit as e:
        rc = e.code
    return rc, (got[0] if got else None)


SITE_ARGV = ["--backend", "genesis", "--model", "cad_backhoe",
             "--joint-converter", "sample_skid_drive"]
WL_ARGV = ["--backend", "genesis", "--model", "cad_wl"]


def test_host_cli_actuators(monkeypatch):
    rc, cfg = _host_cli(monkeypatch, SITE_ARGV + ["--actuators", "0.1,0.2"])
    assert rc == 0 and cfg.actuators.channels["default"].tau_s == 0.2
    assert _host_cli(monkeypatch, SITE_ARGV)[1].actuators is None


def test_host_cli_machine_file(monkeypatch):
    """--machine-file reaches the C++ front-end's host as it does the rclpy bridge."""
    monkeypatch.setenv("COARIA_MACHINE_PATH", "")  # restored afterwards
    root = Path(__file__).resolve().parents[1]
    argv = ["--backend", "genesis", "--model", "sample_excavator", "--joint-converter", "package"]
    rc, cfg = _host_cli(monkeypatch, [*argv, "--machine-file", str(root / "no_such")])
    assert rc == 2 and cfg is None
    pytest.importorskip("numpy")  # the check of the name reads the built-in models
    path = str(root / "examples/machine_package/sample_excavator")
    rc, cfg = _host_cli(monkeypatch, [*argv, "--machine-file", path])
    assert rc == 0 and cfg.model == "sample_excavator"


@pytest.mark.parametrize("extra, names", [
    (["--dig-area", "0", "1", "2", "3", "1"], "--dig-area"),
    (["--publish-tf-static", "--lidar-hz=5"], "--publish-tf-static, --lidar-hz"),
    (["--render-mode", "sync"], "--render-mode"),
    (["--track-support", "firm"], "--track-support")])
def test_host_cli_names_the_options_it_does_not_have(monkeypatch, capsys, extra, names):
    rc, cfg = _host_cli(monkeypatch, SITE_ARGV + extra)
    assert rc == 2 and cfg is None
    assert f"--frontend cpp has no {names}\n" in capsys.readouterr().err


def test_host_cli_motion_and_its_old_spellings(monkeypatch, capsys):
    for argv, want, warn in (
            (SITE_ARGV, None, ""),
            (SITE_ARGV + ["--motion", "dynamic"], "dynamic", ""),
            (SITE_ARGV + ["--motion", "kinematic"], "kinematic", ""),
            (WL_ARGV, None, ""),
            (WL_ARGV + ["--motion", "dynamic"], "dynamic", ""),
            (SITE_ARGV + ["--site-motion", "dynamic"], "dynamic",
             "warning: --site-motion is deprecated, use --motion"),
            (SITE_ARGV + ["--site-dynamics", "physical"], "dynamic",
             "warning: --site-dynamics is deprecated, use --motion (physical -> dynamic)")):
        rc, cfg = _host_cli(monkeypatch, argv)
        assert rc == 0 and cfg.motion == want, argv
        err = capsys.readouterr().err
        assert (warn in err) if warn else "deprecated" not in err, argv
    # the wheel loader: an old spelling is ignored as before (it stays dynamic), with the
    # deprecation line and one note line
    for extra in (["--site-motion", "kinematic"], ["--site-motion", "dynamic"],
                  ["--site-dynamics", "physical"], ["--site-dynamics", "kinematic"]):
        rc, cfg = _host_cli(monkeypatch, WL_ARGV + extra)
        assert rc == 0 and cfg.motion is None, extra
        err = capsys.readouterr().err
        assert f"warning: {extra[0]} is deprecated, use --motion" in err, extra
        assert err.count("note: ") == 1, extra
        assert f"note: {extra[0]} is ignored for the wheel loader (cad_wl)" in err, extra
    # no --model (the default wheel loader cad_wl, also for truck_loading): the same note
    for argv in (["--backend", "genesis", "--site-motion", "kinematic"],
                 ["--backend", "genesis", "--scenario", "truck_loading",
                  "--site-motion", "kinematic"]):
        rc, cfg = _host_cli(monkeypatch, argv)
        assert rc == 0 and cfg.motion is None, argv
        err = capsys.readouterr().err
        assert err.count("note: ") == 1, argv
        assert "note: --site-motion is ignored for the wheel loader (cad_wl)" in err, argv
        assert "(None)" not in err, argv
    rc, cfg = _host_cli(monkeypatch, WL_ARGV + ["--motion", "kinematic"])
    assert rc == 2 and cfg is None
    assert "4-value Action only" in capsys.readouterr().err
    for extra in (["--motion", "dynamic", "--site-motion", "dynamic"],
                  ["--motion", "dynamic", "--site-dynamics", "physical"],
                  ["--site-motion", "dynamic", "--site-dynamics", "physical"]):
        rc, cfg = _host_cli(monkeypatch, SITE_ARGV + extra)
        assert rc == 2 and cfg is None, extra
        assert "use --motion only" in capsys.readouterr().err


def test_motion_cli_registration_of_both_front_ends():
    """bridge.py and shm_host.py register --motion with the old spellings --site-motion and
    --site-dynamics (hidden) through add_renamed_option, no default (the machine's)."""
    import ast
    root = Path(__file__).resolve().parents[1]
    for rel in ("src/coaria/adapters/ros2/bridge.py", "src/coaria/adapters/ros2/shm_host.py"):
        src = (root / rel).read_text()
        calls = [n for n in ast.walk(ast.parse(src)) if isinstance(n, ast.Call)
                 and any(isinstance(a, ast.Constant) and a.value == "--motion"
                         for a in n.args)]
        assert len(calls) == 1, rel
        c = calls[0]
        assert getattr(c.func, "id", "") == "add_renamed_option", rel
        assert ast.literal_eval(c.args[2]) == ("--site-motion", "--site-dynamics"), rel
        assert c.args[3].id == "LEGACY_MOTION", rel
        kw = {k.arg: k.value for k in c.keywords}
        assert ast.literal_eval(kw["default"]) is None, rel
        assert src.count('"--site-motion"') == 1 and src.count('"--site-dynamics"') == 1, rel
        # the old spellings: ignored for the wheel loader once the model is final
        assert src.count("    ignore_old_motion_flag(a)") == 1, rel
        if rel.endswith("bridge.py"):
            # after the cpp branch (the host prints the note there: one line, not two)
            assert src.index("    apply_machine_files(p, a)") \
                < src.index('    if a.frontend == "cpp":\n') \
                < src.index("    ignore_old_motion_flag(a)") \
                < src.index("        cfg = _cli_config(a)"), rel


def test_add_renamed_option_with_two_old_spellings():
    import argparse
    import io

    from coaria.cli_compat import add_renamed_option, check_renamed
    p = argparse.ArgumentParser()
    add_renamed_option(p, "--new", ("--old-a", "--old-b"), {"x": "y"}, default=None,
                       choices=["y", "z"])
    assert "--old-a" not in p.format_help() and "--old-b" not in p.format_help()
    for argv, want, line in ((["--new", "z"], "z", ""),
                             (["--old-a", "z"], "z", "warning: --old-a is deprecated, use --new"),
                             (["--old-b", "x"], "y",
                              "warning: --old-b is deprecated, use --new (x -> y)")):
        err = io.StringIO()
        a = p.parse_args(argv)
        check_renamed(p, a, file=err)
        assert a.new == want and (line in err.getvalue() if line else err.getvalue() == "")
    for argv in (["--new", "z", "--old-b", "z"], ["--old-a", "z", "--old-b", "z"]):
        a = p.parse_args(argv)
        with pytest.raises(SystemExit):
            check_renamed(p, a, file=io.StringIO())
    r = argparse.ArgumentParser()
    add_renamed_option(r, "--need", ("--n1", "--n2"), required=True)
    a = r.parse_args(["--n2", "v"])
    check_renamed(r, a, file=io.StringIO())  # one old spelling satisfies "required"
    assert a.need == "v"
    with pytest.raises(SystemExit):
        check_renamed(r, r.parse_args([]), file=io.StringIO())


class warnings_as_errors:
    """`with warnings_as_errors():` no warning may be emitted inside."""

    def __enter__(self):
        import warnings
        self._cm = warnings.catch_warnings()
        self._cm.__enter__()
        warnings.simplefilter("error")

    def __exit__(self, *exc):
        return self._cm.__exit__(*exc)
