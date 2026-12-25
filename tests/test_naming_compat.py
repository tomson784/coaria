"""Shared helpers for renamed public names (coaria.core.naming, coaria.cli_compat)."""
import argparse
import dataclasses
import io
import os
import subprocess
import sys
import warnings
from pathlib import Path
from types import SimpleNamespace

import pytest

from coaria import cli_compat as cc
from coaria.core import naming as N

SRC = Path(__file__).resolve().parents[1] / "src"


@N.renamed_fields(old_name=("new_name", {"physical": "dynamic"}))
@dataclasses.dataclass
class _Cfg:
    new_name: str = "kinematic"
    other: int = 0


@N.renamed_fields(old_name=("new_name", None))
@dataclasses.dataclass(frozen=True)
class _Frozen:
    new_name: int = 1


def test_renamed_kwarg_maps_and_warns():
    with pytest.warns(DeprecationWarning, match="'old_name' is deprecated"):
        c = _Cfg(old_name="physical")
    assert c.new_name == "dynamic"
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert _Cfg(new_name="dynamic").new_name == "dynamic"


def test_both_kwargs_raise():
    with pytest.raises(TypeError, match="both"):
        _Cfg(new_name="dynamic", old_name="physical")


def test_old_property_reads_and_sets():
    c = _Cfg(new_name="dynamic")
    with pytest.warns(DeprecationWarning):
        assert c.old_name == "dynamic"
    with pytest.warns(DeprecationWarning):
        c.old_name = "physical"
    assert c.new_name == "dynamic"
    f = _Frozen(new_name=3)
    with pytest.warns(DeprecationWarning):
        assert f.old_name == 3
    with pytest.raises(AttributeError):
        f.old_name = 4


def test_replace_and_asdict_see_new_fields_only():
    c = _Cfg(new_name="dynamic", other=2)
    assert dataclasses.asdict(c) == {"new_name": "dynamic", "other": 2}
    assert dataclasses.replace(c, other=5) == _Cfg(new_name="dynamic", other=5)
    with pytest.warns(DeprecationWarning):
        _Frozen(old_name=2)


def test_warning_points_at_caller():
    with pytest.warns(DeprecationWarning) as rec:
        _Cfg(old_name="kinematic")
    assert rec[0].filename == __file__


def test_take_renamed():
    with pytest.warns(DeprecationWarning):
        assert N.take_renamed({"old": 1, "x": 2}, "new", "old", "cfg") == {"new": 1, "x": 2}
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert N.take_renamed({"new": 1}, "new", "old", "cfg") == {"new": 1}
    with pytest.raises(ValueError, match="cfg: both 'new' and 'old' given"):
        N.take_renamed({"new": 1, "old": 1}, "new", "old", "cfg")
    with pytest.warns(DeprecationWarning):
        out = N.take_renamed({"new": "privileged"}, "new", "old", "cfg", N.STATE_SOURCES_LEGACY)
    assert out == {"new": "ideal"}


def test_normalize_motion():
    assert N.normalize_motion("dynamic") == "dynamic"
    with pytest.warns(DeprecationWarning):
        assert N.normalize_motion("physical") == "dynamic"
    with pytest.raises(ValueError):
        N.normalize_motion("teleport")


def test_module_aliases():
    g = {"__name__": "fake_mod", "NewThing": int}
    ga = N.module_aliases(g, {"OldThing": "NewThing"})
    with pytest.warns(DeprecationWarning):
        assert ga("OldThing") is int
    with pytest.raises(AttributeError):
        ga("Missing")


def _parser():
    p = argparse.ArgumentParser(prog="t")
    cc.add_renamed_option(p, "--motion", "--dynamics", {"physical": "dynamic"},
                          choices=["kinematic", "dynamic"], default="kinematic")
    g = p.add_argument_group("g")
    cc.add_renamed_option(g, "--grains", "--rocks", type=int, default=0)
    return p


def _parse(argv):
    p, err = _parser(), io.StringIO()
    ns = p.parse_args(argv)
    cc.check_renamed(p, ns, file=err)
    return ns, err.getvalue()


def test_cli_new_only_no_warning():
    ns, err = _parse(["--motion", "dynamic", "--grains", "3"])
    assert (ns.motion, ns.grains) == ("dynamic", 3) and err == ""
    ns, err = _parse([])
    assert (ns.motion, ns.grains) == ("kinematic", 0) and err == ""


def test_cli_old_only_maps_and_warns():
    ns, err = _parse(["--dynamics", "physical", "--rocks=4"])
    assert (ns.motion, ns.grains) == ("dynamic", 4)
    assert "--dynamics is deprecated, use --motion" in err
    assert "--rocks is deprecated, use --grains" in err
    assert len(err.strip().splitlines()) == 2


def test_cli_old_value_on_new_flag_warns():
    ns, err = _parse(["--motion", "physical"])
    assert ns.motion == "dynamic" and "deprecated value for --motion" in err


def test_cli_both_spellings_exit_2():
    with pytest.raises(SystemExit) as e:
        _parse(["--motion", "dynamic", "--dynamics", "kinematic"])
    assert e.value.code == 2


def test_cli_help_shows_new_only():
    h = _parser().format_help()
    assert "--motion" in h and "--dynamics" not in h and "--rocks" not in h
    assert "physical" not in h


def test_canonical_argv():
    table = {"--dynamics": ("--motion", {"physical": "dynamic"}), "--rocks": ("--grains", None),
             "--render-mode": ("--render-mode", {"async": "auto"})}
    argv = ["--scene", "x", "--dynamics", "physical", "--rocks=5", "--render-mode", "async",
            "--motion=physical", "--rocks", "2"]
    want = ["--scene", "x", "--motion", "dynamic", "--grains=5", "--render-mode", "auto",
            "--motion=dynamic", "--grains", "2"]
    out = cc.canonical_argv(argv, table)
    assert out == want
    assert cc.canonical_argv(out, table) == out
    assert cc.canonical_argv(argv, {}) == argv  # flags not in the table stay


def test_new_kwarg_with_old_value_maps_and_warns():
    with pytest.warns(DeprecationWarning, match="new_name=physical") as rec:
        c = _Cfg(new_name="physical")
    assert c.new_name == "dynamic"
    assert rec[0].filename == __file__


def _required_parser():
    p = argparse.ArgumentParser(prog="t")
    cc.add_renamed_option(p, "--new", "--old", required=True, type=int)
    return p


@pytest.mark.parametrize("argv", [["--new", "1"], ["--old", "1"]])
def test_cli_required_either_spelling(argv):
    p, err = _required_parser(), io.StringIO()
    ns = p.parse_args(argv)
    cc.check_renamed(p, ns, file=err)
    assert ns.new == 1
    assert ("deprecated" in err.getvalue()) == (argv[0] == "--old")


def test_cli_required_neither_exit_2(capsys):
    p = _required_parser()
    ns = p.parse_args([])
    with pytest.raises(SystemExit) as e:
        cc.check_renamed(p, ns)
    assert e.value.code == 2
    assert "required: --new" in capsys.readouterr().err


# ---- rigid grain pool, rock -> grain ------------------------------------------------


def test_s3_shared_flag_table():
    assert cc.canonical_argv(["--rocks", "0"]) == ["--grains", "0"]
    assert cc.canonical_argv(["--rocks=60", "--show-parked-rocks"]) == [
        "--grains=60", "--show-parked-grains"]
    assert cc.canonical_argv(["--grains", "0"]) == ["--grains", "0"]


def test_s3_config_fields():
    pytest.importorskip("numpy")
    from coaria.backends.genesis_wl import GenesisWLConfig
    with pytest.warns(DeprecationWarning, match="'rock_pool' is deprecated, use 'grain_pool'"):
        c = GenesisWLConfig(rock_pool=3)
    assert c.grain_pool == 3
    with pytest.raises(TypeError, match="both"):
        GenesisWLConfig(rock_pool=3, grain_pool=3)
    with pytest.warns(DeprecationWarning):
        c = GenesisWLConfig(rock_spawn_rate=5.0, rock_cut_fraction=0.25, rock_settle_time=1.0,
                            rock_bucket_max=4, hide_parked_rocks=False)
    assert (c.grain_spawn_rate, c.grain_cut_fraction, c.grain_settle_time, c.grain_bucket_max,
            c.hide_parked_grains) == (5.0, 0.25, 1.0, 4, False)
    with pytest.warns(DeprecationWarning):
        assert c.rock_bucket_max == 4  # read alias
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert GenesisWLConfig(grain_pool=0).grain_pool == 0


@pytest.mark.parametrize("modname, cls", [("coaria.backends.genesis_site", "SiteConfig"),
                                          ("coaria.backends.genesis_fleet", "FleetConfig")])
def test_s3_site_and_fleet_config_fields(modname, cls):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    import importlib
    C = getattr(importlib.import_module(modname), cls)
    with pytest.warns(DeprecationWarning):
        c = C(rock_pool=2, rock_bucket_max=3)
    assert (c.grain_pool, c.grain_bucket_max) == (2, 3)
    with pytest.raises(TypeError, match="both"):
        C(rock_pool=2, grain_pool=2)


def test_s3_bridge_config_mapping():
    from coaria.adapters.ros2.config import config_from_mapping
    with pytest.warns(DeprecationWarning):
        assert config_from_mapping({"rock_pool": "0"}).grain_pool == 0
    with pytest.raises(ValueError, match="both"):
        config_from_mapping({"rock_pool": "0", "grain_pool": "1"})


def test_s3_material_display_stone_diameter():
    pytest.importorskip("numpy")
    from coaria.terrain.heightfield import MATERIALS, Material
    with pytest.warns(DeprecationWarning, match="'rock_diameter' is deprecated"):
        m = Material("x", 1600.0, 34.0, 1.0, 1.0, rock_diameter=(0.1, 0.2))
    assert m.display_stone_diameter == (0.1, 0.2)
    with pytest.warns(DeprecationWarning):
        assert MATERIALS["coarse_rock"].rock_diameter == (0.10, 0.20)
    with pytest.raises(TypeError, match="both"):
        Material("x", 1.0, 1.0, 1.0, 1.0, rock_diameter=(0.1, 0.2),
                 display_stone_diameter=(0.1, 0.2))


def test_s3_module_aliases():
    pytest.importorskip("numpy")
    import coaria.backends.genesis_wl as W
    for old, new in (("RockPool", "GrainPool"), ("resolve_rock_pool", "resolve_grain_pool"),
                     ("DEFAULT_ROCK_POOL", "DEFAULT_GRAIN_POOL"),
                     ("rock_settle_mask", "grain_settle_mask")):
        with pytest.warns(DeprecationWarning):
            assert getattr(W, old) is getattr(W, new)
    # backend attribute alias: be.rocks -> be.grains (no scene needed for the property)
    be = W.GenesisWheelLoaderBackend.__new__(W.GenesisWheelLoaderBackend)
    with pytest.warns(DeprecationWarning):
        be.rocks = None
    assert be.grains is None
    with pytest.warns(DeprecationWarning):
        assert be.rocks is None


def test_site_command_type_aliases():
    """The provisional site types: the old names of genesis_site are the same classes (one
    warning per access); the clash with coaria.core.machine.MachineCommand is gone."""
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    import coaria.backends.genesis_site as G
    from coaria.core.machine import MachineCommand
    from coaria.robots import site_commands as C
    for old, new in (("MachineCommand", "SiteDriveCommand"), ("JointCommand", "SiteJointCommand"),
                     ("MachineState", "SiteState")):
        with pytest.warns(DeprecationWarning, match=f"{old}.*{new}") as rec:
            cls = getattr(G, old)
        assert len(rec) == 1 and cls is getattr(C, new) and cls.__name__ == new
        assert cls is not MachineCommand and old not in vars(G)
        with warnings.catch_warnings():
            warnings.simplefilter("error")
            assert getattr(G, new) is cls
    with pytest.warns(DeprecationWarning):
        from coaria.backends.genesis_site import MachineState
    assert MachineState is C.SiteState


def test_site_modules_use_no_old_names():
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    code = ("import warnings\n"
            "warnings.filterwarnings('error', '.*is deprecated, use', DeprecationWarning)\n"
            "import coaria.backends.genesis_fleet, coaria.backends.site_joint\n"
            "import coaria.backends.site_scenarios, coaria.policies.idle\n"
            "import coaria.adapters.ros2.ext_topics.machines\n"
            "coaria.policies.idle.IdleSitePolicy().act(type('S', (), {'t': 0.0})())\n")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, check=False,
                       env={**os.environ, "PYTHONPATH": str(SRC)})
    assert r.returncode == 0, r.stderr


def test_no_import_of_the_old_site_type_names():
    """Imports inside functions too: nothing in src / scripts takes the old names of the site
    types from genesis_site."""
    import ast
    old = {"MachineCommand", "JointCommand", "MachineState"}
    bad = []
    for path in sorted([*SRC.rglob("*.py"), *(SRC.parent / "scripts").rglob("*.py")]):
        for node in ast.walk(ast.parse(path.read_text(encoding="utf-8"))):
            if (isinstance(node, ast.ImportFrom)
                    and (node.module or "").split(".")[-1] == "genesis_site"):
                bad += [f"{path}:{node.lineno} {a.name}" for a in node.names if a.name in old]
    assert not bad


def test_s3_make_backend_old_kwarg():
    from coaria.adapters.ros2.backend import make_backend
    with pytest.warns(DeprecationWarning, match="'rock_pool' is deprecated"):
        make_backend("mock", 10_000_000, rock_pool=0)
    with pytest.raises(TypeError, match="both"):
        make_backend("mock", 10_000_000, rock_pool=0, grain_pool=0)


# ---- motion model, --dynamics physical|kinematic -> --motion dynamic|kinematic --


def test_s4_flag_table():
    assert cc.canonical_argv(["--dynamics", "physical"]) == ["--motion", "dynamic"]
    assert cc.canonical_argv(["--dynamics", "kinematic"]) == ["--motion", "kinematic"]
    assert cc.canonical_argv(["--dynamics=kinematic"]) == ["--motion=kinematic"]
    assert cc.canonical_argv(["--dynamics=physical"]) == ["--motion=dynamic"]
    assert cc.canonical_argv(["--motion", "dynamic"]) == ["--motion", "dynamic"]
    # machines as peers: --site-motion (and its S4 old spelling --site-dynamics) -> --motion
    assert cc.canonical_argv(["--site-dynamics", "physical"]) == ["--motion", "dynamic"]
    assert cc.canonical_argv(["--site-motion", "dynamic"]) == ["--motion", "dynamic"]
    assert cc.canonical_argv(["--site-motion=kinematic"]) == ["--motion=kinematic"]


def test_s4_normalize_motion_and_motion_arg():
    with pytest.warns(DeprecationWarning):
        assert N.normalize_motion("physical") == "dynamic"
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert N.motion_arg(None, None, "f") == "dynamic"
        assert N.motion_arg("kinematic", None, "f") == "kinematic"
        assert N.motion_arg(None, None, "f", default="kinematic") == "kinematic"
    with pytest.warns(DeprecationWarning, match="'dynamics' is deprecated, use 'motion'"):
        assert N.motion_arg(None, "physical", "f") == "dynamic"
    with pytest.raises(TypeError, match="both"):
        N.motion_arg("dynamic", "physical", "f")
    with pytest.raises(ValueError, match="unknown motion model"):
        N.motion_arg("rigid", None, "f")


def test_s4_genesis_wl_config_field():
    pytest.importorskip("numpy")
    from coaria.backends.genesis_wl import GenesisWLConfig
    with pytest.warns(DeprecationWarning, match="'dynamics' is deprecated, use 'motion'"):
        c = GenesisWLConfig(dynamics="physical")
    assert c.motion == "dynamic"
    with pytest.warns(DeprecationWarning):
        assert GenesisWLConfig(dynamics="kinematic").motion == "kinematic"
    with pytest.raises(TypeError, match="both"):
        GenesisWLConfig(dynamics="physical", motion="dynamic")
    with pytest.warns(DeprecationWarning):  # old value under the new name
        assert GenesisWLConfig(motion="physical").motion == "dynamic"
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert GenesisWLConfig().motion == "dynamic"
    with pytest.warns(DeprecationWarning):
        assert c.dynamics == "dynamic"  # read alias


@pytest.mark.parametrize("modname, cls", [("coaria.backends.genesis_site", "SiteConfig"),
                                          ("coaria.backends.genesis_fleet", "FleetConfig")])
def test_s4_site_and_fleet_config_fields(modname, cls):
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    import importlib
    C = getattr(importlib.import_module(modname), cls)
    assert C().motion == "kinematic"
    with pytest.warns(DeprecationWarning):
        assert C(dynamics="physical").motion == "dynamic"
    with pytest.raises(TypeError, match="both"):
        C(dynamics="physical", motion="dynamic")


def test_s4_function_keywords():
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    from coaria.backends.site_scenarios import build_scenario
    with pytest.warns(DeprecationWarning):
        cfg, _ = build_scenario("cad_truck", dynamics="physical")
    assert cfg.motion == "dynamic"
    assert build_scenario("cad_truck", motion="dynamic")[0].motion == "dynamic"
    with pytest.raises(TypeError, match="both"):
        build_scenario("cad_truck", dynamics="physical", motion="dynamic")


def test_s4_bridge_config_mapping():
    from coaria.adapters.ros2.config import config_from_mapping
    site = {"model": "cad_dozer"}  # the old keys apply to the site machines (as before)
    with pytest.warns(DeprecationWarning, match="'site_dynamics' is deprecated, use 'motion'"):
        assert config_from_mapping({**site, "site_dynamics": "physical"}).motion == "dynamic"
    with pytest.warns(DeprecationWarning):
        assert config_from_mapping({**site, "site_dynamics": "kinematic"}).motion == "kinematic"
    with pytest.warns(DeprecationWarning, match="'site_motion' is deprecated, use 'motion'"):
        assert config_from_mapping({**site, "site_motion": "dynamic"}).motion == "dynamic"
    # the wheel loader (default model cad_wl): an old key is ignored with one note
    for old, v in (("site_dynamics", "physical"), ("site_motion", "kinematic"),
                   ("site_motion", "dynamic")):
        with warnings.catch_warnings(record=True) as rec:
            warnings.simplefilter("always")
            assert config_from_mapping({old: v}).motion is None
        dep = [w for w in rec if w.category is DeprecationWarning]
        notes = [w for w in rec if w.category is UserWarning]
        assert len(dep) == 1 and f"'{old}' is deprecated, use 'motion'" in str(dep[0].message)
        assert len(notes) == 1 and "ignored for the wheel loader" in str(notes[0].message)
    for both in ({"site_dynamics": "physical", "site_motion": "dynamic"},
                 {"motion": "dynamic", "site_motion": "dynamic"},
                 {"motion": "dynamic", "site_dynamics": "physical"}):
        with pytest.raises(ValueError, match="both"):
            config_from_mapping(both)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        assert config_from_mapping({"motion": "dynamic"}).motion == "dynamic"
        assert config_from_mapping({"motion": None, "site_motion": None}).motion is None
        assert config_from_mapping({}).motion is None  # the machine's default


def test_s4_make_backend_old_kwarg():
    from coaria.adapters.ros2.backend import SITE_DYNAMICS, SITE_MOTIONS, make_backend
    assert SITE_MOTIONS == ("kinematic", "dynamic") and SITE_DYNAMICS == SITE_MOTIONS
    for old in ("site_dynamics", "site_motion"):  # default model cad_wl: ignored, one note
        with pytest.warns(DeprecationWarning, match=f"'{old}' is deprecated, use 'motion'"), \
                pytest.warns(UserWarning, match=f"{old} is ignored for the wheel loader"):
            make_backend("mock", 10_000_000, **{old: "kinematic"})
    for kw in ({"site_dynamics": "physical", "site_motion": "dynamic"},
               {"motion": "dynamic", "site_motion": "dynamic"},
               {"motion": "dynamic", "site_dynamics": "physical"}):
        with pytest.raises(TypeError, match="both"):
            make_backend("mock", 10_000_000, **kw)
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        make_backend("mock", 10_000_000, motion="dynamic")


def test_s4_old_summary_method_names():
    pytest.importorskip("numpy")
    pytest.importorskip("trimesh")
    from coaria.backends.genesis_site import SiteSimulator
    sim = SiteSimulator.__new__(SiteSimulator)
    sim.physical = False  # no simulated body
    assert sim.dynamic_summary() is None
    with pytest.warns(DeprecationWarning, match="'physical_summary' is deprecated"):
        assert sim.physical_summary() is None
    sim.physical, sim.unit = True, SimpleNamespace(summary=lambda: {"ticks": 1})
    assert sim.dynamic_summary() == {"ticks": 1}


def test_s4_bench_site_motion_args(capsys):
    import sys
    from pathlib import Path
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
    import bench_site_signals as bs
    p = argparse.ArgumentParser()
    bs.add_site_motion_args(p)
    for argv, want, warn in (([], "kinematic", ""), (["--motion", "dynamic"], "dynamic", ""),
                             (["--motion", "kinematic"], "kinematic", ""),
                             (["--site-motion", "dynamic"], "dynamic", "--site-motion"),
                             (["--site-dynamics", "physical"], "dynamic", "--site-dynamics")):
        a = p.parse_args(argv)
        bs.resolve_site_motion(p, a)
        assert a.site_motion == want  # the CSV model column <model>/<site_motion>
        err = capsys.readouterr().err
        assert (f"warning: {warn} is deprecated, use --motion" in err) if warn else err == ""
    for argv in (["--site-motion", "dynamic", "--site-dynamics", "physical"],
                 ["--motion", "dynamic", "--site-motion", "dynamic"],
                 ["--motion", "dynamic", "--site-dynamics", "physical"]):
        a = p.parse_args(argv)
        with pytest.raises(SystemExit):
            bs.resolve_site_motion(p, a)
    help_text = p.format_help()
    assert "--motion" in help_text
    assert "--site-dynamics" not in help_text and "--site-motion" not in help_text
    # with a model: the wheel loader takes dynamic only (none given: unchanged "kinematic"
    # site default, which its runs do not use)
    pm = argparse.ArgumentParser()
    pm.add_argument("--model", default="cad_wl")
    bs.add_site_motion_args(pm)
    for argv, want in (([], "kinematic"), (["--motion", "dynamic"], "dynamic")):
        a = pm.parse_args(argv)
        bs.resolve_site_motion(pm, a)
        assert a.site_motion == want
    with pytest.raises(SystemExit):
        bs.resolve_site_motion(pm, pm.parse_args(["--motion", "kinematic"]))
    capsys.readouterr()
    # an old spelling with the wheel loader: ignored (as before) with one note line
    for argv in (["--site-motion", "kinematic"], ["--site-motion", "dynamic"],
                 ["--site-dynamics", "physical"]):
        a = pm.parse_args(argv)
        bs.resolve_site_motion(pm, a)
        assert a.motion is None and a.site_motion == "kinematic", argv
        err = capsys.readouterr().err
        assert f"warning: {argv[0]} is deprecated, use --motion" in err
        assert err.count(f"note: {argv[0]} is ignored for the wheel loader (cad_wl)") == 1
    a = pm.parse_args(["--model", "cad_dozer", "--site-motion", "dynamic"])
    bs.resolve_site_motion(pm, a)
    assert a.site_motion == "dynamic" and "note:" not in capsys.readouterr().err
    for model in ("cad_dozer", "cad_backhoe20", "sample_excavator"):  # refused for cad_wl only
        a = pm.parse_args(["--model", model, "--motion", "kinematic"])
        bs.resolve_site_motion(pm, a)
        assert a.site_motion == "kinematic"
    assert bs.site_bridge_args(argparse.Namespace(joint_converter="sample_skid_drive",
                                                  site_motion="dynamic")) == [
        "--joint-converter", "sample_skid_drive", "--motion", "dynamic"]


def _glossary(path):
    """Rows of the glossary section of docs/interface_contract(.ja).md (S7)."""
    from pathlib import Path
    text = (Path(__file__).resolve().parents[1] / "docs" / path).read_text(encoding="utf-8")
    head = "## Glossary" if path.endswith(".md") and not path.endswith(".ja.md") else "## 用語集"
    assert head in text, f"{path}: no glossary section"
    section = text.split(head, 1)[1].split("\n## ", 1)[0]
    return [ln for ln in section.splitlines() if ln.startswith("| ") and "---" not in ln]


@pytest.mark.parametrize("path", ["interface_contract.md", "interface_contract.ja.md"])
def test_s7_glossary_names_every_renamed_flag_and_value(path):
    """Every renamed CLI flag / value and contract value of contract 0.4.0 has a glossary row naming
    both the new and the old spelling; both languages have the same number of rows."""
    rows = _glossary(path)
    text = "\n".join(rows)
    pairs = [(new, old) for old, (new, _) in cc.RENAMED_FLAGS.items()]
    pairs += [("--render-mode", "async"), ("auto", "async")]
    pairs += [(new, old) for old, new in N.STATE_SOURCES_LEGACY.items()]
    pairs += [(new, old) for old, new in N.KIND_LEGACY.items()]
    pairs += [(new, old) for old, new in N.LEGACY_MOTION.items()]
    pairs += [(new, old) for old, (new, _) in N.GRAIN_POOL_FIELDS.items()
              if old in ("rock_pool", "hide_parked_rocks")]
    pairs += [("display_stone_diameter", "rock_diameter"), ("controller", "encoder"),
              ("ClockDomain", "ClockDomain")]
    # render presets photo / raytrace -> (renderer, quality camera)
    pairs += [(f"--renderer {r} --quality {q}" if r else f"--quality {q}", f"--quality {old}")
              for old, (r, q) in N.RENDER_QUALITY_LEGACY.items()]
    for new, old in pairs:
        assert new in text, f"{path}: glossary misses {new}"
        assert old in text, f"{path}: glossary misses the old name {old}"
    assert len(rows) == len(_glossary("interface_contract.md"))


# per-script rename tables (cli_compat.SCRIPT_RENAMED_FLAGS / script_renamed_flags)
_SCRIPTS = {"run_dig.py": {"--model": ("--machine", None)}}


def test_script_renamed_flags_merges_over_the_global_table():
    assert cc.script_renamed_flags(None) is cc.RENAMED_FLAGS
    assert cc.script_renamed_flags("scripts/bench_ros2_bridge.py", _SCRIPTS) is cc.RENAMED_FLAGS
    t = cc.script_renamed_flags("scripts/run_dig.py", _SCRIPTS)
    assert t == {**cc.RENAMED_FLAGS, "--model": ("--machine", None)}
    assert cc.script_renamed_flags("run_dig.py", _SCRIPTS) == t  # path or file name
    assert "--model" not in cc.RENAMED_FLAGS  # the global table is not changed


def test_script_table_renames_only_in_its_script():
    """A flag renamed in run_dig only: a ROS bench argv keeps its own `--model`."""
    argv = ["--model", "cad_wl", "--rocks", "0", "--dynamics", "physical"]
    dig = cc.canonical_argv(argv, cc.script_renamed_flags("scripts/run_dig.py", _SCRIPTS))
    assert dig == ["--machine", "cad_wl", "--grains", "0", "--motion", "dynamic"]
    ros = cc.canonical_argv(argv, cc.script_renamed_flags("scripts/bench_ros2_bridge.py",
                                                          _SCRIPTS))
    assert ros == ["--model", "cad_wl", "--grains", "0", "--motion", "dynamic"]
    assert cc.canonical_argv(argv) == ros  # no script: the global renames only


def test_value_expansion_kept_with_a_script_table():
    """`--quality raytrace` still expands to two settings with a script's merged table; a
    custom table without the default `--quality` entry does not expand (as before)."""
    t = cc.script_renamed_flags("run_dig.py", _SCRIPTS)
    want = ["--machine", "cad_wl", "--renderer", "raytracer", "--quality", "camera"]
    assert cc.canonical_argv(["--model", "cad_wl", "--quality", "raytrace"], t) == want
    assert cc.canonical_argv(["--model", "cad_wl", "--quality=raytrace"], t) == want
    assert cc.canonical_argv(want, t) == want
    assert cc.canonical_argv(["--quality", "raytrace"], {}) == ["--quality", "raytrace"]
    assert cc.canonical_argv(["--quality", "raytrace"], {"--rocks": ("--grains", None)}) == [
        "--quality", "raytrace"]
    # the built-in table: run_dig / run_truck_loading / measure_machine_response /
    # granular_probe_wl --model -> --machine (test_s9_*)
    assert set(cc.SCRIPT_RENAMED_FLAGS) == set(_S9_SCRIPTS)


# ---- S9 machines as peers: run scripts' --model -> --machine (ROS keeps --model) --------

_S9_SCRIPTS = ("run_dig.py", "run_truck_loading.py", "measure_machine_response.py",
               "granular_probe_wl.py")
# scripts whose argv must keep --model/--machine as they are (the ROS bridge: --model is the
# machine, --machine the namespace; run_site/run_fleet: --machine is not renamed)
_S9_ROS = ("bench_ros2_bridge.py", "bench_ros2_genesis_rtf.py", "profile_ros2_bridge.py",
           "bench_ros2_camera_transport.py", "run_site.py", "run_fleet.py")


def _s9_parser() -> argparse.ArgumentParser:
    """As scripts/run_dig.py: --machine (old --model) next to --machine-file."""
    p = argparse.ArgumentParser()
    cc.add_renamed_option(p, "--machine", "--model", default="cad_wl", help="wheel loader")
    p.add_argument("--machine-file", action="append", default=[])
    return p


def _s9_parse(argv):
    p = _s9_parser()
    ns = p.parse_args(argv)
    err = io.StringIO()
    cc.check_renamed(p, ns, file=err)
    return ns, err.getvalue()


def test_s9_script_table():
    for s in _S9_SCRIPTS:
        assert cc.SCRIPT_RENAMED_FLAGS[s] == {"--model": ("--machine", None)}, s
    assert "--model" not in cc.RENAMED_FLAGS  # global: the ROS --model is not renamed
    for s in _S9_ROS:
        assert cc.script_renamed_flags(f"scripts/{s}") is cc.RENAMED_FLAGS, s


def test_s9_new_and_old_flag():
    ns, err = _s9_parse([])
    assert (ns.machine, ns.machine_file, err) == ("cad_wl", [], "")
    ns, err = _s9_parse(["--machine", "sample_wheel_loader", "--machine-file", "x.toml"])
    assert (ns.machine, ns.machine_file, err) == ("sample_wheel_loader", ["x.toml"], "")
    ns, err = _s9_parse(["--model=cad_wl"])
    assert ns.machine == "cad_wl" and not hasattr(ns, "model")
    assert err.strip() == "warning: --model is deprecated, use --machine"
    assert "--model" not in _s9_parser().format_help()


def test_s9_both_spellings_exit_2(capsys):
    with pytest.raises(SystemExit) as e:
        _s9_parse(["--machine", "cad_wl", "--model", "cad_wl"])
    assert e.value.code == 2
    assert "--machine and its deprecated spelling --model given" in capsys.readouterr().err


def test_s9_canonical_argv_per_script():
    old = ["--model", "cad_wl", "--rocks", "0", "--quality", "raytrace"]
    new = ["--machine", "cad_wl", "--grains", "0", "--renderer", "raytracer", "--quality",
           "camera"]
    for s in _S9_SCRIPTS:
        t = cc.script_renamed_flags(f"scripts/{s}")
        assert cc.canonical_argv(old, t) == new, s
        assert cc.canonical_argv(["--model=cad_wl"], t) == ["--machine=cad_wl"], s
        assert cc.canonical_argv(new, t) == new, s
    # the ROS bridge: --model (machine) and --machine (namespace) both stay
    ros = ["--backend", "genesis", "--model", "cad_backhoe", "--machine", "ns1", "--rocks", "0"]
    for s in _S9_ROS:
        t = cc.script_renamed_flags(f"scripts/{s}")
        assert cc.canonical_argv(ros, t) == [*ros[:-2], "--grains", "0"], s
    assert cc.canonical_argv(ros) == [*ros[:-2], "--grains", "0"]
