"""Render settings split into renderer x quality: the old presets photo / raytrace
stay deprecated aliases with bit-identical settings (configs, CLI, bridge, demo manifest argv).
No simulator: configs are only constructed, the scripts are checked statically."""
from __future__ import annotations

import argparse
import ast
import warnings
from dataclasses import replace
from pathlib import Path

import pytest

pytest.importorskip("numpy")

from coaria.cli_compat import add_render_options, canonical_argv, check_renamed
from coaria.core.naming import legacy_preset_name, normalize_render
from coaria.rendering.camera_model import CameraModelRanges
from coaria.rendering.quality import PRESETS, RenderQuality, Sun, preset, render_quality

# the old single-word preset table, copied literally
OLD = {
    "fast": RenderQuality("fast"),
    "balanced": RenderQuality(
        "balanced", sun=Sun(), ambient=(0.30, 0.33, 0.38), terrain_detail=True,
        camera_model=CameraModelRanges.mild()),
    "photo": RenderQuality(
        "photo", sun=Sun(intensity=5.5), ambient=(0.28, 0.32, 0.38), terrain_detail=True,
        supersample=2, sky_haze=True, camera_model=CameraModelRanges.full()),
    "raytrace": RenderQuality(
        "raytrace", sun=Sun(intensity=5.5), terrain_detail=True, renderer="raytracer",
        camera_model=CameraModelRanges.full()),
}
NEW = {"fast": ("rasterizer", "fast"), "balanced": ("rasterizer", "balanced"),
       "photo": ("rasterizer", "camera"), "raytrace": ("raytracer", "camera")}


@pytest.mark.parametrize("old", list(OLD))
def test_new_pairs_have_the_old_preset_values(old):
    r, q = NEW[old]
    new = render_quality(q, r)
    assert new == replace(OLD[old], name=q)  # only the name (messages) differs
    assert legacy_preset_name(r, q) == old


@pytest.mark.parametrize("old", ["photo", "raytrace"])
def test_old_names_warn_and_resolve_to_the_same_settings(old):
    with pytest.warns(DeprecationWarning, match=f"'quality={old}' is deprecated"):
        a = render_quality(old)
    assert a == render_quality(NEW[old][1], NEW[old][0])
    with pytest.warns(DeprecationWarning):
        assert PRESETS[old] == PRESETS[NEW[old]]
    with pytest.warns(DeprecationWarning):
        assert preset(old) is PRESETS[NEW[old]]
    # overrides apply the same way as before
    with pytest.warns(DeprecationWarning):
        b = render_quality(old, spp=16, supersample=1)
    assert b == replace(OLD[old], name="camera", spp=16, supersample=1)


def test_new_names_do_not_warn():
    with warnings.catch_warnings():
        warnings.simplefilter("error")
        for (r, q) in PRESETS:
            render_quality(q, r)
        assert PRESETS["fast"] is PRESETS[("rasterizer", "fast")]
        render_quality()
        render_quality(renderer="raytracer")


def test_normalize_render_defaults_and_refusals():
    assert normalize_render(None, None) == ("rasterizer", "fast")
    assert normalize_render("raytracer", None) == ("raytracer", "camera")
    assert normalize_render("rasterizer", "camera") == ("rasterizer", "camera")
    for q in ("fast", "balanced"):
        with pytest.raises(ValueError, match="offers only the quality 'camera'"):
            normalize_render("raytracer", q)
    with pytest.raises(ValueError, match="old name of renderer='raytracer'"):
        normalize_render("rasterizer", "raytrace")  # refused before any warning
    with pytest.warns(DeprecationWarning):
        assert normalize_render("raytracer", "raytrace") == ("raytracer", "camera")
    with pytest.warns(DeprecationWarning):  # photo is a pure value rename
        assert normalize_render("raytracer", "photo") == ("raytracer", "camera")
    with pytest.raises(ValueError, match="unknown render quality 'cinema'"):
        normalize_render(None, "cinema")
    with pytest.raises(ValueError, match="unknown renderer 'vulkan'"):
        normalize_render("vulkan", None)


def _configs():
    from coaria.adapters.ros2.config import BridgeConfig
    out = [BridgeConfig]
    for mod, name in (("coaria.backends.genesis_wl", "GenesisWLConfig"),
                      ("coaria.backends.genesis_site", "SiteConfig"),
                      ("coaria.backends.genesis_fleet", "FleetConfig")):
        try:
            m = __import__(mod, fromlist=[name])
        except ImportError:
            continue
        out.append(getattr(m, name))
    return out


@pytest.mark.parametrize("cls", _configs(), ids=lambda c: c.__name__)
def test_config_fields_are_canonical(cls):
    from coaria.backends.render_setup import quality_of
    c = cls()
    assert (c.renderer, c.render_quality) == ("rasterizer", "fast")
    c = cls(renderer="raytracer")  # the renderer's default look
    assert (c.renderer, c.render_quality) == ("raytracer", "camera")
    with pytest.raises(ValueError, match="offers only the quality 'camera'"):
        cls(renderer="raytracer", render_quality="balanced")
    for old, (r, q) in NEW.items():
        if old in ("photo", "raytrace"):
            with pytest.warns(DeprecationWarning, match=f"{cls.__name__}: 'quality={old}'"):
                c = cls(render_quality=old)
        else:
            c = cls(render_quality=old)
        assert (c.renderer, c.render_quality) == (r, q)
        if cls.__name__ != "BridgeConfig":
            assert quality_of(c) == replace(OLD[old], name=q)
    with pytest.raises(ValueError, match="old name of renderer='raytracer'"):
        cls(renderer="rasterizer", render_quality="raytrace")


def test_raw_renderer_override_keeps_its_old_meaning():
    from types import SimpleNamespace

    from coaria.backends.render_setup import quality_of
    cfg = SimpleNamespace(renderer="rasterizer", render_quality="camera",
                          render_overrides="renderer=raytracer,spp=8")
    assert quality_of(cfg) == replace(OLD["photo"], name="camera", renderer="raytracer", spp=8)


def _parser():
    p = argparse.ArgumentParser()
    add_render_options(p)
    return p


@pytest.mark.parametrize("argv,want,warn", [
    ([], ("rasterizer", "fast"), None),
    (["--quality", "camera"], ("rasterizer", "camera"), None),
    (["--renderer", "raytracer"], ("raytracer", "camera"), None),
    (["--renderer", "raytracer", "--quality", "camera"], ("raytracer", "camera"), None),
    (["--quality", "photo"], ("rasterizer", "camera"),
     "--quality photo is deprecated, use --quality camera"),
    (["--quality", "raytrace"], ("raytracer", "camera"),
     "--quality raytrace is deprecated, use --renderer raytracer --quality camera"),
    (["--renderer", "raytracer", "--quality", "raytrace"], ("raytracer", "camera"),
     "--quality raytrace is deprecated"),
])
def test_cli_resolves_the_pair(argv, want, warn, capsys):
    p = _parser()
    ns = p.parse_args(argv)
    check_renamed(p, ns)
    assert (ns.renderer, ns.quality) == want
    err = capsys.readouterr().err
    assert (warn in err) if warn else err == ""


@pytest.mark.parametrize("argv,msg", [
    (["--renderer", "raytracer", "--quality", "fast"], "offers only --quality camera"),
    (["--renderer", "raytracer", "--quality", "balanced"], "offers only --quality camera"),
    (["--renderer", "rasterizer", "--quality", "raytrace"], "old name of --renderer raytracer"),
    (["--quality", "cinema"], "invalid choice"),
])
def test_cli_refusals(argv, msg, capsys):
    p = _parser()
    with pytest.raises(SystemExit) as e:
        check_renamed(p, p.parse_args(argv))
    assert e.value.code == 2 and msg in capsys.readouterr().err


def test_cli_help_shows_only_the_new_values():
    h = _parser().format_help()
    assert "{fast,balanced,camera}" in h and "{rasterizer,raytracer,nyx}" in h
    assert "photo" not in h and "raytrace " not in h and "raytrace," not in h


def test_bridge_flag_spelling():
    p = argparse.ArgumentParser()
    add_render_options(p, "--render-quality")
    ns = p.parse_args(["--render-quality", "raytrace"])
    check_renamed(p, ns)
    assert (ns.renderer, ns.render_quality) == ("raytracer", "camera")


@pytest.mark.parametrize("old,new", [
    (["--quality", "photo"], ["--quality", "camera"]),
    (["--quality=photo"], ["--quality=camera"]),
    (["--quality", "raytrace"], ["--renderer", "raytracer", "--quality", "camera"]),
    (["--quality=raytrace"], ["--renderer", "raytracer", "--quality", "camera"]),
    (["--renderer", "raytracer", "--quality", "raytrace"],
     ["--renderer", "raytracer", "--quality", "camera"]),
    (["--render-quality", "raytrace"],
     ["--renderer", "raytracer", "--render-quality", "camera"]),
])
def test_canonical_argv_maps_old_and_new_spelling_together(old, new):
    pre, post = ["--model", "cad_wl"], ["--cameras", "side,ego", "--seconds", "20"]
    assert canonical_argv(pre + old + post) == canonical_argv(pre + new + post)
    assert canonical_argv(canonical_argv(pre + old + post)) == canonical_argv(pre + old + post)
    assert canonical_argv(["--quality", "fast"]) == ["--quality", "fast"]


SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"


@pytest.mark.parametrize("name", ["run_dig.py", "run_site.py", "run_fleet.py",
                                  "run_truck_loading.py"])
def test_scripts_register_the_pair_through_cli_compat(name):
    tree = ast.parse((SCRIPTS / name).read_text())
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call)]
    fn = [getattr(c.func, "id", getattr(c.func, "attr", "")) for c in calls]
    assert "add_render_options" in fn and "check_renamed" in fn
    for c in calls:  # no plain --quality / --renderer registrations left
        consts = [a.value for a in c.args if isinstance(a, ast.Constant)]
        assert not ({"--quality", "--renderer"} & set(consts)), (name, c.lineno)
