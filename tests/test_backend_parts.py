"""Shared building blocks (`coaria.backends.parts`): import layering, light imports and the old
import paths of the symbols that live there."""
from __future__ import annotations

import ast
import importlib
import itertools
import os
import pickle
import subprocess
import sys
from pathlib import Path

import pytest

SRC = Path(__file__).resolve().parents[1] / "src"
BACKENDS = SRC / "coaria" / "backends"
PARTS = sorted((BACKENDS / "parts").glob("*.py"))
# modules of coaria.backends built on the parts -> the ones of this table they import (lazy
# imports included)
HOST_IMPORTS = {
    "genesis_wl": {"sensor_handover", "wl_render_worker", "wl_scene", "wl_visuals"},
    "wl_scene": {"hosted_scene", "machine_scene", "scene_physics", "scene_view", "site_config",
                 "wl_visuals"},
    "wl_render_worker": {"wl_visuals"}, "wl_visuals": set(),
    "truck_scenario": {"genesis_wl"},
    # both ways, in functions: site_physical and site_joint
    "site_physical": {"site_joint"}, "site_joint": {"site_physical", "sensor_handover"},
    "site_unit": {"site_joint", "site_physical"},
    "genesis_site": {"site_config", "site_physical", "site_unit", "site_scene"},
    "site_scene": {"hosted_scene", "machine_scene", "scene_view"},
    "site_scenarios": {"genesis_site", "site_config", "site_joint"},
    "site_config": set(), "sensor_handover": set(), "hosted_scene": {"machine_scene"},
    "fleet_physical": {"site_physical"},
    "genesis_fleet": {"fleet_scene", "site_config", "site_physical"},
    "fleet_scene": {"genesis_fleet", "hosted_scene", "machine_scene", "scene_physics", "scene_view",
                    "site_physical"},
    "scene_view": set(), "scene_physics": {"site_physical"},
    "machine_scene": {"fleet_physical", "scene_physics", "scene_view", "site_config",
                      "site_joint", "site_physical", "site_unit"},
}
# imports in functions only, without which no module reaches itself: the body and the drive layout,
# and the scene behind a simulator or the wheel-loader backend
LAZY = {("site_physical", "site_joint"), ("site_joint", "site_physical"),
        ("genesis_site", "site_scene"), ("genesis_wl", "wl_scene"),
        ("genesis_fleet", "fleet_scene")}
# what a part may import from coaria.backends: other parts, and modules that import none of it
PARTS_MAY_IMPORT = {"parts", "scene_assets", "prim_cull", "genesis_tool_proxy", "marker_inplace"}
SCENES = ("genesis_wl", "genesis_site", "genesis_fleet")
HEAVY = {"genesis", "numba", "torch"}
# old module -> names that must stay importable from it
RE_EXPORTS = {
    "genesis_wl": {
        "util": ("_np", "_write_atomic", "_R_to_quat", "_quat_to_R", "_disable_marker_xray"),
        "grain_pool": ("GrainPool", "EntityVisibility", "resolve_pool_size", "resolve_grain_pool",
                       "pool_spheres", "grain_settle_mask", "grain_pool_draws",
                       "grain_unit_solids", "new_pool_stats", "opening_inward", "_inside_profile",
                       "DEFAULT_GRAIN_POOL", "GRAIN_SHAPES_IN_POOL"),
        "wheel_support": ("wheel_support_poses", "wheel_support_kernel_name",
                          "warm_up_wheel_support", "_wheel_support_nb", "_WS_NB",
                          "_WS_S_DEFAULT"),
        "loader_dynamics": ("LoaderDofs", "bind_loader", "configure_action_actuators",
                            "apply_action_targets", "ACTION_ARM_KP", "ACTION_ARM_KV",
                            "ACTION_WHEEL_KV", "ACTION_ARM_FORCE", "WHEEL_HOLD_KV",
                            "WHEEL_HOLD_OMEGA")},
    "genesis_fleet": {
        "tool": ("_ToolSlot",),
        "truck_body": ("DumpTruck", "CAD_TRUCK_WHEELS", "cad_truck_wheel_q"),
        "loader_kinematics": ("KinematicLoader", "KinematicLoaderConfig", "POOL_JUMP_SPEED",
                              "carry_grains", "_calm_pose"),
        "grain_pool": ("GrainPool", "resolve_pool_size"),
        "util": ("_np", "_write_atomic", "_R_to_quat", "_quat_to_R", "_disable_marker_xray",
                 "_rot_y", "_rot_z")},
    "wl_visuals": {"scene_draw": ("payload_heap", "payload_noise_amp", "payload_same",
                                  "PAYLOAD_REBUILD_REL", "PAYLOAD_REBUILD_ABS_M3",
                                  "PAYLOAD_REBUILD_DEG")},
    "genesis_site": {"util": ("_R_to_quat", "_disable_marker_xray", "_rot_x", "_rot_y",
                              "_rot_z")},
}


def _imports(path: Path, top_only: bool = False) -> set[str]:
    """Absolute names imported in a file of coaria.backends (`from a import b` gives a and a.b);
    top_only: without the imports inside functions."""
    pkg = ".".join(path.relative_to(SRC).with_suffix("").parts[:-1])
    out: set[str] = set()

    def visit(node):
        for c in ast.iter_child_nodes(node):
            if isinstance(c, ast.Import):
                out.update(a.name for a in c.names)
            elif isinstance(c, ast.ImportFrom):
                base = c.module or ""
                if c.level:
                    up = pkg.split(".")[:len(pkg.split(".")) - c.level + 1]
                    base = ".".join([*up, *([base] if base else [])])
                out.update([base, *(f"{base}.{a.name}" for a in c.names)])
            if not (top_only and isinstance(c, (ast.FunctionDef, ast.AsyncFunctionDef))):
                visit(c)
    visit(ast.parse(path.read_text(encoding="utf-8"), filename=str(path)))
    return out


def _backends_of(path: Path, top_only: bool = False) -> set[str]:
    """Names directly under coaria.backends that a file imports."""
    pre = "coaria.backends."
    return {m[len(pre):].split(".")[0] for m in _imports(path, top_only) if m.startswith(pre)}


@pytest.mark.parametrize("path", PARTS, ids=lambda p: p.stem)
def test_parts_import_no_backend_and_nothing_heavy(path):
    assert _backends_of(path) <= PARTS_MAY_IMPORT  # in functions and under TYPE_CHECKING too
    assert not {m.split(".")[0] for m in _imports(path, top_only=True)} & HEAVY


@pytest.mark.parametrize("name", sorted(PARTS_MAY_IMPORT - {"parts"}))
def test_modules_the_parts_use_import_no_backend(name):
    assert _backends_of(BACKENDS / f"{name}.py") == set()


def test_import_scanner():
    f = BACKENDS / "fleet_scene.py"
    assert "coaria.backends.genesis_fleet" in _imports(f, top_only=True)
    assert "coaria.backends.site_physical" in _imports(f)  # imported in a function
    assert "coaria.backends.site_physical" not in _imports(f, top_only=True)
    assert "coaria.backends.genesis_granular" in _imports(BACKENDS / "genesis_wl.py")  # relative


def test_backends_do_not_import_each_other_in_a_cycle():
    """The fleet is built on the site scene, the scenes on `parts`. Apart from the lazy imports, no
    backend reaches itself."""
    assert {h: _backends_of(BACKENDS / f"{h}.py") & set(HOST_IMPORTS)
            for h in HOST_IMPORTS} == HOST_IMPORTS
    direct = {h: {m for m in ms if (h, m) not in LAZY} for h, ms in HOST_IMPORTS.items()}
    for h in HOST_IMPORTS:
        seen: set[str] = set()
        todo = set(direct[h])
        while todo:
            m = todo.pop()
            seen.add(m)
            todo |= direct[m] - seen
        assert h not in seen, h
    for h, m in LAZY:
        assert m not in _backends_of(BACKENDS / f"{h}.py", top_only=True)


def _run(code: str) -> subprocess.CompletedProcess:
    env = {**os.environ, "PYTHONPATH": str(SRC)}
    return subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, env=env,
                          timeout=120, check=False)


ORDERS = [(m,) for m in sorted(HOST_IMPORTS)] + list(itertools.permutations(SCENES)) \
    + [(f"parts.{p.stem}",) for p in PARTS if p.stem != "__init__"]


@pytest.mark.parametrize("order", ORDERS, ids="-".join)
def test_each_module_imports_alone_and_in_any_order(order):
    pytest.importorskip("numpy")
    r = _run("import sys\n" + "".join(f"import coaria.backends.{m}\n" for m in order)
             + f"bad = sorted({HEAVY!r} & set(sys.modules)); assert not bad, bad\n")
    assert r.returncode == 0, r.stderr


OLD_NAMES = [(old, part, n) for old, parts in RE_EXPORTS.items() for part, names in parts.items()
             for n in names]


@pytest.mark.parametrize(("old", "part"), sorted({(o, p) for o, p, _ in OLD_NAMES}))
def test_old_import_paths_give_the_same_object(old, part):
    pytest.importorskip("numpy")
    a = importlib.import_module(f"coaria.backends.{old}")
    b = importlib.import_module(f"coaria.backends.parts.{part}")
    for name in RE_EXPORTS[old][part]:
        assert getattr(a, name) is getattr(b, name), name


def test_site_ground_truth_has_its_old_import_path():
    pytest.importorskip("numpy")
    from coaria.backends import genesis_site, site_unit
    assert genesis_site.SiteGroundTruth is site_unit.SiteGroundTruth
    old = b"ccoaria.backends.genesis_site\nSiteGroundTruth\n."
    assert pickle.loads(old) is site_unit.SiteGroundTruth


def test_site_configuration_has_its_old_import_paths():
    pytest.importorskip("numpy")
    from coaria.backends import genesis_site, site_config, site_scenarios
    for name in ("Pile", "SiteConfig", "RENDER_MODES_SITE", "SITE_GRANULAR_KINDS",
                 "SITE_GRANULAR_SCENES", "SITE_PARTICLE_BUDGET", "SITE_POOL_MACHINES",
                 "PACKAGE_GRANULAR_SCENES", "PACKAGE_PARTICLE_BUDGET", "granular_scenes",
                 "particle_budget", "is_pool_machine"):
        assert getattr(genesis_site, name) is getattr(site_config, name), name
        old = f"ccoaria.backends.genesis_site\n{name}\n."
        assert pickle.loads(old.encode()) is getattr(site_config, name)
    for name in ("START_JOINTS", "PACKAGE_START_JOINTS", "start_joints"):
        assert getattr(site_scenarios, name) is getattr(site_config, name), name


def test_truck_route_has_its_old_import_path():
    pytest.importorskip("numpy")
    from coaria.backends import genesis_fleet
    from coaria.policies import truck_route
    assert genesis_fleet.TruckRoute is truck_route.TruckRoute


def test_pickles_load_under_the_old_and_the_new_path():
    pytest.importorskip("numpy")
    from coaria.backends.genesis_fleet import KinematicLoaderConfig, TruckRoute, _ToolSlot
    from coaria.backends.genesis_wl import GenesisWLConfig
    for obj in (KinematicLoaderConfig(), TruckRoute((1.0, 2.0), 0.5), GenesisWLConfig()):
        assert pickle.loads(pickle.dumps(obj)) == obj
    assert vars(pickle.loads(pickle.dumps(_ToolSlot()))) == vars(_ToolSlot())
    for old, _, name in OLD_NAMES:  # a pickle that refers to a class by its old module
        cls = getattr(importlib.import_module(f"coaria.backends.{old}"), name)
        if isinstance(cls, type):
            assert pickle.loads(f"ccoaria.backends.{old}\n{name}\n.".encode()) is cls
