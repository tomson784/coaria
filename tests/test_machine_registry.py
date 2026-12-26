"""coaria.robots.registry: one table of the built-in machines and their kinds, plus machine
packages. The table is a copy kept free of NumPy; the tests below check it against the real
tables (wheel_loader.MODELS, site_machines.CAD_SITE_MACHINES, cad_models.CAD_MODELS,
dump_truck.TRUCKS, the site lists of the backends) and the lists derived from it in the scripts
and the ROS-free config."""
from __future__ import annotations

import importlib.util
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

from coaria.machines import package as P
from coaria.robots import registry as R

ROOT = Path(__file__).resolve().parents[1]
SAMPLES = ROOT / "examples" / "machine_package"
HAS_NUMPY = importlib.util.find_spec("numpy") is not None
NON_MACHINE_CAD = {"cad_conveyor"}  # site equipment (belt conveyor), not a machine


def test_table_and_queries():
    assert R.list_machines() == ("cad_wl", "cad_backhoe", "cad_backhoe20", "cad_dozer",
                                 "cad_truck")
    assert R.list_machines(R.WHEEL_LOADER) == ("cad_wl",)
    assert R.list_machines(R.SITE_KINDS) == ("cad_backhoe", "cad_backhoe20", "cad_dozer",
                                             "cad_truck")
    assert R.list_machines(["excavator", "dozer"]) == ("cad_backhoe", "cad_backhoe20",
                                                       "cad_dozer")
    assert R.list_machines("custom") == ()
    assert set(R.BUILTIN_MACHINES.values()) <= set(P.KINDS)
    assert R.SITE_KINDS is P.SITE_KINDS
    with pytest.raises(ValueError, match="unknown machine kind"):
        R.list_machines("loader")
    for name, kind in R.BUILTIN_MACHINES.items():
        assert R.machine_kind(name) == R.builtin_kind(name) == kind
        assert R.is_site_kind(name) == (kind in P.SITE_KINDS)


def test_unknown_names_without_packages(monkeypatch):
    monkeypatch.delenv(P.ENV_VAR, raising=False)
    for name in ("", "wl30", "cad_conveyor", "local_test_a", "sample_excavator"):
        assert R.machine_kind(name) is None and R.builtin_kind(name) is None
    assert R.list_machines(packages=True) == R.list_machines()


def test_registry_is_numpy_free():
    code = ("import sys; import coaria.robots.registry as r; r.machine_kind('cad_wl'); "
            "r.list_machines(); bad = [m for m in ('numpy', 'genesis', 'rclpy', 'torch') "
            "if m in sys.modules]; print(bad); sys.exit(1 if bad else 0)")
    r = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True,
                       check=False, env={"PYTHONPATH": str(ROOT / "src")})
    assert r.returncode == 0, r.stdout + r.stderr


def test_derived_lists_follow_the_registry():
    from coaria.adapters.ros2 import backend as B
    from coaria.adapters.ros2.ext_topics import machines as X
    assert B.GENESIS_MODELS == R.list_machines(R.WHEEL_LOADER) == ("cad_wl",)
    assert B.SITE_JOINT_MODELS == R.list_machines(R.SITE_KINDS)
    assert B.BRIDGE_TRUCKS == R.list_machines(R.DUMP_TRUCK) == ("cad_truck",)
    assert X.WHEEL_LOADER_MODELS == B.GENESIS_MODELS
    # scripts/bench_site_signals.py runs without coaria, so it keeps its own copy: its wheel
    # loaders match, its site models are a subset (cad_backhoe20 is not in it)
    sys.path.insert(0, str(ROOT / "scripts"))
    try:
        import bench_site_signals as bs
    finally:
        sys.path.remove(str(ROOT / "scripts"))
    assert bs.WHEEL_LOADERS == R.list_machines(R.WHEEL_LOADER)
    assert set(bs.SITE_MODELS) <= set(R.list_machines(R.SITE_KINDS))


@pytest.mark.skipif(not HAS_NUMPY, reason="the real tables need NumPy")
def test_table_equals_the_real_tables():
    from coaria.local_models import is_local_name
    from coaria.robots.cad_models import CAD_MODELS
    from coaria.robots.dump_truck import TRUCKS
    from coaria.robots.site_machines import CAD_SITE_MACHINES
    from coaria.robots.wheel_loader import MODELS
    assert set(CAD_MODELS) - NON_MACHINE_CAD == set(R.BUILTIN_MACHINES)
    assert R.list_machines(R.SITE_KINDS) == CAD_SITE_MACHINES
    assert tuple(TRUCKS) == R.list_machines(R.DUMP_TRUCK)
    if CAD_MODELS["cad_wl"].available():  # MODELS holds cad_wl only with its assets
        # every wheel loader but the local descriptions (gated elsewhere)
        assert {n for n in MODELS if not is_local_name(n)} == set(
            R.list_machines(R.WHEEL_LOADER))
    from coaria.backends.genesis_site import SITE_POOL_MACHINES
    from coaria.backends.site_joint import JOINT_SITE_MACHINES
    from coaria.backends.site_physical import PHYSICAL_SITE_MACHINES
    assert JOINT_SITE_MACHINES == CAD_SITE_MACHINES
    site = set(R.list_machines(R.SITE_KINDS))
    assert set(SITE_POOL_MACHINES) == site
    assert set(PHYSICAL_SITE_MACHINES) == site  # another order


@pytest.mark.skipif(not HAS_NUMPY, reason="the spec kinds need NumPy")
def test_site_kinds_equal_the_specs():
    pytest.importorskip("trimesh")
    from coaria.robots.cad_models import CAD_MODELS
    from coaria.robots.site_machines import site_machine
    names = R.list_machines(R.SITE_KINDS)
    if not all(CAD_MODELS[n].available() for n in names):
        pytest.skip("assets/models not present")
    for n in names:
        assert site_machine(n).kind == R.machine_kind(n)


@pytest.mark.skipif(not HAS_NUMPY, reason="package name checks import cad_models (NumPy)")
def test_machine_packages_follow_the_built_ins(monkeypatch):
    monkeypatch.setenv(P.ENV_VAR, str(SAMPLES))
    kinds = {n: p.kind for n, p in P.packages().items()}
    assert kinds  # the samples
    for n, k in kinds.items():
        assert R.machine_kind(n) == k and R.builtin_kind(n) is None
    allm = R.list_machines(packages=True)
    assert allm[:len(R.BUILTIN_MACHINES)] == R.list_machines()
    assert set(allm[len(R.BUILTIN_MACHINES):]) == set(kinds)
    site = R.list_machines(R.SITE_KINDS, packages=True)
    assert set(site) == set(R.list_machines(R.SITE_KINDS)) | {
        n for n, k in kinds.items() if k in P.SITE_KINDS}
    from coaria.adapters.ros2.backend import is_site_joint_model
    for n in allm:
        assert is_site_joint_model(n) == R.is_site_kind(n)


@pytest.mark.skipif(not HAS_NUMPY, reason="package name checks import cad_models (NumPy)")
def test_default_motion_is_dynamic_where_the_machine_has_a_body(monkeypatch, tmp_path):
    assert {R.default_motion(n) for n in R.BUILTIN_MACHINES} == {"dynamic"}
    monkeypatch.setenv(P.ENV_VAR, str(SAMPLES))
    assert {R.default_motion(n) for n in P.packages()} == {"dynamic"}
    for name in ("sample_excavator", "sample_mucking_loader"):  # the same without [dynamic]
        d = tmp_path / name
        shutil.copytree(SAMPLES / name, d)
        m = d / P.MANIFEST
        text = m.read_text()
        head, _, rest = text.partition("\n[dynamic]")
        m.write_text(head + "\n[" + re.split(r"\n\[(?!dynamic)", rest, maxsplit=1)[1])
    monkeypatch.setenv(P.ENV_VAR, str(tmp_path))
    assert {n: R.default_motion(n) for n in P.packages()} == {
        "sample_excavator": "kinematic", "sample_mucking_loader": "kinematic"}
