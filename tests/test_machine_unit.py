"""The machine units (`coaria.backends.parts.unit`): which class meets which protocol, and the
unit of the wheel loader scene."""
from __future__ import annotations

import importlib
import inspect
import pkgutil

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

import coaria.backends
from coaria.backends.parts import unit as U
from coaria.backends.parts.loader_kinematics import KinematicLoader, KinematicLoaderConfig
from coaria.robots.cad_models import CAD_MODELS
from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain

PROTOCOLS = (U.MachineUnit, U.ToolUnit, U.BodyUnit, U.SyncedUnit)
# unit class -> the protocols it meets, exactly
UNITS = {
    KinematicLoader: {U.MachineUnit, U.ToolUnit},
}


def _needs_cad_wl():
    if not CAD_MODELS["cad_wl"].available():
        pytest.skip("assets/models (cad_wl) not present")


def _loader(out_dir):
    _needs_cad_wl()
    return KinematicLoader(KinematicLoaderConfig(model="cad_wl"), MATERIALS["soil"], out_dir)


MAKE = {KinematicLoader: _loader}  # unit class -> an instance without a scene


def _methods(proto) -> dict:
    return {n: f for c in proto.__mro__ if c in PROTOCOLS for n, f in vars(c).items()
            if inspect.isfunction(f) and not n.startswith("_")}


def _attributes(proto) -> set[str]:
    return {n for c in proto.__mro__ if c in PROTOCOLS for n in inspect.get_annotations(c)}


def _has_methods(cls, proto) -> bool:
    return all(callable(getattr(cls, n, None)) for n in _methods(proto))


def _parameters(f) -> list[str]:
    return list(inspect.signature(f).parameters)


def test_protocols_list_their_members():
    # SyncedUnit has the members of all protocols: the tests below take the full set from it
    for f in (_methods, _attributes):
        assert set().union(*map(f, PROTOCOLS)) == set(f(U.SyncedUnit))
    assert set(_methods(U.MachineUnit)) == {"reset", "base_T", "link_T", "tool_T"}
    assert set(_methods(U.SyncedUnit)) == {"reset", "base_T", "link_T", "tool_T", "tick",
                                           "post_build", "support", "sync", "summary"}
    assert _attributes(U.BodyUnit) == {"spec", "kin", "tool_geometry"}
    assert _attributes(U.SyncedUnit) == {"spec", "kin", "tool_geometry", "q", "v", "edge", "last"}


@pytest.mark.parametrize("cls", UNITS, ids=lambda c: c.__name__)
def test_unit_class_meets_the_protocols_of_its_row(cls):
    assert {p for p in PROTOCOLS if _has_methods(cls, p)} == UNITS[cls]
    # and no method of the other protocols, also not a single one
    assert {n for n in _methods(U.SyncedUnit) if hasattr(cls, n)} == \
        set().union(*map(_methods, UNITS[cls]))
    for proto in UNITS[cls]:
        for name, f in _methods(proto).items():
            assert _parameters(getattr(cls, name)) == _parameters(f), name


@pytest.mark.parametrize("cls", UNITS, ids=lambda c: c.__name__)
def test_unit_has_the_attributes_of_its_row(cls, tmp_path):
    u = MAKE[cls](tmp_path)
    # the class and the instance dict, not getattr on the instance: no live read
    assert {n for n in _attributes(U.SyncedUnit) if hasattr(cls, n) or n in vars(u)} == \
        set().union(*map(_attributes, UNITS[cls]))


def test_every_unit_class_has_a_row():
    found = set()
    for m in pkgutil.walk_packages(coaria.backends.__path__, "coaria.backends."):
        mod = importlib.import_module(m.name)
        found |= {c for c in vars(mod).values() if inspect.isclass(c) and c not in PROTOCOLS
                  and c.__module__ == m.name and _has_methods(c, U.MachineUnit)}
    assert found == set(UNITS) == set(MAKE)


def test_kinematic_loader_tool_and_axle_placement(tmp_path):
    u = _loader(tmp_path)
    t = HeightfieldTerrain(20.0, 10.0, 0.5, (-5.0, -5.0), MATERIALS["soil"])
    t.height[:] = 0.25
    assert u.tool_geometry is u.spec.bucket
    np.testing.assert_array_equal(u.tool_T(), u.link_T(u.spec.bucket_link))
    u.place(t)
    assert u.base_z == u.spec.wheel_radius + 0.25
    u.reset(t)  # does not place the axles
    assert (u.base_z, u.pitch) == (u.spec.wheel_radius, 0.0)


def test_wheel_loader_scene_makes_the_unit_of_the_kinematic_motion(tmp_path):
    _needs_cad_wl()
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    be = GenesisWheelLoaderBackend(GenesisWLConfig(motion="kinematic", out_dir=str(tmp_path)))
    assert type(be.unit) is KinematicLoader and be._kin is be.unit
    assert be.unit.spec is be.spec


def test_wheel_loader_scene_keeps_its_unit(tmp_path):
    _needs_cad_wl()
    pytest.importorskip("genesis")
    pytest.importorskip("torch")
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    be = GenesisWheelLoaderBackend(GenesisWLConfig(motion="kinematic", grain_pool=0,
                                                   scenery=False, out_dir=str(tmp_path)))
    u = be.unit
    be.connect()
    try:
        assert be.unit is be._kin is u
        be.step(2)
        be.reset()
        assert be.unit is be._kin is u
        np.testing.assert_array_equal(be._bucket_pose().origin, u.tool_T()[:3, 3])
    finally:
        be.disconnect()
