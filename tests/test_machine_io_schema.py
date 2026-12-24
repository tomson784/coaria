"""Schema roles, unit vocabulary, registry, intent schema, geometry."""
import pytest

from coaria.control.target_tracking import TARGET_SCHEMA
from coaria.core.contracts import INTERFACE_VERSION
from coaria.core.machine import (
    SCHEMAS,
    WHEEL_LOADER_SCHEMA,
    ChannelSpec,
    MachineSchema,
    SchemaRegistry,
    SchemaRole,
)
from coaria.machines.wheel_loader_io import (
    INTENT_SCHEMA,
    ArticulatedGeometry,
    geometry_from_model,
)


def test_interface_version():
    assert INTERFACE_VERSION == "0.4.0"


def test_roles_of_existing_schemas_and_ids_unchanged():
    assert WHEEL_LOADER_SCHEMA.role == SchemaRole.CANONICAL
    assert TARGET_SCHEMA.role == SchemaRole.TARGET
    assert INTENT_SCHEMA.role == SchemaRole.INTENT
    assert WHEEL_LOADER_SCHEMA.id == "wheel_loader/0.1"
    assert TARGET_SCHEMA.id == "wheel_loader_target/0.1"
    assert WHEEL_LOADER_SCHEMA.fallback_inputs() == (0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0)


def test_unknown_unit_rejected():
    with pytest.raises(ValueError, match="unknown unit"):
        ChannelSpec("x", "furlong", 0, 1)
    for u in ("permille", "V", "rad/s", "deg", "enum", "bool", "1"):
        ChannelSpec("x", u, 0, 1)


def test_registry_is_mapping_and_immutable():
    assert isinstance(SCHEMAS, SchemaRegistry)
    assert SCHEMAS["wheel_loader/0.1"] is WHEEL_LOADER_SCHEMA
    r = SCHEMAS.with_(INTENT_SCHEMA)
    assert set(r) == {"wheel_loader/0.1", "wheel_loader_intent/0.1"}
    assert len(SCHEMAS) == 1  # original unchanged
    assert SCHEMAS.with_(WHEEL_LOADER_SCHEMA) == SCHEMAS  # identical re-registration is fine
    other = MachineSchema("wheel_loader", "0.1", (ChannelSpec("a", "1", 0, 1),), ())
    with pytest.raises(ValueError, match="different contents"):
        SCHEMAS.with_(other)
    with pytest.raises(TypeError):
        SCHEMAS["x"] = WHEEL_LOADER_SCHEMA  # type: ignore[index]


def test_intent_fallback_is_hold():
    assert INTENT_SCHEMA.fallback_inputs() == (0.0, 0.0, 0.0, 0.0)
    assert [c.name for c in INTENT_SCHEMA.inputs] == ["vehicle_velocity", "yaw_rate",
                                                      "boom_velocity", "bucket_velocity"]


def test_geometry_of_an_unknown_model_is_refused():
    """An unknown model has no geometry; the error names the known ones."""
    with pytest.raises(ValueError, match="no articulated geometry for model 'old_loader'.*cad_wl"):
        geometry_from_model("old_loader")


def _need_cad_wl():
    pytest.importorskip("numpy")  # coaria.robots.cad_models
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_wl"].available():
        pytest.skip("assets/models/wheel_loader_description not present")


def test_geometry_cad_wl_from_the_public_urdf():
    """cad_wl: read from the CAD export (no mesh cache): rear axle -> hinge 1.65 m, hinge ->
    front axle 1.65 m, the export's articulation stop +-40 deg (= COARIA's limit)."""
    import math
    _need_cad_wl()
    g = geometry_from_model("cad_wl")
    assert g.rear_axle_to_hinge_m == pytest.approx(1.65, abs=1e-6)
    assert g.hinge_to_front_axle_m == pytest.approx(1.65, abs=1e-6)
    assert math.degrees(g.articulation_limit_rad) == pytest.approx(40.0, abs=1e-6)


def test_mock_geometry_constants_match_cad_wl():
    """The Mock keeps cad_wl's lengths as plain constants (it does not read assets/models)."""
    from coaria.backends.mock_machine import MOCK_GEOMETRY
    _need_cad_wl()
    g = geometry_from_model("cad_wl")
    assert MOCK_GEOMETRY == pytest.approx((g.rear_axle_to_hinge_m, g.hinge_to_front_axle_m),
                                          abs=1e-9)


def test_geometry_cad_wl_same_on_the_simulator_copy():
    """The simulator copy of cad_models (root at the rear-axle centre, frames turned to the
    world axes) gives the same geometry as the export, with the spec's joint names."""
    pytest.importorskip("trimesh")
    _need_cad_wl()
    from coaria.machines.wheel_loader_io import geometry_from_urdf
    from coaria.robots.cad_models import CAD_MODELS, urdf_text
    from coaria.robots.wheel_loader import MODELS
    spec = MODELS["cad_wl"]
    g = geometry_from_urdf(urdf_text(CAD_MODELS["cad_wl"]), spec.steer_joint, spec.wheel_joints)
    ref = geometry_from_model("cad_wl")
    assert g.rear_axle_to_hinge_m == pytest.approx(ref.rear_axle_to_hinge_m, abs=1e-6)
    assert g.hinge_to_front_axle_m == pytest.approx(ref.hinge_to_front_axle_m, abs=1e-6)
    assert g.articulation_limit_rad == pytest.approx(ref.articulation_limit_rad, abs=1e-6)


def test_private_geometry_refused_without_optin(monkeypatch):
    monkeypatch.delenv("COARIA_ALLOW_PRIVATE_MODELS", raising=False)
    with pytest.raises(ValueError, match="COARIA_ALLOW_PRIVATE_MODELS"):
        geometry_from_model("local_test_b")


def test_unknown_model_geometry():
    pytest.importorskip("numpy")
    with pytest.raises(ValueError, match="no articulated geometry"):
        geometry_from_model("nope")


def _hinge_urdf(lower: float | None, upper: float | None, jtype: str = "revolute") -> str:
    lim = "" if lower is None else f'<limit lower="{lower}" upper="{upper}" effort="1" velocity="1"/>'
    wheels = "".join(
        f'<link name="w{i}"/><joint name="wj{i}" type="continuous"><parent link="{p}"/>'
        f'<child link="w{i}"/><origin xyz="{x} {y} 0"/></joint>'
        for i, (p, x, y) in enumerate((("rear", -1.7, 1), ("rear", -1.7, -1),
                                       ("front", 1.55, 1), ("front", 1.55, -1))))
    return (f'<robot name="t"><link name="rear"/><link name="front"/>'
            f'<joint name="hinge" type="{jtype}"><parent link="rear"/><child link="front"/>'
            f'<origin xyz="0 0 0"/>{lim}</joint>{wheels}</robot>')


@pytest.mark.parametrize("lo, hi, expected_deg", [
    (-0.6109, 0.6109, 35.0),    # model stop narrower than COARIA's 40 deg: the stop wins
    (-0.7854, 0.7854, 40.0),    # wider stop: COARIA's 40 deg
    (-0.5236, 0.7854, 30.0),    # asymmetric stop: the narrower side
    (None, None, 40.0),         # no <limit>: COARIA's 40 deg
])
def test_geometry_from_urdf_limit_is_min_of_stop_and_40(lo, hi, expected_deg):
    import math

    from coaria.machines.wheel_loader_io import geometry_from_urdf
    g = geometry_from_urdf(_hinge_urdf(lo, hi), "hinge", ("wj0", "wj1", "wj2", "wj3"))
    assert g.rear_axle_to_hinge_m == pytest.approx(1.7)
    assert g.hinge_to_front_axle_m == pytest.approx(1.55)
    assert math.degrees(g.articulation_limit_rad) == pytest.approx(expected_deg, abs=0.01)


def test_profile_limit_only_narrows_the_model(monkeypatch):
    import math

    from coaria.machines import wheel_loader_io as wio
    monkeypatch.setattr(wio, "geometry_from_model",
                        lambda m: ArticulatedGeometry(1.7, 1.55, math.radians(35)))
    wide = wio.geometry_from_mapping({"from_model": "x", "articulation_limit_deg": 45})
    narrow = wio.geometry_from_mapping({"from_model": "x", "articulation_limit_deg": 30})
    assert math.degrees(wide.articulation_limit_rad) == pytest.approx(35)
    assert math.degrees(narrow.articulation_limit_rad) == pytest.approx(30)


def test_private_geometry_limit_respects_the_model_stop(monkeypatch):
    """Local only (skipped without the non-public descriptions): the encoders' articulation
    limit is min(40 deg, the URDF stop) for every local wheel loader. No model value is
    written here."""
    import math
    import xml.etree.ElementTree as ET

    from coaria import local_models
    models = local_models.local_names()
    if not models:
        pytest.skip("non-public wheel loader descriptions not on this host (local manifest)")
    pytest.importorskip("numpy")  # coaria.robots.wheel_loader
    monkeypatch.setenv("COARIA_ALLOW_PRIVATE_MODELS", "1")
    from coaria.robots.wheel_loader import MODELS, local_xacro_text
    for model in models:
        spec = MODELS[model]
        root = ET.fromstring(local_xacro_text(model))
        (j,) = [j for j in root.findall("joint") if j.get("name") == spec.steer_joint]
        lim = j.find("limit")
        stop = min(abs(float(lim.get("lower"))), abs(float(lim.get("upper"))))
        g = geometry_from_model(model)
        assert g.articulation_limit_rad == pytest.approx(min(math.radians(40), stop))
