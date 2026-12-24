"""Curve maths and profile validation rules."""
import copy

import pytest

from coaria.core.machine_io import Curve
from coaria.machine_io.files import profile_from_mapping

STEER = Curve(((25, -1.0), (48, 0.0), (52, 0.0), (75, 1.0)))  # invented dead band for the maths


def test_curve_forward_inverse_dead_band_midpoint():
    assert STEER.forward(50) == 0.0
    assert STEER.forward(25) == -1.0 and STEER.forward(0) == -1.0  # clamp outside
    assert STEER.forward(100) == 1.0
    assert STEER.forward(63.5) == pytest.approx(0.5)
    assert STEER.inverse(0.0) == 50.0  # flat run -> midpoint
    assert STEER.inverse(1.0) == 75.0 and STEER.inverse(2.0) == 75.0
    assert STEER.inverse(-1.0) == 25.0 and STEER.inverse(-5.0) == 25.0
    for f in (-0.9, -0.3, 0.2, 0.77):
        assert STEER.forward(STEER.inverse(f)) == pytest.approx(f)


def test_curve_flat_run_at_the_start():
    c = Curve(((0, 0.0), (2, 0.0), (25, 1.0)))
    assert c.inverse(0.0) == 1.0
    assert c.forward(1.0) == 0.0
    assert c.inverse(0.5) == pytest.approx(13.5)


def test_curve_monotone_decreasing():
    c = Curve(((0, 1.0), (10, 0.0), (20, -1.0)))
    assert c.forward(5) == pytest.approx(0.5)
    assert c.inverse(-0.5) == pytest.approx(15.0)
    assert c.inverse(2.0) == 0.0  # beyond the range -> nearest end raw


@pytest.mark.parametrize("pts,msg", [
    (((0, 0.0),), "two points"),
    (((0, 0.0), (0, 1.0)), "strictly increasing"),
    (((0, 0.0), (1, 1.0), (2, 0.5)), "monotone"),
    (((0, 0.0), (1, 0.0)), "flat"),
])
def test_curve_invalid(pts, msg):
    with pytest.raises(ValueError, match=msg):
        Curve(pts)


def _base(yaml_text: str):
    import yaml
    return yaml.safe_load(yaml_text)


@pytest.fixture(scope="module")
def ecu_doc():
    pytest.importorskip("yaml")
    from coaria.machine_io.files import CONFIG_DIR, _read_yaml
    return _read_yaml(CONFIG_DIR / "profiles" / "wl_ecu_example.yaml")


def _mut(doc, fn):
    d = copy.deepcopy(doc)
    fn(d)
    return d


def _set(path, value):
    def f(d):
        cur = d
        for k in path[:-1]:
            cur = cur[k]
        cur[path[-1]] = value
    return f


def _del(path):
    def f(d):
        cur = d
        for k in path[:-1]:
            cur = cur[k]
        del cur[path[-1]]
    return f


CASES = [
    (_set(["timing", "command_hz"], 30), "command_hz must divide 100"),
    (_set(["timing", "ttl_periods"], 6), "ttl_periods must be 1..5"),
    (_set(["timing", "ttl_periods"], 0), "ttl_periods must be 1..5"),
    (_set(["calibration", "steer_valve", "maps_to"], "nope"), "not a canonical input"),
    (_set(["calibration", "boom_valve", "maps_to"], "steering"), "already covered"),
    (_del(["calibration", "parking"]), "not covered"),
    (_set(["calibration", "steer_valve", "curve"], [[25, -2.0], [75, 1.0]]),
     "outside canonical"),
    (_set(["calibration", "fnr", "table"], {-1: -1.0, 1: 1.0}), "table keys"),
    (_set(["calibration", "fnr", "table"], {-1: -1.0, 0: 0.5, 1: 1.0}), "table values"),
    (_set(["calibration", "steer_valve", "table"], {0: 0.0}), "exactly one of curve"),
    (_set(["constants"], {"steering": 0.0}), "already covered"),
    (_set(["controller", "saturation", "steer_valve"], [0, 120]), "outside raw"),
    (_set(["controller", "saturation", "steer_valve"], [60, 75]), "neutral"),
    (_set(["controller", "feedback", "vehicle_speed"], "output:nope"), "not a raw output"),
    (_del(["controller", "feedback", "boom_angle"]), "no source"),
    (_set(["controller", "feedback", "pump_pressure"], "output:pump_pressure"), "not read"),
    (_set(["controller", "feedback", "boom_angle"], "truth:boom"), "source must be"),
    (_set(["controller", "type"], "rate_passthrough"), "needs controller type"),
    (_set(["actuators", "default", "type"], "servo_rate"), "only for kind joint_rate"),
    (_set(["actuators", "nope"], {"type": "deadtime"}), "not a raw input"),
    (_set(["raw", "fallback"], {"brake_pct": 200}), "outside"),
    (_set(["raw", "outputs"], [{"name": "x", "from": "nope"}]), "not an output"),
    (_set(["geometry"], {}), "geometry needs"),
    (_set(["profile", "kind"], "magic"), "magic"),
    (_set(["profile", "canonical"], "wheel_loader/9.9"), "unknown schema"),
    (_set(["profile", "sensor_suite"], "nosuite"), "sensor_suite"),
    (_set(["raw", "inputs", 0, "unit"], "furlong"), "unknown unit"),
    (_set(["actuators", "signal_loss"], {"type": "hold"}), "signal-loss"),
    # review fixes: the actuator type decides which dynamics apply
    (_set(["actuators", "fnr"], {"type": "deadtime", "deadtime_s": 0.2, "tau_s": 0.1}),
     "deadtime actuators take no"),
    (_set(["actuators", "default"], {"type": "identity", "deadtime_s": 0.5}),
     "identity actuators take no"),
    (_set(["raw", "outputs", 3], {"name": "fnr_state", "from": "direction_state",
                                  "noise_std": 0.1}), "discrete outputs"),
    (_set(["raw", "outputs", 1, "latency_s"], -0.1), ">= 0"),
    (_set(["output_models"], {}), "only for kind canonical"),
    (_set(["geometry", "articulation_limit_deg"], 120), "articulation_limit_deg"),
]


@pytest.mark.parametrize("mut,msg", CASES, ids=[c[1] for c in CASES])
def test_profile_validation_errors(ecu_doc, mut, msg):
    with pytest.raises(ValueError, match=msg):
        profile_from_mapping(_mut(ecu_doc, mut), env={})


def test_profile_ok_and_properties(ecu_doc):
    p = profile_from_mapping(ecu_doc, env={})
    assert p.schema_id == "wl_ecu_example/0.2"
    assert p.command_period_ns == 50_000_000 and p.ttl_ns == 150_000_000
    assert p.raw.role.value == "raw"
    assert p.raw.fallback_inputs()[p.raw.input_index("brake_pct")] == 100.0
    assert p.actuator("steer_valve").deadtime_s == 0.06
    assert p.actuator("boom_valve").deadtime_s == 0.04  # default


@pytest.fixture(scope="module")
def jr_doc():
    pytest.importorskip("yaml")
    from coaria.machine_io.files import CONFIG_DIR, _read_yaml
    return _read_yaml(CONFIG_DIR / "profiles" / "wl_joint_rate_example.yaml")


def test_joint_rate_needs_exactly_the_default_actuator(jr_doc):
    """Review fix: per-channel actuators were silently ignored (identity spec)."""
    servo = {"type": "servo_rate", "kp": 5.0, "deadtime_s": 0.5}
    for acts in ({"boom_rate": servo}, {"default": servo, "boom_rate": servo}, {}):
        with pytest.raises(ValueError, match="exactly one actuator, named 'default'"):
            profile_from_mapping(_mut(jr_doc, _set(["actuators"], acts)), env={})
    p = profile_from_mapping(jr_doc, env={})
    assert [n for n, _ in p.actuators] == ["default"]


def test_geometry_articulation_limit(ecu_doc):
    import math

    from coaria.machine_io.controllers import make_controller
    d = _mut(ecu_doc, _set(["geometry"], {"rear_axle_to_hinge_m": 1.5,
                                          "hinge_to_front_axle_m": 1.5,
                                          "articulation_limit_deg": 30}))
    p = profile_from_mapping(d, env={})
    enc = make_controller(p)
    assert enc.g.articulation_limit_rad == pytest.approx(math.radians(30))
    p0 = profile_from_mapping(ecu_doc, env={})
    assert make_controller(p0).g.articulation_limit_rad == pytest.approx(math.radians(40))


def test_cad_wl_profile_geometry_from_the_model(ecu_doc):
    """cad_wl_canonical: geometry from the cad_wl URDF (assets/models); a profile limit with
    from_model cad_wl only narrows the export's 40 deg stop."""
    import math

    from coaria.machine_io.controllers import make_controller
    from coaria.machine_io.files import load_bound
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_wl"].available():
        pytest.skip("assets/models/wheel_loader_description not present")
    p, s = load_bound("cad_wl_canonical")
    g = make_controller(p).g
    assert s.full_id == "cad_wl_basic/0.1"
    assert (g.rear_axle_to_hinge_m, g.hinge_to_front_axle_m) == pytest.approx((1.65, 1.65))
    assert g.articulation_limit_rad == pytest.approx(math.radians(40))
    for lim, want in ((30, 30), (50, 40)):
        d = _mut(ecu_doc, _set(["geometry"], {"from_model": "cad_wl",
                                              "articulation_limit_deg": lim}))
        enc = make_controller(profile_from_mapping(d, env={}))
        assert enc.g.articulation_limit_rad == pytest.approx(math.radians(want))
        assert enc.g.rear_axle_to_hinge_m == pytest.approx(1.65)
