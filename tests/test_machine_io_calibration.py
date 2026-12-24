"""RAW <-> canonical through the shipped calibrations."""
import pytest

pytest.importorskip("yaml")

from coaria.core.machine_io import ProfileKind
from coaria.machine_io.calibration import canonical_to_raw, raw_to_canonical
from coaria.machine_io.files import find_profile, load_profile

CALIBRATED = ["wl_ecu_example", "wl_cab_lever_example"]


def _p(name):
    return load_profile(find_profile(name), env={})


@pytest.mark.parametrize("name", CALIBRATED)
def test_round_trip_within_one_resolution_step(name):
    p = _p(name)
    res = dict(p.controller.resolution)
    S = p.canonical
    for c in p.calibration:
        if c.curve is None:
            continue
        spec = S.inputs[S.input_index(c.maps_to)]
        lo, hi = c.curve.frac_range
        flats = {f0 for (_, f0), (_, f1) in zip(c.curve.points, c.curve.points[1:]) if f0 == f1}
        for k in range(101):
            v = lo + (hi - lo) * k / 100
            canon = list(p.canonical.neutral_inputs())
            for n, val in p.constants:
                canon[S.input_index(n)] = val
            canon[S.input_index(c.maps_to)] = v
            raw, sat = canonical_to_raw(p, canon)
            back = raw_to_canonical(p, raw)[S.input_index(c.maps_to)]
            if v in flats:
                assert back == v
                continue
            # one resolution step in raw, expressed as the steepest slope of the curve
            q = res.get(c.channel, 0.0)
            slope = max(abs(f1 - f0) / (r1 - r0) for (r0, f0), (r1, f1)
                        in zip(c.curve.points, c.curve.points[1:]))
            assert abs(back - v) <= q * slope + 1e-9, (c.channel, v, back)
            assert spec.lo <= back <= spec.hi
            assert not sat


@pytest.mark.parametrize("name", CALIBRATED)
def test_neutral_canonical_maps_to_dead_band_midpoint(name):
    p = _p(name)
    S = p.canonical
    canon = list(S.neutral_inputs())
    for n, val in p.constants:
        canon[S.input_index(n)] = val
    raw, _ = canonical_to_raw(p, canon)
    back = raw_to_canonical(p, raw)
    assert back == tuple(canon)
    if name == "wl_ecu_example":
        assert raw[p.raw.input_index("steer_valve")] == 50.0
        assert raw[p.raw.input_index("boom_valve")] == 50.0
    else:
        assert raw[p.raw.input_index("steer_lever")] == 0.0
        assert raw[p.raw.input_index("accel_pedal")] == 1.0  # midpoint of the 0..2 deg dead band


@pytest.mark.parametrize("name", CALIBRATED)
def test_raw_fallback_gives_brake_and_neutral(name):
    p = _p(name)
    c = p.canonical.named(raw_to_canonical(p, p.raw.fallback_inputs()))
    assert c["service_brake"] == 1.0
    assert c["direction"] == 0.0
    assert c["accelerator"] == 0.0
    assert c["steering"] == c["boom_lever"] == c["bucket_lever"] == 0.0


def test_saturation_reported():
    p = _p("wl_ecu_example")
    from dataclasses import replace

    from coaria.core.machine_io import ControllerSpec
    enc = p.controller
    narrow = replace(p, controller=ControllerSpec(enc.type, enc.tracker, enc.feedback,
                                                  (("steer_valve", 37.5, 62.5),),
                                                  enc.resolution, enc.params))
    canon = list(p.canonical.fallback_inputs())
    canon[p.canonical.input_index("steering")] = 1.0
    raw, sat = canonical_to_raw(narrow, canon)
    assert raw[p.raw.input_index("steer_valve")] == 62.5
    assert sat == ("steer_valve",)


def test_discrete_tables():
    p = _p("wl_ecu_example")
    for d in (-1.0, 0.0, 1.0):
        canon = list(p.canonical.fallback_inputs())
        canon[p.canonical.input_index("direction")] = d
        raw, _ = canonical_to_raw(p, canon)
        assert raw[p.raw.input_index("fnr")] == d
        assert raw_to_canonical(p, raw)[p.canonical.input_index("direction")] == d


def test_resolution_quantises():
    p = _p("wl_ecu_example")
    canon = list(p.canonical.fallback_inputs())
    canon[p.canonical.input_index("accelerator")] = 0.3333
    raw, _ = canonical_to_raw(p, canon)
    v = raw[p.raw.input_index("accel_pedal_pct")]
    assert v == pytest.approx(33.2)  # 100 * 0.3333 = 33.33 % -> 0.4 % steps (J1939 SPN 91)


def test_joint_rate_has_no_calibration():
    p = _p("wl_joint_rate_example")
    assert p.kind == ProfileKind.JOINT_RATE
    with pytest.raises(ValueError, match="no calibration"):
        canonical_to_raw(p, p.canonical.neutral_inputs())


def test_canonical_identity():
    p = _p("cad_wl_canonical")
    v = (0.3, 0.1, 0.0, 1.0, -0.2, 0.5, 0.0)
    assert raw_to_canonical(p, v) == v
    assert canonical_to_raw(p, v) == (v, ())


def test_encoder_limits_is_the_old_name_of_controller_limits():
    """Contract 0.4.0: calibration.encoder_limits still resolves, with a DeprecationWarning."""
    from coaria.machine_io import calibration
    p = load_profile(find_profile("wl_ecu_example"))
    with pytest.warns(DeprecationWarning, match="controller_limits"):
        old = calibration.encoder_limits
    assert old is calibration.controller_limits
    assert old(p) == calibration.controller_limits(p)
