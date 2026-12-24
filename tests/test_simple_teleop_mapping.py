"""Standard-message teleop sample, ROS-free part (coaria.adapters.ros2.samples.teleop_mapping):
the relay builds the same converter schema as the bridge, maps Twist / JointState onto it,
times inputs out and clamps to the range. No ROS, no Genesis."""
import math

import pytest

try:
    from coaria.adapters.ros2.samples.teleop_mapping import (
        DEFAULT_CONVERTERS,
        DEFAULT_NAMESPACES,
        MODELS,
        TeleopMixer,
        channel_map,
        machine_info,
        next_sequence,
        teleop_converter,
    )
    from coaria.robots.cad_models import CAD_MODELS
    MISSING = ""
except ImportError as e:  # numpy / trimesh missing (Core-only venv)
    MISSING = str(e)

pytestmark = pytest.mark.skipif(bool(MISSING), reason=f"machine descriptions: {MISSING}")


def _available(model):
    return model in CAD_MODELS and CAD_MODELS[model].available()


@pytest.fixture(params=["cad_wl", "cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck"])
def model(request):
    if not _available(request.param):
        pytest.skip(f"assets/models ({request.param}) absent")
    return request.param


def test_every_cad_machine_has_a_converter_and_namespace():
    assert set(MODELS) == set(DEFAULT_CONVERTERS) == set(DEFAULT_NAMESPACES)
    assert set(MODELS) == {"cad_wl", "cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck"}


def test_machine_info_matches_the_site_backend_schema(model):
    """The relay's joint schema is the one the backend builds (same source functions)."""
    info = machine_info(model)
    if model == "cad_wl":
        assert info.work_joints == ("articulation_joint", "boom_joint", "bucket_joint")
        assert len(info.wheel_joints) == 4
    else:
        from coaria.backends.site_joint import site_joint_schema
        assert info.joint_schema == site_joint_schema(model)
        assert set(info.wheel_sides) == {"left", "right"} and info.track > 0
    assert info.joint_schema.id == f"{model}_joints/0.1"


def test_channel_map_per_machine(model):
    conv, info = teleop_converter(model)
    cm = channel_map(conv.schema, info)
    assert cm.linear == "vehicle_speed"
    if model == "cad_wl":
        assert conv.schema.id == "sample_wl_drive/0.1"
        assert cm.angular == "articulation_rate"
        assert cm.joints["boom_joint"] == "boom_rate"
        assert cm.joints["bucket_joint"] == "bucket_rate"
        assert cm.joints["articulation_joint"] == "articulation_rate"
    else:
        assert conv.schema.id == "sample_skid_drive/0.1"
        assert cm.angular == "yaw_rate"
        for j in info.work_joints:
            assert cm.joints[j] == f"{j}_rate"
        if model == "cad_truck":
            assert info.work_joints == ("bed_joint",)
    # channel names are accepted as they are
    for c in conv.schema.inputs:
        assert cm.joints[c.name] == c.name


def test_identity_converter_takes_joint_names_and_no_twist():
    if not _available("cad_truck"):
        pytest.skip("assets/models (cad_truck) absent")
    conv, info = teleop_converter("cad_truck", "identity")
    cm = channel_map(conv.schema, info)
    assert cm.linear is None and cm.angular is None
    assert cm.joints["wheel_0_left"] == "wheel_0_left" and cm.joints["bed_joint"] == "bed_joint"
    mx = TeleopMixer(conv.schema, cm)
    upd = mx.on_twist(1.0, 0.0, 0.0)
    assert upd.unknown == ("linear.x",) and not upd.channels


def _skid(model="cad_backhoe"):
    if not _available(model):
        pytest.skip(f"assets/models ({model}) absent")
    conv, info = teleop_converter(model)
    return conv, info, TeleopMixer(conv.schema, channel_map(conv.schema, info), timeout_s=0.5)


def test_twist_and_joint_state_fill_the_command_and_convert():
    conv, info, mx = _skid()
    s = conv.schema
    assert mx.on_twist(0.4, 0.1, 10.0).channels == ("vehicle_speed", "yaw_rate")
    upd = mx.on_joint_state(["boom_joint", "nope"], [0.2, 1.0], 10.0)
    assert upd.channels == ("boom_joint_rate",) and upd.unknown == ("nope",)
    values, clamped = mx.values(10.1)
    assert not clamped
    named = s.named(values)
    assert named["vehicle_speed"] == 0.4 and named["yaw_rate"] == 0.1
    assert named["boom_joint_rate"] == 0.2 and named["swing_joint_rate"] == 0.0
    s.check_inputs(values)  # the bridge would accept it
    joint = conv.convert(values)
    info.joint_schema.check_inputs(joint)
    jn = info.joint_schema.named(joint)
    assert jn["boom_joint"] == 0.2
    r, g = info.wheel_radius, info.track
    assert math.isclose(jn["track_left"], (0.4 - 0.1 * g / 2) / r)
    assert math.isclose(jn["track_right"], (0.4 + 0.1 * g / 2) / r)


def test_each_channel_times_out_on_its_own():
    _, _, mx = _skid()
    mx.on_twist(0.4, 0.0, 0.0)
    mx.on_joint_state(["boom_joint"], [0.2], 0.3)
    assert set(mx.active(0.4)) == {"vehicle_speed", "yaw_rate", "boom_joint_rate"}
    v = mx.schema.named(mx.values(0.6)[0])  # twist 0.6 s old, joint 0.3 s old
    assert v["vehicle_speed"] == 0.0 and v["boom_joint_rate"] == 0.2
    assert mx.active(0.6) == ("boom_joint_rate",)
    v = mx.schema.named(mx.values(0.8)[0])
    assert all(x == 0.0 for x in v.values())
    assert mx.active(0.8) == ()
    assert mx.values(0.8)[0] == mx.schema.fallback_inputs()


def test_out_of_range_is_clamped_and_reported():
    conv, _, mx = _skid("cad_dozer")
    s = conv.schema
    hi = {c.name: c.hi for c in s.inputs}
    mx.on_twist(100.0, -100.0, 0.0)
    mx.on_joint_state(["blade_lift_joint"], [5.0], 0.0)
    values, clamped = mx.values(0.1)
    assert set(clamped) == {"vehicle_speed", "yaw_rate", "blade_lift_joint_rate"}
    n = s.named(values)
    assert n["vehicle_speed"] == hi["vehicle_speed"] and n["yaw_rate"] == -hi["yaw_rate"]
    assert n["blade_lift_joint_rate"] == hi["blade_lift_joint_rate"]
    s.check_inputs(values)  # clamped values are valid for the bridge


def test_invalid_inputs_are_ignored():
    _, _, mx = _skid()
    upd = mx.on_twist(math.nan, 0.1, 0.0)
    assert upd.invalid == ("linear.x",) and upd.channels == ("yaw_rate",)
    upd = mx.on_joint_state(["boom_joint"], [], 0.0)  # JointState without velocity
    assert upd.invalid == ("boom_joint",) and not upd.channels
    upd = mx.on_joint_state(["boom_joint"], [math.inf], 0.0)
    assert upd.invalid == ("boom_joint",)
    assert mx.schema.named(mx.values(0.1)[0])["boom_joint_rate"] == 0.0


def test_wheel_loader_twist_angular_is_the_articulation_rate():
    if not _available("cad_wl"):
        pytest.skip("assets/models (cad_wl) absent")
    conv, info = teleop_converter("cad_wl")
    mx = TeleopMixer(conv.schema, channel_map(conv.schema, info))
    mx.on_twist(1.0, 0.2, 0.0)
    mx.on_joint_state(["boom_joint", "bucket_rate"], [0.1, -0.3], 0.0)
    values, clamped = mx.values(0.1)
    assert not clamped
    joint = info.joint_schema.named(conv.convert(values))
    assert joint["articulation_joint"] == 0.2 and joint["boom_joint"] == 0.1
    assert joint["bucket_joint"] == -0.3
    for w in info.wheel_joints:
        assert math.isclose(joint[w], 1.0 / info.wheel_radius)


def test_sequence_stays_above_the_bridge():
    assert next_sequence(-1, -1) == 0
    assert next_sequence(5, 3) == 6
    assert next_sequence(-1, 41) == 42  # relay restarted while the bridge kept running


def test_timeout_must_be_positive():
    conv, info, _ = _skid()
    with pytest.raises(ValueError):
        TeleopMixer(conv.schema, channel_map(conv.schema, info), timeout_s=0.0)


def test_compose_keeps_the_sim_isolation():
    """docker/compose.ros2-simple-teleop.yaml: no network, SIM domain, public models only."""
    from pathlib import Path
    yaml = pytest.importorskip("yaml")
    path = Path(__file__).resolve().parents[1] / "docker" / "compose.ros2-simple-teleop.yaml"
    text = path.read_text(encoding="utf-8")
    c = yaml.safe_load(text)
    base = c["x-teleop"]
    assert "/workspace/assets:rw,mode=0755" in base["tmpfs"]
    assert "/workspace/configs/local:rw,mode=0755" in base["tmpfs"]
    assert any(v.endswith("/workspace/assets/models:ro") for v in base["volumes"])
    assert "ROS_DOMAIN_ID=42" in base["environment"]
    assert "wheel_loader" not in text and "PRIVATE" not in text
    s = c["services"]
    assert s["bridge"]["network_mode"] == "none" and s["test"]["network_mode"] == "none"
    for name in ("relay", "shell"):
        assert s[name]["network_mode"] == "service:bridge"
        assert s[name]["ipc"] == "service:bridge"
