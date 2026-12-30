"""The sample of docs/extending/actuator_models.md (examples/actuator_model) and the Python code
of the two guides on writing a model of your own, run as they are written."""
import re
from pathlib import Path

import pytest

from coaria.core.actuator_table import actuators_from_argument
from coaria.core.joint_response import (
    ActuatorConfig,
    CommandResponse,
    drive_channel,
    velocity_channel,
)

ROOT = Path(__file__).resolve().parents[1]
SAMPLE = ROOT / "examples" / "actuator_model"
FULL = {"boom_joint": 0.5, "arm_joint": 0.8, "swing_joint": 1.0, "bucket_joint": 1.0}
DOCS = ("docs/extending/{}.md", "docs/extending/{}.ja.md")


def response(**params):
    config = actuators_from_argument(str(SAMPLE / "shared_flow.toml"))
    if params:
        config = ActuatorConfig(config.model, config.channels, params)
    channels = [velocity_channel(n, n.removesuffix("_joint"), v) for n, v in FULL.items()]
    return CommandResponse(config, "excavator", {"joint": [*channels, drive_channel("track", 1.0)]})


def settle(r, command, ticks=300):
    for _ in range(ticks):
        out = r.step("joint", command, {}, {}, 0.01)
    return out


@pytest.mark.parametrize("joint", FULL)
def test_one_joint_alone_gets_its_full_speed(joint):
    assert settle(response(), {joint: -FULL[joint]})[joint] == pytest.approx(-FULL[joint])


def test_joints_moving_together_share_the_flow_and_the_travel_does_not():
    r = response()
    out = settle(r, {**FULL, "track": 1.0})
    # boom 1.0 + arm 0.8 + bucket 0.6 + swing 0.5 = 2.9 of 1.5
    assert {n: out[n] / v for n, v in FULL.items()} == pytest.approx(dict.fromkeys(FULL, 1.5 / 2.9))
    assert out["track"] == pytest.approx(1.0)
    # enough for these two: 0.6 + 0.5
    two = {n: FULL[n] for n in ("bucket_joint", "swing_joint")}
    out = settle(r, two)
    assert {n: out[n] for n in two} == pytest.approx(two)


def test_the_command_zero_gets_to_exactly_zero():
    r = response()
    settle(r, FULL)
    assert all(v == 0.0 for v in settle(r, {}).values())


@pytest.mark.parametrize("params", ({"flow": 0.0}, {"flow": 1.0, "pumps": 2}))
def test_wrong_values_are_refused(params):
    with pytest.raises(ValueError, match="flow"):
        settle(response(**params), FULL, 1)


def code_blocks(name):
    """The Python blocks of a guide without comments; English and Japanese have the same code."""
    pages = [re.findall(r"^```python\n(.*?)^```", (ROOT / d.format(name)).read_text("utf-8"),
                        re.MULTILINE | re.DOTALL) for d in DOCS]
    bare = [[re.sub(r" *#.*", "", b) for b in p] for p in pages]
    assert bare[0] == bare[1]
    return pages[0]


def test_the_code_of_the_actuator_guide(monkeypatch):
    step, check = code_blocks("actuator_models")
    source = re.sub(r" *#.*", "", (SAMPLE / "shared_flow.py").read_text("utf-8"))
    for line in re.sub(r" *#.*", "", step).splitlines():
        assert line.strip() in source
    monkeypatch.chdir(ROOT)
    space = {}
    exec(check, space)  # noqa: S102
    assert space["speed"] == pytest.approx(dict.fromkeys(("boom_joint", "arm_joint"), 0.5 * 1.5 / 1.8))


def test_the_resistance_of_the_terrain_guide():
    np = pytest.importorskip("numpy")
    from coaria.terrain.heightfield import (
        MATERIALS,
        BucketGeometry,
        BucketPose,
        HeightfieldTerrain,
    )
    from coaria.terrain.resistance import RESISTANCE_MODELS

    space = {}
    code = next(b for b in code_blocks("terrain_algorithms") if "class PressureResistance" in b)
    exec(code, space)  # noqa: S102
    assert "pressure" not in RESISTANCE_MODELS
    blade = BucketGeometry(((-0.1, -0.3), (0.05, -0.3), (0.05, 0.8), (-0.1, 0.8)),
                           edge_xz=(0.05, -0.3), lip_xz=(0.0, 0.8), width=2.0,
                           side_spill_cost=10.0, mode="push")
    runs = []
    for resistance in ("simple", space["PressureResistance"]()):
        t = HeightfieldTerrain(8.0, 8.0, 0.1, (-4.0, -4.0), MATERIALS["crushed_stone"],
                               resistance=resistance)
        t.height[:] = 0.3
        for k in range(100):
            pose = BucketPose(np.array([-2.0 + 0.01 * k, 0.0, 0.4]), np.eye(3),
                              np.array([1.0, 0.0, 0.0]))
            t.interact(blade, pose, 0.01)
        runs.append(t)
    parts = runs[1].last_resistance
    assert parts.push > 1000.0
    assert parts.cut[0] == pytest.approx(-parts.push, rel=0.01)
    assert parts.against(np.array([1.0, 0.0, 0.0])) == pytest.approx([-parts.push, 0.0, 0.0])
    assert np.array_equal(runs[0].height, runs[1].height)  # a resistance changes forces only
