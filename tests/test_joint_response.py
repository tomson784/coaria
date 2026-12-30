"""Response of a machine to its commands (coaria.core.joint_response): settings, the per-joint
model and `CommandResponse`. Standard library only."""
import math
import re
from pathlib import Path

import pytest

from coaria.core.actuator_table import (
    actuators_from_argument,
    actuators_from_table,
    actuators_table,
)
from coaria.core.joint_response import (
    ActuatorConfig,
    CommandResponse,
    PerJointResponse,
    ResponseChannel,
    actuator_config,
    drive_channel,
    torque_channel,
    velocity_channel,
)
from coaria.core.machine_io import ActuatorSpec

TICK = 10_000_000
DT = 0.01
LAG = ActuatorSpec("deadtime_lag", deadtime_s=0.05, tau_s=0.1)
BOOM = velocity_channel("boom_joint", "boom", 0.4)
ANGLE = ResponseChannel("steer_joint", "steer", "position", -0.7, 0.7)
TORQUE = torque_channel("gate_joint", "gate")
SPEED = velocity_channel("speed", "travel", 3.0)


def response(spec=LAG, channels=(BOOM, ANGLE, TORQUE, SPEED), key="default"):
    return CommandResponse(ActuatorConfig("per_joint", {key: spec}), "m", {"joint": channels})


def step(r, u, q=None, hold=False, dt=DT, form="joint"):
    return r.step(form, u, q or {}, {"speed": 0.0}, dt, hold)


@pytest.mark.parametrize("hz", [100, 1000])
def test_step_response_is_dead_time_then_first_order(hz):
    """The closed form, at the rate of the machines and at that of a legged robot."""
    r, dt = response(), 1.0 / hz
    n = round(0.05 * hz)
    for k in range(1, hz // 2):
        y = step(r, {"boom_joint": 0.3}, dt=dt)["boom_joint"]
        want = 0.0 if k <= n else 0.3 * (1.0 - math.exp(-(k - n) * dt / 0.1))
        assert y == pytest.approx(want, abs=1e-12)


def test_a_stopped_joint_gets_exactly_zero():
    r = response()
    for _ in range(100):
        step(r, {"boom_joint": 0.4, "speed": 3.0})
    ys = [step(r, {}) for _ in range(100)]
    for name, limit in (("boom_joint", 0.4), ("speed", 3.0)):
        y = [u[name] for u in ys]
        k = y.index(0.0)
        assert set(y[k:]) == {0.0}
        assert k <= 5 + math.ceil(math.log(1000) * 0.1 / DT)  # dead time + down to 0.1 %
        # the way of the joint until it stands: speed x (dead time + time constant)
        assert sum(y) * DT == pytest.approx(limit * 0.15, rel=0.04)


def test_a_position_target_is_followed_without_overshoot():
    r = response()
    q = {"steer_joint": 0.2}  # goes on from the joint, not from 0
    y = [step(r, {"steer_joint": 0.5}, q)["steer_joint"] for _ in range(200)]
    assert y[:5] == [None] * 5  # held by the machine for the dead time
    y = y[5:]
    assert 0.2 < y[0] < 0.25 and y == sorted(y) and max(y) <= 0.5
    assert y[-1] == pytest.approx(0.5, abs=1e-6)


def test_commands_stay_in_the_range_of_the_channel():
    r = response(ActuatorSpec("identity"))
    u = step(r, {"boom_joint": 9.0, "steer_joint": -9.0, "gate_joint": 9e9, "speed": -9.0})
    assert u == {"boom_joint": 0.4, "steer_joint": -0.7, "gate_joint": 9e9, "speed": -3.0}


def test_hold_lets_velocities_run_out_and_restarts_the_others():
    r = response()
    q = {"steer_joint": 0.1}
    for _ in range(100):
        step(r, {"boom_joint": 0.4, "steer_joint": 0.5, "gate_joint": 100.0}, q)
    q = {"steer_joint": 0.3}
    u = step(r, {}, q, hold=True)
    assert u["boom_joint"] == pytest.approx(0.4, rel=1e-3)  # still in the dead time
    assert u["steer_joint"] is None and u["gate_joint"] is None  # held at once
    # held on for the dead time of the next command, then from the angle and with its torque
    for k in range(5):
        u = step(r, {"steer_joint": 0.5, "gate_joint": 100.0 + 50.0 * (k > 0)}, q)
        assert u["steer_joint"] is None and u["gate_joint"] is None
    u = step(r, {"steer_joint": 0.5, "gate_joint": 150.0}, q)
    assert 0.3 < u["steer_joint"] < 0.35 and u["gate_joint"] == pytest.approx(100.0)
    u = step(r, {"steer_joint": 0.5, "gate_joint": 150.0}, q)
    assert 100.0 < u["gate_joint"] < 110.0


def test_drive_speeds_are_the_machine_s_to_limit():
    r = CommandResponse(ActuatorConfig("per_joint", {"travel": LAG}), "m",
                        {"joint": (drive_channel("wheel", 2.0),)})
    y = [step(r, {"wheel": 5.0})["wheel"] for _ in range(300)]
    assert y[-1] == pytest.approx(5.0)
    assert [step(r, {})["wheel"] for _ in range(300)][-1] == 0.0


def test_missing_channels_are_zero():
    r = response(ActuatorSpec("identity"))
    assert step(r, {}, {"steer_joint": 0.2})["steer_joint"] == 0.0


def test_rate_limit_of_a_velocity():
    r = response(ActuatorSpec("deadtime_lag", rate_limit_per_s=1.0), key="boom")
    y = [step(r, {"boom_joint": 0.4})["boom_joint"] for _ in range(50)]
    assert y[:3] == pytest.approx([0.01, 0.02, 0.03]) and y[-1] == pytest.approx(0.4)
    y = [step(r, {})["boom_joint"] for _ in range(50)]
    assert y[-1] == 0.0


def test_default_rate_limit_leaves_positions_and_travel_alone():
    r = response(ActuatorSpec("deadtime_lag", rate_limit_per_s=0.5))
    u = step(r, {"boom_joint": 0.4, "steer_joint": 0.5, "speed": 3.0})
    assert u["boom_joint"] == pytest.approx(0.005)
    assert u["steer_joint"] == 0.5 and u["speed"] == 3.0


def test_name_goes_before_role_before_default():
    c = ActuatorConfig("per_joint", {
        "boom_joint": ActuatorSpec("deadtime", deadtime_s=0.01),
        "boom": ActuatorSpec("deadtime", deadtime_s=0.02),
        "default": ActuatorSpec("deadtime", deadtime_s=0.03)})
    assert c.spec(BOOM).deadtime_s == 0.01
    assert c.spec(velocity_channel("other", "boom", 1.0)).deadtime_s == 0.02
    assert c.spec(SPEED).deadtime_s == 0.03
    assert ActuatorConfig("per_joint").spec(BOOM).type == "identity"


def test_clear_and_a_new_form_start_at_rest():
    config = ActuatorConfig("per_joint", {"default": LAG})
    r = CommandResponse(config, "m", {"joint": (BOOM,), "drive": (BOOM, SPEED)})
    fresh = [step(r, {"boom_joint": 0.4}) for _ in range(20)]
    r.clear()
    assert [step(r, {"boom_joint": 0.4}) for _ in range(20)] == fresh
    assert step(r, {"boom_joint": 0.4}, form="drive")["boom_joint"] == 0.0


@pytest.mark.parametrize(("kw", "msg"), [
    ({"model": "nope"}, "unknown actuator model"),
    ({"model": "none", "channels": {"default": LAG}}, "the model is 'none'"),
    ({"model": "per_joint", "params": {"a": 1}}, "takes no params"),
    ({"model": "per_joint", "channels": {"boom": ActuatorSpec("servo_rate")}}, "machine I/O"),
    ({"model": "per_joint", "channels": {"boom": ActuatorSpec("deadtime", deadtime_s=math.inf)}},
     "finite"),
])
def test_settings_that_are_refused(kw, msg):
    with pytest.raises(ValueError, match=msg):
        ActuatorConfig(**kw)


def test_settings_that_the_machine_refuses():
    with pytest.raises(ValueError, match=r"no channel 'bom'.*boom"):
        response(key="bom")
    limited = ActuatorSpec("deadtime_lag", rate_limit_per_s=1.0)
    for key in ("travel", "speed", "steer"):
        with pytest.raises(ValueError, match="rate_limit_per_s"):
            response(limited, key=key)


def test_actuator_config_takes_a_name_or_nothing():
    assert actuator_config(None) == ActuatorConfig() and actuator_config("none").model == "none"
    c = ActuatorConfig("per_joint")
    assert actuator_config(c) is c and actuator_config("per_joint") == c
    with pytest.raises(TypeError):
        actuator_config({"model": "per_joint"})


OWN = '''
from coaria.core.joint_response import JointResponse, PerJointResponse

class SharedPump(JointResponse):
    """All velocities together get at most `flow`."""
    def reset(self, position):
        self.seen = []
    def step(self, command, position, velocity, hold):
        self.seen.append((tuple(position), tuple(velocity), hold))
        k = min(1.0, self.config.params["flow"] / max(sum(map(abs, command)), 1e-9))
        return [k * x for x in command]

class Short(SharedPump):
    def step(self, *a):
        return []

class Holds(SharedPump):
    def step(self, *a):
        return [None, None]

class Late(PerJointResponse):
    def __init__(self, *a):
        super().__init__(*a)
        self.flow = self.config.params['flow']
    def reset(self, position):
        assert self.flow
        super().reset(position)

class Abstract(JointResponse):
    def reset(self, position):
        pass

class NoModel:
    pass
'''


def test_own_class_from_a_file(tmp_path):
    f = Path(tmp_path) / "own.py"
    f.write_text(OWN)
    arm = velocity_channel("arm_joint", "arm", 0.5)

    def make(cls):
        return CommandResponse(ActuatorConfig(f"{f}:{cls}", params={"flow": 0.3}), "m",
                               {"joint": (BOOM, arm)})
    r = make("SharedPump")
    u = step(r, {"boom_joint": 0.2, "arm_joint": 0.4}, {"boom_joint": 1.0})
    assert u == pytest.approx({"boom_joint": 0.1, "arm_joint": 0.2})
    step(r, {}, {"boom_joint": 1.02}, hold=True)
    q, dq, hold = r._model.seen[1]
    assert q == (1.02, 0.0) and dq == pytest.approx((2.0, 0.0)) and hold
    with pytest.raises(ValueError, match="2 finite values"):
        step(make("Short"), {})
    with pytest.raises(ValueError, match="torque channels only"):
        step(make("Holds"), {})
    assert step(make("Late"), {"boom_joint": 0.1})["boom_joint"] == 0.1  # a class of per_joint
    with pytest.raises(ValueError, match="needs the methods step"):
        make("Abstract")
    with pytest.raises(ValueError, match="JointResponse"):
        make("NoModel")
    with pytest.raises(ValueError, match="Missing"):
        make("Missing")
    with pytest.raises(ValueError, match="not found"):
        CommandResponse(ActuatorConfig(f"{tmp_path}/no.py:A"), "m", {"joint": (BOOM,)})


def test_a_model_that_fails_names_the_machine(tmp_path):
    f = Path(tmp_path) / "own.py"
    f.write_text(OWN)
    r = CommandResponse(ActuatorConfig(f"{f}:Late", params={"flw": 1}), "m", {"joint": (BOOM,)})
    with pytest.raises(ValueError, match=r"m: actuator model .*KeyError"):
        step(r, {})


def test_the_model_can_be_used_on_its_own():
    m = PerJointResponse((BOOM,), TICK, ActuatorConfig("per_joint", {"default": LAG}))
    assert m.step([0.4], [0.0], [0.0], False) == [0.0]


# -------------------------------------------------------------------- tables and arguments
def test_table_round_trip(tmp_path):
    t = {"model": "per_joint",
         "channels": {"default": {"deadtime_s": 0.1, "tau_s": 0.2}, "arm": {"deadtime_s": 0.3},
                      "boom": {}, "swing": {"rate_limit_per_s": 2.0}}}
    c = actuators_from_table(t)
    assert [s.type for s in c.channels.values()] == ["deadtime_lag", "deadtime", "identity",
                                                     "deadtime_lag"]
    assert actuators_table(c) == t
    assert actuators_from_table({"channels": {}}).model == "per_joint"  # model omitted
    for none in ("none", {"model": "none"}):
        assert actuators_from_table(none) == ActuatorConfig()
    assert actuators_table(ActuatorConfig()) == {"model": "none"}
    own = actuators_from_table({"model": "own.py:A", "params": {"flow": [1, 2.5]}}, base=tmp_path)
    assert own.model == f"{tmp_path / 'own.py'}:A"  # relative to the folder of the file
    assert actuators_from_table(actuators_table(own)) == own
    assert actuators_from_table("a.b:C", base=tmp_path).model == "a.b:C"


@pytest.mark.parametrize("table, message", [
    (3, "here must be a table"),
    ({"modle": "none"}, "here: unknown key 'modle'"),
    ({"model": 1}, "here.model must be a model name"),
    ("fast", "here: unknown actuator model 'fast'"),
    ({"channels": 1}, "here.channels must be a table"),
    ({"channels": {"boom": 0.1}}, "here.channels.boom must be a table"),
    ({"channels": {"boom": {"tau": 0.1}}}, "here.channels.boom: unknown key 'tau'"),
    ({"channels": {"boom": {"tau_s": "0.1"}}}, "here.channels.boom.tau_s must be a number"),
    ({"channels": {"boom": {"tau_s": True}}}, "here.channels.boom.tau_s must be a number"),
    ({"channels": {"boom": {"tau_s": -0.1}}}, "here.channels.boom.tau_s must be at least 0"),
    ({"channels": {"boom": {"rate_limit_per_s": 0}}}, "rate_limit_per_s must be above 0"),
    ({"model": "none", "channels": {"boom": {"tau_s": 0.1}}}, "the model is 'none'"),
    ({"params": {"a": 1}}, "takes no params"),
    ({"model": "a:B", "params": {"a": float("nan")}}, "here.params.a must be a string"),
])
def test_table_errors_name_the_key(table, message):
    with pytest.raises(ValueError, match=re.escape(message)):
        actuators_from_table(table, "here")


def test_argument(tmp_path):
    assert actuators_from_argument("none") == ActuatorConfig()
    assert actuators_table(actuators_from_argument("0.1, 0.2")) == {
        "model": "per_joint", "channels": {"default": {"deadtime_s": 0.1, "tau_s": 0.2}}}
    f = tmp_path / "lag.toml"
    f.write_text('model = "own.py:A"\n[channels]\nboom = { tau_s = 0.1 }\n')
    c = actuators_from_argument(str(f))
    assert c.model == f"{tmp_path / 'own.py'}:A" and c.channels["boom"].tau_s == 0.1
    f.write_text("[channels")
    for bad, message in ((str(f), "not a valid TOML file"), (str(tmp_path / "no.toml"),
                         "cannot read"), ("0.1", "DEADTIME,TAU"), ("1.2.3,1", "two numbers"),
                         ("per_joint", "DEADTIME,TAU")):
        with pytest.raises(ValueError, match=message):
            actuators_from_argument(bad)
