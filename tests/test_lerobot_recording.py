"""Recordings for a LeRobot dataset: what is stored, what is refused (no simulator, no LeRobot)."""
import importlib.util
import json
from dataclasses import replace
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")

from coaria.adapters.lerobot.recording import EpisodeRecorder, load_episode
from coaria.core.contracts import ClockDomain, Observation, RobotState, SensorFrame, Stamp
from coaria.core.joint_response import ActuatorConfig
from coaria.core.machine import (
    CommandState,
    MachineCommand,
    MachineFeedback,
    joint_rate_schema,
)

S = joint_rate_schema("m_joints", [("boom", 0.4)], [("wheel", 3.0)])
P = 50_000_000


def pair(k, *, age=0, values=None, epoch=0, cam=True):
    st = Stamp(k * P, ClockDomain.SIM, epoch)
    img = np.full((4, 6, 3), k, np.uint8)
    f = SensorFrame("camera_ego", Stamp(k * P - age, ClockDomain.SIM, epoch),
                    "camera_ego_optical", "rgb8", img.shape, "uint8", "cpu", img)
    fb = MachineFeedback(st, S.id, values or (0.1 * k, 0.2, 0.3), CommandState.ACTIVE)
    # RobotState holds simulator values: 99 must not reach the recording
    obs = Observation(st, RobotState(99.0), (f,) if cam else (), fb)
    return obs, MachineCommand(st, st.ns + P + 1, k, S.id, (0.01 * k, 1.0), S)


def recorder(tmp_path, **kw):
    return EpisodeRecorder(tmp_path / "e", S, machine="m", fps=20, task="dig", cameras=("ego",),
                           **{"actuators": ActuatorConfig(), **kw})


def test_round_trip(tmp_path):
    r = recorder(tmp_path, calibration={"ego": {"K": np.eye(3)}})
    for k in range(3):
        r.add(*pair(k))
    out = r.close(result={"payload_m3": 99.0})
    meta, cols, img = load_episode(out)
    assert meta["machine"] == "m" and meta["schema"] == "m_joints/0.1" and meta["steps"] == 3
    assert [c["name"] for c in meta["state"]] == ["boom_position", "boom_velocity",
                                                  "wheel_velocity"]
    assert [(c["name"], c["unit"]) for c in meta["action"]] == [("boom", "rad/s"),
                                                                ("wheel", "rad/s")]
    assert cols["state"][:, 0].tolist() == [0.0, 0.1, 0.2]
    assert cols["action"][2].tolist() == [0.02, 1.0]
    assert cols["stamp_ns"].tolist() == cols["ego_stamp_ns"].tolist() == [0, P, 2 * P]
    assert img["ego"].shape == (3, 4, 6, 3) and img["ego"][2].min() == 2
    assert meta["cameras"]["ego"]["calibration"]["K"][1] == [0.0, 1.0, 0.0]
    assert not any((v == 99.0).any() for v in cols.values())
    assert "99" not in json.dumps(meta)


@pytest.mark.parametrize("bad, match", [
    ({"age": P}, "older"), ({"cam": False}, "no image"), ({"epoch": 1}, "epoch"),
    ({"values": (float("nan"), 0.0, 0.0)}, "finite"), ({"k": 2}, "apart")])
def test_a_bad_step_is_refused_and_not_stored(tmp_path, bad, match):
    r = recorder(tmp_path)
    r.add(*pair(0))
    bad = dict(bad)
    with pytest.raises(ValueError, match=match):
        r.add(*pair(bad.pop("k", 1), **bad))
    r.add(*pair(1))
    _, cols, img = load_episode(r.close())
    assert len(cols["stamp_ns"]) == len(img["ego"]) == 2


def test_command_of_another_observation(tmp_path):
    r = recorder(tmp_path)
    with pytest.raises(ValueError, match="same stamp"):
        r.add(pair(0)[0], pair(1)[1])
    obs, cmd = pair(0)
    with pytest.raises(ValueError, match="m_joints"):
        r.add(replace(obs, machine=None), cmd)


def test_folder_must_be_empty_and_a_recording_has_steps(tmp_path):
    r = recorder(tmp_path)
    with pytest.raises(ValueError, match="no steps"):
        r.close()
    with pytest.raises(FileExistsError):
        recorder(tmp_path)


def test_features_and_rows_for_lerobot(tmp_path):
    p = Path(__file__).parents[1] / "scripts/lerobot_convert.py"
    spec = importlib.util.spec_from_file_location("lerobot_convert", p)
    conv = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(conv)
    r = recorder(tmp_path)
    r.add(*pair(0))
    ep = load_episode(r.close())
    f = conv.features(ep[0])
    assert f["observation.state"]["names"] == ["boom_position", "boom_velocity", "wheel_velocity"]
    # LeRobot takes a column with "image" in its name for pictures
    assert [k for k in f if "image" in k] == ["observation.images.ego"]
    row, = conv.rows(*ep)
    assert set(row) == {*f, "task"}
    assert all(row[k].shape == tuple(v["shape"]) for k, v in f.items())


def test_response_of_the_machine_is_recorded(tmp_path):
    from coaria.core.actuator_table import actuators_from_argument
    r = recorder(tmp_path, actuators=actuators_from_argument("0.1,0.2"))
    r.add(*pair(0))
    out = r.close()
    want = {"model": "per_joint", "channels": {"default": {"deadtime_s": 0.1, "tau_s": 0.2}}}
    assert load_episode(out)[0]["actuators"] == want
    meta = json.loads((out / "meta.json").read_text())
    del meta["actuators"]  # a recording without the entry
    (out / "meta.json").write_text(json.dumps(meta))
    assert load_episode(out)[0]["actuators"] == {"model": "none"}
