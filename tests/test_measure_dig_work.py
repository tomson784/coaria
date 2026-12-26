"""Pure functions of scripts/measure_dig_work.py (no Genesis, no NumPy)."""
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import measure_dig_work as m


def test_stall_needs_a_demand_a_slow_machine_and_time():
    ref = [1.0] * 60
    assert not any(m.stall_ticks(ref, [0.5] * 60, 0.1))  # moves
    assert not any(m.stall_ticks([0.05] * 60, [0.0] * 60, 0.1))  # demand too small
    act = [1.0] * 10 + [0.05] * 19 + [1.0] * 11 + [0.05] * 20  # 0.19 s, then 0.2 s
    assert m.stall_ticks(ref, act, 0.1) == [False] * 40 + [True] * 20


def test_stall_counts_the_direction_of_the_demand():
    assert all(m.stall_ticks([-1.0] * 30, [0.5] * 30, 0.1))  # pushed the wrong way
    assert not any(m.stall_ticks([-1.0] * 30, [-0.5] * 30, 0.1))


def test_standing_slide_starts_again_after_every_demand():
    ref = [0.0, 0.0, 1.0, 1.0, 0.0, 0.0, 0.0]
    x = [0.0, 0.3, 5.0, 9.0, 10.0, 10.0, 10.0]
    y = [0.0, 0.4, 0.0, 0.0, 0.0, 0.2, 0.1]
    assert m.standing_slide(ref, x, y) == pytest.approx(0.5)
    assert m.standing_slide([1.0, 1.0], [0.0, 1.0], [0.0, 0.0]) == 0.0


def test_segments():
    assert m.segments("aabccc") == [(0, 2), (2, 3), (3, 6)]
    assert m.segments("a") == [(0, 1)]
    assert m.segments([]) == []


def test_mean_max_leaves_out_ticks_without_force():
    assert m.mean_max([0.0, 0.5, 2.0, 4.0]) == {"mean": 3.0, "max": 4.0, "ticks": 2}
    assert m.mean_max([0.0]) == {"mean": 0.0, "max": 0.0, "ticks": 0}


def _row(k, phase, cycle=0, **over):
    return {"t": k * m.DT, "phase": phase, "cycle": cycle, "x": 0.0, "y": 0.0, "pitch": 0.0,
            "roll": -0.1, "v": 1.0, "v_drive": 1.5, "v_ref": 2.0, "q": [0.0], "dq": [0.0],
            "dq_ref": [0.0], "tau": [-5.0], "at_limit": [False], "drive_limit": False,
            "cut_m3": 0.01, "pushed_m3": 0.0, "cut": 0.0, "passive": 0.0, "weight": 0.0,
            "total": 0.0, "payload": 0.0, "grains": None, "applied": 0.0, "clamp": False,
            "torque_read": True, **over}


JOINT = [{"name": "boom", "limit_Nm": 10.0, "lo": -1.0, "hi": 1.0}]


def test_summary_of_two_cycles():
    rows = [_row(0, "dig", payload=0.4, total=100.0, cut=100.0),
            _row(1, "swing_dump", payload=0.3, tau=[10.0], at_limit=[True]),
            _row(2, "dig", 1, payload=0.2, clamp=True, applied=50.0, drive_limit=True,
                 torque_read=False),
            _row(3, "done", 2, v_ref=-2.0, v=-1.0, v_drive=-1.5)]
    s = m.summarise(rows, JOINT)
    assert s["finished"] and s["ticks"] == 4
    assert [c["payload_max_m3"] for c in s["cycles"]] == [0.4, 0.2]
    assert [c["payload_carried_m3"] for c in s["cycles"]] == [0.3, None]
    assert s["cycles"][0]["cut_m3"] == pytest.approx(0.02)
    assert s["travel_m"] == pytest.approx({"demand": 0.08, "drive": 0.06, "base": 0.04})
    boom = s["joints"]["boom"]
    assert (boom["max_Nm"], boom["ticks_at_limit"], boom["stall_s"]) == (10.0, 1, 0.0)
    assert s["force_N"]["cut"] == {"mean": 100.0, "max": 100.0, "ticks": 1}
    assert (s["clamp_ticks"], s["drive_limit_ticks"], s["torque_unread_ticks"]) == (1, 1, 1)
    assert s["force_N"]["applied"] == {"mean": 50.0, "max": 50.0, "ticks": 1}
    assert s["roll_max_deg"] == pytest.approx(5.7296, abs=1e-3)
    assert [(p["cycle"], p["phase"]) for p in s["phases"]] == [
        (0, "dig"), (0, "swing_dump"), (1, "dig"), (2, "done")]
    assert [p["clamp_ticks"] for p in s["phases"]] == [0, 0, 1, 0]


def test_a_joint_at_its_stop_does_not_stall():
    held = [_row(k, "dig", dq_ref=[0.5], q=[0.5]) for k in range(30)]
    assert m.summarise(held, JOINT)["joints"]["boom"]["stall_s"] == pytest.approx(0.3)
    stop = [_row(k, "dig", dq_ref=[0.5], q=[0.99]) for k in range(30)]
    assert m.summarise(stop, JOINT)["joints"]["boom"]["stall_s"] == 0.0


def test_limits_come_from_the_running_counts():
    body = SimpleNamespace(sat_ticks=[3, 0], wheel_sat_ticks=1, ticks=5)
    rise = m.at_limit(body, "wheel_sat_ticks")
    body.sat_ticks, body.ticks = [3, 1], 6
    assert rise() == {"at_limit": [False, True], "drive_limit": False, "torque_read": True}
    body.wheel_sat_ticks = 2
    assert rise() == {"at_limit": [False, False], "drive_limit": True, "torque_read": False}
