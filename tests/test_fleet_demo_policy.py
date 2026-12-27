"""The loading demo from outside the scene: the drivers of the trucks and the dispatch between the
machines (`policies.truck_route`, `policies.fleet_demo`). No Genesis."""
from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

pytest.importorskip("numpy")

from coaria.policies.fleet_demo import FleetDirector
from coaria.policies.truck_route import RouteDriver, TruckRoute, wheel_command

DT = 0.05


def _follow(driver, pose, t, seconds, until=None, wall=None):
    """A truck that does exactly what the driver says (`wall`: it does not get past this x)."""
    x, y, yaw = pose
    speeds = []
    for _ in range(round(seconds / DT)):
        v, w = driver.drive(x, y, yaw, DT, t)
        speeds.append(v)
        yaw += w * DT
        x, y = x + v * math.cos(yaw) * DT, y + v * math.sin(yaw) * DT
        if wall is not None:
            x = min(x, wall)
        t += DT
        if driver.phase == until:
            break
    return (x, y, yaw), t, speeds


@pytest.mark.parametrize("reverse_in", [False, True])
@pytest.mark.parametrize("yaw", [0.0, math.pi, 0.7])
def test_a_truck_drives_in_waits_and_leaves(yaw, reverse_in):
    r = TruckRoute((3.0, -4.0), yaw, approach=15.0, leave=12.0, reverse_in=reverse_in)
    d = RouteDriver(r)
    x, y, a = r.start()
    s, lat, dyaw = r.coords(x, y, a)
    assert s == pytest.approx(15.0 if reverse_in else -15.0)
    assert (lat, dyaw) == (pytest.approx(0.0, abs=1e-9), 0.0)
    d.depart(0.0)  # not there yet
    assert d.phase == "approach" and not d.parked
    # it starts beside its line and turned away from it
    pose, t, v = _follow(d, (x - 0.3 * math.sin(a), y + 0.3 * math.cos(a), a + 0.05), 0.0, 60.0,
                         "parked")
    s, lat, dyaw = r.coords(*pose)
    assert d.parked and abs(s) < 0.1 and abs(lat) < 0.05 and abs(dyaw) < 0.05
    assert (max(v) == 0.0) if reverse_in else (min(v) >= 0.0)
    assert max(abs(a) for a in v) <= r.max_speed
    pose, t, v = _follow(d, pose, t, 2.0)
    assert d.parked and set(v) == {0.0}
    d.depart(t)
    pose, t, v = _follow(d, pose, t, 60.0, "gone")
    assert r.coords(*pose)[0] == pytest.approx(12.0, abs=0.3) and min(v) >= 0.0
    assert [p for _, p in d.log] == ["parked", "leave", "gone"] and d.v_cmd == 0.0
    d.reset()
    assert (d.phase, d.log, d.v_cmd) == ("approach", [], 0.0)


def test_a_blocked_truck_gives_up():
    d = RouteDriver(TruckRoute((0.0, 0.0), 0.0, approach=0.0, leave=20.0))
    pose, t, _ = _follow(d, (0.0, 0.0, 0.0), 0.0, 1.0, "parked")
    d.depart(t)
    _, t1, _ = _follow(d, pose, t, 60.0, "gone", wall=5.0)
    assert [p for _, p in d.log] == ["parked", "leave", "gone", "blocked"]
    assert t1 - t < 5.0 + d.blocked_time


def test_wheel_speeds_of_a_truck():
    spec = SimpleNamespace(track=2.0, wheel_radius=0.5, axles_x=(3.0, 0.5, -0.8))
    c = wheel_command(spec, 1.0, 0.0)
    assert set(c.rates) == {f"wheel_{k}_{s}" for k in range(3) for s in ("left", "right")}
    assert set(c.rates.values()) == {2.0} and not c.hold
    c = wheel_command(spec, 0.0, 0.25)  # turns left
    assert c.rates["wheel_1_right"] == 0.5 and c.rates["wheel_1_left"] == -0.5


def test_the_director_sends_a_truck_off_after_the_last_load():
    acts = []
    exc = SimpleNamespace(phase="dig", act=lambda s: acts.append(("exc", s)) or "exc cmd")
    loader = SimpleNamespace(phase="dig", act=lambda o: acts.append(("wl", o)) or "wl cmd",
                             reset=lambda: acts.append("reset"))
    drivers = [RouteDriver(TruckRoute((0.0, y), 0.0, approach=0.0)) for y in (0.0, 9.0)]
    d = FleetDirector(exc, loader, drivers)
    d.dispatch(0.0)
    assert not exc.dump_ready and not loader.truck_ready
    states = [SimpleNamespace(x=0.0, y=y, yaw=0.0) for y in (0.0, 9.0)]
    assert d.drive(states, DT, 0.0) == [(0.0, 0.0)] * 2  # both are in place
    d.dispatch(1.0)
    assert exc.dump_ready and loader.truck_ready and d.events == []
    assert d.work("state", "obs") == ("exc cmd", "wl cmd")
    assert acts == [("exc", "state"), ("wl", "obs")]
    exc.phase = "done"
    d.dispatch(2.0)
    assert d.events == [(2.0, "truck_a leaves")]
    assert [x.phase for x in drivers] == ["leave", "parked"] and not d.finished()
    loader.phase = "park"
    d.dispatch(3.0)
    assert d.events[1] == (3.0, "truck_b leaves")
    for x in drivers:
        x.phase = "gone"
    assert d.finished()
    d.reset()  # a policy without a reset is left as it is
    assert d.events == [] and [x.phase for x in drivers] == ["approach"] * 2
    assert acts[-1] == "reset"
