"""Phase timeouts of the demo policies: a machine that cannot reach a phase's
target moves on after `phase_timeout` instead of hanging; dispatch waits are not cut short."""
import math
from dataclasses import replace

import pytest

pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.core.contracts import ClockDomain, Observation, RobotState, Stamp
from coaria.policies.site_scripts import (
    DozerPushPolicy,
    DozerScenario,
    DumpTruckLoadPolicy,
    DumpTruckScenario,
    ExcavatorDigPolicy,
    ExcavatorScenario,
)
from coaria.policies.truck_loading import LoaderGeometry, LoadingParams, TruckLoadingPolicy
from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy
from coaria.robots.clearance import TruckSite
from coaria.robots.dump_truck import TRUCKS
from coaria.robots.site_commands import SiteState
from coaria.robots.site_machines import site_machine

PERIOD = 50_000_000  # 20 Hz


def _obs(k: int, state: RobotState) -> Observation:
    return Observation(Stamp(k * PERIOD, ClockDomain.SIM, 1), state)


def _run(pol, state: RobotState, seconds: float) -> None:
    for k in range(int(seconds * 20) + 1):
        pol.act(_obs(k, state))


def test_dig_policy_moves_on_after_the_timeout_and_records_it():
    # joints that never move: "prepare" waits for the dig pose forever without the timeout
    pol = WheelLoaderDigPolicy(PERIOD, DigParams(phase_timeout=5.0))
    _run(pol, RobotState(), 5.5)
    assert pol.phase == "approach"
    assert [ph for _, ph in pol.timeouts] == ["prepare"]
    hang = WheelLoaderDigPolicy(PERIOD, DigParams(phase_timeout=None))
    _run(hang, RobotState(), 60.0)
    assert hang.phase == "prepare" and hang.timeouts == []


def test_default_dig_timeout_is_far_above_todays_phases():
    # 30 s against at most 6 s per phase in the cad_wl dig
    assert DigParams().phase_timeout == 30.0
    pol = WheelLoaderDigPolicy(PERIOD)
    _run(pol, RobotState(), 29.9)
    assert pol.phase == "prepare" and pol.timeouts == []


def _geom() -> LoaderGeometry:
    return LoaderGeometry(0.0, 1.65, 1.65, 0.8, 2.8, 3.0, 3.0)


def test_truck_loading_waits_for_the_truck_without_timing_out():
    p = LoadingParams(phase_timeout=5.0)
    pol = TruckLoadingPolicy(PERIOD, _geom(), p)
    pol.phase = "to_truck"
    pol.goal = pol.dump_goal(0)
    (gx, gy), th = pol.goal
    pol.x, pol.y, pol.th = gx - 4.0 * math.cos(th), gy - 4.0 * math.sin(th), th  # 4 m short
    pol.truck_ready = False
    s = RobotState(boom_angle=p.dump_boom)
    _run(pol, s, 20.0)
    assert pol.phase == "to_truck" and pol.timeouts == []  # only waiting for the truck
    pol.truck_ready = True
    for k in range(401, 401 + 20 * 6):  # standing still (no speed): the timeout ends the leg
        pol.act(_obs(k, s))
    assert pol.phase == "dump" and [ph for _, ph in pol.timeouts] == ["to_truck"]


def _state(t: float, **joints) -> SiteState:
    return SiteState(t, 0.0, 0.0, 0.0, 0.0, joints)


def test_site_policies_time_out_stuck_phases():
    dz = DozerPushPolicy(site_machine("cad_dozer"))
    dz.phase_timeout = 10.0
    for k in range(20 * 11):  # the blade never reaches its target
        dz.act(_state(k / 20, lift=-0.3))
    assert dz.phase == "push" and dz.timeouts and dz.timeouts[0][0] == "lower"
    cr = DumpTruckLoadPolicy(site_machine("cad_truck"), DumpTruckScenario(load_x=5.0, dump_x=20.0))
    cr.phase_timeout = 10.0
    for k in range(20 * 11):  # never moves: approach would wait forever
        cr.act(_state(k / 20, vessel=0.0))
    assert cr.phase == "load" and cr.timeouts[0][0] == "approach"


@pytest.mark.parametrize("make", [
    lambda: ExcavatorDigPolicy(site_machine("cad_backhoe"), ExcavatorScenario(
        truck=TruckSite(TRUCKS["cad_truck"], (0.3, 3.55, math.pi))), cycles=1),
    lambda: DozerPushPolicy(site_machine("cad_dozer"), DozerScenario(stall_retry=True)),
    lambda: DumpTruckLoadPolicy(site_machine("cad_truck"), DumpTruckScenario(5.0, 20.0))],
    ids=["excavator", "dozer", "truck"])
def test_a_reset_site_policy_repeats_its_commands(make):
    def run(pol):
        # a machine that slides and never gets anywhere: every phase runs into its timeout
        out = []
        for k in range(400):
            s = _state(0.5 * k, swing=0.0, boom=0.1, arm=0.0, bucket=0.0, lift=0.2, vessel=0.0)
            s = replace(s, x=0.001 * k)
            out.append((pol.phase, pol.act(s)))
        return out, pol.log, pol.timeouts
    pol = make()
    first = run(pol)
    assert len(first[1]) > 3 and first[2]
    pol.dump_ready = False
    pol.reset()
    assert (pol.phase, pol.log, pol.timeouts) == ("start", [], [])
    assert run(pol) == first == run(make())


def test_old_dump_truck_policy_names_still_import():
    """Contract 0.4.0: Carrier* are deprecated aliases of DumpTruck*."""
    import coaria.policies.site_scripts as ss
    with pytest.warns(DeprecationWarning, match="CarrierLoadPolicy"):
        assert ss.CarrierLoadPolicy is DumpTruckLoadPolicy
    with pytest.warns(DeprecationWarning, match="CarrierScenario"):
        from coaria.policies.site_scripts import CarrierScenario
    assert CarrierScenario is DumpTruckScenario
    assert site_machine("cad_truck").kind == "dump_truck"
    with pytest.warns(DeprecationWarning, match="carrier"):
        assert replace(site_machine("cad_truck"), kind="carrier").kind == "dump_truck"


def test_policy_params_keep_the_timeout_through_replace():
    assert replace(LoadingParams(), yaw_rate_scale=1.0).phase_timeout == 30.0
