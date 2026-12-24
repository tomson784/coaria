"""Wheel loader articulation (steering) ANGLE limit: one shared +/-40 deg value for the Mock
backends, the TargetTracker, the truck-loading policy and the public cad_wl URDF."""
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")
pytest.importorskip("trimesh")

from coaria.backends.mock import MockBackend
from coaria.backends.mock_machine import JOINT_LIMITS, MockMachineBackend
from coaria.control import TargetTracker
from coaria.core.contracts import Action
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
from coaria.machines.wheel_loader import ARTICULATION_LIMIT_DEG, ARTICULATION_LIMIT_RAD
from coaria.policies.truck_loading import LoaderGeometry, LoadingParams, TruckLoadingPolicy

L = math.radians(40.0)
CMD = math.radians(45.0)  # beyond the limit
ROOT = Path(__file__).resolve().parents[1]


def test_shared_constant_is_40_deg():
    assert ARTICULATION_LIMIT_DEG == 40.0
    assert ARTICULATION_LIMIT_RAD == pytest.approx(L, abs=1e-15)


def test_mock_backend_clamps_45_deg_to_40_deg():
    b = MockBackend()
    b.connect()
    for sign in (1.0, -1.0):
        obs = b.reset()
        b.send_action(Action(obs.stamp, obs.stamp.ns + 10**9, 1,
                             target_articulation_angle=sign * CMD))
        obs = b.step()
        assert obs.state.articulation_angle == pytest.approx(sign * L, abs=1e-12)


def test_mock_machine_joint_stop_and_tracker_clamp_at_40_deg():
    assert JOINT_LIMITS["articulation"] == pytest.approx((-L, L), abs=1e-15)
    for sign in (1.0, -1.0):
        be = MockMachineBackend()
        be.connect()
        obs, tr = be.observe(), TargetTracker()
        ticks, peak = 20_000_000 // be.tick_ns, 0.0
        for n in range(1, 251):  # 5 s at 50 Hz: 0.5 rad/s reaches 0.698 rad in about 1.4 s
            st = obs.stamp
            a = Action(st, st.ns + 10**9, n, 0.0, sign * CMD, 0.0, 0.0)
            be.send_command(tr.command(obs.machine, a))
            obs = be.step(ticks)
            art = S.named(obs.machine.values, outputs=True)["articulation_angle"]
            peak = max(peak, abs(art))
        assert art == pytest.approx(sign * L, abs=0.006)  # tracker tolerance 0.005 rad
        assert peak <= L + 1e-9
        # the tracker stops driving once the clamped target is reached (no push on the stop)
        assert tr.last["steering"] == 0.0


def test_truck_loading_follow_clamps_at_40_deg():
    pol = TruckLoadingPolicy(50_000_000, LoaderGeometry(0.0, 1.8, 1.0, 0.6, 2.36, 2.96),
                             LoadingParams())
    pol.x, pol.y, pol.th = 0.0, 0.0, 0.0
    for sign in (1.0, -1.0):  # line far to the left / right: raw command is about 1.7 rad
        steer, _, _ = pol._follow(0.0, np.array([10.0, sign * 20.0]), 0.0)
        assert steer == pytest.approx(sign * L, abs=1e-12)


def test_public_urdf_uses_40_deg():
    urdf = ROOT / "assets/models/wheel_loader_description/urdf/wheel_loader.urdf"
    if not urdf.exists():
        pytest.skip("public wheel_loader URDF not present")
    j = ET.parse(urdf).getroot().find("joint[@name='articulation_joint']")
    lim = j.find("limit")
    assert float(lim.get("lower")) == pytest.approx(-L, abs=1e-9)
    assert float(lim.get("upper")) == pytest.approx(L, abs=1e-9)


def test_tracker_clamps_commanded_target_but_holds_measured_angle_on_expiry():
    from dataclasses import replace
    be = MockMachineBackend()
    be.connect()
    fb = be.observe().machine
    names = [c.name for c in S.outputs]
    vals = list(fb.values)
    vals[names.index("articulation_angle")] = 0.75  # beyond 40 deg (e.g. a wider foreign stop)
    fb = replace(fb, values=tuple(vals))
    st = fb.stamp
    tr = TargetTracker()
    tr.inputs(fb, Action(st, st.ns + 10**9, 1, 0.0, CMD, 0.0, 0.0))
    assert tr.last["target_articulation_angle"] == pytest.approx(L, abs=1e-12)  # commanded
    tr = TargetTracker()
    tr.inputs(fb, None)  # no / expired target: hold where it is, do not steer back to 40 deg
    assert tr.last["target_articulation_angle"] == pytest.approx(0.75)
    assert tr.last["steering"] == 0.0
