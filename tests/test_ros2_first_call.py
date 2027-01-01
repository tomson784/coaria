"""The first request of a lockstep client can be lost (coaria.adapters.ros2.first_call). The wait
itself is tested without ROS; the nodes against a Mock bridge in the ROS 2 container
(scripts/ros2_machine_io.sh test tests/test_ros2_first_call.py)."""
import time
from concurrent.futures import Future
from types import SimpleNamespace

import pytest

from coaria.adapters.ros2 import first_call
from coaria.adapters.ros2.first_call import wait_step_answers

try:
    import rclpy  # noqa: F401
    from coaria_msgs.srv import Step  # noqa: F401
    NO_ROS = ""
except ImportError as e:
    NO_ROS = f"ROS 2 (rclpy + coaria_msgs) not available: {e}"
try:
    import coaria_io_msgs.msg  # noqa: F401
    NO_IO = NO_ROS
except ImportError as e:
    NO_IO = f"coaria_io_msgs not available: {e}"


class FakeClient:
    """Loses the first `lost` requests; answers the others at once."""
    srv_type = SimpleNamespace(Request=lambda ticks: ticks)

    def __init__(self, lost, ready=True):
        self.lost, self.ready = lost, ready
        self.sent, self.removed = [], []

    def wait_for_service(self, timeout_sec):
        if not self.ready:
            time.sleep(timeout_sec)
        return self.ready

    def call_async(self, req):
        self.sent.append(req)
        fut = Future()
        if len(self.sent) > self.lost:
            fut.set_result(None)
        return fut

    def remove_pending_request(self, fut):
        self.removed.append(fut)


def nap(_fut, seconds):
    time.sleep(min(seconds, 0.002))


@pytest.fixture
def fast(monkeypatch):
    monkeypatch.setattr(first_call, "REPEAT_S", 0.02)


def test_lost_requests_are_repeated_with_zero_ticks(fast):
    c = FakeClient(lost=3)
    assert wait_step_answers(c, nap, 5.0)
    assert c.sent == [0, 0, 0, 0] and len(c.removed) == 3


def test_gives_up_after_the_timeout_or_when_stopped(fast):
    c = FakeClient(lost=10**6)
    assert not wait_step_answers(c, nap, 0.1)
    assert len(c.removed) == len(c.sent) >= 2
    c = FakeClient(lost=10**6)
    assert not wait_step_answers(c, nap, 60.0, stopped=lambda: len(c.sent) >= 2)
    c = FakeClient(lost=0, ready=False)
    assert not wait_step_answers(c, nap, 0.1) and not c.sent


# ------------------------------------------------------------------ the nodes, with ROS
@pytest.fixture
def lose(monkeypatch):
    """lose(pred): step requests for which pred(number of the request, ticks) are not sent."""
    for k, v in {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
                 "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}.items():
        monkeypatch.setenv(k, v)
    from rclpy.client import Client
    from rclpy.task import Future as RosFuture
    send, sent = Client.call_async, []

    def install(pred):
        def call_async(self, req):
            if not self.srv_name.endswith("/step"):
                return send(self, req)
            sent.append(req.ticks)
            return RosFuture() if pred(len(sent), req.ticks) else send(self, req)
        monkeypatch.setattr(Client, "call_async", call_async)
        return sent
    return install


def wait_until(pred, what, timeout=20.0):
    end = time.monotonic() + timeout
    while not pred():
        assert time.monotonic() < end, f"timeout: {what}"
        time.sleep(0.01)


def run_node(kind):
    """A lockstep bridge and the node `kind` on it (not started)."""
    from coaria.adapters.ros2.bridge import SimBridge
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    if kind == "tracker":
        from coaria.adapters.ros2.tracker import TrackerNode
        return (SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP)),
                TrackerNode(source="dig", drive="lockstep"))
    from coaria.adapters.ros2.machine_io.controller_node import ControllerNode
    profile = "wl_ecu_example"
    return (SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP, machine_io_profile=profile)),
            ControllerNode("wheel_loader", profile, drive="lockstep"))


NODES = [pytest.param("tracker", marks=pytest.mark.skipif(bool(NO_ROS), reason=NO_ROS)),
         pytest.param("controller", marks=pytest.mark.skipif(bool(NO_IO), reason=NO_IO))]


@pytest.mark.parametrize("kind", NODES)
def test_node_steps_although_the_first_requests_are_lost(lose, kind):
    sent = lose(lambda n, _ticks: n <= 2)
    bridge, node = run_node(kind)
    with bridge, node:
        wait_until(lambda: node.steps >= 5 or node.lockstep_error, "steps")
        assert node.steps >= 5 and node.lockstep_error == "" and node.step_failures == 0
    assert sent[:3] == [0, 0, 0] and 0 not in sent[3:]  # only the repeated ones do not step


@pytest.mark.parametrize("kind", NODES)
@pytest.mark.parametrize("steps", [0, 3])
def test_node_reports_that_no_answer_comes(lose, monkeypatch, kind, steps):
    sent = lose(lambda _n, ticks: ticks == 0 if steps == 0 else sent.count(ticks) > steps)
    bridge, node = run_node(kind)
    monkeypatch.setattr(type(node).__module__ + ".STEP_TIMEOUT_S", 1.2)
    with bridge, node:
        wait_until(lambda: node.lockstep_error, "the error")
        assert node.steps == steps
        assert ("no answer from the step service" if steps == 0 else "step not answered"
                ) in node.lockstep_error
