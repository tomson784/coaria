"""ROS 2 adapter through ROS. Runs in the ROS 2 container (scripts/ros2_docker.sh
test); skipped where rclpy or coaria_msgs is not importable (e.g. the host .venv).

The bridge and the test client each own an rclpy Context in this process and talk over DDS on
the SIM domain (ROS_DOMAIN_ID=42, localhost discovery)."""
import dataclasses
import os
import signal
import threading
import time
import types

import pytest

try:  # any ImportError (also a mismatched rclpy from another Python) means "no ROS here"
    import coaria_msgs.msg  # noqa: F401
    import rclpy
except ImportError as e:
    pytest.skip(f"ROS 2 (rclpy + coaria_msgs) not available: {e}", allow_module_level=True)

from coaria_msgs.msg import MachineCommand as MachineCommandMsg
from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
from coaria_msgs.srv import Step
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.clock import ClockType
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.task import Future

from coaria.adapters.ros2 import bridge as bridge_mod
from coaria.adapters.ros2 import host
from coaria.adapters.ros2.bridge import FEEDBACK_QOS, LOCKSTEP_COMMAND_QOS, STATUS_QOS, SimBridge
from coaria.adapters.ros2.config import BridgeConfig, BridgeMode, DomainError
from coaria.adapters.ros2.mapping import (
    command_to_msg,
    feedback_to_msg,
    msg_to_command,
    msg_to_feedback,
)
from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S

T = Stamp(1_500_000_000, ClockDomain.SIM, 3)
KEEP_ALL_QOS = QoSProfile(history=HistoryPolicy.KEEP_ALL, reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL)
SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


# ------------------------------------------------------------------ mapping
def test_command_mapping_round_trip():
    c = S.command(T, T.ns + 100_000_000, 7, accelerator=0.5, direction=-1.0, steering=0.25)
    m = command_to_msg(c)
    assert m.stamp_ns == T.ns and m.epoch == 3 and m.clock_domain == "sim"
    assert m.header.stamp.sec == 1 and m.header.stamp.nanosec == 500_000_000
    assert list(m.names) == [ch.name for ch in S.inputs]
    back = msg_to_command(m)
    assert back == c and back.schema is S


def test_command_mapping_named_subset_and_rejections():
    m = command_to_msg(S.command(T, T.ns + 1, 0))
    m.names, m.values = ["bucket_lever", "accelerator"], [0.5, 0.2]
    c = msg_to_command(m)
    assert c.value("bucket_lever") == 0.5 and c.value("accelerator") == 0.2
    assert c.value("service_brake") == 0.0  # not named: released value
    bad = []
    for edit in (lambda m: setattr(m, "names", ["throttle"]),  # unknown channel
                 lambda m: setattr(m, "values", [1.5, 0.2]),  # out of range, not clamped
                 lambda m: setattr(m, "names", ["accelerator", "accelerator"]),
                 lambda m: setattr(m, "names", ["accelerator"]),  # length mismatch
                 lambda m: setattr(m, "schema_id", "backhoe/0.1"),
                 lambda m: setattr(m, "clock_domain", "wall"),
                 lambda m: setattr(m, "valid_until_ns", m.stamp_ns),  # expiry not after stamp
                 lambda m: (setattr(m, "names", []), setattr(m, "values", [0.0] * 3))):
        mm = command_to_msg(S.command(T, T.ns + 1, 0))
        mm.names, mm.values = ["bucket_lever", "accelerator"], [0.5, 0.2]
        edit(mm)
        with pytest.raises(ValueError):
            msg_to_command(mm)
        bad.append(mm)
    assert len(bad) == 8


def test_feedback_mapping_round_trip():
    b = MockMachineBackend()
    b.connect()
    b.send_command(S.command(b.observe().stamp, 10**9, 0, accelerator=0.6, direction=1.0))
    fb = b.step(5).machine
    m = feedback_to_msg(fb, S, received=3, rejected=1, overwritten=2, last_reject_reason="x")
    assert m.command_state == MachineFeedbackMsg.COMMAND_ACTIVE and m.commands_rejected == 1
    assert list(m.names) == [ch.name for ch in S.outputs]
    assert msg_to_feedback(m) == fb


# ------------------------------------------------------------------ helpers
class Client:
    """Test-side ROS node in its own Context: publishes commands, records feedback."""

    def __init__(self, machine="wheel_loader", lockstep=False):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("coaria_test_client", context=self.ctx)
        self.lock = threading.Lock()
        self.feedback: list[MachineFeedbackMsg] = []
        self.node.create_subscription(MachineFeedbackMsg, f"/{machine}/feedback",
                                      self._on_fb, FEEDBACK_QOS)
        # every feedback sample received (keep all), for order checks
        self.all_feedback: list[MachineFeedbackMsg] = []
        self.node.create_subscription(MachineFeedbackMsg, f"/{machine}/feedback",
                                      self._on_fb_all, KEEP_ALL_QOS)
        self.pub = self.node.create_publisher(
            MachineCommandMsg, f"/{machine}/command", LOCKSTEP_COMMAND_QOS if lockstep else 10)
        self.step_cli = self.node.create_client(Step, f"/{machine}/step") if lockstep else None
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def _on_fb(self, m):
        with self.lock:
            self.feedback.append(m)

    def _on_fb_all(self, m):
        with self.lock:
            self.all_feedback.append(m)

    def latest(self):
        with self.lock:
            return self.feedback[-1] if self.feedback else None

    def wait(self, pred, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            fb = self.latest()
            if fb is not None and pred(fb):
                return fb
            time.sleep(0.005)
        raise AssertionError(f"timeout; last feedback: {self.latest()}")

    def wait_matched(self, timeout=5.0):
        end = time.monotonic() + timeout
        while self.pub.get_subscription_count() < 1:
            assert time.monotonic() < end, "bridge subscription not discovered"
            time.sleep(0.01)

    def command(self, seq, valid_s=1.0, fb=None, epoch=None, **values):
        fb = fb or self.wait(lambda f: True)
        st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch if epoch is None else epoch)
        return command_to_msg(S.command(st, st.ns + int(valid_s * 1e9), seq, **values))

    def wait_server(self, bridge, timeout=5.0):
        """Wait until the bridge node has discovered this step client. wait_for_service only
        says the client sees the server; a first call made before the server sees the client can
        lose its response (DDS discovery is not symmetric under load)."""
        end = time.monotonic() + timeout
        while bridge.node is None or bridge.node.count_clients(self.step_cli.srv_name) < 1:
            assert time.monotonic() < end, "bridge did not discover the step client"
            time.sleep(0.01)

    def step(self, ticks=1, command=None, wait_sequence=None, timeout=5.0):
        assert self.step_cli.wait_for_service(timeout_sec=timeout)
        req = Step.Request(ticks=ticks)
        if command is not None:
            req.with_command, req.command = True, command
        if wait_sequence is not None:
            req.wait, req.wait_sequence, req.wait_timeout_s = True, wait_sequence, 2.0
        fut = self.step_cli.call_async(req)
        end = time.monotonic() + timeout
        while not fut.done():
            assert time.monotonic() < end, "step service timeout"
            time.sleep(0.001)
        return fut.result()

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


@pytest.fixture
def realtime():
    with SimBridge(BridgeConfig(mode=BridgeMode.REALTIME)) as br:
        cl = Client()
        cl.wait_matched()
        yield br, cl
        cl.close()


@pytest.fixture
def lockstep():
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, lockstep_queue=4)
    with SimBridge(cfg) as br:
        cl = Client(lockstep=True)
        cl.wait_matched()
        yield br, cl
        cl.close()


# ------------------------------------------------------------------ realtime
def test_realtime_command_round_trip(realtime):
    br, cl = realtime
    fb0 = cl.wait(lambda f: True)
    assert fb0.schema_id == "wheel_loader/0.1" and fb0.clock_domain == "sim"
    assert fb0.command_state == MachineFeedbackMsg.COMMAND_NO_COMMAND
    cl.pub.publish(cl.command(0, accelerator=0.8, direction=1.0, boom_lever=0.5))
    fb = cl.wait(lambda f: f.last_sequence == 0)
    assert fb.command_state == MachineFeedbackMsg.COMMAND_ACTIVE
    applied = S.named(tuple(fb.applied_inputs))
    assert applied["accelerator"] == 0.8 and applied["direction"] == 1.0
    assert fb.stamp_ns > fb0.stamp_ns and fb.epoch == fb0.epoch
    # the simulated machine responds (boom rises, vehicle moves forward)
    fb = cl.wait(lambda f: S.named(tuple(f.values), outputs=True)["boom_angle"] > 0.01)
    assert fb.commands_received == 1 and fb.commands_rejected == 0
    assert br.ticks > 0


def test_realtime_expiry_applies_fallback(realtime):
    _br, cl = realtime
    cl.pub.publish(cl.command(0, valid_s=0.05, accelerator=0.5, direction=1.0))
    cl.wait(lambda f: f.last_sequence == 0 and f.command_state == MachineFeedbackMsg.COMMAND_ACTIVE)
    fb = cl.wait(lambda f: f.command_state == MachineFeedbackMsg.COMMAND_EXPIRED)
    assert tuple(fb.applied_inputs) == S.fallback_inputs()  # brake on, neutral direction


def test_realtime_rejects_bad_commands(realtime):
    _br, cl = realtime
    fb = cl.wait(lambda f: True)
    cl.pub.publish(cl.command(0, fb=fb, epoch=fb.epoch + 1))  # other epoch
    cl.wait(lambda f: f.commands_rejected == 1)
    bad = cl.command(1)
    bad.values = [2.0] + list(bad.values[1:])  # accelerator out of range
    cl.pub.publish(bad)
    f = cl.wait(lambda f: f.commands_rejected == 2)
    assert "accelerator" in f.last_reject_reason
    cl.pub.publish(cl.command(5, accelerator=0.1))
    cl.wait(lambda f: f.last_sequence == 5)
    cl.pub.publish(cl.command(4, accelerator=0.1))  # sequence not increasing
    f = cl.wait(lambda f: f.commands_rejected == 3)
    assert f.last_sequence == 5 and "sequence" in f.last_reject_reason
    assert f.command_state == MachineFeedbackMsg.COMMAND_ACTIVE


# ------------------------------------------------------------------ lockstep
def test_lockstep_no_dropped_commands(lockstep):
    br, cl = lockstep
    r = cl.step(1)
    assert r.success and r.feedback.command_state == MachineFeedbackMsg.COMMAND_NO_COMMAND
    fb = r.feedback
    n = 40
    for k in range(n):
        cl.pub.publish(cl.command(k, fb=fb, accelerator=(k % 10) / 10, direction=1.0))
        r = cl.step(2, wait_sequence=k)
        assert r.success, r.message
        assert r.feedback.last_sequence == k  # every command reached the backend, in order
        assert r.feedback.stamp_ns == fb.stamp_ns + 2 * br.config.tick_ns  # exact sim time
        assert S.named(tuple(r.feedback.applied_inputs))["accelerator"] == (k % 10) / 10
        fb = r.feedback
    assert fb.commands_received == n and fb.commands_rejected == 0
    assert fb.commands_overwritten == 0 and br.ticks == 1 + 2 * n
    # a command carried in the request is applied atomically with the step
    r = cl.step(1, command=cl.command(n, fb=fb, boom_lever=1.0))
    assert r.success and r.feedback.last_sequence == n
    # simulation time only advances on step
    t = r.feedback.stamp_ns
    time.sleep(0.1)
    assert cl.step(1).feedback.stamp_ns == t + br.config.tick_ns
    # the feedback topic (single: published after each response; multi: before it
    # §5) keeps the step order. A keep-all subscriber records every sample it got; the bridge
    # publisher keeps the last sample only, so a slow reader could miss one, but never sees
    # them out of order or twice.
    last = cl.wait(lambda f: f.stamp_ns == t + br.config.tick_ns)
    assert last.commands_received == n + 1
    end = time.monotonic() + 5.0
    while True:
        with cl.lock:
            stamps = [f.stamp_ns for f in cl.all_feedback]
        if stamps and stamps[-1] == last.stamp_ns or time.monotonic() > end:
            break
        time.sleep(0.01)
    assert stamps[-1] == last.stamp_ns
    assert stamps == sorted(set(stamps)), stamps  # strictly increasing
    assert all((s - stamps[0]) % br.config.tick_ns == 0 for s in stamps)


def test_lockstep_step_waits_for_a_later_topic_command(lockstep):
    """The step call arrives first and waits; the command callback must still run (the step
    coroutine awaits). A timeout does not step."""
    br, cl = lockstep
    fb = cl.step(1).feedback
    assert cl.step_cli.wait_for_service(timeout_sec=5.0)
    req = Step.Request(ticks=1, wait=True, wait_sequence=0, wait_timeout_s=3.0)
    t0 = time.monotonic()
    fut = cl.step_cli.call_async(req)
    time.sleep(0.3)
    assert not fut.done()  # waiting for sequence 0
    cl.pub.publish(cl.command(0, fb=fb, boom_lever=0.5))
    end = time.monotonic() + 5.0
    while not fut.done():
        assert time.monotonic() < end, "step service timeout"
        time.sleep(0.001)
    r = fut.result()
    assert r.success and r.feedback.last_sequence == 0
    assert r.feedback.stamp_ns == fb.stamp_ns + br.config.tick_ns
    assert time.monotonic() - t0 < 2.5  # woken by the command, not by the timeout
    # timeout: answered after about wait_timeout_s, nothing stepped
    t0 = time.monotonic()
    r = cl.step(1, wait_sequence=7)
    assert not r.success and "timeout" in r.message
    assert 1.5 < time.monotonic() - t0 < 4.5
    assert cl.step(1).feedback.stamp_ns == fb.stamp_ns + 2 * br.config.tick_ns
    assert not br._waiters  # no waiter left behind


def test_lockstep_wait_stress_no_lost_wakeup(lockstep):
    """Many steps that wait for a command published just after the call.
    Every step must be woken by its command: no false timeout, no hang."""
    br, cl = lockstep
    fb = cl.step(1).feedback
    assert cl.step_cli.wait_for_service(timeout_sec=5.0)
    n = 300
    for k in range(n):
        req = Step.Request(ticks=1, wait=True, wait_sequence=k, wait_timeout_s=2.0)
        fut = cl.step_cli.call_async(req)
        if k % 3:  # vary the order: command after (2/3) or before (1/3) the call
            time.sleep((k % 7) * 1e-4)
        cl.pub.publish(cl.command(k, fb=fb, boom_lever=0.1))
        end = time.monotonic() + 5.0
        while not fut.done():
            assert time.monotonic() < end, f"step {k} not answered (hang)"
            time.sleep(0.0002)
        r = fut.result()
        assert r.success, f"step {k}: {r.message}"
        assert r.feedback.last_sequence == k
        fb = r.feedback
    assert fb.commands_received == n and fb.commands_rejected == 0
    assert br.ticks == 1 + n and not br._waiters


def test_lockstep_command_that_comes_just_after_the_timeout(lockstep, monkeypatch):
    """The wait has timed out, and the wanted command is queued before the step goes on."""
    br, cl = lockstep

    async def timed_out(want, timeout_s):
        return False
    monkeypatch.setattr(br, "_wait_sequences", timed_out)
    cl.pub.publish(cl.command(0))
    wait_for(lambda: br.channel.fifo.max_sequence == 0)
    r = cl.step(1, wait_sequence=0)
    assert not r.success and r.message == "timeout waiting for command sequence 0"
    assert br.failed is None and br.stats()["ticks"] == 0
    monkeypatch.undo()
    assert cl.step(1, wait_sequence=0).success


def test_lockstep_failure_while_a_step_waits(lockstep, monkeypatch):
    br, cl = lockstep

    async def fails(want, timeout_s):
        br._fail("elsewhere", RuntimeError("injected"))
        return True
    monkeypatch.setattr(br, "_wait_sequences", fails)
    r = cl.step(1, wait_sequence=0)
    assert not r.success and "bridge failed: elsewhere" in r.message
    assert br.stats()["ticks"] == 0


class SlowBackend(MockMachineBackend):
    """Mock whose step takes `seconds`; records what is called while it runs."""

    def __init__(self, seconds):
        super().__init__()
        self.seconds, self.stepping, self.calls = seconds, False, []

    def step(self, ticks=1):
        self.stepping = True
        time.sleep(self.seconds)
        obs = super().step(ticks)
        self.stepping = False
        return obs

    def disconnect(self):
        self.calls.append(("disconnect", self.stepping))
        super().disconnect()


@pytest.mark.parametrize("waits", [True, False])
def test_stop_during_a_long_lockstep_step(monkeypatch, capsys, waits):
    """stop() waits for the step; past the limit it leaves the simulation connected."""
    from coaria.adapters.ros2 import host
    monkeypatch.setattr(host, "STOP_JOIN_S", 0.1)
    monkeypatch.setattr(host, "STOP_BUSY_WAIT_S", 10.0 if waits else 0.1)
    be = SlowBackend(3.5)  # longer than the 2 s of the executor's shutdown
    br = SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP), backend=be).start()
    cl = Client(lockstep=True)
    try:
        cl.wait_matched()
        cl.wait_server(br)
        cl.step_cli.call_async(Step.Request(ticks=1))
        wait_for(lambda: be.stepping)
        br.stop()
        assert br.failed is None
        assert be.calls == ([("disconnect", False)] if waits else [])
        assert ("simulation not disconnected" in capsys.readouterr().err) is not waits
        wait_for(lambda: not be.stepping)
        time.sleep(0.2)
        assert br.failed is None  # the late end of the step is not a failure
    finally:
        cl.close()


def test_failure_to_publish_the_last_step_while_stopping():
    br = SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP)).start()
    br._pending.append(None)  # not publishable
    br.stop()
    assert br.failed is not None and br.failed.startswith("publish: ")


def test_realtime_reset_is_answered_when_the_status_cannot_be_published(monkeypatch):
    br = SimBridge(BridgeConfig(mode=BridgeMode.REALTIME)).start()
    try:
        fut = br._reset_fut = Future()

        def broken(state=""):
            raise RuntimeError("injected status failure")
        monkeypatch.setattr(br, "_publish_status", broken)
        br._fail("physics thread", RuntimeError("injected"))
        wait_for(fut.done)
        assert fut.result() is None
    finally:
        br.stop()


def test_lockstep_full_queue_refuses_explicitly(lockstep):
    _br, cl = lockstep
    fb = cl.step(1).feedback
    for k in range(6):  # queue holds 4
        cl.pub.publish(cl.command(k, fb=fb))
    r = cl.step(1, wait_sequence=5)
    assert r.success
    assert r.feedback.commands_received == 6 and r.feedback.commands_rejected == 2
    assert r.feedback.last_sequence == 3 and "queue full" in r.feedback.last_reject_reason


def test_lockstep_rejected_request_command_does_not_step(lockstep):
    _br, cl = lockstep
    fb = cl.step(1).feedback
    r = cl.step(1, command=cl.command(0, fb=fb, epoch=fb.epoch + 1))
    assert not r.success and "rejected" in r.message
    assert r.feedback.stamp_ns == fb.stamp_ns


# ------------------------------------------------------------------ failures
class FailingBackend(MockMachineBackend):
    """Mock whose physics raises after `fail_after` ticks (stands in for a Genesis error)."""

    def __init__(self, fail_after):
        super().__init__()
        self.fail_after, self.n = fail_after, 0

    def step(self, ticks=1):
        self.n += ticks
        if self.n > self.fail_after:
            raise FloatingPointError("injected physics failure")
        return super().step(ticks)


class TypeErrorBackend(MockMachineBackend):
    """Mock whose send_command raises an unexpected exception type (not a rejection)."""

    def send_command(self, cmd):
        raise TypeError("injected command failure")


class NaNBackend(MockMachineBackend):
    """Mock whose physics diverges (non-finite feedback) after `fail_after` ticks."""

    def __init__(self, fail_after):
        super().__init__()
        self.fail_after, self.n = fail_after, 0

    def step(self, ticks=1):
        obs = super().step(ticks)
        self.n += ticks
        if self.n > self.fail_after:
            m = obs.machine
            obs = dataclasses.replace(obs, machine=dataclasses.replace(
                m, values=(float("nan"),) + m.values[1:]))
        return obs


class NoFeedbackBackend(MockMachineBackend):
    def observe(self):
        return dataclasses.replace(super().observe(), machine=None)


def subscribe_status(cl):
    got = []
    cl.node.create_subscription(DiagnosticStatus, "/wheel_loader/bridge_status", got.append,
                                STATUS_QOS)
    return got


def wait_for(pred, timeout=5.0):
    end = time.monotonic() + timeout
    while not pred():
        assert time.monotonic() < end, "timeout"
        time.sleep(0.01)


TICK_PROFILE_KEYS = {"late_ms_p99", "late_ms_max", "late_ticks", "tick_ms_step",
                     "tick_ms_bridge", "profile_ticks"}


@pytest.mark.parametrize("mode", [BridgeMode.REALTIME, BridgeMode.LOCKSTEP])
def test_timers_run_on_the_steady_clock(mode):
    """The node clock is the system clock here (no use_sim_time); a host can step it back
    (WSL2: ~1.2 s every ~32 s) and pause a timer on it by the step."""
    with SimBridge(BridgeConfig(mode=mode)) as br:
        types = [t.clock.clock_type for t in br.node.timers]
        assert types and all(t == ClockType.STEADY_TIME for t in types), types


@pytest.mark.parametrize("tick_profile", [False, True])
def test_status_ready_running_stopped(tick_profile):
    cl = Client()  # subscribed before the bridge starts: sees "ready" however slow discovery is
    try:
        st = subscribe_status(cl)
        with SimBridge(BridgeConfig(mode=BridgeMode.REALTIME, status_period_s=0.5,
                                    tick_profile=tick_profile)):
            wait_for(lambda: any(s.message == "ready" for s in st))
            wait_for(lambda: any(s.message == "running" or s.level == DiagnosticStatus.WARN
                                 for s in st), timeout=5.0)
            keys = {kv.key for kv in st[-1].values}
            assert {"ticks", "overruns", "window_rtf", "step_ms_max", "connect_s"} <= keys
            # measurement only, opt-in (docs/ros2_internals.md §16.7.2): realtime lateness and parts
            if tick_profile:
                assert TICK_PROFILE_KEYS <= keys
            else:
                assert not keys & TICK_PROFILE_KEYS
                assert not any(k.startswith(("tick_ms_", "overrun_ms_", "backend_"))
                               for k in keys)
        # the executor is shut down before the final status: "stopped" is the last sample
        wait_for(lambda: any(s.message == "stopped" for s in st))
        time.sleep(0.7)
        assert st[-1].message == "stopped" and st[-1].level == DiagnosticStatus.STALE
    finally:
        cl.close()


class _OwnerLock:
    """A lock that knows which thread holds it (to check what runs under it)."""

    def __init__(self):
        self._lock = threading.Lock()
        self.owner = None

    def __enter__(self):
        self._lock.acquire()
        self.owner = threading.get_ident()
        return self

    def __exit__(self, *exc):
        self.owner = None
        self._lock.release()


def test_realtime_tick_profile_matches_overruns(monkeypatch):
    """The opt-in tick profile (measurement only) sees every realtime tick and counts exactly
    the bridge's overruns as late ticks; lockstep has no lateness (backend timers only)."""
    with SimBridge(BridgeConfig(mode=BridgeMode.REALTIME, tick_profile=True)) as br:
        wait_for(lambda: br.ticks >= 20)
    tp = br.tick_profile_stats()
    assert tp["profile_ticks"] == br.ticks and tp["late_ticks"] == br.overruns
    assert tp["late_ms_max"] >= tp["late_ms_p99"] >= 0.0
    assert tp["tick_ms_step"] >= 0.0 and "tick_ms_wake" in tp
    assert not any(k.startswith("backend_") for k in tp)  # the Mock has no timers
    # the summary (sorting the lateness sample) runs after the stats lock is released
    lock = br._stats_lock = _OwnerLock()
    real = bridge_mod.summarize
    under = []

    def spy(snap):
        under.append(lock.owner == threading.get_ident())
        return real(snap)
    monkeypatch.setattr(bridge_mod, "summarize", spy)
    assert br.tick_profile_stats() == tp and under == [False]
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP, tick_profile=True)) as br:
        assert br.tick_profile_stats() == {}  # Mock: no timers, no realtime lateness


def test_tick_profile_off_by_default():
    """Off (default): no profile object, nothing per tick, no keys."""
    with SimBridge(BridgeConfig(mode=BridgeMode.REALTIME)) as br:
        assert br._prof is None
        wait_for(lambda: br.ticks >= 5)
    assert br.tick_profile_stats() == {}


def test_realtime_physics_failure_is_reported_not_silent():
    with SimBridge(BridgeConfig(mode=BridgeMode.REALTIME), backend=FailingBackend(30)) as br:
        cl = Client()
        try:
            cl.wait_matched()
            st = subscribe_status(cl)
            wait_for(lambda: br.failed is not None)
            assert "injected physics failure" in br.failed
            br._physics.join(timeout=2.0)
            assert not br._physics.is_alive()
            wait_for(lambda: any(s.level == DiagnosticStatus.ERROR for s in st))
            err = [s for s in st if s.level == DiagnosticStatus.ERROR][-1]
            assert "FloatingPointError" in err.message
            fb = cl.wait(lambda f: True)
            cl.pub.publish(cl.command(0, fb=fb))  # refused after the failure, and counted
            wait_for(lambda: br.rejected == 1)
            assert "bridge failed" in br.last_reject_reason
        finally:
            cl.close()


def test_lockstep_backend_failure_fails_the_step():
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP), backend=FailingBackend(3)) as br:
        cl = Client(lockstep=True)
        try:
            cl.wait_matched()
            assert cl.step(2).success
            r = cl.step(2)
            assert not r.success and "injected physics failure" in r.message
            assert br.failed is not None
            r = cl.step(1)
            assert not r.success and "bridge failed" in r.message
        finally:
            cl.close()


@pytest.mark.parametrize("queued", [False, True])
def test_lockstep_unexpected_exception_answers_the_step_and_reports_error(queued):
    """An exception that escapes command handling must not kill the executor: the step call is
    answered (success=False) and ERROR is published at once, before stop()."""
    cl = Client(lockstep=True)
    try:
        st = subscribe_status(cl)
        with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP), backend=TypeErrorBackend()) as br:
            cl.wait_matched()
            cl.wait_server(br)
            fb = cl.wait(lambda f: True)
            cmd = cl.command(0, fb=fb)
            if queued:
                cl.pub.publish(cmd)
                r = cl.step(1, wait_sequence=0)
            else:
                r = cl.step(1, command=cmd)
            assert not r.success and "TypeError" in r.message
            assert br.failed is not None and "injected command failure" in br.failed
            wait_for(lambda: any(s.level == DiagnosticStatus.ERROR for s in st))
            assert br._spin.is_alive()  # the executor kept spinning
            r = cl.step(1)
            assert not r.success and "bridge failed" in r.message
    finally:
        cl.close()


def test_non_finite_feedback_is_a_failure():
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP), backend=NaNBackend(2)) as br:
        cl = Client(lockstep=True)
        try:
            cl.wait_matched()
            assert cl.step(2).success
            r = cl.step(1)
            assert not r.success and "non-finite" in r.message
            assert br.failed is not None
        finally:
            cl.close()


@pytest.mark.parametrize("tick_profile", [False, True])
def test_main_exits_1_on_failure(monkeypatch, capsys, tick_profile):
    monkeypatch.setattr(bridge_mod, "make_backend", lambda *a, **k: FailingBackend(30))
    handlers = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}
    try:
        assert bridge_mod.main(["--mode", BridgeMode.REALTIME.value]
                               + (["--tick-profile"] if tick_profile else [])) == 1
    finally:
        for s, h in handlers.items():
            signal.signal(s, h)
    out = capsys.readouterr()
    assert "FAILED" in out.err
    # the tick_profile line (measurement only) only with --tick-profile
    assert ("coaria sim bridge: tick_profile " in out.out) is tick_profile


def test_main_refuses_tick_profile_with_cpp_frontend(capsys):
    assert bridge_mod.main(["--frontend", "cpp", "--tick-profile"]) == 2
    assert "--tick-profile" in capsys.readouterr().err


def test_partial_start_releases_backend(monkeypatch):
    """A failure after the backend connected (here: rclpy.init) disconnects it again."""
    be = MockMachineBackend()

    def boom(**_):
        raise RuntimeError("injected rclpy.init failure")
    monkeypatch.setattr(host.rclpy, "init", boom)
    br = SimBridge(BridgeConfig(), backend=be)
    with pytest.raises(RuntimeError, match="injected"):
        br.start()
    assert not be._connected
    br.stop()  # idempotent


def test_backend_without_machine_feedback_is_refused_before_ros():
    br = SimBridge(BridgeConfig(), backend=NoFeedbackBackend())
    with pytest.raises(RuntimeError, match="machine feedback"):
        br.start()
    assert br.context is None  # nothing was started on ROS
    br.stop()


# ------------------------------------------------------------------ domain separation
@pytest.mark.parametrize("env", [{"ROS_DOMAIN_ID": "0"}, {"ROS_DOMAIN_ID": "7"},
                                 {"ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"}])
def test_bridge_refuses_non_sim_domain(monkeypatch, env, capsys):
    for k, v in env.items():
        monkeypatch.setenv(k, v)
    with pytest.raises(DomainError):
        SimBridge(BridgeConfig())
    assert bridge_mod.main([]) == 2
    assert "refused" in capsys.readouterr().err


def test_bridge_refuses_unset_domain(monkeypatch):
    monkeypatch.delenv("ROS_DOMAIN_ID")
    with pytest.raises(DomainError):
        SimBridge(BridgeConfig())
    assert os.environ.get("ROS_DOMAIN_ID") is None


# ------------------------------------------------------------------ prepare next tick
class PreparingBackend(MockMachineBackend):
    """Mock with a `prepare_next_tick` that records the order of steps and prepares and checks
    that the two never overlap (the bridge runs both under the physics lock)."""

    def __init__(self, fail_prepare=False):
        super().__init__()
        self.events: list[str] = []
        self.busy = False
        self.fail_prepare = fail_prepare

    def _enter(self, what):
        assert not self.busy, f"{what} overlaps another step / prepare"
        self.busy = True
        self.events.append(what)

    def step(self, ticks=1):
        self._enter("step")
        try:
            return super().step(ticks)
        finally:
            self.busy = False

    def prepare_next_tick(self):
        self._enter("prepare")
        try:
            if self.fail_prepare:
                raise RuntimeError("injected prepare failure")
            return True
        finally:
            self.busy = False


@pytest.mark.parametrize("enabled", [True, False])
def test_lockstep_prepares_the_next_tick_after_each_answered_step(enabled):
    """After each answered step the publish task runs the backend's prepare_next_tick once; never
    with the option off."""
    be = PreparingBackend()
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, lockstep_prepare=enabled)
    with SimBridge(cfg, backend=be) as br:
        cl = Client(lockstep=True)
        try:
            cl.wait_matched()
            fb = cl.wait(lambda f: True)
            for k in range(5):
                r = cl.step(2, command=cl.command(k, fb=fb, accelerator=0.5))
                assert r.success
                fb = r.feedback
            r = cl.step(1, command=cl.command(5, fb=fb, epoch=fb.epoch + 1))  # rejected
            assert not r.success
            if enabled:
                wait_for(lambda: br.prepares == 5)
                assert be.events == ["step", "prepare"] * 5
                assert br.stats()["prepare_ms_mean"] >= 0.0
            else:
                time.sleep(0.2)
                assert br.prepares == 0 and be.events == ["step"] * 5
        finally:
            cl.close()


def test_lockstep_prepare_failure_fails_the_bridge():
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP),
                   backend=PreparingBackend(fail_prepare=True)) as br:
        cl = Client(lockstep=True)
        try:
            cl.wait_matched()
            assert cl.step(1).success  # answered before the prepare runs
            wait_for(lambda: br.failed is not None)
            assert br.failed.startswith("prepare next tick: ")
            assert "injected prepare failure" in br.failed
            r = cl.step(1)
            assert not r.success and "bridge failed" in r.message
        finally:
            cl.close()


def test_realtime_does_not_prepare():
    be = PreparingBackend()
    with SimBridge(BridgeConfig(mode=BridgeMode.REALTIME), backend=be) as br:
        wait_for(lambda: br.ticks > 20)
    assert br.prepares == 0 and "prepare" not in be.events


# ------------------------------------------------------------------ GC freeze (process-wide)
@pytest.mark.parametrize("freeze", [False, True], ids=["library", "command-line"])
def test_gc_freeze_is_opt_in_and_undone_on_stop(freeze):
    """Only the command line freezes the garbage collector after the connect (process-wide);
    an in-process bridge leaves it alone, and the bridge that froze unfreezes in stop()."""
    import gc
    before = gc.get_freeze_count()  # another library may have frozen objects
    br = SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP), freeze_gc=freeze).start()
    try:
        assert (gc.get_freeze_count() > before) == freeze
    finally:
        br.stop()
    if freeze and before > 0:
        # something else had frozen objects first: kept (gc.unfreeze() would release theirs)
        assert gc.get_freeze_count() >= before
    else:
        assert gc.get_freeze_count() == before  # untouched, or undone in stop()


@pytest.mark.parametrize("mode,want", [(BridgeMode.REALTIME, "split"),
                                       (BridgeMode.LOCKSTEP, "deferred")])
def test_site_async_render_mode_follows_the_bridge_mode(monkeypatch, mode, want):
    """The bridge's render_mode auto (default) is the site's split in
    realtime and its deferred in lockstep (SimBridge passes render_wait = lockstep)."""
    from coaria.adapters.ros2 import backend as backend_mod
    seen = []

    class Stop(Exception):
        pass

    def site(*a):
        seen.append(a[-1])
        raise Stop
    monkeypatch.setattr(backend_mod, "_site_backend", site)
    monkeypatch.setattr(backend_mod, "check_genesis_options", lambda *a: None)
    monkeypatch.setattr(backend_mod, "importlib", types.SimpleNamespace(
        util=types.SimpleNamespace(find_spec=lambda name: object())))
    cfg = BridgeConfig(mode=mode, backend="genesis", model="cad_backhoe",
                       joint_converter="sample_skid_drive", cameras=("ego",))
    with pytest.raises(Stop):
        SimBridge(cfg, env=SIM_ENV)
    assert seen[-1]["render_mode"] == want
