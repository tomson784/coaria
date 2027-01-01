"""EXPERIMENTAL C++ ROS front-end + ROS-free physics host over shared memory.

Runs in the ROS images (scripts/ros2_docker.sh test / test-genesis); skipped where rclpy,
coaria_msgs or the built front-end (coaria_bridge_cpp) is missing. The physics host
(`ShmHost`) runs in this process (serving thread), the front-end is its child process; the test
client talks to the front-end over DDS on the SIM domain."""
import json
import os
import signal
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest
from ros2_first_call import step_ready

from coaria.adapters.ros2 import shm
from coaria.adapters.ros2.config import BridgeConfig, BridgeMode, DomainError
from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S

# Skip by marker, not by a module-level pytest.skip (see tests/test_ros2_genesis.py).
try:
    import rclpy
    from coaria_msgs.msg import MachineCommand as MachineCommandMsg
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from coaria_msgs.srv import Step
    from diagnostic_msgs.msg import DiagnosticStatus
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import JointState

    from coaria.adapters.ros2.bridge import FEEDBACK_QOS, LOCKSTEP_COMMAND_QOS, STATUS_QOS
    from coaria.adapters.ros2.mapping import command_to_msg
    from coaria.adapters.ros2.shm_host import FrontendError, ShmHost, find_frontend
    EXE = find_frontend()
    MISSING = ""
except (ImportError, RuntimeError) as e:
    MISSING = str(e)

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 or the C++ front-end not "
                                f"available: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
TICK_NS = 10_000_000


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


def segments() -> set[str]:
    return {p.name for p in Path("/dev/shm").glob(f"coaria_bridge_{os.getpid()}_*")}


class Client:
    def __init__(self, lockstep=False, ns="wheel_loader", schema=S):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("coaria_test_cpp_client", context=self.ctx)
        self.lock = threading.Lock()
        self.schema = schema
        self.feedback, self.status, self.joint_states = [], [], []
        self.node.create_subscription(MachineFeedbackMsg, f"/{ns}/feedback",
                                      self._on_fb, FEEDBACK_QOS)
        self.node.create_subscription(DiagnosticStatus, f"/{ns}/bridge_status",
                                      self._on_status, STATUS_QOS)
        self.node.create_subscription(JointState, f"/{ns}/joint_states", self._on_js, 100)
        self.pub = self.node.create_publisher(MachineCommandMsg, f"/{ns}/command",
                                              LOCKSTEP_COMMAND_QOS if lockstep else 10)
        self.step_cli = self.node.create_client(Step, f"/{ns}/step") if lockstep else None
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()
        end = time.monotonic() + 10.0
        while self.pub.get_subscription_count() < 1:
            assert time.monotonic() < end, "front-end subscription not discovered"
            time.sleep(0.01)

    def _on_fb(self, m):
        with self.lock:
            self.feedback.append(m)

    def _on_status(self, m):
        with self.lock:
            self.status.append(m)

    def _on_js(self, m):
        with self.lock:
            self.joint_states.append(m)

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

    def wait_status(self, pred, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                hit = [s for s in self.status if pred(s)]
            if hit:
                return hit[-1]
            time.sleep(0.01)
        raise AssertionError(f"timeout; status: {self.status[-1:] if self.status else None}")

    def command(self, seq, valid_s=1.0, fb=None, epoch=None, **values):
        fb = fb or self.wait(lambda f: True)
        st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch if epoch is None else epoch)
        return command_to_msg(self.schema.command(st, st.ns + int(valid_s * 1e9), seq, **values))

    def call(self, req):
        assert step_ready(self.step_cli)
        return self.step_cli.call_async(req)

    def step(self, ticks=1, command=None, wait_sequence=None, timeout=10.0, wait_timeout=2.0):
        req = Step.Request(ticks=ticks)
        if command is not None:
            req.with_command, req.command = True, command
        if wait_sequence is not None:
            req.wait, req.wait_sequence, req.wait_timeout_s = True, wait_sequence, wait_timeout
        fut = self.call(req)
        end = time.monotonic() + timeout
        while not fut.done():
            assert time.monotonic() < end, "step service timeout"
            time.sleep(0.0005)
        return fut.result()

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


@pytest.fixture
def realtime():
    with ShmHost(BridgeConfig(mode=BridgeMode.REALTIME)) as h:
        cl = Client()
        yield h, cl
        cl.close()


@pytest.fixture(params=[0.0, 2000.0], ids=["block", "spin"])
def lockstep(request):
    """Both hand-over variants: block on the doorbells at once, or poll first (--spin-us)."""
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, lockstep_queue=4)
    with ShmHost(cfg, spin_us=request.param) as h:
        cl = Client(lockstep=True)
        yield h, cl
        cl.close()


# ------------------------------------------------------------------ layout / start-up
def test_layout_matches_the_front_end():
    out = subprocess.run([str(EXE), "--print-layout"], capture_output=True, text=True,
                         check=True).stdout
    cpp = json.loads(out)
    py = shm.layout(4)
    for k in ("sizeof_cmd", "sizeof_fb", "sizeof_header", "sizeof_req_head", "sizeof_reply",
              "sizeof_latest_head"):
        assert cpp[k] == py[k], k
    assert cpp["header_off_rmw"] == shm.HEADER_RMW_OFFSET
    assert cpp["fb_off_received"] == struct.calcsize(f"<QqqIIII16s64s{2 * shm.MAX_CH + 3}d")
    assert cpp["cmd_off_values"] == 120 and cpp["cmd_off_names"] == 248
    assert cpp["header_off_js"] == shm.HEADER_JS_OFFSET == py["header_off_js"] == 1248


def test_slot_command_round_trip():
    import mmap
    buf = mmap.mmap(-1, shm.CMD.size)
    c = shm.SlotCommand(5, 7, 9, 3, "sim", "wheel_loader/0.1", [0.5, 1.0], ["accelerator", "x"])
    shm.encode_cmd(buf, 0, c)
    assert shm.decode_cmd(buf, 0) == c


@pytest.mark.parametrize("env", [{"ROS_DOMAIN_ID": "0"}, {"ROS_DOMAIN_ID": "7"},
                                 {"ROS_DOMAIN_ID": ""}, {"ROS_DOMAIN_ID": "x"},
                                 {"ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET"},
                                 {"ROS_STATIC_PEERS": "10.0.0.1"}])
def test_refuses_non_sim_domain(monkeypatch, env):
    """Both the host (before anything starts) and the front-end itself (before any ROS
    context) refuse; the front-end exits 2."""
    for k, v in env.items():
        monkeypatch.setenv(k, v)
    with pytest.raises(DomainError):
        ShmHost(BridgeConfig())
    r = subprocess.run([str(EXE), "--shm", "none", "--rpc-fd", "0", "--evt-fd", "0"],
                       capture_output=True, text=True, timeout=10, env=dict(os.environ),
                       check=False)
    assert r.returncode == 2 and "refused to start" in r.stderr, r.stderr
    client = EXE.parent / "coaria_lockstep_client"  # the C++ measurement client: same rules
    r = subprocess.run([str(client), "--ticks", "1", "--startup-s", "1"], capture_output=True,
                       text=True, timeout=10, env=dict(os.environ), check=False)
    assert r.returncode == 2 and "refused to start" in r.stderr, r.stderr


def test_front_end_refusal_is_reported(monkeypatch):
    """The host's environment passes, the front-end's does not (e.g. a different denied set):
    start fails with the front-end's exit code and nothing is left in /dev/shm."""
    host = ShmHost(BridgeConfig())
    host._env["COARIA_DENIED_DOMAIN_IDS"] = "42"
    with pytest.raises(FrontendError) as e:
        host.start()
    assert e.value.returncode == 2
    assert not segments()


def test_shutdown_cleans_shared_memory():
    before = segments()
    with ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP)) as h:
        assert h.shm_name and h.rmw
        # the name is unlinked as soon as the front-end has attached
        assert not Path(f"/dev/shm/{h.shm_name}").exists()
        child = h._child
    assert child.returncode == 0  # stopped by b"Q"
    assert h._mm is None and h._fd == -1
    assert segments() == before


def test_front_end_exits_when_the_host_is_gone():
    h = ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP)).start()
    try:
        child = h._child
        h._stop.set()
        h._loop.join(timeout=5.0)
        h._evt.close()  # as if the host process had died
        h._rpc.close()
        assert child.wait(timeout=10.0) == 0
    finally:
        h.stop()


# ------------------------------------------------------------------ realtime
def test_realtime_command_round_trip(realtime):
    h, cl = realtime
    fb0 = cl.wait(lambda f: True)
    assert fb0.schema_id == "wheel_loader/0.1" and fb0.clock_domain == "sim"
    assert list(fb0.names) == [c.name for c in S.outputs]
    cl.pub.publish(cl.command(0, accelerator=0.8, direction=1.0, boom_lever=0.5))
    fb = cl.wait(lambda f: f.last_sequence == 0)
    assert fb.command_state == MachineFeedbackMsg.COMMAND_ACTIVE
    applied = S.named(tuple(fb.applied_inputs))
    assert applied["accelerator"] == 0.8 and applied["direction"] == 1.0
    fb = cl.wait(lambda f: S.named(tuple(f.values), outputs=True)["boom_angle"] > 0.01)
    assert fb.commands_received == 1 and fb.commands_rejected == 0
    assert h.ticks > 0
    st = cl.wait_status(lambda s: s.message == "running")
    vals = {kv.key: kv.value for kv in st.values}
    assert vals["frontend"] == "cpp" and int(vals["ticks"]) > 0


def test_realtime_expiry_applies_fallback(realtime):
    _h, cl = realtime
    cl.pub.publish(cl.command(0, valid_s=0.05, accelerator=0.5, direction=1.0))
    cl.wait(lambda f: f.last_sequence == 0 and f.command_state == MachineFeedbackMsg.COMMAND_ACTIVE)
    fb = cl.wait(lambda f: f.command_state == MachineFeedbackMsg.COMMAND_EXPIRED)
    assert tuple(fb.applied_inputs) == S.fallback_inputs()


def test_realtime_rejects_bad_commands(realtime):
    _h, cl = realtime
    fb = cl.wait(lambda f: True)
    cl.pub.publish(cl.command(0, fb=fb, epoch=fb.epoch + 1))
    cl.wait(lambda f: f.commands_rejected == 1)
    bad = cl.command(1)
    bad.values = [2.0] + list(bad.values[1:])
    cl.pub.publish(bad)
    f = cl.wait(lambda f: f.commands_rejected == 2)
    assert "accelerator" in f.last_reject_reason
    cl.pub.publish(cl.command(5, accelerator=0.1))
    cl.wait(lambda f: f.last_sequence == 5)
    cl.pub.publish(cl.command(4, accelerator=0.1))
    f = cl.wait(lambda f: f.commands_rejected == 3)
    assert f.last_sequence == 5 and "sequence" in f.last_reject_reason
    big = cl.command(6)
    big.names = [f"n{i}" for i in range(20)]
    big.values = [0.0] * 20
    cl.pub.publish(big)  # does not fit the slot: rejected by the host, not dropped
    f = cl.wait(lambda f: f.commands_rejected == 4)
    assert "shared-memory slot" in f.last_reject_reason and f.commands_received == 5


def test_realtime_latest_wins_counts_overwritten(realtime):
    """Commands published faster than the 100 Hz physics: the ones never taken are counted.

    The topic keeps the last 10 (realtime: latest wins), so DDS itself may drop some of a burst
    before the front-end: only the last command is sure to arrive, and the counts are checked
    against the commands that arrived."""
    h, cl = realtime
    fb = cl.wait(lambda f: True)
    n = 200
    for k in range(n):
        cl.pub.publish(cl.command(k, fb=fb, accelerator=0.1))
    f = cl.wait(lambda f: f.last_sequence == n - 1)
    assert f.commands_rejected == 0
    assert f.commands_overwritten > 0
    assert f.commands_received <= n
    assert h.received + f.commands_overwritten == f.commands_received  # each taken or counted


# ------------------------------------------------------------------ lockstep
def test_lockstep_no_dropped_commands(lockstep):
    h, cl = lockstep
    r = cl.step(1)
    assert r.success and r.feedback.command_state == MachineFeedbackMsg.COMMAND_NO_COMMAND
    fb = r.feedback
    n = 40
    for k in range(n):
        cl.pub.publish(cl.command(k, fb=fb, accelerator=(k % 10) / 10, direction=1.0))
        r = cl.step(2, wait_sequence=k)
        assert r.success, r.message
        assert r.feedback.last_sequence == k
        assert r.feedback.stamp_ns == fb.stamp_ns + 2 * TICK_NS
        assert S.named(tuple(r.feedback.applied_inputs))["accelerator"] == (k % 10) / 10
        fb = r.feedback
    assert fb.commands_received == n and fb.commands_rejected == 0
    assert fb.commands_overwritten == 0 and h.ticks == 1 + 2 * n
    r = cl.step(1, command=cl.command(n, fb=fb, boom_lever=1.0))
    assert r.success and r.feedback.last_sequence == n
    t = r.feedback.stamp_ns
    time.sleep(0.1)
    assert cl.step(1).feedback.stamp_ns == t + TICK_NS  # sim time only advances on step
    last = cl.wait(lambda f: f.stamp_ns == t + TICK_NS)  # topic published after the response
    assert last.commands_received == n + 1


def test_lockstep_step_waits_for_a_later_topic_command(lockstep):
    h, cl = lockstep
    fb = cl.step(1).feedback
    t0 = time.monotonic()
    fut = cl.call(Step.Request(ticks=1, wait=True, wait_sequence=0, wait_timeout_s=3.0))
    time.sleep(0.3)
    assert not fut.done()
    cl.pub.publish(cl.command(0, fb=fb, boom_lever=0.5))
    end = time.monotonic() + 5.0
    while not fut.done():
        assert time.monotonic() < end
        time.sleep(0.001)
    r = fut.result()
    assert r.success and r.feedback.last_sequence == 0
    assert r.feedback.stamp_ns == fb.stamp_ns + TICK_NS
    assert time.monotonic() - t0 < 2.5
    t0 = time.monotonic()
    r = cl.step(1, wait_sequence=7)
    assert not r.success and "timeout" in r.message
    assert 1.5 < time.monotonic() - t0 < 4.5
    assert cl.step(1).feedback.stamp_ns == fb.stamp_ns + 2 * TICK_NS
    assert h.ticks == 3


def test_lockstep_wait_stress_no_lost_wakeup(lockstep):
    h, cl = lockstep
    fb = cl.step(1).feedback
    n = 200
    for k in range(n):
        fut = cl.call(Step.Request(ticks=1, wait=True, wait_sequence=k, wait_timeout_s=2.0))
        if k % 3:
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
    assert fb.commands_received == n and fb.commands_rejected == 0 and h.ticks == 1 + n


def test_lockstep_full_queue_refuses_explicitly(lockstep):
    _h, cl = lockstep
    fb = cl.step(1).feedback
    for k in range(6):  # queue holds 4
        cl.pub.publish(cl.command(k, fb=fb))
    r = cl.step(1, wait_sequence=5)
    assert r.success
    assert r.feedback.commands_received == 6 and r.feedback.commands_rejected == 2
    assert r.feedback.last_sequence == 3 and "queue full" in r.feedback.last_reject_reason


def test_lockstep_rejections_are_counted(lockstep):
    _h, cl = lockstep
    fb = cl.step(1).feedback
    cl.pub.publish(cl.command(5, fb=fb, accelerator=0.1))
    cl.pub.publish(cl.command(4, fb=fb, accelerator=0.1))  # sequence not increasing
    cl.pub.publish(cl.command(6, fb=fb, epoch=fb.epoch + 1))  # other epoch
    r = cl.step(1, wait_sequence=6)
    assert r.success and "queued command rejected" in r.message
    f = r.feedback
    assert f.last_sequence == 5 and f.commands_received == 3 and f.commands_rejected == 2
    assert "epoch" in f.last_reject_reason or "clock" in f.last_reject_reason
    r = cl.step(1, command=cl.command(7, fb=f, epoch=f.epoch + 1))
    assert not r.success and "rejected" in r.message
    assert r.feedback.stamp_ns == f.stamp_ns and r.feedback.commands_rejected == 3


def test_lockstep_expiry_applies_fallback(lockstep):
    _h, cl = lockstep
    fb = cl.step(1).feedback
    cl.pub.publish(cl.command(0, valid_s=0.05, fb=fb, accelerator=0.5, direction=1.0))
    r = cl.step(2, wait_sequence=0)
    assert r.success and r.feedback.command_state == MachineFeedbackMsg.COMMAND_ACTIVE
    r = cl.step(6)
    assert r.feedback.command_state == MachineFeedbackMsg.COMMAND_EXPIRED
    assert tuple(r.feedback.applied_inputs) == S.fallback_inputs()


class FailingBackend(MockMachineBackend):
    def __init__(self, fail_after):
        super().__init__(tick_ns=TICK_NS)
        self.fail_after = fail_after
        self.n = 0

    def step(self, ticks=1):
        self.n += ticks
        if self.n > self.fail_after:
            raise RuntimeError("physics exploded")
        return super().step(ticks)


def test_lockstep_backend_failure_fails_the_step_and_reports_error():
    with ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP), backend=FailingBackend(2)) as h:
        cl = Client(lockstep=True)
        try:
            assert cl.step(2).success
            r = cl.step(1)
            assert not r.success and "physics exploded" in r.message
            st = cl.wait_status(lambda s: s.level == DiagnosticStatus.ERROR)
            assert "physics exploded" in st.message
            r = cl.step(1)
            assert not r.success and "bridge failed" in r.message
            assert h.failed is not None
        finally:
            cl.close()


# ------------------------------------------------------------------ robustness
def test_realtime_rejects_nul_strings_and_huge_sequence(realtime):
    """A NUL inside a string would be cut in the slot (to a valid value): the front-end flags
    it and the host rejects it. rclpy publishers already cut strings at a NUL, so the slot is
    written here directly, as the front-end does for such a message (C++ publishers can send
    one). A sequence >= 2**63 does not fit feedback.last_sequence (int64): rejected, and the
    feedback stays readable."""
    h, cl = realtime
    fb = cl.wait(lambda f: True)
    off = shm.OFF_LATEST
    seq, w = shm.LATEST_HEAD.unpack_from(h._mm, off)
    shm.encode_cmd(h._mm, off + shm.LATEST_HEAD.size, shm.SlotCommand(
        fb.stamp_ns, 0, fb.stamp_ns + 10**9, fb.epoch, "sim", "wheel_loader/0.1\x00junk",
        [0.1], ["accelerator"]))
    shm.LATEST_HEAD.pack_into(h._mm, off, seq, w + 1)
    f = cl.wait(lambda f: f.commands_rejected == 1)
    assert "NUL" in f.last_reject_reason and f.last_sequence == -1
    cl.pub.publish(cl.command(2**63, accelerator=0.1))
    f = cl.wait(lambda f: f.commands_rejected == 2)
    assert "sequence" in f.last_reject_reason and f.last_sequence == -1
    cl.pub.publish(cl.command(3, accelerator=0.1))
    f = cl.wait(lambda f: f.last_sequence == 3)
    assert h.failed is None and f.commands_rejected == 2


def test_lockstep_huge_sequence_fails_the_step_only(lockstep):
    h, cl = lockstep
    fb = cl.step(1).feedback
    r = cl.step(1, command=cl.command(2**63, fb=fb, accelerator=0.1))
    assert not r.success and "sequence" in r.message
    r = cl.step(1, command=cl.command(0, fb=r.feedback, accelerator=0.1))
    assert r.success and r.feedback.last_sequence == 0 and h.failed is None


def test_realtime_physics_does_not_wait_on_a_slot_left_half_written(realtime):
    """The latest-command slot left odd (a front-end killed between its two stores): the
    physics keeps ticking without a command; the slot is taken once it is consistent."""
    h, cl = realtime
    fb = cl.wait(lambda f: True)
    off = shm.OFF_LATEST
    seq, w = shm.LATEST_HEAD.unpack_from(h._mm, off)
    shm.LATEST_HEAD.pack_into(h._mm, off, seq + 1, w + 1)  # odd, one new write
    t0 = h.ticks
    time.sleep(0.3)
    assert h.ticks >= t0 + 10 and h.latest_busy >= 10
    shm.LATEST_HEAD.pack_into(h._mm, off, seq, w)  # back as it was (nothing new)
    cl.pub.publish(cl.command(0, fb=fb, accelerator=0.2))
    cl.wait(lambda f: f.last_sequence == 0)


@pytest.mark.parametrize("mode", [BridgeMode.REALTIME, BridgeMode.LOCKSTEP])
def test_front_end_stops_when_the_host_dies_mid_feedback_write(mode):
    """The feedback seqlock left odd (host killed while writing): the front-end's readers give
    up after a bound, so it still sees the end of file and exits (no orphan spinning)."""
    h = ShmHost(BridgeConfig(mode=mode, status_period_s=0.2)).start()
    try:
        child = h._child
        h._stop.set()
        h._loop.join(timeout=5.0)
        seq = struct.unpack_from("<Q", h._mm, shm.OFF_FB)[0]
        struct.pack_into("<Q", h._mm, shm.OFF_FB, seq + 1)  # odd: "writing"
        h._ring(b"F")
        time.sleep(0.5)  # status timer and the feedback bell read the odd slot
        h._evt.close()  # as if the host process had died
        h._rpc.close()
        assert child.wait(timeout=10.0) == 0
    finally:
        h.stop()


def _children(pid: int) -> list[int]:
    try:
        return [int(x) for x in Path(f"/proc/{pid}/task/{pid}/children").read_text().split()]
    except FileNotFoundError:
        return []


def test_front_end_dies_with_a_killed_host():
    """SIGKILL of the host: the front-end gets SIGTERM (PR_SET_PDEATHSIG) or sees the end of
    file, and exits; nothing stays on the SIM domain."""
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    p = subprocess.Popen([sys.executable, "-m", "coaria.adapters.ros2.bridge", "--frontend",
                          "cpp", "--mode", "ros2_realtime"], env=env, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True)
    try:
        end = time.monotonic() + 30.0
        while time.monotonic() < end and "ready after" not in p.stdout.readline():
            pass
        kids = _children(p.pid)
        assert len(kids) == 1, kids
        p.kill()
        p.wait(timeout=10)
        end = time.monotonic() + 10.0
        while Path(f"/proc/{kids[0]}").exists():
            # a zombie (reaped by init later) has exited too
            stat = Path(f"/proc/{kids[0]}/stat").read_text() if Path(
                f"/proc/{kids[0]}/stat").exists() else ""
            if stat.split(") ", 1)[-1].startswith("Z"):
                break
            assert time.monotonic() < end, "front-end still running after the host was killed"
            time.sleep(0.05)
    finally:
        if p.poll() is None:
            p.kill()


@pytest.mark.parametrize("mode", [BridgeMode.REALTIME, BridgeMode.LOCKSTEP])
def test_host_fails_when_the_front_end_is_killed(mode):
    with ShmHost(BridgeConfig(mode=mode)) as h:
        h._child.kill()
        h._child.wait(timeout=5.0)
        end = time.monotonic() + 5.0
        while h.failed is None:
            assert time.monotonic() < end, "host did not notice the front-end exit"
            time.sleep(0.01)
        assert "front-end" in h.failed


# ------------------------------------------------------------------ CLI
def test_main_frontend_cpp_runs_and_stops_cleanly():
    """`python -m coaria.adapters.ros2.bridge --frontend cpp`: the rclpy module execs the
    ROS-free host; SIGTERM stops both processes, exit code 0, no segment left."""
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    p = subprocess.Popen([sys.executable, "-m", "coaria.adapters.ros2.bridge", "--frontend",
                          "cpp", "--mode", "ros2_lockstep"], env=env, stdout=subprocess.PIPE,
                         stderr=subprocess.STDOUT, text=True)
    try:
        lines = []
        end = time.monotonic() + 30.0
        while time.monotonic() < end:
            line = p.stdout.readline()
            lines.append(line)
            if "ready after" in line:
                break
        assert "executor=cpp" in lines[-1], lines
        cl = Client(lockstep=True)
        try:
            assert cl.step(3).success
        finally:
            cl.close()
        before = {q.name for q in Path("/dev/shm").glob(f"coaria_bridge_{p.pid}_*")}
        assert not before  # unlinked after attach
        p.send_signal(signal.SIGTERM)
        out, _ = p.communicate(timeout=20)
    finally:
        if p.poll() is None:
            p.kill()
    assert p.returncode == 0, out
    assert "stopped after 3 ticks" in out


# ------------------------------------------------------------------ Genesis (ros2-genesis image)
try:
    import genesis  # noqa: F401
    HAVE_GENESIS = True
except ImportError:
    HAVE_GENESIS = False


@pytest.mark.skipif(not HAVE_GENESIS, reason="Genesis not available (mock image)")
def test_genesis_lockstep_dig_matches_direct_path():
    """Tracker + dig policy over the C++ front-end, against the same loop without ROS on the
    same backend: same phases at the same simulation times, bit-identical commands."""
    from coaria.adapters.ros2.backend import make_backend
    from coaria.adapters.ros2.tracker import TrackerNode
    from coaria.control import TargetTracker, observation_from_feedback
    from coaria.policies.wheel_loader_dig import WheelLoaderDigPolicy
    period_ns = 20_000_000
    be = make_backend("genesis", TICK_NS, model="cad_wl", scenario="pile")
    be.connect()
    try:
        obs, tr, pol = be.observe(), TargetTracker(), WheelLoaderDigPolicy(period_ns)
        direct = []
        while pol.phase != "done" and len(direct) < 5000:
            cmd = tr.command(obs.machine, pol.act(observation_from_feedback(obs.machine)))
            direct.append((cmd.stamp.ns, cmd.sequence, cmd.values))
            be.send_command(cmd)
            obs = be.step(period_ns // TICK_NS)
        direct_log = list(pol.log)
    finally:
        be.disconnect()
    assert direct_log[-1][1] == "done"
    cmds = []
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis")
    with ShmHost(cfg, backend=be, spin_us=2000.0) as h:
        tn = TrackerNode(source="dig", drive="lockstep", period_ns=period_ns)
        tn.on_command = lambda c, fb: cmds.append((c.stamp.ns, c.sequence, c.values))
        with tn:
            end = time.monotonic() + 300.0
            while not tn.done:
                assert time.monotonic() < end, f"dig stuck in {tn.policy.phase}"
                time.sleep(0.05)
            log = list(tn.policy.log)
        assert h.rejected == 0 and tn.step_failures == 0 and h.failed is None
        assert h.prepares > 0  # the terrain part of each next tick ran early
    assert log == direct_log
    assert cmds == direct


# ------------------------------------------------------------------ prepare next tick
class PreparingBackend(MockMachineBackend):
    """Mock with a `prepare_next_tick` that records the order of steps and prepares."""

    def __init__(self, fail_prepare=False, prepare_delay=0.0):
        super().__init__(tick_ns=TICK_NS)
        self.events: list[str] = []
        self.fail_prepare = fail_prepare
        self.prepare_delay = prepare_delay

    def step(self, ticks=1):
        self.events.append("step")
        return super().step(ticks)

    def prepare_next_tick(self):
        self.events.append("prepare")
        time.sleep(self.prepare_delay)
        if self.fail_prepare:
            raise RuntimeError("injected prepare failure")
        return True


def _wait(pred, timeout=5.0):
    end = time.monotonic() + timeout
    while not pred():
        assert time.monotonic() < end, "timeout"
        time.sleep(0.01)


@pytest.mark.parametrize("spin_us", [0.0, 2000.0], ids=["block", "spin"])
@pytest.mark.parametrize("enabled", [True, False], ids=["prepare", "no-prepare"])
def test_lockstep_host_prepares_the_next_tick_after_each_reply(spin_us, enabled):
    be = PreparingBackend()
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, lockstep_prepare=enabled)
    with ShmHost(cfg, backend=be, spin_us=spin_us) as h:
        cl = Client(lockstep=True)
        try:
            fb = cl.step(1).feedback
            for k in range(4):
                r = cl.step(2, command=cl.command(k, fb=fb, accelerator=0.5))
                assert r.success
                fb = r.feedback
            r = cl.step(1, command=cl.command(4, fb=fb, epoch=fb.epoch + 1))  # rejected
            assert not r.success
            if enabled:
                _wait(lambda: h.prepares == 5)
                assert be.events == ["step", "prepare"] * 5
            else:
                time.sleep(0.2)
                assert h.prepares == 0 and be.events == ["step"] * 5
        finally:
            cl.close()


def test_lockstep_host_prepare_failure_fails_the_bridge():
    with ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP),
                 backend=PreparingBackend(fail_prepare=True)) as h:
        cl = Client(lockstep=True)
        try:
            assert cl.step(1).success  # answered before the prepare runs
            _wait(lambda: h.failed is not None)
            assert "injected prepare failure" in h.failed
            # the front-end learns it from the host's b"X" bell (its own thread)
            st = cl.wait_status(lambda s: s.level == DiagnosticStatus.ERROR)
            assert "injected prepare failure" in st.message
            r = cl.step(1)
            assert not r.success and "bridge failed" in r.message
        finally:
            cl.close()


@pytest.mark.parametrize("spin_us", [0.0, 2000.0], ids=["block", "spin"])
def test_lockstep_step_sent_during_a_failing_prepare_is_answered(spin_us):
    """The next request reaches the host while its prepare is still running (before the
    front-end has the b"X" bell): the host fails, then still answers that request with the
    failure instead of leaving it waiting until stop()."""
    be = PreparingBackend(fail_prepare=True, prepare_delay=0.3)
    with ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP), backend=be, spin_us=spin_us) as h:
        cl = Client(lockstep=True)
        try:
            assert cl.step(1).success
            r = cl.step(1, timeout=5.0)  # sent at once: the host is inside the prepare
            assert not r.success and "injected prepare failure" in r.message
            assert h.failed is not None and be.events == ["step", "prepare"]
            r = cl.step(1, timeout=5.0)  # later requests: refused, never stepped
            assert not r.success and "bridge failed" in r.message
            assert be.events == ["step", "prepare"]
        finally:
            cl.close()


@pytest.mark.parametrize("freeze", [False, True], ids=["library", "command-line"])
def test_host_gc_freeze_is_opt_in_and_undone_on_stop(freeze):
    import gc
    before = gc.get_freeze_count()  # another library may have frozen objects
    h = ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP), freeze_gc=freeze).start()
    try:
        assert (gc.get_freeze_count() > before) == freeze
    finally:
        h.stop()
    if freeze and before > 0:
        # something else had frozen objects first: kept (gc.unfreeze() would release theirs)
        assert gc.get_freeze_count() >= before
    else:
        assert gc.get_freeze_count() == before  # untouched, or undone in stop()


# ------------------------------------------------------------------ site machines

def _cad_available(name: str) -> bool:
    """The CAD site machines need assets/models (hidden in the Mock image coaria:ros2-jazzy)."""
    try:
        from coaria.robots.cad_models import CAD_MODELS
        return CAD_MODELS[name].available()
    except ImportError:
        return False


NEEDS_CAD_BACKHOE = pytest.mark.skipif(not _cad_available("cad_backhoe"),
                                       reason="assets/models (cad_backhoe) not mounted")


class FakeSiteJointBackend:
    """cad_backhoe's joint-level schema without Genesis: integrates the commanded work-joint
    rates (deterministic), reports the drive inputs as the drive encoders; joint_state /
    joint_state_indices as SiteJointBackend."""
    control_mode = "joint"
    is_site_machine = True

    def __init__(self, machine="cad_backhoe", with_indices=True):
        from coaria.backends.site_joint import drive_layout, site_joint_schema
        from coaria.robots.site_machines import site_machine
        spec = site_machine(machine)
        self.machine, self.layout = machine, drive_layout(machine)
        self.schema = self.joint_schema = site_joint_schema(machine)
        self.work_joints = tuple(spec.joints[r] for r in spec.joints)
        self.tick_ns = TICK_NS
        self.tick, self.epoch, self.cmd, self.last_seq = 0, 1, None, -1
        self.q = {j: 0.0 for j in self.work_joints}
        self.dq = dict.fromkeys(self.work_joints, 0.0)
        self.applied = self.schema.fallback_inputs()
        if not with_indices:
            self.joint_state_indices = None

    def machine_info(self):
        from coaria.backends.site_joint import site_machine_info
        return site_machine_info(self)

    def _stamp(self):
        return Stamp(self.tick * TICK_NS, ClockDomain.SIM, self.epoch)

    def connect(self):
        pass

    def disconnect(self):
        pass

    def send_command(self, cmd):
        if cmd.schema_id != self.schema.id or not cmd.valid_at(self._stamp()):
            raise ValueError("rejected by the fake site backend")
        if cmd.sequence <= self.last_seq:
            raise ValueError("sequence not increasing")
        self.schema.check_inputs(cmd.values)
        self.cmd, self.last_seq = cmd, cmd.sequence

    def _state(self):
        from coaria.core.machine import CommandState
        c = self.cmd
        if c is None:
            return CommandState.NO_COMMAND
        return CommandState.ACTIVE if c.valid_at(self._stamp()) else CommandState.EXPIRED

    def step(self, ticks=1):
        from coaria.core.machine import CommandState
        for _ in range(ticks):
            act = self._state() is CommandState.ACTIVE
            self.applied = self.cmd.values if act else self.schema.fallback_inputs()
            v = dict(zip([c.name for c in self.schema.inputs], self.applied, strict=True))
            for j in self.work_joints:
                self.dq[j] = v[j]
                self.q[j] += v[j] * TICK_NS / 1e9
            self.tick += 1
        return self.observe()

    def observe(self):
        from coaria.core.contracts import Observation, RobotState
        from coaria.core.machine import MachineFeedback
        S = self.schema
        vals = [0.0] * len(S.outputs)
        app = dict(zip([c.name for c in S.inputs], self.applied, strict=True))
        for j in self.work_joints:
            vals[S.output_index(f"{j}_position")] = self.q[j]
            vals[S.output_index(f"{j}_velocity")] = self.dq[j]
        for n in self.layout.names:
            vals[S.output_index(f"{n}_velocity")] = app[n]
        fb = MachineFeedback(self._stamp(), S.id, tuple(vals), self._state(), self.last_seq,
                             tuple(self.applied))
        return Observation(self._stamp(), RobotState(), machine=fb)

    def joint_state(self, obs):
        S, fb = self.schema, obs.machine
        return (self.work_joints,
                tuple(float(fb.values[S.output_index(f"{j}_position")]) for j in self.work_joints),
                tuple(float(fb.values[S.output_index(f"{j}_velocity")]) for j in self.work_joints))

    def joint_state_indices(self):
        S = self.schema
        return (self.work_joints,
                tuple(S.output_index(f"{j}_position") for j in self.work_joints),
                tuple(S.output_index(f"{j}_velocity") for j in self.work_joints))


def fake_site(machine="cad_backhoe", **kw):
    """The fake behind the sample_skid_drive converter (as `--joint-converter`)."""
    from coaria.joint_io import ConvertingBackend, load_converter
    inner = FakeSiteJointBackend(machine, **kw)
    return ConvertingBackend(inner, load_converter("sample_skid_drive", inner.machine_info()))


def site_signal(k: int, schema) -> dict[str, float]:
    """scripts/bench_site_signals.site_values with a travel component (drives move too)."""
    work = [c for c in schema.inputs if c.name not in ("vehicle_speed", "yaw_rate")]
    return {"vehicle_speed": 0.3 if (k // 7) % 2 == 0 else -0.2, "yaw_rate": 0.1,
            work[0].name: 0.25 * work[0].hi * (-1.0 if (k // 10) % 2 == 0 else 1.0),
            work[1].name: 0.25 * work[1].hi * (1.0 if (k // 5) % 2 == 0 else -1.0)}


def _fb_key(f):
    return (f.stamp_ns, f.epoch, f.clock_domain, f.schema_id, tuple(f.names), tuple(f.values),
            f.command_state, f.last_sequence, tuple(f.applied_inputs), f.commands_received,
            f.commands_rejected, f.commands_overwritten)


def _js_key(m):
    return (m.header.stamp.sec, m.header.stamp.nanosec, tuple(m.name), tuple(m.position),
            tuple(m.velocity))


def run_site_lockstep(bridge, ns, n=30, topic_every=3):
    """Lockstep run: commands in the request, every `topic_every`-th on the topic (waited
    for), one stale-sequence rejection; returns (feedback of the responses, joint_states
    published after each step)."""
    fbs, js = [], []
    with bridge as br:
        cl = Client(lockstep=True, ns=ns, schema=br.backend.schema)
        try:
            r = cl.step(1)
            assert r.success, r.message
            fb, fbs = r.feedback, [_fb_key(r.feedback)]
            for k in range(n):
                cmd = cl.command(k, fb=fb, valid_s=0.5, **site_signal(k, cl.schema))
                if k % topic_every == 0:
                    cl.pub.publish(cmd)
                    r = cl.step(2, wait_sequence=k)
                else:
                    r = cl.step(2, command=cmd)
                assert r.success, r.message
                fb = r.feedback
                fbs.append(_fb_key(fb))
            r = cl.step(1, command=cl.command(n - 1, fb=fb))  # stale sequence: rejected
            assert not r.success
            fbs.append(_fb_key(r.feedback))
            r = cl.step(30)  # expires: fallback
            fbs.append(_fb_key(r.feedback))
            last = r.feedback.stamp_ns
            end = time.monotonic() + 5.0
            while True:  # topics follow the response
                with cl.lock:  # the initial message (tick 0) may precede discovery
                    js = [_js_key(m) for m in cl.joint_states
                          if (m.header.stamp.sec, m.header.stamp.nanosec) != (0, 0)]
                if js and js[-1][0] * 10**9 + js[-1][1] == last:
                    break
                assert time.monotonic() < end, "joint_states of the last step missing"
                time.sleep(0.01)
        finally:
            cl.close()
    return fbs, js


@NEEDS_CAD_BACKHOE
def test_site_lockstep_matches_the_rclpy_bridge():
    """Same backend (fake cad_backhoe behind sample_skid_drive), same requests: the C++
    front-end answers with the same feedback and publishes the same joint_states (work joints
    by URDF name, position and velocity) as the rclpy bridge."""
    from coaria.adapters.ros2.bridge import SimBridge
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, machine="backhoe")
    py_fb, py_js = run_site_lockstep(SimBridge(cfg, backend=fake_site()), "backhoe")
    cpp_fb, cpp_js = run_site_lockstep(ShmHost(cfg, backend=fake_site()), "backhoe")
    assert py_fb[0][3] == "sample_skid_drive/0.1" and len(py_fb[0][4]) == 10
    assert cpp_fb == py_fb
    assert cpp_js == py_js
    names = cpp_js[-1][2]
    assert names == ("swing_joint", "boom_joint", "arm_joint", "bucket_joint")
    assert len(cpp_js[-1][4]) == 4 and any(v != 0.0 for v in cpp_js[1][3])
    assert len(cpp_js) == 1 + 30 + 1  # each stepped response (not the rejected request)


@NEEDS_CAD_BACKHOE
def test_site_realtime_publishes_joint_states():
    cfg = BridgeConfig(mode=BridgeMode.REALTIME, machine="backhoe")
    with ShmHost(cfg, backend=fake_site()) as h:
        assert h.js_map[0] == ("swing_joint", "boom_joint", "arm_joint", "bucket_joint")
        cl = Client(ns="backhoe", schema=h.backend.schema)
        try:
            cl.pub.publish(cl.command(0, valid_s=2.0, swing_joint_rate=0.5))
            fb = cl.wait(lambda f: f.last_sequence == 0 and dict(zip(
                f.names, f.values))["swing_joint_position"] > 0.05)
            assert fb.schema_id == "sample_skid_drive/0.1" and fb.commands_rejected == 0
            end = time.monotonic() + 5.0
            while True:
                with cl.lock:
                    m = cl.joint_states[-1] if cl.joint_states else None
                if m is not None and m.position[0] > 0.05:
                    break
                assert time.monotonic() < end
                time.sleep(0.01)
            assert list(m.name)[:2] == ["swing_joint", "boom_joint"] and m.velocity[0] == 0.5
        finally:
            cl.close()


@NEEDS_CAD_BACKHOE
def test_site_without_joint_states_option_and_wheel_loader_map():
    """--no-joint-states: nothing on joint_states; the wheel loader keeps the fixed joints
    (empty map in the header)."""
    with ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP, machine="backhoe",
                              publish_joint_states=False), backend=fake_site()) as h:
        assert not h.publish_joint_states
        hdr = shm.HEADER.unpack_from(h._mm, 0)
        assert hdr[1] == shm.VERSION == 2  # work joints in JS_MAP (not published here)
        cl = Client(lockstep=True, ns="backhoe", schema=h.backend.schema)
        try:
            assert cl.step(3).success
            time.sleep(0.3)
            assert cl.joint_states == []
            assert cl.node.count_publishers("/backhoe/joint_states") == 0
        finally:
            cl.close()
    with ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP)) as h:
        n_js = shm.JS_MAP.unpack_from(h._mm, shm.HEADER_JS_OFFSET)[0]
        assert h.js_map == () and n_js == 0 and h.publish_joint_states
        # VERSION 1 for the wheel loader: front-ends of images built before VERSION 2 attach
        assert shm.HEADER.unpack_from(h._mm, 0)[1] == shm.VERSION_V1 == 1
        cl = Client(lockstep=True)
        try:
            assert cl.step(2).success
            end = time.monotonic() + 5.0
            while not cl.joint_states:
                assert time.monotonic() < end
                time.sleep(0.01)
            m = cl.joint_states[-1]
            assert list(m.name) == ["articulation", "boom", "bucket"] and list(m.velocity) == []
        finally:
            cl.close()


@NEEDS_CAD_BACKHOE
def test_site_refusals():
    """joint_state() without joint_state_indices() and sensors are refused before anything
    starts; a front-end of another layout version refuses the segment (exit 3)."""
    with pytest.raises(ValueError, match="joint_state_indices"):
        ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP, machine="backhoe"),
                backend=fake_site(with_indices=False))
    with pytest.raises(ValueError, match="cameras"):
        ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP, cameras=("ego",)))
    with pytest.raises(ValueError, match="topic_map"):  # ROS remaps: rclpy front-end only
        ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP, machine="wl", topic_map="wl_example_names"))
    for version in (1, 3):  # 1 with a non-empty JS_MAP; 3: an unknown layout
        host = ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP, machine="backhoe"),
                       backend=fake_site())
        real = shm.VERSION
        try:
            shm.VERSION = version
            with pytest.raises(FrontendError) as e:
                host.start()
            assert e.value.returncode == 3
        finally:
            shm.VERSION = real
        assert not segments()


def _bad_js_map(n_out, kind):
    """JS_MAP fields the front-end must refuse (js_map_ok): written raw, past pack_js_map."""
    names = bytearray(shm.MAX_CH * shm.NAME_LEN)
    names[:shm.NAME_LEN] = b"x" * shm.NAME_LEN  # no NUL in the slot
    if kind != "name":
        names[:shm.NAME_LEN] = shm.enc("swing_joint", shm.NAME_LEN)
    pos = [n_out if kind == "pos" else 0] + [-1] * (shm.MAX_CH - 1)
    vel = [-1 if kind == "vel" else 1] + [-1] * (shm.MAX_CH - 1)
    n = shm.MAX_CH + 1 if kind == "count" else 1
    return (n, 0, bytes(names), *pos, *vel)


@NEEDS_CAD_BACKHOE
@pytest.mark.parametrize("kind", ["name", "pos", "vel", "count"])
def test_front_end_refuses_a_bad_joint_states_map(monkeypatch, kind):
    """An unterminated name, an index outside the feedback values (or negative) or more than
    MAX_CH joints: layout mismatch (exit 3), nothing left in /dev/shm."""
    host = ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP, machine="backhoe"),
                   backend=fake_site())
    n_out = len(host.schema.outputs)
    monkeypatch.setattr(shm, "pack_js_map", lambda *_: _bad_js_map(n_out, kind))
    with pytest.raises(FrontendError) as e:
        host.start()
    assert e.value.returncode == 3
    assert not segments()


def test_bridge_cli_accepts_a_site_machine_with_cpp_but_not_its_sensors():
    import coaria.adapters.ros2.bridge as bridge_mod
    assert bridge_mod.main(["--frontend", "cpp", "--backend", "genesis", "--model",
                            "cad_backhoe", "--joint-converter", "sample_skid_drive",
                            "--sensor-suite", "cad_backhoe_basic/0.1"]) == 2


def test_cpp_refuses_a_joint_converter_for_the_wheel_loader(capsys):
    """The wheel loader behind a joint converter has no parity test on this front-end: refused
    before a backend is built (site machines only)."""
    with pytest.raises(ValueError, match="site machines"):
        ShmHost(BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_wl",
                             joint_converter="identity"))
    import coaria.adapters.ros2.bridge as bridge_mod
    assert bridge_mod.main(["--frontend", "cpp", "--mode", "ros2_lockstep", "--backend",
                            "genesis", "--model", "cad_wl", "--joint-converter",
                            "sample_wl_drive"]) == 2
    assert "only for the site machines" in capsys.readouterr().err


@pytest.mark.skipif(not HAVE_GENESIS, reason="Genesis not available (mock image)")
def test_genesis_site_backhoe_kinematic_lockstep_matches_the_rclpy_bridge():
    """Genesis cad_backhoe (kinematic) behind sample_skid_drive, built from the config by each
    bridge: same feedback and joint_states for the same requests."""
    from coaria.adapters.ros2.bridge import SimBridge
    from coaria.robots.cad_models import CAD_MODELS
    if not CAD_MODELS["cad_backhoe"].available():
        pytest.skip("assets/models (cad_backhoe) absent")
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_backhoe",
                       machine="backhoe", joint_converter="sample_skid_drive",
                       motion="kinematic")
    py_fb, py_js = run_site_lockstep(SimBridge(cfg), "backhoe", n=60)
    cpp_fb, cpp_js = run_site_lockstep(ShmHost(cfg), "backhoe", n=60)
    assert py_fb[0][3] == "sample_skid_drive/0.1"
    assert cpp_fb == py_fb
    assert cpp_js == py_js
    assert "swing_joint" in cpp_js[-1][2] and any(v != 0.0 for v in cpp_js[-2][3])
