"""The scene bridge through ROS: several machines, one clock. Runs where rclpy and the services of
coaria_msgs are importable (scripts/ros2_docker.sh), skipped elsewhere. The bridge and the client
own a Context each and talk over DDS on the SIM domain."""
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

try:
    import rclpy
    from coaria_msgs.srv import SceneReset, SceneStep
except ImportError as e:
    pytest.skip(f"ROS 2 (rclpy + coaria_msgs with SceneStep) not available: {e}",
                allow_module_level=True)

from coaria_msgs.msg import MachineCommand as CommandMsg
from coaria_msgs.msg import MachineFeedback as FeedbackMsg
from diagnostic_msgs.msg import DiagnosticStatus
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from ros2_first_call import request_seen
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from coaria.adapters.ros2.bridge import FEEDBACK_QOS, LOCKSTEP_COMMAND_QOS, STATUS_QOS
from coaria.adapters.ros2.config import BridgeMode, DomainError
from coaria.adapters.ros2.mapping import command_to_msg
from coaria.adapters.ros2.scene_bridge import SceneBridge
from coaria.adapters.ros2.scene_config import SceneBridgeConfig
from coaria.backends.mock_scene import MockScene
from coaria.core.contracts import ClockDomain, Stamp

MACHINES = (("a", "m1"), ("b", "m2"), ("c", "m1"))
ROOT = Path(__file__).parents[1]


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
                 "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}.items():
        monkeypatch.setenv(k, v)


def until(pred, what, timeout=10.0):
    end = time.monotonic() + timeout
    while not (r := pred()):
        assert time.monotonic() < end, f"timeout: {what}"
        time.sleep(0.005)
    return r


class Client:
    def __init__(self, schemas):
        self.schemas = schemas
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = Node("scene_client", context=self.ctx)
        self.fb, self.js, self.clock, self.status = {}, {}, [], []
        self.pub = {}
        for m in schemas:
            n.create_subscription(FeedbackMsg, f"/{m}/feedback",
                                  lambda x, m=m: self.fb.setdefault(m, []).append(x),
                                  FEEDBACK_QOS)
            n.create_subscription(JointState, f"/{m}/joint_states",
                                  lambda x, m=m: self.js.__setitem__(m, x), 10)
            self.pub[m] = n.create_publisher(CommandMsg, f"/{m}/command", LOCKSTEP_COMMAND_QOS)
        n.create_subscription(Clock, "/clock", self.clock.append, rclpy.qos.qos_profile_sensor_data)
        n.create_subscription(DiagnosticStatus, "/sim/bridge_status", self.status.append,
                              STATUS_QOS)
        self.step_cli = n.create_client(SceneStep, "/sim/step")
        self.reset_cli = n.create_client(SceneReset, "/sim/reset")
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(n)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()

    def wait_matched(self, bridge, lockstep):
        until(lambda: all(p.get_subscription_count() for p in self.pub.values()), "commands")
        for cli in [self.reset_cli] + [self.step_cli] * lockstep:
            until(cli.service_is_ready, cli.srv_name)
            until(lambda c=cli: request_seen(bridge.node, self.node, c),
                  "client seen by the bridge")
        until(lambda: len(self.fb) == len(self.schemas), "first feedback")

    def command(self, m, seq, at=None, valid_s=1.0, epoch=None, frac=0.5):
        f = at or self.fb[m][-1]
        s = self.schemas[m]
        st = Stamp(f.stamp_ns, ClockDomain.SIM, f.epoch if epoch is None else epoch)
        return command_to_msg(s.command(st, st.ns + int(valid_s * 1e9), seq,
                                        **{c.name: frac * c.hi for c in s.inputs}))

    def call(self, cli, req, timeout=20.0):
        fut = cli.call_async(req)
        until(fut.done, cli.srv_name, timeout)
        return fut.result()

    def step(self, ticks=1, commands=None, wait=None, timeout_s=3.0):
        commands, wait = commands or {}, wait or {}
        return self.call(self.step_cli, SceneStep.Request(
            ticks=ticks, machines=list(commands), commands=list(commands.values()),
            wait_machines=list(wait), wait_sequences=list(wait.values()),
            wait_timeout_s=timeout_s))

    def close(self):
        self.ex.shutdown(timeout_sec=2.0)
        self.th.join(timeout=5.0)
        self.node.destroy_node()
        rclpy.shutdown(context=self.ctx)


class Slow(MockScene):
    """A mock that can fail or diverge on demand."""
    fail = diverge = False

    def step(self, ticks=1):
        if self.fail:
            raise OSError("broken")
        if self.diverge:
            self.machines["b"].q["boom_joint"] = float("nan")
        return super().step(ticks)


def hosted(mode, **kw):
    scene = Slow(MACHINES)
    br = SceneBridge(scene, SceneBridgeConfig(mode=mode, status_period_s=0.1, **kw))
    br.start()
    cl = Client({n: m.schema for n, m in scene.machines.items()})
    cl.wait_matched(br, mode is BridgeMode.LOCKSTEP)
    return br, cl


@pytest.fixture
def lockstep():
    br, cl = hosted(BridgeMode.LOCKSTEP, lockstep_queue=4)
    yield br, cl
    cl.close()
    br.stop()


@pytest.fixture
def realtime():
    br, cl = hosted(BridgeMode.REALTIME)
    yield br, cl
    cl.close()
    br.stop()


# ------------------------------------------------------------------ lockstep
def test_every_machine_has_its_own_topics_and_one_clock(lockstep):
    _, cl = lockstep
    r = cl.step(3, {"a": cl.command("a", 0), "b": cl.command("b", 7)})
    assert r.success and list(r.machines) == ["a", "b", "c"]
    assert [f.schema_id for f in r.feedback] == ["m1_joints/0.1", "m2_joints/0.1",
                                                 "m1_joints/0.1"]
    assert [f.last_sequence for f in r.feedback] == [0, 7, -1]
    assert [f.command_state for f in r.feedback] == [1, 1, 0]
    assert {f.stamp_ns for f in r.feedback} == {30_000_000}
    until(lambda: all(cl.fb[m][-1].stamp_ns == 30_000_000 for m in "abc"), "feedback topics")
    until(lambda: cl.clock and cl.clock[-1].clock.nanosec == 30_000_000, "/clock")
    until(lambda: len(cl.js) == 3 and cl.js["a"].header.stamp.nanosec == 30_000_000, "joints")
    assert list(cl.js["a"].name) == ["boom_joint", "tool_joint"]
    assert cl.js["a"].position[0] > 0 and cl.js["c"].position[0] == 0


def test_same_result_as_the_scene_stepped_directly(lockstep):
    _, cl = lockstep
    scene = MockScene(MACHINES)
    scene.connect()
    obs = scene.reset()  # epoch 2, as after the reset of the bridge
    r = cl.call(cl.reset_cli, SceneReset.Request())
    for k in range(20):
        fracs = {m: 0.1 * (i + 1) * (-1) ** (k // 5) for i, m in enumerate("abc")}
        at = dict(zip(r.machines, r.feedback, strict=True))
        r = cl.step(5, {m: cl.command(m, k, at=at[m], frac=f) for m, f in fracs.items()})
        assert r.success, r.message
        for m, f in fracs.items():
            s, st = scene.machines[m].schema, obs[m].stamp
            scene.machines[m].send_command(s.command(
                st, st.ns + 10**9, k, **{c.name: f * c.hi for c in s.inputs}))
        obs = scene.step(5)
        assert [tuple(f.values) for f in r.feedback] == [o.machine.values for o in obs.values()]
        assert r.feedback[0].stamp_ns == obs["a"].stamp.ns


def test_step_waits_for_the_topic_commands_of_several_machines(lockstep):
    br, cl = lockstep
    cl.pub["a"].publish(cl.command("a", 3))
    threading.Timer(0.3, lambda: cl.pub["b"].publish(cl.command("b", 5))).start()
    r = cl.step(1, wait={"a": 3, "b": 5})
    assert r.success and [f.last_sequence for f in r.feedback] == [3, 5, -1]
    r = cl.step(1, wait={"a": 3, "c": 9}, timeout_s=0.2)
    assert not r.success and "timeout" in r.message and "c 9" in r.message
    assert "a 3" not in r.message and br.ticks == 1  # no step


def test_a_waiting_step_is_answered_when_the_bridge_stops():
    br, cl = hosted(BridgeMode.LOCKSTEP)
    try:
        fut = cl.step_cli.call_async(SceneStep.Request(
            ticks=1, wait_machines=["a"], wait_sequences=[9], wait_timeout_s=30.0))
        until(lambda: br._waiters, "the step waits")
        t0 = time.monotonic()
        br.stop()
        assert time.monotonic() - t0 < 5.0 and br.ticks == 0
        r = until(fut.done, "answer") and fut.result()
        assert not r.success and r.message == "the bridge is stopping"
    finally:
        cl.close()
        br.stop()


def test_refused_requests_do_not_step(lockstep):
    br, cl = lockstep
    ok = cl.command("a", 0)
    bad = cl.command("b", 0)
    bad.values = [9.0] + list(bad.values[1:])
    for r, text in ((cl.step(0), "ticks"), (cl.step(1, {"x": ok}), "unknown machine 'x'"),
                    (cl.step(1, {"b": ok}), "b: request command rejected"),
                    (cl.step(1, {"a": ok, "b": bad}), "b: request command rejected"),
                    (cl.call(cl.step_cli, SceneStep.Request(ticks=1, machines=["a"])), "length"),
                    (cl.call(cl.step_cli, SceneStep.Request(
                        ticks=1, machines=["a", "a"], commands=[ok, ok])), "twice")):
        assert not r.success and text in r.message, r.message
        assert br.ticks == 0
    # the malformed command of b kept the one of a from being applied
    assert cl.step(1, {"a": ok}).success


def test_counters_and_queue_belong_to_their_machine(lockstep):
    _, cl = lockstep
    at = cl.fb["a"][-1]
    for k in range(6):  # the queue holds 4
        cl.pub["a"].publish(cl.command("a", k, at=at))
    r = cl.step(1, wait={"a": 5})
    a, b, _ = r.feedback
    assert r.success and a.commands_received == 6 and a.commands_rejected == 2
    assert "queue full" in a.last_reject_reason and a.last_sequence == 3
    assert (b.commands_received, b.commands_rejected, b.last_reject_reason) == (0, 0, "")


def test_reset_in_lockstep(lockstep):
    br, cl = lockstep
    r = cl.step(2, {m: cl.command(m, 4) for m in "abc"})
    old = r.feedback[0]
    cl.pub["a"].publish(cl.command("a", 5, at=old))
    until(lambda: len(br.machines["a"].fifo), "queued command")
    r = cl.call(cl.reset_cli, SceneReset.Request())
    assert r.success and r.epoch == old.epoch + 1 and list(r.machines) == ["a", "b", "c"]
    assert all(f.stamp_ns == 0 and f.last_sequence == -1 and not any(f.values)
               for f in r.feedback)
    assert br.commands_flushed == 1
    cl.pub["a"].publish(cl.command("a", 6, at=old))  # of the old epoch: refused, not seen
    r2 = cl.step(1, wait={"a": 6}, timeout_s=0.3)
    assert not r2.success and r2.feedback[0].commands_rejected == 1
    # sequences start again
    assert cl.step(1, {"a": cl.command("a", 0, at=r.feedback[0])}).success


# ------------------------------------------------------------------ realtime
def test_realtime_moves_and_expires_per_machine(realtime):
    br, cl = realtime
    cl.pub["a"].publish(cl.command("a", 0, valid_s=0.3))
    cl.pub["b"].publish(cl.command("b", 0, valid_s=30.0))
    until(lambda: cl.fb["a"][-1].command_state == 1, "a active")
    until(lambda: cl.fb["a"][-1].command_state == 2, "a expired")
    until(lambda: cl.fb["b"][-1].command_state == 1, "b active")
    assert cl.fb["b"][-1].command_state == 1 and cl.fb["c"][-1].command_state == 0
    stamps = [f.stamp_ns for f in cl.fb["c"]]
    assert stamps == sorted(stamps) and br.ticks > 20


def test_realtime_reset(realtime):
    br, cl = realtime
    until(lambda: br.ticks > 20, "ticks")
    epoch = cl.fb["a"][-1].epoch
    r = cl.call(cl.reset_cli, SceneReset.Request(seed=3))
    assert r.success and r.epoch == epoch + 1 and r.feedback[0].stamp_ns == 0
    until(lambda: cl.fb["b"][-1].epoch == epoch + 1 and cl.fb["b"][-1].stamp_ns > 0, "goes on")
    cl.pub["b"].publish(cl.command("b", 0, epoch=epoch))
    until(lambda: cl.fb["b"][-1].commands_rejected == 1, "old epoch refused")


@pytest.mark.parametrize(("flag", "text"), [("fail", "OSError: broken"),
                                            ("diverge", "b: non-finite")])
def test_a_failure_is_reported_and_stops_everything(realtime, flag, text):
    br, cl = realtime
    setattr(br.scene, flag, True)
    until(lambda: cl.status and cl.status[-1].level == DiagnosticStatus.ERROR, "ERROR status")
    assert text in cl.status[-1].message and text in br.failed
    ticks = br.ticks
    r = cl.call(cl.reset_cli, SceneReset.Request())
    assert not r.success and "bridge failed" in r.message and br.ticks == ticks


# ------------------------------------------------------------------ start
def test_status_and_domain(lockstep, monkeypatch):
    _, cl = lockstep
    s = until(lambda: cl.status, "status")[-1]
    values = {v.key: v.value for v in s.values}
    assert s.level == DiagnosticStatus.OK and values["machines"] == "a,b,c"
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")
    with pytest.raises(DomainError):
        SceneBridge(MockScene(MACHINES))


@pytest.mark.parametrize("args", [("--backend", "mock"), ("--motion", "kinematic")])
def test_command_line_with_the_shipped_file(args):
    if "mock" not in args:
        pytest.importorskip("trimesh")
        from coaria.robots.cad_models import CAD_MODELS
        if not CAD_MODELS["cad_wl"].available():
            pytest.skip("assets/models not present")
    p = subprocess.Popen(
        [sys.executable, "-m", "coaria.adapters.ros2.scene_bridge", "--config",
         "configs/sim/free_scene.toml", "--mode", "ros2_lockstep", *args], cwd=ROOT,
        env=os.environ | {"PYTHONUNBUFFERED": "1"}, stdout=subprocess.PIPE,
        stderr=subprocess.STDOUT, text=True)
    out = []
    try:
        for line in p.stdout:
            out.append(line)
            if "ready after" in line:
                break
        assert "ready after" in out[-1], "".join(out)
        p.send_signal(signal.SIGTERM)
        out += p.communicate(timeout=30)[0].splitlines()
    finally:
        p.kill()
    assert p.returncode == 0, out
    text = "\n".join(out)
    assert "/digger_2: cad_backhoe" in text and "stopped, ticks=0" in text
