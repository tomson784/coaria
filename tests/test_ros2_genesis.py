"""SIM bridge hosting the Genesis wheel loader. Runs in the coaria:ros2-genesis image
(scripts/ros2_docker.sh test-genesis); skipped where rclpy / coaria_msgs or Genesis is missing.

One Genesis build per module (`be`, cad_wl, machine mode, headless, CPU). Each SimBridge connects
it again (new epoch, terrain rebuilt from the config). The scenario is switched between tests by
setting `be.cfg.pile_center` before the bridge connects (test-only shortcut; `reset` rebuilds
the terrain from the config, so no scene rebuild is needed).

Thresholds are loose sanity bounds of provisional drive parameters (as in
tests/test_genesis_machine.py), not real-machine data."""
import threading
import time

import pytest
from ros2_first_call import step_ready

from coaria.adapters.ros2.backend import FLAT_PILE_CENTER, make_backend
from coaria.control import TargetTracker, observation_from_feedback
from coaria.core.contracts import ClockDomain, Stamp
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
from coaria.policies.wheel_loader_dig import WheelLoaderDigPolicy

# Skip by marker, not by a module-level pytest.skip: in the ROS image the launch_testing pytest
# plugin turns a module-level skip into "no tests collected" for the whole session (pytest 7.4.4,
# observed 2026-12-07).
try:  # any ImportError means "no ROS here" / "no Genesis here"
    import genesis  # noqa: F401
    import rclpy
    import torch  # noqa: F401
    from coaria_msgs.msg import MachineCommand as MachineCommandMsg
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from coaria_msgs.srv import Step
    from diagnostic_msgs.msg import DiagnosticStatus
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions

    from coaria.adapters.ros2 import bridge as bridge_mod
    from coaria.adapters.ros2.bridge import (
        FEEDBACK_QOS,
        LOCKSTEP_COMMAND_QOS,
        STATUS_QOS,
        SimBridge,
    )
    from coaria.adapters.ros2.config import BridgeConfig, BridgeMode
    from coaria.adapters.ros2.mapping import command_to_msg
    from coaria.adapters.ros2.tracker import TrackerNode
    MISSING = ""
except ImportError as e:
    MISSING = str(e)

pytestmark = pytest.mark.skipif(bool(MISSING), reason="ROS 2 (rclpy + coaria_msgs) or Genesis "
                                f"not available: {MISSING}")

SIM_ENV = {"ROS_DOMAIN_ID": "42", "COARIA_SIM_DOMAIN_IDS": "42",
           "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST"}
TICK_NS = 10_000_000
PERIOD_NS = 20_000_000
DIG_PHASES = ["approach", "crowd", "curl", "reverse", "dump_raise", "dump", "done"]
PILE_CENTER = (13.0, 0.0)  # GenesisWLConfig default


@pytest.fixture(autouse=True)
def sim_domain(monkeypatch):
    for k, v in SIM_ENV.items():
        monkeypatch.setenv(k, v)


@pytest.fixture(scope="module")
def be():
    b = make_backend("genesis", TICK_NS, model="cad_wl", scenario="flat")
    yield b
    if b._connected:
        b.disconnect()


def _site_backhoe_available() -> bool:
    try:
        from coaria.robots.cad_models import CAD_MODELS
    except ImportError:  # numpy / trimesh missing (Core-only venv)
        return False
    return CAD_MODELS["cad_backhoe"].available()


def scenario(be, name):
    be.cfg.pile_center = FLAT_PILE_CENTER if name == "flat" else PILE_CENTER


def out(fb):
    return S.named(tuple(fb.values), outputs=True)


class Client:
    """Test-side node in its own Context: commands, step service, feedback and status."""

    def __init__(self, lockstep=False):
        self.ctx = Context()
        rclpy.init(context=self.ctx, domain_id=42, signal_handler_options=SignalHandlerOptions.NO)
        self.node = Node("coaria_test_genesis_client", context=self.ctx)
        self.lock = threading.Lock()
        self.feedback = []
        self.status = []
        self.node.create_subscription(MachineFeedbackMsg, "/wheel_loader/feedback",
                                      self._on_fb, FEEDBACK_QOS)
        self.node.create_subscription(DiagnosticStatus, "/wheel_loader/bridge_status",
                                      self._on_status, STATUS_QOS)
        self.pub = self.node.create_publisher(MachineCommandMsg, "/wheel_loader/command",
                                              LOCKSTEP_COMMAND_QOS if lockstep else 10)
        self.step_cli = self.node.create_client(Step, "/wheel_loader/step") if lockstep else None
        self.ex = SingleThreadedExecutor(context=self.ctx)
        self.ex.add_node(self.node)
        self.th = threading.Thread(target=self.ex.spin, daemon=True)
        self.th.start()
        end = time.monotonic() + 10.0
        while self.pub.get_subscription_count() < 1:
            assert time.monotonic() < end, "bridge subscription not discovered"
            time.sleep(0.01)

    def _on_fb(self, m):
        with self.lock:
            self.feedback.append(m)

    def _on_status(self, m):
        with self.lock:
            self.status.append(m)

    def latest(self):
        with self.lock:
            return self.feedback[-1] if self.feedback else None

    def wait(self, pred, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            fb = self.latest()
            if fb is not None and pred(fb):
                return fb
            time.sleep(0.005)
        raise AssertionError(f"timeout; last feedback: {self.latest()}")

    def wait_status(self, pred, timeout=10.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            with self.lock:
                hit = [s for s in self.status if pred(s)]
            if hit:
                return hit[-1]
            time.sleep(0.01)
        raise AssertionError(f"timeout; status: {self.status[-1:] if self.status else None}")

    def command(self, seq, fb, valid_s=0.1, epoch=None, **values):
        st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch if epoch is None else epoch)
        return command_to_msg(S.command(st, st.ns + int(valid_s * 1e9), seq, **values))

    def step(self, ticks=1, command=None, wait_sequence=None, timeout=30.0):
        assert step_ready(self.step_cli)
        req = Step.Request(ticks=ticks)
        if command is not None:
            req.with_command, req.command = True, command
        if wait_sequence is not None:
            req.wait, req.wait_sequence, req.wait_timeout_s = True, wait_sequence, 5.0
        fut = self.step_cli.call_async(req)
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


class Driver:
    """Lockstep: one 100 ms command per 20 ms of sim time, carried in the step request."""

    def __init__(self, cl):
        self.cl, self.seq = cl, 0
        r = cl.step(1)
        assert r.success, r.message
        self.fb = r.feedback

    def run(self, seconds, **inputs):
        for _ in range(round(seconds * 50)):
            self.seq += 1
            r = self.cl.step(2, command=self.cl.command(self.seq, self.fb, **inputs))
            assert r.success, r.message
            assert r.feedback.stamp_ns == self.fb.stamp_ns + 2 * TICK_NS  # exact sim time
            assert r.feedback.last_sequence == self.seq
            self.fb = r.feedback
        return out(self.fb)


@pytest.fixture
def lockstep(be):
    scenario(be, "flat")
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis"), backend=be) as br:
        cl = Client(lockstep=True)
        yield br, cl
        cl.close()


# ------------------------------------------------------------------ lockstep
def test_lockstep_round_trip_status_and_boom(lockstep, be):
    br, cl = lockstep
    st = cl.wait_status(lambda s: s.level == DiagnosticStatus.OK)  # transient local: "ready"
    vals = {kv.key: kv.value for kv in st.values}
    assert vals["backend"] == "genesis" and vals["model"] == "cad_wl"
    assert float(vals["connect_s"]) > 0
    d = Driver(cl)
    assert d.fb.schema_id == "wheel_loader/0.1" and d.fb.clock_domain == "sim"
    assert d.fb.command_state == MachineFeedbackMsg.COMMAND_NO_COMMAND
    b0 = d.run(0.2)["boom_angle"]
    o = d.run(2.0, accelerator=1.0, boom_lever=1.0)
    assert d.fb.command_state == MachineFeedbackMsg.COMMAND_ACTIVE
    assert o["boom_angle"] > b0 + 0.3  # boom lever raises the boom
    assert o["pump_pressure"] > be.drive.p.standby_bar  # the boom carries its weight
    b1 = o["boom_angle"]
    o = d.run(1.0)  # lever released: the boom holds
    assert abs(o["boom_angle"] - b1) < 0.03
    assert d.fb.commands_rejected == 0 and br.failed is None


def test_lockstep_accelerate_then_brake(lockstep):
    _br, cl = lockstep
    d = Driver(cl)
    o = d.run(3.0, accelerator=1.0, direction=1.0)
    assert o["vehicle_speed"] > 3.0 and o["engine_speed"] > 1800.0
    o = d.run(4.0, service_brake=1.0)
    assert abs(o["vehicle_speed"]) < 0.05 and o["direction_state"] == 0.0


def test_lockstep_expiry_applies_fallback(lockstep):
    _br, cl = lockstep
    fb = cl.step(1).feedback
    cl.pub.publish(cl.command(0, fb, valid_s=0.05, accelerator=0.5, direction=1.0))
    r = cl.step(2, wait_sequence=0)
    assert r.success and r.feedback.command_state == MachineFeedbackMsg.COMMAND_ACTIVE
    r = cl.step(6)  # 80 ms after the stamp: expired
    assert r.feedback.command_state == MachineFeedbackMsg.COMMAND_EXPIRED
    assert tuple(r.feedback.applied_inputs) == S.fallback_inputs()  # brake on, neutral


def test_lockstep_rejections_are_counted(lockstep):
    br, cl = lockstep
    fb = cl.step(1).feedback
    stale0 = br.channel.fifo.stale
    cl.pub.publish(cl.command(5, fb, accelerator=0.1))
    cl.pub.publish(cl.command(4, fb, accelerator=0.1))  # sequence not increasing
    cl.pub.publish(cl.command(6, fb, epoch=fb.epoch + 1))  # other epoch
    cl.pub.publish(cl.command(7, fb, accelerator=0.1))
    # topic commands are bound to the bridge's epoch: the other-epoch command is
    # refused on arrival and its sequence is not seen (waiting for 6 would time out); 7 arrives
    # after it (reliable, in order)
    r = cl.step(1, wait_sequence=7)
    assert r.success  # queued commands are rejected one by one; the step still runs
    f = r.feedback
    assert f.last_sequence == 7 and f.commands_received == 4 and f.commands_rejected == 2
    assert br.channel.fifo.stale == stale0 + 1  # the other-epoch one, refused before the backend
    assert "sequence" in f.last_reject_reason  # seq 4, refused by the backend in the step
    # a rejected command in the request does not step
    r = cl.step(1, command=cl.command(8, f, epoch=f.epoch + 1))
    assert not r.success and r.feedback.stamp_ns == f.stamp_ns
    assert r.feedback.commands_rejected == 3


def test_lockstep_raise_lower_over_ros(be):
    scenario(be, "flat")
    boom = []
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis"), backend=be) as br:
        tn = TrackerNode(source="raise_lower", drive="lockstep", period_ns=PERIOD_NS)
        tn.on_command = lambda c, fb: boom.append(S.named(fb.values, outputs=True)["boom_angle"])
        with tn:
            end = time.monotonic() + 300.0
            while not tn.done:
                assert time.monotonic() < end, f"raise_lower stuck in {tn.policy.phase}"
                time.sleep(0.05)
            phases = [ph for _, ph in tn.policy.log]
        assert br.rejected == 0 and tn.step_failures == 0 and br.failed is None
    assert phases == ["stop", "raise", "lower", "reverse", "done"]
    assert max(boom) > tn.policy.p.raise_boom - 0.06


def direct_dig_run(be):
    """The same loop without ROS on the same backend: tracker + dig policy every 20 ms."""
    be.connect()
    try:
        obs, tr, pol = be.observe(), TargetTracker(), WheelLoaderDigPolicy(PERIOD_NS)
        cmds = []
        while pol.phase != "done" and len(cmds) < 5000:
            cmd = tr.command(obs.machine, pol.act(observation_from_feedback(obs.machine)))
            cmds.append((cmd.stamp.ns, cmd.sequence, cmd.values))
            be.send_command(cmd)
            obs = be.step(PERIOD_NS // be.tick_ns)
        return cmds, pol.log
    finally:
        be.disconnect()


def test_lockstep_dig_on_pile_matches_direct_path(be):
    scenario(be, "pile")
    direct_cmds, direct_log = direct_dig_run(be)
    assert [ph for _, ph in direct_log] == DIG_PHASES
    cmds = []
    with SimBridge(BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis"), backend=be) as br:
        tn = TrackerNode(source="dig", drive="lockstep", period_ns=PERIOD_NS)
        tn.on_command = lambda c, fb: cmds.append((c.stamp.ns, c.sequence, c.values))
        with tn:
            end = time.monotonic() + 300.0
            while not tn.done:
                assert time.monotonic() < end, f"dig stuck in {tn.policy.phase}"
                time.sleep(0.05)
            log = list(tn.policy.log)
        assert br.rejected == 0 and tn.step_failures == 0 and br.failed is None
        assert br.prepares > 0  # the terrain part of each next tick ran early
    assert log == direct_log  # same phases at the same simulation times
    # bit-identical commands: Genesis on the CPU is deterministic across reconnects here, and
    # the ROS lockstep path adds no difference
    assert cmds == direct_cmds


def test_lockstep_joint_converter_drives_forward(be):
    """The topic carries the sample converter's signal; Genesis gets joint-level
    commands (wheel spin, joint rates) and the feedback reports the wheel encoders."""
    scenario(be, "flat")
    be.set_control_mode("joint")
    try:
        cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis",
                           joint_converter="sample_wl_drive")
        with SimBridge(cfg, backend=be) as br:
            assert br.schema.id == "sample_wl_drive/0.1"
            cl = Client(lockstep=True)
            try:
                r = cl.step(1)
                assert r.success, r.message
                fb = r.feedback
                assert fb.schema_id == "sample_wl_drive/0.1"
                for seq in range(1, 151):  # 3 s, 1.5 m/s
                    st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch)
                    cmd = br.schema.command(st, st.ns + 100_000_000, seq, vehicle_speed=1.5)
                    r = cl.step(2, command=command_to_msg(cmd))
                    assert r.success, r.message
                    fb = r.feedback
                assert fb.last_sequence == 150 and fb.applied_inputs[0] == 1.5
                o = dict(zip(fb.names, fb.values, strict=True))
                spins = [o[f"{n}_velocity"] for n in be.spec.wheel_joints]
                assert all(abs(w - 1.5 / be.spec.wheel_radius) < 0.2 for w in spins), spins
                assert br.rejected == 0 and br.failed is None
            finally:
                cl.close()
    finally:
        be.set_control_mode("machine")


@pytest.mark.skipif(not _site_backhoe_available(), reason="assets/models (cad_backhoe) absent")
@pytest.mark.parametrize("motion", ["kinematic", "dynamic"])
def test_lockstep_site_backhoe_tracks_through_the_sample_converter(motion):
    """A site machine on the bridge; the topic carries the skid-steer sample's
    signal, the simulator gets the track speeds and the feedback reports the track encoders."""
    cfg = BridgeConfig(mode=BridgeMode.LOCKSTEP, backend="genesis", model="cad_backhoe",
                       joint_converter="sample_skid_drive", motion=motion)
    with SimBridge(cfg) as br:
        assert br.schema.id == "sample_skid_drive/0.1"
        # joint_states of the work joints (URDF names), not the wheel loader's
        assert br._js_pub is not None and br._js_fn is not None
        names, _, _ = br.inner.joint_state(br.backend.observe())
        assert "swing_joint" in names and "boom_joint" in names
        r_track = br.inner.layout.radius
        cl = Client(lockstep=True)
        try:
            r = cl.step(1)
            assert r.success, r.message
            fb = r.feedback
            for seq in range(1, 101):  # 2 s, 0.4 m/s
                st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch)
                cmd = br.schema.command(st, st.ns + 100_000_000, seq, vehicle_speed=0.4)
                r = cl.step(2, command=command_to_msg(cmd))
                assert r.success, r.message
                fb = r.feedback
            assert fb.last_sequence == 100 and fb.applied_inputs[0] == 0.4
            o = dict(zip(fb.names, fb.values, strict=True))
            for side in ("left", "right"):
                assert abs(o[f"track_{side}_velocity"] - 0.4 / r_track) < 0.2 * 0.4 / r_track, o
            assert br.rejected == 0 and br.failed is None
        finally:
            cl.close()


# ------------------------------------------------------------------ realtime
def test_realtime_smoke_with_commands(be):
    scenario(be, "flat")
    seconds, rate = 4.0, 50.0
    with SimBridge(BridgeConfig(mode=BridgeMode.REALTIME, backend="genesis"), backend=be) as br:
        cl = Client()
        try:
            fb = cl.wait(lambda f: True)
            t0 = time.monotonic()
            stamp0 = cl.latest().stamp_ns
            n = int(seconds * rate)
            for seq in range(n):
                fb = cl.latest()
                cl.pub.publish(cl.command(seq, fb, valid_s=0.1, accelerator=0.6, direction=1.0,
                                          boom_lever=0.5))
                time.sleep(max(0.0, t0 + (seq + 1) / rate - time.monotonic()))
            wall = time.monotonic() - t0
            stamp1 = cl.latest().stamp_ns
            last = cl.wait(lambda f: f.last_sequence == n - 1)
            assert last.command_state == MachineFeedbackMsg.COMMAND_ACTIVE
            assert last.commands_rejected == 0
            o = out(last)
            assert o["vehicle_speed"] > 0.5 and o["boom_angle"] > 0.1
            assert br._physics.is_alive() and br.failed is None
            st = cl.wait_status(lambda s: any(kv.key == "window_rtf" for kv in s.values)
                                and s.message != "ready")
            assert st.level in (DiagnosticStatus.OK, DiagnosticStatus.WARN)
        finally:
            cl.close()
        stats = br.stats()
    # RTF over the command window, from the feedback stamps (simulation time) and the wall clock
    rtf = (stamp1 - stamp0) / 1e9 / wall
    print(f"\nrealtime genesis cad_wl: window RTF {rtf:.3f}, wall {wall:.2f} s, "
          f"ticks {stats['ticks']}, "
          f"overruns {stats['overruns']}, resyncs {stats['resyncs']}, "
          f"step mean {stats['step_ms_mean']:.2f} ms, max {stats['step_ms_max']:.2f} ms, "
          f"received {stats['received']}, overwritten {stats['overwritten']}, "
          f"connect {stats['connect_s']:.1f} s")
    # the paced physics thread kept up with the wall clock (RTF 1) during the command window;
    # loose bound for a shared CPU, the exact numbers are reported
    assert rtf > 0.9


def test_main_refuses_private_and_bad_options(capsys):
    for argv in (["--backend", "genesis", "--model", "local_test_a"],
                 ["--backend", "genesis", "--model", "local_test_b"],
                 ["--backend", "genesis", "--tick-ns", "5000000"]):
        assert bridge_mod.main(argv) == 2
        err = capsys.readouterr().err
        assert "refused" in err
