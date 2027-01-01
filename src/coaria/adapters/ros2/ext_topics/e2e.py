"""End-to-end runs: external topic bridge process + ext_topics sample nodes + a recorder (SIM only).

    python3 -m coaria.adapters.ros2.ext_topics.e2e --machine excavator|wheel_loader|all \
        [--out-dir docs/bench] [--quick]

For each machine the bridge runs as a separate process (`python3 -m
coaria.adapters.ros2.ext_topics.bridge`, realtime at RTF 1). The sample nodes (path follower, front
controller, dig_and_drive) and a recorder node run in this process, each with its own rclpy
Context, and use only external topics. A session is one bridge process; it runs several scenarios
one after the other (the machine is not reset between them; path waypoints use `frame: start`).

Scenarios:
- `path`: examples/ros2_ext_topics/<m>_path.yaml with `path_follower` (pose from global_pose).
- `front_position` / `front_velocity`: examples/ros2_ext_topics/<m>_cycle.yaml with
  `front_controller`; the bridge runs with the matching `--front-control-mode`.
- `dig_and_drive`: examples/ros2_ext_topics/<m>_dig_and_drive.yaml (drive, then the sequence).
- `expiry`: the recorder streams cmd_vel and a position front_cmd at 10 Hz, then stops
  sending. Measures when the bridge reports the commands expired and how the machine stops.

Metrics (simulation time from the bridge stamps): cross-track error of global_pose against the
path the sample resolved (max / RMS), time to the goal, goal error, odometry drift against
global_pose, per joint |reference - measured| at the sample's 10 Hz ticks, step durations,
command expiry latency. Results are written as CSV (see `write_csv`). Single runs: no
statistics. global_pose is the simulator pose (simulated GNSS, no noise by default): the
cross-track error here is the error of the true pose, not of an estimate.
"""
from __future__ import annotations

import argparse
import csv
import itertools
import math
import os
import signal
import subprocess
import sys
import threading
import time
from dataclasses import dataclass, field
from pathlib import Path

import rclpy
from com3_msgs.msg import JointCmd
from diagnostic_msgs.msg import DiagnosticStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState

from coaria.adapters.ros2.config import check_sim_domain
from coaria.control.front_sequence import (
    EXCAVATOR_JOINTS,
    POSITION,
    VELOCITY,
    WHEEL_LOADER_JOINTS,
    FrontCommand,
)
from coaria.control.path_following import wrap_angle, yaw_from_quaternion

from .bridge import STATUS_QOS
from .e2e_metrics import cross_track_progress, interp, rms, settle_time
from .samples import dig_and_drive
from .samples.front_controller import FrontControllerNode, sequencer_from_args
from .samples.node import CMD_QOS, STATE_QOS, front_cmd_msg, load_yaml, twist_msg
from .samples.path_follower import PathFollowerNode, path_from_args

REPO = Path(__file__).resolve().parents[5]
EXAMPLES = REPO / "examples" / "ros2_ext_topics"


@dataclass(frozen=True)
class MachineSetup:
    machine: str  # bridge --machine
    ns: str  # topic namespace
    joints: dict  # sequencer joint specs (external side)
    expiry_joint: str
    expiry_v: float  # m/s streamed in the expiry scenario


MACHINES = {
    "excavator": MachineSetup("excavator", "backhoe", EXCAVATOR_JOINTS, "boom_joint", 0.5),
    "wheel_loader": MachineSetup("wheel_loader", "wheel_loader", WHEEL_LOADER_JOINTS,
                                 "lift_joint", 0.8),
}


@dataclass(frozen=True)
class Session:
    front_mode: str  # bridge --front-control-mode
    scenarios: tuple[str, ...]


# One bridge process per session. Excavator: the path square would cross the pile when started
# from the digging pose, so dig_and_drive gets its own session from the start pose.
SESSIONS = {
    "excavator": (Session(POSITION, ("path", "front_position", "expiry")),
                  Session(VELOCITY, ("front_velocity",)),
                  Session(POSITION, ("dig_and_drive",))),
    "wheel_loader": (Session(POSITION, ("dig_and_drive", "front_position", "expiry")),
                     Session(VELOCITY, ("path", "front_velocity"))),
}
QUICK = {
    "excavator": SESSIONS["excavator"],
    "wheel_loader": (Session(POSITION, ("dig_and_drive", "expiry")),),
}


# ---------------------------------------------------------------------------- bridge process
class BridgeProcess:
    """`python3 -m coaria.adapters.ros2.ext_topics.bridge` as a child process (same SIM domain)."""

    def __init__(self, machine: str, args: list[str], log=None) -> None:
        self.cmd = [sys.executable, "-u", "-m", "coaria.adapters.ros2.ext_topics.bridge",
                    "--machine", machine, *args]
        self.lines: list[str] = []
        self.log = log
        self.proc: subprocess.Popen | None = None
        self._ready = threading.Event()
        self.connect_s = float("nan")

    def start(self, timeout: float = 900.0) -> BridgeProcess:
        check_sim_domain()  # the child checks again; fail early here
        self.proc = subprocess.Popen(self.cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     text=True, env=dict(os.environ))
        threading.Thread(target=self._read, daemon=True).start()
        t_end = time.monotonic() + timeout
        while not self._ready.wait(0.2):
            if self.proc.poll() is not None or time.monotonic() > t_end:
                self.stop()
                tail = "".join(self.lines[-30:])
                raise RuntimeError(f"bridge not ready ({self.cmd}):\n{tail}")
        return self

    def _read(self) -> None:
        for line in self.proc.stdout:
            self.lines.append(line)
            if self.log is not None:
                self.log.write(f"[bridge] {line}")
                self.log.flush()
            if "ready (connect" in line:
                try:
                    self.connect_s = float(line.split("ready (connect")[1].split("s")[0])
                except (IndexError, ValueError):
                    pass
                self._ready.set()

    def stop(self) -> int | None:
        p = self.proc
        if p is None:
            return None
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
            try:
                p.wait(timeout=30)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait(timeout=10)
        return p.returncode


# ---------------------------------------------------------------------------- recorder
def _status_values(msg: DiagnosticStatus) -> dict[str, str]:
    return {kv.key: kv.value for kv in msg.values}


class Recorder:
    """Subscribes the machine's external topics (and the bridge status); publishes the expiry test
    commands. Commands are timed by the latest /clock at receipt (simulation seconds)."""

    def __init__(self, ns: str) -> None:
        self.ns = ns
        self.domain_id = check_sim_domain()
        self._lock = threading.Lock()
        self.sim_now = 0.0
        self.clear()

    def clear(self) -> None:
        with getattr(self, "_lock", threading.Lock()):
            self.js: list[tuple[float, dict[str, float]]] = []
            self.gp: list[tuple[float, float, float, float, float]] = []  # t x y yaw v
            self.op: list[tuple[float, float, float, float]] = []  # t x y yaw
            self.cmd_vel: list[tuple[float, float, float]] = []
            self.front: list[tuple[float, int, tuple, tuple]] = []
            self.status: list[tuple[float, int, str, dict[str, str]]] = []

    def t(self, leaf: str) -> str:
        return f"/{self.ns}/{leaf}"

    def start(self) -> Recorder:
        self.context = Context()
        rclpy.init(context=self.context, domain_id=self.domain_id,
                   signal_handler_options=SignalHandlerOptions.NO)
        n = self.node = Node(f"ext_topics_e2e_recorder_{self.ns}", context=self.context)
        n.create_subscription(Clock, "/clock", self._on_clock, 10)
        n.create_subscription(JointState, self.t("joint_states"), self._on_js, STATE_QOS)
        n.create_subscription(Odometry, self.t("global_pose"), self._on_gp, STATE_QOS)
        n.create_subscription(Odometry, self.t("odom_pose"), self._on_op, STATE_QOS)
        n.create_subscription(Twist, self.t("cmd_vel"), self._on_cmd_vel, CMD_QOS)
        n.create_subscription(JointCmd, self.t("front_cmd"), self._on_front, CMD_QOS)
        n.create_subscription(DiagnosticStatus, self.t("ext_topics_bridge_status"), self._on_status,
                              STATUS_QOS)
        self.pub_cmd_vel = n.create_publisher(Twist, self.t("cmd_vel"), CMD_QOS)
        self.pub_front = n.create_publisher(JointCmd, self.t("front_cmd"), CMD_QOS)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(n)
        self._spin = threading.Thread(target=self._spin_loop, daemon=True)
        self._spin.start()
        return self

    def _spin_loop(self) -> None:
        try:
            self.executor.spin()
        except Exception:
            if self.context.ok():
                raise

    def stop(self) -> None:
        self.executor.shutdown(timeout_sec=2.0)
        self._spin.join(timeout=5.0)
        self.node.destroy_node()
        if self.context.ok():
            rclpy.shutdown(context=self.context)

    @staticmethod
    def _stamp(msg) -> float:
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_clock(self, m: Clock) -> None:
        self.sim_now = m.clock.sec + m.clock.nanosec * 1e-9

    def _on_js(self, m: JointState) -> None:
        with self._lock:
            self.js.append((self._stamp(m), dict(zip(m.name, (float(v) for v in m.position)))))

    @staticmethod
    def _pose(m: Odometry) -> tuple[float, float, float]:
        p, q = m.pose.pose.position, m.pose.pose.orientation
        return float(p.x), float(p.y), yaw_from_quaternion(q.x, q.y, q.z, q.w)

    def _on_gp(self, m: Odometry) -> None:
        with self._lock:
            self.gp.append((self._stamp(m), *self._pose(m), float(m.twist.twist.linear.x)))

    def _on_op(self, m: Odometry) -> None:
        with self._lock:
            self.op.append((self._stamp(m), *self._pose(m)))

    def _on_cmd_vel(self, m: Twist) -> None:
        with self._lock:
            self.cmd_vel.append((self.sim_now, float(m.linear.x), float(m.angular.z)))

    def _on_front(self, m: JointCmd) -> None:
        with self._lock:
            self.front.append((self.sim_now, int(m.control_type), tuple(m.joint_name),
                               tuple(m.position if m.control_type == 0 else m.velocity)))

    def _on_status(self, m: DiagnosticStatus) -> None:
        v = _status_values(m)
        try:
            t = float(v.get("sim_time_s", "nan"))
        except ValueError:
            t = float("nan")
        with self._lock:
            self.status.append((t, int.from_bytes(m.level, "little") if isinstance(
                m.level, bytes) else int(m.level), m.message, v))

    def wait_for_states(self, timeout: float = 20.0) -> None:
        t_end = time.monotonic() + timeout
        while time.monotonic() < t_end:
            with self._lock:
                if self.js and self.gp and self.sim_now > 0:
                    return
            time.sleep(0.05)
        raise RuntimeError(f"no joint_states / global_pose on /{self.ns}")

    def snapshot(self) -> dict:
        with self._lock:
            return {"js": list(self.js), "gp": list(self.gp), "op": list(self.op),
                    "cmd_vel": list(self.cmd_vel), "front": list(self.front),
                    "status": list(self.status)}


# ---------------------------------------------------------------------------- results
@dataclass
class Result:
    machine: str
    scenario: str
    mode: str
    outcome: str = ""
    metrics: list[tuple[str, float, str]] = field(default_factory=list)
    pose_rows: list[tuple] = field(default_factory=list)  # t gx gy gyaw gv ox oy (world)
    path: list[tuple[float, float]] = field(default_factory=list)
    joint_rows: list[tuple] = field(default_factory=list)  # t joint ref meas
    expiry_rows: list[tuple] = field(default_factory=list)  # t_rel speed dq drive front

    def add(self, name: str, value, unit: str = "") -> None:
        self.metrics.append((name, float(value), unit))

    def get(self, name: str) -> float:
        for n, v, _ in self.metrics:
            if n == name:
                return v
        raise KeyError(name)


def _status_counter(status, key: str, t0: float, t1: float) -> float:
    vals = [float(v[key]) for t, _, _, v in status if key in v and t0 <= t <= t1]
    return (vals[-1] - vals[0]) if len(vals) >= 2 else 0.0


def _last_status(status, t0: float) -> dict[str, str]:
    for t, _, _, v in reversed(status):
        if t >= t0:
            return v
    return {}


def _decimate(rows, period: float = 0.1):
    out, t_next = [], -math.inf
    for r in rows:
        if r[0] >= t_next:
            out.append(r)
            t_next = r[0] + period - 1e-6
    return out


def pose_rows(snap: dict, t0: float, t1: float) -> list[tuple]:
    """global_pose rows with odom_pose expressed in the world: odom displacement rotated by the
    heading difference at t0 and added to the global position at t0 (drift shows as the gap)."""
    gp = [r for r in snap["gp"] if t0 <= r[0] <= t1]
    op = [r for r in snap["op"] if t0 <= r[0] <= t1]
    if not gp or not op:
        return []
    g0, o0 = gp[0], op[0]
    dyaw = wrap_angle(g0[3] - o0[3])
    c, s = math.cos(dyaw), math.sin(dyaw)
    ots = [r[0] for r in op]
    rows = []
    for t, x, y, yaw, v in _decimate(gp):
        ox, oy = interp(ots, [r[1] for r in op], t), interp(ots, [r[2] for r in op], t)
        dx, dy = ox - o0[1], oy - o0[2]
        oyaw = interp(ots, [r[3] for r in op], t)
        rows.append((t, x, y, yaw, v, g0[1] + c * dx - s * dy, g0[2] + s * dx + c * dy,
                     wrap_angle(oyaw + dyaw)))
    return rows


def path_metrics(res: Result, snap: dict, path: list, t0: float, t1: float) -> None:
    res.path = [tuple(p) for p in path]
    gp = [r for r in snap["gp"] if t0 <= r[0] <= t1]
    if not gp:
        return
    xte = cross_track_progress(path, [(r[1], r[2]) for r in gp])
    gx, gy = path[-1]
    res.add("cross_track_max", max(xte), "m")
    res.add("cross_track_rms", rms(xte), "m")
    res.add("goal_time", t1 - t0, "s")
    res.add("goal_error", math.hypot(gp[-1][1] - gx, gp[-1][2] - gy), "m")
    plen = sum(math.dist(a, b) for a, b in itertools.pairwise(path))
    res.add("path_length", plen, "m")
    rows = pose_rows(snap, t0, t1)
    if rows:
        last = rows[-1]
        res.add("odom_drift_end", math.hypot(last[5] - last[1], last[6] - last[2]), "m")
        res.add("odom_yaw_drift_end", abs(wrap_angle(last[7] - last[3])), "rad")
    res.pose_rows = rows
    cv = [r for r in snap["cmd_vel"] if t0 <= r[0] <= t1]
    if cv:
        res.add("cmd_speed_max", max(abs(r[1]) for r in cv), "m/s")
        res.add("cmd_yaw_rate_max", max(abs(r[2]) for r in cv), "rad/s")


def front_metrics(res: Result, seq, log: list, joints: dict) -> None:
    """`log`: (t, reference dict, measured dict) at the sample's ticks while steps run."""
    by_joint: dict[str, list[float]] = {}
    for t, ref, q in log:
        for j, r in ref.items():
            e = r - q[j]
            if joints[j].continuous:
                e = wrap_angle(e)
            by_joint.setdefault(j, []).append(abs(e))
            res.joint_rows.append((t, j, r, q[j]))
    for j, errs in by_joint.items():
        res.add(f"joint_err_max/{j}", max(errs), "rad")
        res.add(f"joint_err_rms/{j}", rms(errs), "rad")
    steps = seq.log
    for (t, name), (t_next, _) in itertools.pairwise(steps):
        res.add(f"step_time/{name}", t_next - t, "s")
    if steps:
        res.add("sequence_time", steps[-1][0] - steps[0][0], "s")


# ---------------------------------------------------------------------------- scenarios
def _args(**kw) -> argparse.Namespace:
    base = {"waypoints": None, "frame": None, "speed": None, "max_yaw_rate": None, "min_turn_radius": None,
                "lookahead": None, "goal_tolerance": None, "vehicle": None, "kind": None, "mode": POSITION,
                "loops": 1, "tolerance": None, "kp": None, "step_timeout": None, "rate": 10.0,
                "pose_topic": "global_pose", "stale": 0.5, "use_sim_time": False, "return_": False}
    base.update(kw)
    return argparse.Namespace(**base)


def _log_front(runner, log: list) -> None:
    """Wrap FrontRunner.step: log (t, reference, measured) at every sequencer tick."""
    orig = runner.step

    def step(node):
        end = orig(node)
        js = node.fresh_joints(runner.seq.names)
        ref = runner.seq.reference
        if js is not None and ref and not (runner.seq.done or runner.seq.failed):
            log.append((js[0], ref, js[1]))
        return end
    runner.step = step


def _run_node(node, rec: Recorder, timeout: float) -> tuple[float, float, float]:
    """Start the sample, wait for it to finish; returns (t0, t_done, wall_s) in sim seconds."""
    w0 = time.monotonic()
    t0 = rec.sim_now
    node.start()
    t_end = w0 + timeout
    while not node.finished.wait(0.02):
        if time.monotonic() > t_end:
            node.halt("timeout")
            break
    t1 = rec.sim_now
    node.stop()
    return t0, t1, time.monotonic() - w0


def run_scenario(setup: MachineSetup, scenario: str, rec: Recorder, *,
                 timeout: float = 240.0, examples: Path = EXAMPLES) -> Result:
    m = setup.machine
    mode = VELOCITY if scenario == "front_velocity" else POSITION
    res = Result(m, scenario, mode)
    rec.clear()
    time.sleep(0.3)  # some state before the start
    rec.wait_for_states()  # clear() emptied the record: a busy computer may need longer
    if scenario == "expiry":
        return run_expiry(setup, rec, res)
    if scenario == "path":
        cfg = load_yaml(examples / f"{m}_path.yaml") or {}
        wps, frame, params = path_from_args(_args(), cfg)
        node = PathFollowerNode(setup.ns, wps, frame=frame, params=params, rate_hz=10.0)
        t0, t1, wall = _run_node(node, rec, timeout)
        res.outcome = node.status
        time.sleep(1.0)
        snap = rec.snapshot()
        if node.driver.pp is not None:
            path_metrics(res, snap, list(node.driver.pp.path.points), t0, t1)
    elif scenario.startswith("front_"):
        cfg = load_yaml(examples / f"{m}_cycle.yaml") or {}
        seq = sequencer_from_args(_args(mode=mode), cfg)
        node = FrontControllerNode(setup.ns, seq, rate_hz=10.0)
        log: list = []
        _log_front(node.runner, log)
        t0, t1, wall = _run_node(node, rec, timeout)
        res.outcome = node.status
        time.sleep(1.0)
        snap = rec.snapshot()
        front_metrics(res, seq, log, setup.joints)
    elif scenario == "dig_and_drive":
        cfg = load_yaml(examples / f"{m}_dig_and_drive.yaml") or {}
        node = dig_and_drive.build(_args(machine=setup.ns), cfg)
        log = []
        _log_front(node.runner, log)
        t0, t1, wall = _run_node(node, rec, timeout)
        res.outcome = node.status
        time.sleep(1.0)
        snap = rec.snapshot()
        t_front = log[0][0] if log else t1
        if node.driver.pp is not None:
            path_metrics(res, snap, list(node.driver.pp.path.points), t0, t_front)
        res.pose_rows = pose_rows(snap, t0, t1)
        front_metrics(res, node.runner.seq, log, setup.joints)
        res.add("phases", len(node.phase_log), "")
    else:
        raise ValueError(f"unknown scenario {scenario!r}")
    res.add("sim_time", t1 - t0, "s")
    res.add("wall_time", wall, "s")
    res.add("expired_front_during_run",
            _status_counter(snap["status"], "expired_front", t0, t1), "count")
    res.add("expired_drive_during_run",
            _status_counter(snap["status"], "expired_drive", t0, t1), "count")
    last = _last_status(snap["status"], t0)
    res.add("rtf_observed", (t1 - t0) / wall if wall > 0 else float("nan"), "")
    for key in ("overruns", "step_ms_max", "rejected"):
        if key in last:
            try:
                res.add(f"bridge_{key}", float(last[key]))
            except ValueError:
                pass
    return res


def run_expiry(setup: MachineSetup, rec: Recorder, res: Result, stream_s: float = 1.5,
               after_s: float = 2.5) -> Result:
    """Stream cmd_vel + a position front_cmd at 10 Hz, then stop sending (no zero command)."""
    j = setup.expiry_joint
    spec = setup.joints[j]
    q0 = rec.snapshot()["js"][-1][1][j]
    target = spec.upper - 0.05 if spec.upper - q0 > q0 - spec.lower else spec.lower + 0.05
    names = tuple(setup.joints)
    q_all = rec.snapshot()["js"][-1][1]
    vals = tuple(target if n == j else q_all[n] for n in names)
    cmd = FrontCommand(names, vals, POSITION, "expiry")
    t_end = time.monotonic() + stream_s
    while True:
        rec.pub_cmd_vel.publish(twist_msg(setup.expiry_v, 0.0))
        rec.pub_front.publish(front_cmd_msg(cmd))
        t_last = rec.sim_now  # sim time of the last publish (receipt at the bridge is later)
        if time.monotonic() >= t_end:
            break
        time.sleep(0.1)
    time.sleep(after_s)
    snap = rec.snapshot()
    st = snap["status"]

    def first_expired(key: str) -> float | None:
        for t, _, _, v in st:
            if t >= t_last - 0.05 and v.get(key) == "expired":
                return t
        return None
    t_exp_d, t_exp_f = first_expired("drive_state"), first_expired("front_state")
    res.outcome = "expired" if t_exp_d is not None and t_exp_f is not None else "not expired"
    res.add("ttl_setting", float(_last_status(st, 0.0).get("ttl_s", "nan")), "s")
    if t_exp_d is not None:
        res.add("drive_expired_after_last_cmd", t_exp_d - t_last, "s")
    if t_exp_f is not None:
        res.add("front_expired_after_last_cmd", t_exp_f - t_last, "s")
    gp = snap["gp"]
    ts = [r[0] for r in gp]
    t_stop = settle_time(ts, [r[4] for r in gp], t_last, 0.02)
    if t_stop is not None:
        res.add("speed_below_0.02_after_last_cmd", t_stop - t_last, "s")
    x_l, y_l = interp(ts, [r[1] for r in gp], t_last), interp(ts, [r[2] for r in gp], t_last)
    res.add("distance_after_last_cmd", math.hypot(gp[-1][1] - x_l, gp[-1][2] - y_l), "m")
    res.add("speed_at_last_cmd", interp(ts, [r[4] for r in gp], t_last), "m/s")
    jts = [r[0] for r in snap["js"]]
    jq = [r[1][j] for r in snap["js"]]
    q_l = interp(jts, jq, t_last)
    res.add(f"joint_motion_after_last_cmd/{j}", abs(jq[-1] - q_l), "rad")
    if t_exp_f is not None:
        q_e = interp(jts, jq, t_exp_f + 0.1)
        res.add(f"joint_motion_after_expiry/{j}", abs(jq[-1] - q_e), "rad")
    res.add("joint_target_gap_at_end", abs(target - jq[-1]), "rad")
    # trace relative to the last command
    states = [(t, v.get("drive_state", ""), v.get("front_state", "")) for t, _, _, v in st]
    for t, x, y, yaw, v in _decimate([r for r in gp if r[0] >= t_last - stream_s], 0.05):
        dr = fr = ""
        for ts_, d, f in states:
            if ts_ <= t:
                dr, fr = d, f
        res.expiry_rows.append((t - t_last, v, interp(jts, jq, t) - q_l, dr, fr))
    res.add("sim_time", (snap["gp"][-1][0] - t_last) + stream_s, "s")
    return res


# ---------------------------------------------------------------------------- driver
def run_machine(machine: str, sessions, *, log=sys.stdout, timeout: float = 240.0,
                bridge_extra: tuple[str, ...] = ()) -> list[Result]:
    setup = MACHINES[machine]
    results = []
    for s in sessions:
        args = ["--front-control-mode", s.front_mode, "--rtf", "1", *bridge_extra]
        br = BridgeProcess(machine, args, log=log).start()
        rec = Recorder(setup.ns).start()
        try:
            rec.wait_for_states()
            for sc in s.scenarios:
                log.write(f"[e2e] {machine} {sc} ...\n")
                log.flush()
                r = run_scenario(setup, sc, rec, timeout=timeout)
                r.add("bridge_connect", br.connect_s, "s")
                results.append(r)
                log.write(f"[e2e] {machine} {sc}: {r.outcome} "
                          f"{[(n, round(v, 3)) for n, v, _ in r.metrics]}\n")
                log.flush()
        finally:
            rec.stop()
            rc = br.stop()
            log.write(f"[e2e] bridge exit {rc}\n")
    return results


def write_csv(results: list[Result], out_dir: Path, prefix: str = "ext_topics_e2e") -> list[Path]:
    out_dir.mkdir(parents=True, exist_ok=True)
    files = {k: out_dir / f"{prefix}_{k}.csv" for k in ("summary", "pose", "joints", "paths",
                                                         "expiry")}
    with open(files["summary"], "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["machine", "scenario", "mode", "outcome", "metric", "value", "unit"])
        for r in results:
            for n, v, u in r.metrics:
                w.writerow([r.machine, r.scenario, r.mode, r.outcome, n, f"{v:.6g}", u])
    with open(files["pose"], "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["machine", "scenario", "t", "global_x", "global_y", "global_yaw",
                    "global_v", "odom_world_x", "odom_world_y", "odom_world_yaw"])
        for r in results:
            for row in r.pose_rows:
                w.writerow([r.machine, r.scenario, *(f"{v:.4f}" for v in row)])
    with open(files["joints"], "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["machine", "scenario", "mode", "t", "joint", "reference", "measured"])
        for r in results:
            for t, j, ref, q in r.joint_rows:
                w.writerow([r.machine, r.scenario, r.mode, f"{t:.3f}", j, f"{ref:.4f}",
                            f"{q:.4f}"])
    with open(files["paths"], "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["machine", "scenario", "index", "x", "y"])
        for r in results:
            for i, (x, y) in enumerate(r.path):
                w.writerow([r.machine, r.scenario, i, f"{x:.4f}", f"{y:.4f}"])
    with open(files["expiry"], "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["machine", "t_after_last_cmd", "global_v", "joint_delta", "drive_state",
                    "front_state"])
        for r in results:
            for t, v, dq, d, fr in r.expiry_rows:
                w.writerow([r.machine, f"{t:.3f}", f"{v:.4f}", f"{dq:.4f}", d, fr])
    return list(files.values())


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description="external topic bridge + samples end-to-end (SIM only)")
    p.add_argument("--machine", choices=("excavator", "wheel_loader", "all"), default="all")
    p.add_argument("--quick", action="store_true", help="fewer wheel loader scenarios")
    p.add_argument("--out-dir", default="", help="write CSVs here (e.g. docs/bench)")
    p.add_argument("--prefix", default="ext_topics_e2e")
    p.add_argument("--timeout", type=float, default=240.0, help="wall s per scenario")
    p.add_argument("--scenarios", default="", help="comma list: run only these")
    a = p.parse_args(argv)
    table = QUICK if a.quick else SESSIONS
    if a.scenarios:
        keep = set(a.scenarios.split(","))
        table = {m: tuple(Session(s.front_mode, tuple(x for x in s.scenarios if x in keep))
                          for s in ss if any(x in keep for x in s.scenarios))
                 for m, ss in table.items()}
    machines = ("excavator", "wheel_loader") if a.machine == "all" else (a.machine,)
    results = []
    for m in machines:
        results += run_machine(m, table[m], timeout=a.timeout)
    if a.out_dir:
        for f in write_csv(results, Path(a.out_dir), a.prefix):
            print(f"[e2e] wrote {f}")
    bad = [f"{r.machine}/{r.scenario}: {r.outcome}" for r in results
           if r.outcome not in ("done", "expired")]
    print(f"[e2e] {len(results)} scenarios, not ok: {bad}")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())
