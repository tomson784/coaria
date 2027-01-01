#!/usr/bin/env python3
"""Where the time of a lockstep step call goes: direct vs the ROS 2 SIM bridge.

Runs inside coaria:ros2-genesis (Genesis cad_wl, flat, CPU, no cameras). One process per run:
- `--what direct`: this process builds the backend and calls `send_command` + `step` back to
  back (the bench's direct mode), optionally in a non-main thread (`--direct-thread`).
- `--what bridge`: this process hosts `SimBridge` (lockstep) with the same backend; the client
  is the lockstep client of scripts/bench_ros2_genesis_rtf.py (`--client lockstep`) in a child
  process. Same lever script, same command rate and same work as direct.

Knobs (both): `--gc default|freeze|disable` (after connect), `--torch-threads N`
(torch.set_num_threads before connect), `--pin CPUS` (os.sched_setaffinity of the whole
process before connect, e.g. "2"; the client child inherits it unless `--pin-client`),
`--pin-executor CPUS` (bridge executor thread only), `--gap-us` with
`--gap-kind sleep|work` (direct: idle or Python work between steps). `--breakdown` wraps bridge
methods (time per call, adds a few µs per wrapped call). `--timeline` uses this file's client
(`--what client`, same calls as the bench client; `--client-wait`, `--client-fb`,
`--client-executor`) and reports the mean µs per call of: client build + call_async, send ->
step callback entry, the callback, callback exit -> response at the client, client wake-up,
client to the next call (time.monotonic_ns in both processes; first 50 calls left out).

Reported (one JSON line): RTF and wall per call, backend.step mean (`step_us`), GC collections
and time after connect (total and inside backend.step), CPU time per thread name of this
process, and the breakdown / timeline when asked.

`--suite FILE`: run the conditions listed in FILE (one argument line per condition), `--reps`
times, interleaved (rep 1 of all conditions, then rep 2, ...), one fresh process each; JSON
lines to `--out`. Simulation only, SIM ROS domain.

  python3 scripts/profile_ros2_bridge.py --what bridge --ticks 3000 --tpc 1 --breakdown
  python3 scripts/profile_ros2_bridge.py --suite /prof/conditions.txt --reps 3 --out /prof/p.jsonl
  (docker compose -f docker/compose.ros2-genesis.yaml run --rm -v <dir>:/prof ros2-genesis ...)
Screening tool: one or two runs per condition, a few percent of noise between runs.
"""
from __future__ import annotations

import argparse
import gc
import json
import os
import shlex
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
BENCH = ROOT / "scripts" / "bench_ros2_genesis_rtf.py"
TICK_NS = 10_000_000
VALID_MS = 100.0


class GcMeter:
    """GC collections and time (gc.callbacks), split by whether backend.step was running."""

    def __init__(self) -> None:
        self.in_step = False
        self.count = [0, 0, 0]
        self.total_s = 0.0
        self.step_s = 0.0
        self._t0 = 0.0
        gc.callbacks.append(self._cb)

    def _cb(self, phase: str, info: dict) -> None:
        if phase == "start":
            self._t0 = time.perf_counter()
            return
        d = time.perf_counter() - self._t0
        self.count[info["generation"]] += 1
        self.total_s += d
        if self.in_step:
            self.step_s += d

    def wrap_step(self, be) -> None:
        orig = be.step

        def step(ticks: int = 1):
            self.in_step = True
            try:
                return orig(ticks)
            finally:
                self.in_step = False
        be.step = step

    def reset(self) -> None:
        self.count = [0, 0, 0]
        self.total_s = self.step_s = 0.0

    def result(self) -> dict:
        return {"gc_count": self.count, "gc_ms": round(1e3 * self.total_s, 2),
                "gc_in_step_ms": round(1e3 * self.step_s, 2)}


def thread_cpu() -> dict[str, float]:
    """CPU seconds (user + system) per thread name of this process."""
    tick = os.sysconf("SC_CLK_TCK")
    out: dict[str, float] = {}
    for t in Path("/proc/self/task").iterdir():
        try:
            stat = (t / "stat").read_text()
        except OSError:
            continue
        name = stat[stat.index("(") + 1:stat.rindex(")")]
        f = stat[stat.rindex(")") + 2:].split()
        out[name] = out.get(name, 0.0) + (int(f[11]) + int(f[12])) / tick
    return out


def cpu_delta(a: dict[str, float], b: dict[str, float]) -> dict[str, float]:
    return {k: round(b[k] - a.get(k, 0.0), 3) for k in b if b[k] - a.get(k, 0.0) > 0.005}


def setup(a: argparse.Namespace) -> None:
    if a.pin:
        os.sched_setaffinity(0, {int(c) for c in a.pin.split(",")})
    if a.torch_threads:
        import torch
        torch.set_num_threads(a.torch_threads)


def client_affinity(a: argparse.Namespace):
    """The client child inherits the affinity of this process unless `--pin-client` is set."""
    if not a.pin_client:
        return None
    cpus = {int(c) for c in a.pin_client.split(",")}
    return lambda: os.sched_setaffinity(0, cpus)


def gap(a: argparse.Namespace, work) -> None:
    """Direct only: idle (`sleep`) or Python work (`work`: build and serialize ROS messages)
    for about `--gap-us` between steps, like the time between two step calls in the bridge."""
    if a.gap_us <= 0:
        return
    end = time.perf_counter() + a.gap_us / 1e6
    if a.gap_kind == "sleep":
        time.sleep(a.gap_us / 1e6)
        return
    while time.perf_counter() < end:
        work()


def apply_gc(a: argparse.Namespace) -> None:
    if a.gc == "freeze":
        gc.collect()
        gc.freeze()  # objects built so far (scene, kernels) are never scanned again
    elif a.gc == "disable":
        gc.disable()


def make(a: argparse.Namespace):
    from coaria.adapters.ros2.backend import make_backend
    return make_backend(a.backend, TICK_NS, model=a.model, scenario=a.scenario)


def run_direct(a: argparse.Namespace) -> dict:
    sys.path.insert(0, str(ROOT / "scripts"))
    from bench_ros2_genesis_rtf import lever_values

    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
    setup(a)
    be = make(a)
    be.connect()
    apply_gc(a)
    gm = GcMeter()
    gm.wrap_step(be)
    n_cmd = a.ticks // a.tpc
    res: dict = {}
    work = None
    if a.gap_us > 0 and a.gap_kind == "work":
        from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
        from rclpy.serialization import deserialize_message, serialize_message

        from coaria.adapters.ros2.mapping import feedback_to_msg
        fb0 = be.observe().machine

        def work() -> None:
            m = feedback_to_msg(fb0, S)
            deserialize_message(serialize_message(m), MachineFeedbackMsg)

    def loop() -> None:
        obs = be.observe()
        step_s = 0.0
        c0 = thread_cpu()
        w0 = time.perf_counter()
        for k in range(n_cmd):
            st = obs.machine.stamp
            be.send_command(S.command(st, st.ns + int(VALID_MS * 1e6), k, **lever_values(k)))
            s0 = time.perf_counter()
            obs = be.step(a.tpc)
            step_s += time.perf_counter() - s0
            gap(a, work)
        wall = time.perf_counter() - w0
        res.update(wall_s=wall, step_us=1e6 * step_s / n_cmd, cpu=cpu_delta(c0, thread_cpu()))

    if a.direct_thread:
        th = threading.Thread(target=loop, name="direct-step")
        th.start()
        th.join()
    else:
        loop()
    be.disconnect()
    return {"calls": n_cmd, "rtf": round(n_cmd * a.tpc * TICK_NS / 1e9 / res["wall_s"], 3),
            "call_us": round(1e6 * res["wall_s"] / n_cmd, 1),
            "step_us": round(res["step_us"], 1), **gm.result(), "cpu": res["cpu"]}


class Breakdown:
    """Mean wall time per call of wrapped callables (perf_counter)."""

    def __init__(self) -> None:
        self.s: dict[str, float] = {}

    def wrap(self, obj, attr: str, key: str | None = None) -> None:
        orig = getattr(obj, attr)
        key = key or attr
        acc = self.s
        acc.setdefault(key, 0.0)
        if attr == "_on_step":  # coroutine: time from entry to completion
            async def coro(*args):
                t0 = time.perf_counter()
                try:
                    return await orig(*args)
                finally:
                    acc[key] += time.perf_counter() - t0
            setattr(obj, attr, coro)
            return

        def fn(*args, **kw):
            t0 = time.perf_counter()
            try:
                return orig(*args, **kw)
            finally:
                acc[key] += time.perf_counter() - t0
        setattr(obj, attr, fn)

    def result(self, calls: int) -> dict:
        return {k: round(1e6 * v / calls, 1) for k, v in self.s.items()}


def run_client(a: argparse.Namespace) -> dict:
    """Lockstep client like the bench's (`--client lockstep`), with a timeline per call
    (time.monotonic_ns, the same clock as the bridge process in the container)."""
    import rclpy
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from coaria_msgs.srv import Step
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions

    sys.path.insert(0, str(ROOT / "scripts"))
    from bench_ros2_genesis_rtf import lever_values

    from coaria.adapters.ros2.bridge import FEEDBACK_QOS
    from coaria.adapters.ros2.config import check_sim_domain
    from coaria.adapters.ros2.first_call import wait_step_answers
    from coaria.adapters.ros2.mapping import command_to_msg
    from coaria.core.contracts import ClockDomain, Stamp
    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
    ctx = Context()
    rclpy.init(context=ctx, domain_id=check_sim_domain(),
               signal_handler_options=SignalHandlerOptions.NO)
    node = Node("coaria_profile_client", context=ctx)
    state: dict = {"fb": None}
    sub = node.create_subscription(MachineFeedbackMsg, "/wheel_loader/feedback",
                                   lambda m: state.__setitem__("fb", m), FEEDBACK_QOS)
    if a.client_executor == "events":
        from rclpy.experimental import EventsExecutor
        ex = EventsExecutor(context=ctx)
    else:
        ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    spin_main = a.client_wait == "spin"
    if not spin_main:
        threading.Thread(target=ex.spin, daemon=True).start()
    cli = node.create_client(Step, "/wheel_loader/step")
    while not cli.wait_for_service(timeout_sec=0.5):
        pass
    while state["fb"] is None:
        ex.spin_once(timeout_sec=0.01) if spin_main else time.sleep(0.01)
    if not wait_step_answers(
            cli, lambda fut, s: ex.spin_until_future_complete(fut, timeout_sec=s)
            if spin_main else time.sleep(0.001), 30.0):
        raise SystemExit("step service does not answer")
    if a.client_fb == "drop":  # the step responses carry the feedback
        node.destroy_subscription(sub)
    fb = fb0 = state["fb"]
    n_cmd = a.ticks // a.tpc
    t_build, t_sent, t_resp, t_wake, t_built = ([0] * n_cmd for _ in range(5))
    t_take0: list[int] = []  # executor takes the response (entry / exit of _take_client)
    t_take1: list[int] = []
    done = threading.Event()
    now = time.monotonic_ns
    orig_take_client = ex._take_client

    def take_client(c):
        t_take0.append(now())
        try:
            return orig_take_client(c)
        finally:
            t_take1.append(now())
    if hasattr(ex, "_take_client"):
        ex._take_client = take_client

    def on_done(_f) -> None:
        t_resp[k] = now()
        done.set()

    rejected = 0
    w0 = time.perf_counter()
    for k in range(n_cmd):
        t_build[k] = now()
        st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch)
        msg = command_to_msg(S.command(st, st.ns + int(VALID_MS * 1e6), k, **lever_values(k)))
        req = Step.Request(ticks=a.tpc, with_command=True, command=msg)
        t_built[k] = now()
        done.clear()
        fut = cli.call_async(req)
        t_sent[k] = now()
        if spin_main:
            ex.spin_until_future_complete(fut, timeout_sec=30.0)
            t_resp[k] = now()
        else:
            fut.add_done_callback(on_done)
            if not done.wait(30.0):
                raise SystemExit(f"step {k} timed out")
        t_wake[k] = now()
        res = fut.result()
        rejected += not res.success
        fb = res.feedback
    wall = time.perf_counter() - w0
    out = {"ticks": (fb.stamp_ns - fb0.stamp_ns) // TICK_NS, "wall_s": wall,
           "rejected": rejected, "t_build": t_build, "t_sent": t_sent, "t_resp": t_resp,
           "t_wake": t_wake, "t_built": t_built, "t_take0": t_take0, "t_take1": t_take1}
    Path(a.timeline_out).write_text(json.dumps(out))
    return {"ok": True}


def timeline(cl: dict, entry: list[int], exit_: list[int], skip: int = 50) -> dict:
    """Mean µs per call of each segment (first `skip` calls left out)."""
    n = len(cl["t_build"])
    seg: dict[str, float] = {}
    rows = range(skip, n - 1)
    for name, f in (
            ("client_build_send", lambda k: cl["t_sent"][k] - cl["t_build"][k]),
            ("send_to_callback", lambda k: entry[k] - cl["t_sent"][k]),
            ("callback", lambda k: exit_[k] - entry[k]),
            ("callback_to_client", lambda k: cl["t_resp"][k] - exit_[k]),
            ("client_wake", lambda k: cl["t_wake"][k] - cl["t_resp"][k]),
            ("client_next", lambda k: cl["t_build"][k + 1] - cl["t_wake"][k]),
            ("call_total", lambda k: cl["t_build"][k + 1] - cl["t_build"][k])):
        seg[name] = round(sum(f(k) for k in rows) / len(rows) / 1e3, 1)
    return seg


def run_bridge(a: argparse.Namespace) -> dict:
    from coaria.adapters.ros2.bridge import SimBridge
    from coaria.adapters.ros2.config import config_from_mapping
    setup(a)
    cfg = config_from_mapping({"mode": "ros2_lockstep",
                               "backend": a.backend, "model": a.model, "scenario": a.scenario,
                               "tick_ns": TICK_NS, "publish_feedback": a.publish_feedback,
                               "lockstep_prepare": a.lockstep_prepare})
    be = make(a)
    gm = GcMeter()
    bd = Breakdown()
    br = SimBridge(cfg, be, freeze_gc=True)  # as the command line
    if a.breakdown:
        # wrapped before start: the service keeps a reference to the bound method
        for attr in ("_on_step", "_publish"):
            bd.wrap(br, attr)
        for attr in ("convert", "apply", "feedback"):
            bd.wrap(br.channel, attr)
        bd.wrap(be, "step", "backend.step")
    gm.wrap_step(be)
    entry: list[int] = []
    exit_: list[int] = []
    if a.timeline:  # entry / exit of the step callback (coroutine), time.monotonic_ns
        orig_on_step = br._on_step

        async def on_step(req, res):
            entry.append(time.monotonic_ns())
            try:
                return await orig_on_step(req, res)
            finally:
                exit_.append(time.monotonic_ns())
        br._on_step = on_step
    br.start()
    marks: dict[str, list[int]] = {"take0": [], "take1": [], "resp0": [], "resp1": []}
    if a.timeline:  # executor: take of the step request, send of its response (monotonic_ns)
        ex = br.executor
        orig_take = ex._take_service
        step_srv = next(s for s in br.node.services if s.srv_name.endswith("/step"))

        def take_service(srv):
            if srv is not step_srv:
                return orig_take(srv)
            marks["take0"].append(time.monotonic_ns())
            try:
                return orig_take(srv)
            finally:
                marks["take1"].append(time.monotonic_ns())
        ex._take_service = take_service
        orig_send = step_srv.send_response

        def send_response(response, header):
            marks["resp0"].append(time.monotonic_ns())
            try:
                return orig_send(response, header)
            finally:
                marks["resp1"].append(time.monotonic_ns())
        step_srv.send_response = send_response
    apply_gc(a)
    gm.reset()  # count from here (the backend connect inside start() allocates a lot)
    if a.pin_executor:  # only the executor thread (it runs the step); DDS threads unchanged
        os.sched_setaffinity(br._spin.native_id, {int(c) for c in a.pin_executor.split(",")})
    n_cmd = a.ticks // a.tpc
    c0 = thread_cpu()
    env = dict(os.environ, PYTHONUNBUFFERED="1")
    tl_file = Path("/tmp/coaria_profile_timeline.json")
    if a.timeline:  # this file's client (same calls as the bench client, plus timestamps)
        cmd = [sys.executable, __file__, "--what", "client", "--ticks", str(a.ticks), "--tpc",
               str(a.tpc), "--client-wait", a.client_wait, "--client-fb", a.client_fb,
               "--client-executor", a.client_executor,
               "--timeline-out", str(tl_file)]
    else:
        cmd = [sys.executable, str(BENCH), "--client", "lockstep", "--ticks", str(a.ticks),
               "--ticks-per-command", str(a.tpc), "--startup-s", "60",
               "--client-wait", a.client_wait]
    cl = subprocess.run(cmd,
                        env=env, capture_output=True, text=True, check=False, timeout=600,
                        preexec_fn=client_affinity(a))
    cpu = cpu_delta(c0, thread_cpu())
    st = br.stats()
    gcr = gm.result()  # before stop: the Genesis teardown collects garbage
    failed = br.failed
    br.stop()
    if cl.returncode != 0 or failed:
        raise RuntimeError(f"client failed: {cl.stderr[-3000:]} bridge: {failed}")
    if a.timeline:
        res = json.loads(tl_file.read_text())
        for marks_of in (entry, exit_, *marks.values()):  # without the client's 0-tick requests
            del marks_of[:-n_cmd]
    else:
        res = json.loads(cl.stdout.strip().splitlines()[-1])
    out = {"calls": n_cmd, "rtf": round(res["ticks"] * TICK_NS / 1e9 / res["wall_s"], 3),
           "call_us": round(1e6 * res["wall_s"] / n_cmd, 1),
           "step_us": round(1e3 * st["step_ms_mean"] * a.tpc, 1), "rejected": res["rejected"],
           "sim_ticks": res["ticks"], **gcr, "cpu": cpu,
           "prepares": st.get("prepares", 0),
           "prepare_us": round(1e3 * st.get("prepare_ms_mean", 0.0), 1)}
    if a.breakdown:
        out["breakdown_us"] = bd.result(st["ticks"] // a.tpc)
    if a.timeline:
        out["timeline_us"] = timeline(res, entry, exit_)
        out["detail_us"] = detail(res, entry, exit_, marks)
    return out


def detail(cl: dict, entry: list[int], exit_: list[int], marks: dict, skip: int = 50) -> dict:
    """Finer segments (mean µs; first `skip` calls left out): client build / call_async,
    DDS + wake-up of the bridge executor up to the take of the request, the take, take ->
    callback, callback -> send_response, send_response, DDS + client wake-up up to the take of
    the response, the take, take -> spin returns. Needs one entry per call in every list."""
    n = len(cl["t_build"])
    lists = [cl.get("t_built", []), cl.get("t_take0", []), cl.get("t_take1", []), entry,
             exit_, *marks.values()]
    if any(len(x) < n for x in lists):
        return {"error": f"marks of unequal length {[len(x) for x in lists]} for {n} calls"}
    m = marks
    rows = range(skip, n - 1)
    seg = {}
    for name, f in (
            ("c_build", lambda k: cl["t_built"][k] - cl["t_build"][k]),
            ("c_call_async", lambda k: cl["t_sent"][k] - cl["t_built"][k]),
            ("dds_and_wake_to_take", lambda k: m["take0"][k] - cl["t_sent"][k]),
            ("b_take_request", lambda k: m["take1"][k] - m["take0"][k]),
            ("b_take_to_callback", lambda k: entry[k] - m["take1"][k]),
            ("b_callback", lambda k: exit_[k] - entry[k]),
            ("b_exit_to_send", lambda k: m["resp0"][k] - exit_[k]),
            ("b_send_response", lambda k: m["resp1"][k] - m["resp0"][k]),
            ("dds_and_wake_to_ctake", lambda k: cl["t_take0"][k] - m["resp1"][k]),
            ("c_take_response", lambda k: cl["t_take1"][k] - cl["t_take0"][k]),
            ("c_take_to_return", lambda k: cl["t_resp"][k] - cl["t_take1"][k]),
            ("c_next", lambda k: cl["t_build"][k + 1] - cl["t_resp"][k])):
        seg[name] = round(sum(f(k) for k in rows) / len(rows) / 1e3, 1)
    return seg


def run_suite(a: argparse.Namespace) -> int:
    lines = [ln.strip() for ln in Path(a.suite).read_text().splitlines()
             if ln.strip() and not ln.lstrip().startswith("#")]
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    with out.open("a") as f:
        for rep in range(1, a.reps + 1):
            for ln in lines:
                args = shlex.split(ln)
                env = dict(os.environ)
                while args and "=" in args[0] and not args[0].startswith("-"):
                    k, v = args.pop(0).split("=", 1)  # leading VAR=value: environment
                    env[k] = v
                cmd = [sys.executable, __file__, *args]
                r = subprocess.run(cmd, capture_output=True, text=True, env=env, check=False,
                                   timeout=1200)
                if r.returncode != 0:
                    row = {"cond": ln, "rep": rep, "error": (r.stderr or r.stdout)[-2000:]}
                else:
                    row = {"cond": ln, "rep": rep,
                           **json.loads(r.stdout.strip().splitlines()[-1])}
                f.write(json.dumps(row) + "\n")
                f.flush()
                print(json.dumps({k: v for k, v in row.items() if k != "cpu"}), flush=True)
    return 0


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--what", choices=["direct", "bridge", "client"], default="bridge",
                   help="client: internal (the --timeline client of a bridge run)")
    p.add_argument("--ticks", type=int, default=3000)
    p.add_argument("--tpc", type=int, default=1, help="ticks per command (1: 100 Hz)")
    p.add_argument("--backend", default="genesis", choices=["genesis", "mock"],
                   help="mock: no physics engine (the ROS round trip on its own)")
    p.add_argument("--model", default="cad_wl")
    p.add_argument("--scenario", default="flat")
    p.add_argument("--publish-feedback", default=None,
                   help="bridge publish_feedback option (default: the bridge default)")
    p.add_argument("--lockstep-prepare", default=None, choices=["true", "false"],
                   help="bridge lockstep_prepare option (default: the bridge default)")
    p.add_argument("--client-wait", default="event", choices=["event", "spin"])
    p.add_argument("--client-executor", default="single", choices=["single", "events"],
                   help="timeline client: rclpy executor")
    p.add_argument("--client-fb", default="keep", choices=["keep", "drop"],
                   help="timeline client: keep the feedback topic subscription or drop it")
    p.add_argument("--gc", default="default", choices=["default", "freeze", "disable"])
    p.add_argument("--torch-threads", type=int, default=0)
    p.add_argument("--pin", default="", help="CPU list for the whole process, e.g. 2 or 2,3")
    p.add_argument("--pin-executor", default="", help="CPU list for the bridge executor thread")
    p.add_argument("--pin-client", default="", help="CPU list for the client child")
    p.add_argument("--direct-thread", action="store_true")
    p.add_argument("--gap-us", type=float, default=0.0, help="direct: gap between steps")
    p.add_argument("--gap-kind", default="sleep", choices=["sleep", "work"])
    p.add_argument("--breakdown", action="store_true")
    p.add_argument("--timeline", action="store_true",
                   help="bridge: per-call timeline (this file's client, timestamps)")
    p.add_argument("--timeline-out", default="", help=argparse.SUPPRESS)
    p.add_argument("--suite", default="")
    p.add_argument("--reps", type=int, default=3)
    p.add_argument("--out", default="/tmp/profile_ros2_bridge.jsonl",
                   help="suite output (JSON lines); mount a host directory to keep it")
    a = p.parse_args()
    if a.suite:
        return run_suite(a)
    res = {"direct": run_direct, "bridge": run_bridge, "client": run_client}[a.what](a)
    print(json.dumps(res), flush=True)
    os._exit(0)  # skip rclpy / Genesis teardown at exit


if __name__ == "__main__":
    sys.exit(main())
