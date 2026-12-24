#!/usr/bin/env python3
"""ROS 2 SIM bridge latency mini-benchmark (P0-07 B05/B06/B08/B09 style).

Measures command publish -> first feedback that reports the command as accepted
(`last_sequence == seq`), on the host monotonic clock of the client process. Each case runs the
bridge (`python3 -m coaria.adapters.ros2.bridge`, realtime mode, mock backend) and the client in
separate processes. Cases: bridge executor single / multi x RMW (Fast DDS, CycloneDDS if
installed). The latency includes the wait for the next physics tick (up to one tick, 10 ms at
100 Hz) and the hand-over to the executor; it is end-to-end, not DDS transport alone.

Run inside the ROS 2 container (scripts/ros2_docker.sh bench [args]):
  python3 scripts/bench_ros2_bridge.py --seconds 30 --rate 100 --out docs/bench/ros2_bridge_latency.csv
Genesis backend (coaria:ros2-genesis, scripts/ros2_docker.sh bench-genesis [args]):
  python3 scripts/bench_ros2_bridge.py --backend genesis --model cad_wl --scenario flat ...
The bridge's step-time statistics (wall clock per physics tick) and overruns are recorded too.
Site machines (--model cad_backhoe | cad_dozer | cad_truck, Genesis only):
the bridge gets --joint-converter sample_skid_drive and --motion kinematic | dynamic,
the client sends the converter's schema (`sample_skid_drive/0.1`) with the fixed test signal of
scripts/bench_site_signals.py (travel 0 with --inputs hold, 0.3 m/s with forward; work-joint
rates) on /<backhoe|dozer|truck>/command. The model column reads `<model>/<motion>` (rows
before contract 0.4.0: `<model>/physical` = dynamic).
Optional bridge sensors (--cameras, --lidars; need coaria_io_msgs, image coaria:ros2-mio) are
only passed through (not subscribed) and noted in the note column.
Only the SIM domain is used (the bridge refuses others).
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from bench_site_signals import (  # scripts/ is not a package
    SITE_CONVERTERS,
    add_render_mode_arg,
    add_site_motion_args,
    default_namespace,
    is_site,
    resolve_render_mode,
    resolve_site_motion,
    site_bridge_args,
    site_command_schema,
    site_values,
)

RMWS = ("rmw_fastrtps_cpp", "rmw_cyclonedds_cpp")
FIELDS = ["date", "case", "rmw", "bridge_executor", "rate_hz", "seconds", "tick_ns", "sent",
          "acked", "superseded", "rejected", "overwritten", "p50_ms", "p90_ms", "p99_ms",
          "max_ms", "mean_ms", "bridge_ticks", "bridge_overruns", "note", "backend", "model",
          "bridge_resyncs", "bridge_step_ms_mean", "bridge_step_ms_max", "bridge_connect_s"]


def rmw_available(rmw: str) -> bool:
    prefix = os.environ.get("AMENT_PREFIX_PATH", "/opt/ros/jazzy").split(":")
    return any((Path(p) / "lib" / f"lib{rmw}.so").exists() for p in prefix)


def pct(xs: list[float], q: float) -> float:
    if not xs:
        return float("nan")
    s = sorted(xs)
    return s[min(len(s) - 1, round(q * (len(s) - 1)))]


# ------------------------------------------------------------------ client process
def client(seconds: float, rate: float, machine: str, valid_ms: float,
           startup_s: float, inputs: str, model: str = "",
           joint_converter: str = "sample_skid_drive") -> dict:
    import rclpy
    from coaria_msgs.msg import MachineCommand as MachineCommandMsg
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions

    from coaria.adapters.ros2.bridge import FEEDBACK_QOS
    from coaria.adapters.ros2.config import check_sim_domain
    from coaria.adapters.ros2.mapping import command_to_msg
    from coaria.core.contracts import ClockDomain, Stamp
    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S

    site = is_site(model)
    if site:  # the bridge's command schema (sample_skid_drive/0.1)
        S = site_command_schema(model, joint_converter)
    domain = check_sim_domain()
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
    node = Node("coaria_bench_client", context=ctx)
    lock = threading.Lock()
    sent_at: dict[int, int] = {}
    lat_ms: list[float] = []
    state = {"fb": None, "last": -1, "superseded": 0}

    def on_fb(m: MachineFeedbackMsg) -> None:
        now = time.monotonic_ns()
        with lock:
            state["fb"] = m
            seq = m.last_sequence
            if seq > state["last"]:
                state["superseded"] += sum(1 for s in range(state["last"] + 1, seq)
                                           if s in sent_at)
                t0 = sent_at.get(seq)
                if t0 is not None:
                    lat_ms.append((now - t0) / 1e6)
                state["last"] = seq

    node.create_subscription(MachineFeedbackMsg, f"/{machine}/feedback", on_fb, FEEDBACK_QOS)
    pub = node.create_publisher(MachineCommandMsg, f"/{machine}/command", 10)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    end = time.monotonic() + startup_s  # the bridge appears on ROS only when its backend is ready
    while (state["fb"] is None or pub.get_subscription_count() < 1) and time.monotonic() < end:
        time.sleep(0.01)
    if state["fb"] is None:
        raise SystemExit("no feedback from the bridge")
    time.sleep(0.5)  # let discovery settle
    period = 1.0 / rate
    n = int(seconds * rate)
    t_next = time.monotonic()
    for seq in range(n):
        with lock:
            fb = state["fb"]
        st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch)
        if site:  # fixed site test signal (travel 0 when "hold")
            values = site_values(seq, S, 0.3 if inputs == "forward" else 0.0)
        elif inputs == "forward":
            values = {"accelerator": 0.3 + 0.2 * (seq % 2), "direction": 1.0}
        else:  # "hold": stays in place (Genesis: the machine must not leave the terrain)
            values = {"accelerator": 0.3 + 0.2 * (seq % 2), "service_brake": 1.0}
        msg = command_to_msg(S.command(st, st.ns + int(valid_ms * 1e6), seq, **values))
        with lock:
            sent_at[seq] = time.monotonic_ns()
        pub.publish(msg)
        t_next += period
        d = t_next - time.monotonic()
        if d > 0:
            time.sleep(d)
    time.sleep(0.3)  # last feedback
    with lock:
        fb = state["fb"]
        out = {"sent": n, "acked": len(lat_ms), "superseded": state["superseded"],
               "rejected": int(fb.commands_rejected), "overwritten": int(fb.commands_overwritten),
               "lat_ms": list(lat_ms)}
    ex.shutdown(timeout_sec=2.0)
    th.join(timeout=5.0)  # the spin thread must be gone before the context is shut down
    node.destroy_node()
    rclpy.shutdown(context=ctx)
    return out


# ------------------------------------------------------------------ orchestrator
def run_case(rmw: str, executor: str, a: argparse.Namespace) -> dict:
    env = dict(os.environ, RMW_IMPLEMENTATION=rmw, PYTHONUNBUFFERED="1")
    site = a.backend == "genesis" and is_site(a.model)
    br = subprocess.Popen([sys.executable, "-m", "coaria.adapters.ros2.bridge",
                           "--machine", a.machine, "--executor", executor,
                           "--tick-ns", str(a.tick_ns), "--backend", a.backend,
                           "--model", a.model, "--scenario", a.scenario,
                           *(site_bridge_args(a) if site else []), *bridge_sensor_args(a)],
                          env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    site_client = (["--model", a.model, "--joint-converter", a.joint_converter]
                   if site else [])
    try:
        cl = subprocess.run([sys.executable, __file__, "--client", "--seconds", str(a.seconds),
                             "--rate", str(a.rate), "--machine", a.machine,
                             "--valid-ms", str(a.valid_ms), "--startup-s", str(a.startup_s),
                             "--inputs", a.inputs, *site_client],
                            env=env, capture_output=True, text=True,
                            timeout=a.seconds + a.startup_s + 60,
                            check=False)
    finally:
        br.send_signal(signal.SIGTERM)
        try:
            br_out, _ = br.communicate(timeout=10)
        except subprocess.TimeoutExpired:
            br.kill()
            br_out, _ = br.communicate()
    if cl.returncode != 0:
        raise RuntimeError(f"client failed ({rmw}, {executor}):\n{cl.stderr}\n{br_out}")
    res = json.loads(cl.stdout.strip().splitlines()[-1])
    stats = {}
    for line in br_out.splitlines():
        if "stopped after" in line:
            for tok in line.split():
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    stats[k] = v
            stats["ticks"] = line.split("stopped after ")[1].split()[0]
    lat = res.pop("lat_ms")
    return {
        "date": dt.date.today().isoformat(),
        "case": f"{'B05' if executor == 'single' else 'B06'}/"
                f"{'B08' if 'fastrtps' in rmw else 'B09'}",
        "rmw": rmw, "bridge_executor": executor, "rate_hz": a.rate, "seconds": a.seconds,
        "tick_ns": a.tick_ns, **res,
        "p50_ms": round(pct(lat, 0.50), 3), "p90_ms": round(pct(lat, 0.90), 3),
        "p99_ms": round(pct(lat, 0.99), 3), "max_ms": round(max(lat), 3) if lat else "",
        "mean_ms": round(sum(lat) / len(lat), 3) if lat else "",
        "bridge_ticks": stats.get("ticks", ""), "bridge_overruns": stats.get("overruns", ""),
        "note": " ".join(x for x in (a.note, sensor_note(a)) if x), "backend": a.backend,
        "model": (f"{a.model}/{a.site_motion}" if site else
                  a.model if a.backend == "genesis" else ""),
        "bridge_resyncs": stats.get("resyncs", ""),
        "bridge_step_ms_mean": stats.get("step_ms_mean", ""),
        "bridge_step_ms_max": stats.get("step_ms_max", ""),
        "bridge_connect_s": stats.get("connect_s", ""),
    }


def bridge_sensor_args(a: argparse.Namespace) -> list[str]:
    """Optional bridge sensors, passed through (each only when set: the default argv of the
    bridge is unchanged)."""
    out: list[str] = []
    if a.cameras:
        out += ["--cameras", a.cameras, "--camera-res", a.camera_res,
                "--render-mode", a.render_mode]
    if a.lidars:
        out += ["--lidars", a.lidars, "--lidar-hz", str(a.lidar_hz),
                "--lidar-pattern", a.lidar_pattern]
    return out


def sensor_note(a: argparse.Namespace) -> str:
    """Sensors of the run for the note column ("" without sensors)."""
    out = []
    if a.cameras:
        out.append(f"cameras={a.cameras}@{a.camera_res}/{a.render_mode}")
    if a.lidars:
        out.append(f"lidars={a.lidars}@{a.lidar_hz}Hz/{a.lidar_pattern}")
    return " ".join(out)


def check_append_header(path: Path, fields: list[str]) -> None:
    """Refuse to append to a CSV whose header differs from `fields` (older column layout)."""
    if not path.exists():
        return
    with path.open(newline="") as f:
        header = next(csv.reader(f), None)
    if header != fields:
        raise SystemExit(f"--append: {path} has a different header ({header}); "
                         f"expected {fields}. Write to a new file instead.")


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--client", action="store_true", help=argparse.SUPPRESS)
    p.add_argument("--seconds", type=float, default=10.0)
    p.add_argument("--rate", type=float, default=100.0, help="command rate [Hz]")
    p.add_argument("--tick-ns", type=int, default=10_000_000, help="bridge physics tick")
    p.add_argument("--valid-ms", type=float, default=100.0, help="command validity")
    p.add_argument("--machine", default=None,
                   help="bridge namespace (default wheel_loader; site machines: backhoe, dozer, "
                        "truck)")
    p.add_argument("--executors", default="single,multi")
    p.add_argument("--rmws", default="auto", help="comma list or 'auto' (all installed)")
    p.add_argument("--out", default="docs/bench/ros2_bridge_latency.csv")
    p.add_argument("--note", default="")
    p.add_argument("--reps", type=int, default=1, help="repetitions of every case")
    p.add_argument("--append", action="store_true", help="append rows to --out")
    p.add_argument("--backend", default="mock", choices=["mock", "genesis"])
    p.add_argument("--model", default="cad_wl",
                   help="Genesis model (public models only); site machines cad_backhoe, "
                        "cad_dozer, cad_truck take joint-level commands (below)")
    p.add_argument("--joint-converter", default="sample_skid_drive", choices=SITE_CONVERTERS,
                   help="site machines: the bridge's converter (the test signal is built for "
                        "its schema)")
    add_site_motion_args(p)  # --motion (old spellings --site-motion, --site-dynamics accepted)
    p.add_argument("--cameras", default="", help="bridge cameras, e.g. ego (pass-through)")
    p.add_argument("--camera-res", default="640x360")
    add_render_mode_arg(p, "bridge render mode: auto (default) = render worker process for the "
                           "wheel loader; site machines: split in realtime, deferred in "
                           "lockstep; deferred / split force one")
    p.add_argument("--lidars", default="", help="bridge LiDARs, e.g. roof (pass-through)")
    p.add_argument("--lidar-hz", type=int, default=10)
    p.add_argument("--lidar-pattern", default="generic16")
    p.add_argument("--scenario", default="flat", choices=["pile", "flat"],
                   help="Genesis terrain (flat: the command drives forward unobstructed)")
    p.add_argument("--inputs", default=None, choices=["forward", "hold"],
                   help="command values (default forward for mock, hold for genesis)")
    p.add_argument("--startup-s", type=float, default=None,
                   help="wait for the bridge (default 15 s mock, 600 s genesis: build + compile)")
    a = p.parse_args()
    resolve_site_motion(p, a)
    resolve_render_mode(a)
    if a.append:
        check_append_header(Path(a.out), FIELDS)
    if a.inputs is None:
        a.inputs = "hold" if a.backend == "genesis" else "forward"
    if a.startup_s is None:
        a.startup_s = 600.0 if a.backend == "genesis" else 15.0
    if a.machine is None:
        a.machine = default_namespace(a.model) if a.backend == "genesis" else "wheel_loader"
    if a.client:
        print(json.dumps(client(a.seconds, a.rate, a.machine, a.valid_ms, a.startup_s,
                                a.inputs, a.model, a.joint_converter)),
              flush=True)
        # Results are written. Skip interpreter teardown: rclpy / DDS threads intermittently
        # aborted the process at exit ("terminate called without an active exception").
        os._exit(0)
    rmws = [r for r in RMWS if rmw_available(r)] if a.rmws == "auto" else a.rmws.split(",")
    rows = []
    note = a.note
    cases = [(rep, rmw, ex) for rep in range(1, a.reps + 1) for rmw in rmws
             for ex in a.executors.split(",")]
    for rep, rmw, ex in cases:
        if a.reps > 1:
            a.note = f"{note} rep {rep}".strip()
        row = run_case(rmw, ex, a)
        rows.append(row)
        print(", ".join(f"{k}={row[k]}" for k in FIELDS if k not in ("date",)), flush=True)
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    new = not (a.append and out.exists())
    with out.open("w" if new else "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            w.writeheader()
        w.writerows(rows)
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
