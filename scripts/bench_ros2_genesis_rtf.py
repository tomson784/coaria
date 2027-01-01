#!/usr/bin/env python3
"""RTF of the Genesis wheel loader with and without the ROS 2 SIM bridge.

The same headless Genesis cad_wl (machine mode, no cameras, CPU) is driven by the same fixed
lever script (`lever_values`: brake held, accelerator, boom and bucket levers switching sign) in
three ways:
- direct: in this process, `send_command` + `step(ticks_per_command)`, no ROS at all.
- lockstep: the bridge in its own process (`--mode ros2_lockstep`); this process calls the step
  service with the command in the request, back to back, as fast as possible (unpaced).
- realtime: the bridge in its own process (`--mode ros2_realtime`, RTF 1 pacing); this process
  publishes the commands at 1 / (ticks_per_command * tick) Hz. Overruns are counted by the
  bridge's physics thread.

Build + compile (connect) time is measured separately from the stepping. RTF is simulated time
/ wall time of the stepping only. Each run is a fresh process (fresh Genesis build; the kernel
cache in the container volume is warm after the first run).

Run inside coaria:ros2-genesis (scripts/ros2_docker.sh rtf-genesis [args]):
  python3 scripts/bench_ros2_genesis_rtf.py --modes direct,lockstep,realtime --reps 3 \
      --out <scratch>/ros2_bridge_genesis_rtf.csv

Sensors (image coaria:ros2-mio, with the WSL GPU overlay for the rendering):
`--cameras ego --machine-io-profile cad_wl_canonical` builds the same backend with the camera
(async render worker; render_wait as in lockstep) and the machine I/O sensor suite in every
mode. direct drains every frame (no ROS, no conversion); the bridge publishes them and the
client subscribes to every sensor topic (counting only, plus the camera receive age in
simulation time). The extra columns (SENSOR_FIELDS, written with --cameras /
--machine-io-profile / --sensor-columns) hold the bridge's camera statistics, the render worker
timings and the CPU time per process (/proc utime + stime during the stepping). GPU use is not
measured here: t0_unix / t1_unix (wall clock of the timed stepping) let host nvidia-smi samples
be cut to the stepping window. They stay on the system clock on purpose: nvidia-smi stamps its
samples with the same clock, so a host clock step moves both alike (t1_unix - t0_unix is not a
duration; wall_s and RTF use perf_counter).

Warm-up (`--warmup-commands`, default 0 = the original runs): that many commands of the lever
script are stepped untimed after connect (direct and lockstep alike; the timed run continues
the script from there, so the final angles stay comparable). Removes one-off first-step costs
(first render, lazy allocations) from the timed window.

Site machines (`--model cad_backhoe | cad_backhoe20 | cad_dozer | cad_truck`): the
same three modes with the site machine behind `--joint-converter sample_skid_drive` (direct:
`ConvertingBackend` in this process; bridge: `--joint-converter`, `--motion`) and the
fixed test signal of scripts/bench_site_signals.py instead of `lever_values` (travel held at
0, work-joint rates switching sign). Topics under /<backhoe|dozer|truck> (`--machine`). The
model column reads `<model>/<motion>` (older rows: `<model>/physical` = dynamic); final_boom /
final_bucket hold the positions of the first / second work joint (backhoe: swing / boom, dozer:
blade lift / tilt, truck: bed / "").
`--lidars roof` (with `--lidar-hz`, `--lidar-pattern`, `--lidar-objects`) adds the LiDAR in
every mode (the client counts the clouds in sensor_rx; noted in the note column); cameras as
above. `--client-impl cpp` (lockstep) passes the namespace and
the first two work channels with their limits to coaria_lockstep_client, which sends the same
signal (4 names; no warm-up: refused with `--warmup-commands` > 0); `--frontend cpp` hosts the site machine behind the C++ front-end.
`--depth-cameras ego` (a subset of --cameras) adds the depth image in every mode
(direct: drained with the colour frames; bridge: published on sensors/camera/<cam>/depth, the
client subscribes and counts it) and the DEPTH_FIELDS columns (only in files written with it).
`--camera-transport jpeg|png|zstd|h264|hevc` (with
`--camera-quality` / `--camera-encoder`) is passed to the bridge, and the client subscribes to
that topic instead of image_raw (counted under the same columns; put the transport in --note).

Timing columns (TIMING_FIELDS, appended after the other columns,
docs/ros2_internals.md §16.7.2; measurement only): step_wall_ms_* is the wall time of one command step as this script
sees it (direct: command + step + drain in this process; lockstep: request to response at the
client), mean / p50 / p99 over the timed commands. bridge_cost_ms_* (lockstep rows, when the same
rep ran direct): lockstep minus direct step_wall_ms (mean; p99 is the difference of the p99s, not
a p99 of differences), i.e. the bridge's fixed cost per step in absolute ms. late_* (realtime,
the bridge's whole life as the overrun count): per-tick lateness behind the deadline (p99 with
on-time ticks as 0, max), late_own / late_render: overrun ticks whose own loop exceeded the
period / that rendered. be_* : the backend's own timers as ms per tick (direct: timed window;
bridge: its whole life), be_ms_tick all of them ("k:v;..."; site machines split render into
render_draw and readback). overrun_ms / tick_ms (realtime): mean ms per overrun tick / per tick
of wake, step, each backend timer, step_other and bridge (coaria.adapters.ros2.tick_profile).
The bridge's late_* / be_* / overrun_ms / tick_ms come from its opt-in `--tick-profile`, which
this script passes (python front-end; `--no-tick-profile` for bridge code without the option).
`--append` to a file with the older header (without these columns) keeps that header.

Simulation only, SIM ROS domain only.
"""
from __future__ import annotations

import argparse
import csv
import datetime as dt
import hashlib
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

from coaria.cli_compat import add_renamed_option, check_renamed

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
    site_outputs,
    site_values,
    work_channels,
)

TICK_NS = 10_000_000
VALID_MS = 100.0
FIELDS = ["date", "mode", "rep", "rmw", "executor", "model", "scenario", "ticks",
          "ticks_per_command", "commands", "sim_s", "wall_s", "rtf", "wall_ms_per_tick",
          "step_ms_mean", "step_ms_max", "connect_s", "bridge_ticks", "bridge_overruns",
          "bridge_resyncs", "overrun_rate", "rejected", "final_boom", "final_bucket", "client", "code", "note"]
# sensor runs: appended columns, only in files written with sensors / --sensor-columns
SENSOR_FIELDS = ["cameras", "camera_res", "profile", "image", "frames", "camera_rx",
                 "camera_rx_wall_hz", "camera_rx_age_ms_p50", "camera_rx_age_ms_p99",
                 "camera_published", "camera_overwritten", "camera_queue_overflow",
                 "camera_latency_ms_p50", "camera_latency_ms_p99", "camera_convert_ms_mean",
                 "camera_publish_ms_mean", "render_submitted", "render_delivered",
                 "render_skipped", "render_ms_mean", "render_ms_p99", "render_shm_write_ms_mean",
                 "render_poll_copy_ms_mean", "imu_rx", "sensor_rx", "sync_last",
                 "cpu_main_s", "cpu_worker_s", "cpu_client_s", "warmup", "t0_unix", "t1_unix",
                 "camera_tail_published", "camera_reset_dropped", "sensor_rx_hz", "rock_pool"]
# depth runs: appended after SENSOR_FIELDS, only with --depth-cameras
DEPTH_FIELDS = ["depth_cameras", "depth_frames", "depth_published", "depth_missing",
                "depth_convert_ms_mean", "depth_publish_ms_mean", "depth_rx"]
# timing (docs/ros2_internals.md §16.7.2): appended last (older files may lack these columns)
TIMING_FIELDS = ["step_wall_ms_mean", "step_wall_ms_p50", "step_wall_ms_p99",
                 "bridge_cost_ms_mean", "bridge_cost_ms_p99", "late_ms_p99", "late_ms_max",
                 "late_own", "late_render", "be_vis_ms_tick", "be_render_ms_tick",
                 "be_readback_ms_tick", "be_ms_tick", "overrun_ms", "tick_ms"]
RENDER_KEYS = {"render_submitted": "render_submitted", "render_delivered": "render_delivered",
               "render_skipped": "render_skipped", "render_render_ms_mean": "render_ms_mean",
               "render_render_ms_p99": "render_ms_p99",
               "render_shm_write_ms_mean": "render_shm_write_ms_mean",
               "render_poll_copy_ms_mean": "render_poll_copy_ms_mean"}


def pctl(values, q: float) -> float | str:
    """q-quantile (nearest rank below, as the other percentiles of the benches); "" if empty."""
    if not values:
        return ""
    s = sorted(values)
    return s[min(len(s) - 1, int(q * len(s)))]


def step_wall_columns(step_s: list[float]) -> dict:
    """step_wall_ms_mean / p50 / p99 from per-step wall times [s]."""
    if not step_s:
        return {}
    ms = [1e3 * x for x in step_s]
    return {"step_wall_ms_mean": round(sum(ms) / len(ms), 4),
            "step_wall_ms_p50": round(pctl(ms, 0.5), 4),
            "step_wall_ms_p99": round(pctl(ms, 0.99), 4)}


def bridge_cost_columns(lock: dict, direct: dict | None) -> dict:
    """Lockstep minus direct step_wall_ms (mean, p99): the bridge's cost per step [ms]."""
    if not direct:
        return {}
    out = {}
    for q in ("mean", "p99"):
        a, b = lock.get(f"step_wall_ms_{q}"), direct.get(f"step_wall_ms_{q}")
        if isinstance(a, (int, float)) and isinstance(b, (int, float)):
            out[f"bridge_cost_ms_{q}"] = round(a - b, 4)
    return out


def split_render(d: dict) -> dict:
    """render - readback as render_draw when both are there (same rule as tick_profile)."""
    if "render" in d and "readback" in d:
        d = dict(d)
        d["render_draw"] = d.pop("render") - d["readback"]
    return d


def backend_timing_columns(ms_tick: dict) -> dict:
    """be_* columns from the backend timers as ms per tick (keys as the backend's; render may
    already be split into render_draw + readback)."""
    if not ms_tick:
        return {}
    render = ms_tick.get("render", ms_tick.get("render_draw", 0.0) + ms_tick.get("readback", 0.0))
    out = {"be_vis_ms_tick": round(ms_tick.get("vis", 0.0), 4),
           "be_render_ms_tick": round(render, 4),
           "be_ms_tick": ";".join(f"{k}:{v:.3f}" for k, v in ms_tick.items())}
    if "readback" in ms_tick:
        out["be_readback_ms_tick"] = round(ms_tick["readback"], 4)
    return out


def timer_delta_ms_tick(t0: dict, t1: dict, ticks: int) -> dict:
    """Backend timers [s] before / after -> ms per tick (render split as above)."""
    if not ticks:
        return {}
    return {k: 1e3 * v / ticks for k, v in
            split_render({k: t1[k] - t0.get(k, 0.0) for k in t1}).items()}


def tick_profile_columns(tp: dict) -> dict:
    """CSV columns from the bridge's `tick_profile` line (Bridge.tick_profile_stats)."""
    if not tp:
        return {}
    be = {k[len("backend_"):-len("_ms_per_tick")]: v for k, v in tp.items()
          if k.startswith("backend_") and k.endswith("_ms_per_tick")}
    out = backend_timing_columns(be)
    for k in ("late_ms_p99", "late_ms_max", "late_own", "late_render"):
        if k in tp:
            out[k] = tp[k]
    for part in ("overrun_ms", "tick_ms"):
        items = [(k[len(part) + 1:], v) for k, v in tp.items() if k.startswith(part + "_")]
        if items:
            out[part] = ";".join(f"{k}:{v:.3f}" for k, v in items)
    return out


def lever_values(k: int) -> dict[str, float]:
    """Command k of the fixed script (deterministic; brake held so the machine stays put)."""
    boom = 0.6 if (k // 100) % 2 == 0 else -0.6  # switches every 100 commands
    bucket = 0.5 if (k // 50) % 2 == 0 else -0.5
    return {"accelerator": 0.5, "service_brake": 1.0, "boom_lever": boom,
            "bucket_lever": bucket}


def outputs(values) -> tuple[float, float]:
    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
    o = S.named(tuple(values), outputs=True)
    return round(o["boom_angle"], 4), round(o["bucket_angle"], 4)


# ------------------------------------------------------------------ direct (no ROS)
def proc_cpu_s(pid: int) -> float:
    """utime + stime of a process [s] (/proc; 0 when gone)."""
    try:
        with open(f"/proc/{pid}/stat") as f:
            parts = f.read().rsplit(")", 1)[1].split()
    except OSError:
        return 0.0
    return (int(parts[11]) + int(parts[12])) / os.sysconf("SC_CLK_TCK")


def child_pids(pid: int) -> list[int]:
    out = []
    for d in os.listdir("/proc"):
        if not d.isdigit():
            continue
        try:
            with open(f"/proc/{d}/stat") as f:
                ppid = int(f.read().rsplit(")", 1)[1].split()[1])
        except (OSError, ValueError, IndexError):
            continue
        if ppid == pid:
            out.append(int(d))
    return out


def cpu_of(pid: int) -> tuple[float, float]:
    """(CPU s of `pid`, CPU s of its children: the render worker)."""
    return proc_cpu_s(pid), sum(proc_cpu_s(c) for c in child_pids(pid))


def build_backend(a: argparse.Namespace):
    from coaria.adapters.ros2.backend import make_backend
    cams = tuple(c for c in a.cameras.split(",") if c)
    w, h = (int(x) for x in a.camera_res.lower().split("x"))
    site = is_site(a.model)
    skw = ({"control_mode": "joint", "motion": a.site_motion} if site else {})
    if getattr(a, "lidars", ""):
        skw.update(lidars=tuple(x for x in a.lidars.split(",") if x), lidar_hz=a.lidar_hz,
                   lidar_pattern=a.lidar_pattern, lidar_wait=True)
        if getattr(a, "lidar_objects", "off") != "off":  # opt-in
            skw["lidar_objects"] = a.lidar_objects
    if getattr(a, "depth_cameras", ""):
        skw["depth_cameras"] = tuple(x for x in a.depth_cameras.split(",") if x)
    be = make_backend("genesis", TICK_NS, model=a.model, scenario=a.scenario, cameras=cams,
                      camera_res=(w, h), render_mode=a.render_mode, render_wait=True,
                      grain_pool=a.grains, **skw)
    if site:  # as the bridge: the converter's schema in front of the joint-level backend
        from coaria.joint_io import ConvertingBackend, load_converter
        be = ConvertingBackend(be, load_converter(a.joint_converter, be.machine_info()))
    if a.machine_io_profile:
        from coaria.machine_io import MachineIoBackend, load_bound
        be = MachineIoBackend(be, *load_bound(a.machine_io_profile, None))
    if cams:
        be.enable_frame_drain(64)
    if getattr(a, "lidars", ""):
        be.enable_lidar_drain(64)
    return be, cams


def run_direct(a: argparse.Namespace) -> dict:
    from coaria.core.machine import WHEEL_LOADER_SCHEMA
    be, cams = build_backend(a)
    site = is_site(a.model)
    S = be.schema if (a.machine_io_profile or site) else WHEEL_LOADER_SCHEMA
    values = (lambda k: site_values(k, S)) if site else lever_values
    lid = bool(a.lidars)
    clouds = 0
    t0 = time.perf_counter()
    be.connect()
    connect_s = time.perf_counter() - t0
    depth_frames = 0

    def take() -> int:  # colour frames taken; depth frames counted apart
        nonlocal depth_frames
        d = be.drain_frames()
        nd = sum(f.encoding == "32FC1" for f, _ in d)
        depth_frames += nd
        return len(d) - nd
    frames = take() if cams else 0  # the connect frame
    n_sensor = 0
    obs = be.observe()
    n_cmd = a.ticks // a.ticks_per_command
    for k in range(a.warmup_commands):  # untimed (see --warmup-commands)
        st = obs.machine.stamp
        be.send_command(S.command(st, st.ns + int(VALID_MS * 1e6), k, **values(k)))
        obs = be.step(a.ticks_per_command)
        if cams:
            frames += take()
        if lid:
            be.drain_lidar()
    step_s, step_max = 0.0, 0.0
    step_walls: list[float] = []
    inner = getattr(be, "inner", be)
    snap = (inner.timing_snapshot if callable(getattr(inner, "timing_snapshot", None))
            else (lambda: dict(inner.timing)) if isinstance(getattr(inner, "timing", None), dict)
            else None)
    tm0 = snap() if snap is not None else None
    me = os.getpid()
    c0 = cpu_of(me)
    t0_unix = time.time()
    w0 = time.perf_counter()
    for k in range(a.warmup_commands, a.warmup_commands + n_cmd):
        it0 = time.perf_counter()
        st = obs.machine.stamp
        be.send_command(S.command(st, st.ns + int(VALID_MS * 1e6), k, **values(k)))
        s0 = time.perf_counter()
        obs = be.step(a.ticks_per_command)
        ds = time.perf_counter() - s0
        step_s += ds
        step_max = max(step_max, ds / a.ticks_per_command)
        n_sensor += len(obs.sensors)
        if cams:  # every frame taken (ownership passes here), nothing converted
            frames += take()
        if lid:  # every cloud taken, nothing converted
            clouds += len(be.drain_lidar())
        step_walls.append(time.perf_counter() - it0)
    wall = time.perf_counter() - w0
    tm1 = snap() if snap is not None else None
    t1_unix = time.time()
    c1 = cpu_of(me)
    ticks = n_cmd * a.ticks_per_command
    boom, bucket = (site_outputs(S, [c.name for c in S.outputs], obs.machine.values) if site
                    else outputs(obs.machine.values))
    be.disconnect()
    out = {"rmw": "", "executor": "", "ticks": ticks, "commands": n_cmd, "wall_s": wall,
           "step_ms_mean": 1e3 * step_s / ticks, "step_ms_max": 1e3 * step_max,
           "connect_s": connect_s, "rejected": 0, "final_boom": boom, "final_bucket": bucket,
           **step_wall_columns(step_walls)}
    if tm0 is not None:
        out.update(backend_timing_columns(timer_delta_ms_tick(tm0, tm1, ticks)))
    if cams or a.machine_io_profile or lid:
        # direct: suite frames returned by observe() (camera frames not included: drained)
        rx = f"suite_frames_direct:{n_sensor}" + (f";lidar_clouds_direct:{clouds}" if lid else "")
        if getattr(a, "depth_cameras", ""):
            out["depth_frames"] = depth_frames
        out.update({"frames": frames, "sensor_rx": rx,
                    "cpu_main_s": round(c1[0] - c0[0], 2),
                    "cpu_worker_s": round(c1[1] - c0[1], 2),
                    "t0_unix": round(t0_unix, 3), "t1_unix": round(t1_unix, 3)})
        if lid and hasattr(inner, "lidar_stats"):  # printed only, not a CSV column
            out["lidar_stats"] = {f"lidar_{k}": v for k, v in inner.lidar_stats().items()}
        r = inner.render_stats() if hasattr(inner, "render_stats") else None
        for k, v in (r or {}).items():
            if f"render_{k}" in RENDER_KEYS:
                out[RENDER_KEYS[f"render_{k}"]] = v
    return out


def run_direct_child(a: argparse.Namespace) -> dict:
    """run_direct in a fresh process (one Genesis build per process, as for the bridge)."""
    cl = subprocess.run([sys.executable, __file__, "--client", "direct", "--ticks", str(a.ticks),
                         "--ticks-per-command", str(a.ticks_per_command), "--model", a.model,
                         "--scenario", a.scenario, "--warmup-commands", str(a.warmup_commands),
                         *sensor_args(a), *site_args(a)],
                        capture_output=True, text=True, check=False,
                        timeout=a.startup_s + a.ticks * TICK_NS / 1e9 * 20 + 120)
    if cl.returncode != 0:
        raise RuntimeError(f"direct run failed:\n{cl.stdout[-4000:]}\n{cl.stderr[-4000:]}")
    return json.loads(cl.stdout.strip().splitlines()[-1])


# ------------------------------------------------------------------ bridge process
def start_bridge(a: argparse.Namespace, mode: str) -> subprocess.Popen:
    env = dict(os.environ, RMW_IMPLEMENTATION=a.rmw, PYTHONUNBUFFERED="1")
    # --frontend only when not the default, so that older bridge code (main) still runs
    front = (["--frontend", a.frontend, "--spin-us", str(a.spin_us)]
             if a.frontend != "python" else [])
    if not a.lockstep_prepare:  # only when off, so that older bridge code (main) still runs
        front.append("--no-lockstep-prepare")
    if a.tick_profile and a.frontend == "python":  # TIMING_FIELDS late_* / be_* (bridge rows)
        front.append("--tick-profile")
    front += sensor_args(a)  # empty without sensors (older bridge code has no camera options)
    if is_site(a.model):  # empty for the wheel loader (argv unchanged)
        front += ["--machine", a.machine, *site_bridge_args(a)]
    return subprocess.Popen([sys.executable, "-m", "coaria.adapters.ros2.bridge",
                             "--mode", f"ros2_{mode}",
                             "--backend", "genesis", "--model", a.model,
                             "--scenario", a.scenario, "--tick-ns", str(TICK_NS), *front],
                            env=env, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def stop_bridge(br: subprocess.Popen) -> tuple[dict, str]:
    br.send_signal(signal.SIGTERM)
    try:
        out, _ = br.communicate(timeout=30)
    except subprocess.TimeoutExpired:
        br.kill()
        out, _ = br.communicate()
    stats: dict = {}
    for line in out.splitlines():
        if "camera_stats " in line:
            stats["camera"] = json.loads(line.split("camera_stats ", 1)[1])
            continue
        if "lidar_stats " in line:  # printed only, not a CSV column
            stats["lidar"] = json.loads(line.split("lidar_stats ", 1)[1])
            continue
        if "tick_profile " in line:  # TIMING_FIELDS (absent with older bridge code)
            stats["tick_profile"] = json.loads(line.split("tick_profile ", 1)[1])
            continue
        if "stopped after" in line:
            for tok in line.split():
                if "=" in tok:
                    k, v = tok.split("=", 1)
                    stats[k] = v
            stats["ticks"] = line.split("stopped after ")[1].split()[0]
    return stats, out


def run_client(a: argparse.Namespace, mode: str) -> dict:
    """Client side in a child process with the chosen RMW (this file with --client)."""
    env = dict(os.environ, RMW_IMPLEMENTATION=a.rmw, PYTHONUNBUFFERED="1")
    br = start_bridge(a, mode)
    cpp_client = mode == "lockstep" and a.client_impl == "cpp"
    if cpp_client:  # C++ lockstep client (ros2/coaria_bridge_cpp): different condition
        cmd = [str(cpp_tool("coaria_lockstep_client")), "--ticks", str(a.ticks),
               "--ticks-per-command", str(a.ticks_per_command), "--startup-s", str(a.startup_s),
               *cpp_client_site_args(a)]
    else:
        cmd = [sys.executable, __file__, "--client", mode, "--ticks", str(a.ticks),
               "--ticks-per-command", str(a.ticks_per_command),
               "--startup-s", str(a.startup_s), "--client-wait", a.client_wait,
               "--client-feedback-topic", a.client_feedback_topic,
               "--bridge-pid", str(br.pid), "--warmup-commands", str(a.warmup_commands),
               *sensor_args(a), *site_args(a),
               *(["--model", a.model] if is_site(a.model) else [])]
    try:
        cl = subprocess.run(cmd, env=env, capture_output=True, text=True, check=False,
                            timeout=a.startup_s + a.ticks * TICK_NS / 1e9 * 20 + 120)
    finally:
        stats, br_out = stop_bridge(br)
    if cl.returncode != 0:
        raise RuntimeError(f"client failed ({mode}):\n{cl.stderr}\n{br_out}")
    res = json.loads(cl.stdout.strip().splitlines()[-1])
    if cpp_client:  # site machines: null = no second work joint ("", as site_outputs)
        for key, col in (("boom", "final_boom"), ("bucket", "final_bucket")):
            v = res.pop(key)
            res[col] = "" if v is None else round(v, 4)
    res.update({"rmw": a.rmw, "executor": "single",
                "step_ms_mean": float(stats.get("step_ms_mean", "nan")),
                "step_ms_max": float(stats.get("step_ms_max", "nan")),
                "connect_s": float(stats.get("connect_s", "nan")),
                "bridge_ticks": int(stats.get("ticks", 0)),
                "bridge_overruns": int(stats.get("overruns", 0)),
                "bridge_resyncs": int(stats.get("resyncs", 0))})
    if mode == "realtime" and res["bridge_ticks"]:
        res["overrun_rate"] = res["bridge_overruns"] / res["bridge_ticks"]
    cam = stats.get("camera") or {}
    for k in ("camera_published", "camera_overwritten", "camera_queue_overflow",
              "camera_latency_ms_p50", "camera_latency_ms_p99", "camera_convert_ms_mean",
              "camera_publish_ms_mean", "camera_tail_published", "camera_reset_dropped",
              "depth_published", "depth_missing", "depth_convert_ms_mean",
              "depth_publish_ms_mean"):
        if k in cam:
            res[k] = cam[k]
    for k, col in RENDER_KEYS.items():
        if k in cam:
            res[col] = cam[k]
    if stats.get("lidar"):
        res["lidar_stats"] = stats["lidar"]
    res.update(tick_profile_columns(stats.get("tick_profile") or {}))
    return res


def resolved_grain_pool(grains: int | None) -> int:
    """Pool size the backend builds (the bench uses the default material, soil; no Genesis
    import: genesis_wl imports Genesis lazily)."""
    from coaria.backends.genesis_wl import GenesisWLConfig, resolve_grain_pool
    from coaria.terrain.heightfield import MATERIALS
    cfg = GenesisWLConfig(grain_pool=grains)
    return resolve_grain_pool(cfg, MATERIALS[cfg.material])


def sensor_args(a: argparse.Namespace) -> list[str]:
    """Backend options shared by the direct child and the bridge: cameras, machine I/O profile
    and the rigid grain pool (each only when set, so that older bridge code still runs)."""
    out = [] if a.grains is None else ["--grains", str(a.grains)]
    if a.cameras:
        out += ["--cameras", a.cameras, "--camera-res", a.camera_res,
                "--render-mode", a.render_mode]
    if getattr(a, "camera_transport", "raw") != "raw":  # only when set (older bridge code)
        out += ["--camera-transport", a.camera_transport, *a.camera_transport_args]
    if getattr(a, "depth_cameras", ""):
        out += ["--depth-cameras", a.depth_cameras]
    if getattr(a, "lidars", ""):
        out += ["--lidars", a.lidars, "--lidar-hz", str(a.lidar_hz),
                "--lidar-pattern", a.lidar_pattern]
        if getattr(a, "lidar_objects", "off") != "off":
            out += ["--lidar-objects", a.lidar_objects]
    if a.machine_io_profile:
        out += ["--machine-io-profile", a.machine_io_profile]
    return out


def site_args(a: argparse.Namespace) -> list[str]:
    """Site-machine options for the child processes of this script (direct, client); empty
    for the wheel loader (argv unchanged)."""
    if not is_site(a.model):
        return []
    return ["--machine", a.machine, "--joint-converter", a.joint_converter,
            "--motion", a.site_motion]


def cpp_client_site_args(a: argparse.Namespace) -> list[str]:
    """coaria_lockstep_client options of a site machine run: namespace and the first two work
    channels of the command schema with their upper limits (the client builds `site_values`
    from them); empty for the wheel loader (argv unchanged)."""
    if not is_site(a.model):
        return []
    work = work_channels(site_command_schema(a.model, a.joint_converter))[:2]
    return ["--ns", a.machine, "--site", ",".join(f"{c.name}:{c.hi!r}" for c in work)]


def cpp_tool(name: str) -> Path:
    """An executable of ros2/coaria_bridge_cpp (installed in the ROS images)."""
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        p = Path(prefix) / "lib" / "coaria_bridge_cpp" / name
        if prefix and p.is_file():
            return p
    raise SystemExit(f"{name} not found (ros2/coaria_bridge_cpp is built in the ROS images)")


def client(mode: str, ticks: int, tpc: int, startup_s: float, client_wait: str = "event",
           feedback_topic: bool = True, a: argparse.Namespace | None = None) -> dict:
    import rclpy
    from coaria_msgs.msg import MachineCommand as MachineCommandMsg
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from coaria_msgs.srv import Step
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions

    from coaria.adapters.ros2.bridge import FEEDBACK_QOS, REALTIME_COMMAND_QOS
    from coaria.adapters.ros2.config import check_sim_domain
    from coaria.adapters.ros2.first_call import wait_step_answers
    from coaria.adapters.ros2.mapping import command_to_msg
    from coaria.core.contracts import ClockDomain, Stamp
    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S

    site = a is not None and is_site(a.model)
    ns = f"/{a.machine}" if a is not None else "/wheel_loader"
    if site:  # the bridge's command schema (sample_skid_drive/0.1)
        S = site_command_schema(a.model, a.joint_converter)

    def values(k: int) -> dict[str, float]:
        return site_values(k, S) if site else lever_values(k)

    domain = check_sim_domain()
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
    node = Node("coaria_rtf_client", context=ctx)
    lock = threading.Lock()
    state: dict = {"fb": None, "first": None, "last": None}

    def on_fb(m: MachineFeedbackMsg) -> None:
        now = time.perf_counter()
        with lock:
            state["fb"] = m
            if state["first"] is None and state.get("armed"):
                state["first"] = (m.stamp_ns, now)
            state["last"] = (m.stamp_ns, now)

    sub = node.create_subscription(MachineFeedbackMsg, f"{ns}/feedback", on_fb, FEEDBACK_QOS)
    sens = (SensorCounter(node, mode, a, state, lock)
            if a is not None and (a.cameras or a.machine_io_profile or a.lidars) else None)
    bridge_pid = a.bridge_pid if a is not None else 0
    c0 = c1 = None
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    # lockstep with --client-wait spin: no executor thread, the main thread spins (below)
    spin_main = mode == "lockstep" and client_wait == "spin"
    th = threading.Thread(target=ex.spin, daemon=True)
    if not spin_main:
        th.start()
    end = time.monotonic() + startup_s
    n_cmd = ticks // tpc
    rejected = 0

    def cmd_msg(k: int, fb: MachineFeedbackMsg):
        st = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch)
        return command_to_msg(S.command(st, st.ns + int(VALID_MS * 1e6), k, **values(k)))

    def idle(dt: float) -> None:
        if spin_main:
            ex.spin_once(timeout_sec=dt)
        else:
            time.sleep(dt)

    if mode == "lockstep":
        cli = node.create_client(Step, f"{ns}/step")
        while not cli.wait_for_service(timeout_sec=0.5):
            if time.monotonic() > end:
                raise SystemExit("step service not available")
        while state["fb"] is None:
            if time.monotonic() > end:
                raise SystemExit("no feedback from the bridge")
            idle(0.01)
        if not wait_step_answers(
                cli, lambda fut, dt: ex.spin_until_future_complete(fut, timeout_sec=dt)
                if spin_main else time.sleep(0.001), startup_s):
            raise SystemExit("step service does not answer")
        if not feedback_topic:
            # the step responses carry the feedback: stop receiving the topic copy
            node.destroy_subscription(sub)
        fb = state["fb"]
        done = threading.Event()
        warm = a.warmup_commands if a is not None else 0
        for k in range(warm):  # untimed (see --warmup-commands)
            fut = cli.call_async(Step.Request(ticks=tpc, with_command=True,
                                              command=cmd_msg(k, fb)))
            if spin_main:
                ex.spin_until_future_complete(fut, timeout_sec=30.0)
            else:
                done.clear()
                fut.add_done_callback(lambda _f: done.set())
                done.wait(30.0)
            if not fut.done():
                raise SystemExit(f"warm-up step {k} timed out")
            fb = fut.result().feedback
        fb0 = fb
        if bridge_pid:
            c0 = (cpu_of(bridge_pid), proc_cpu_s(os.getpid()))
        if sens is not None:
            sens.arm()
        t0_unix = time.time()
        step_walls: list[float] = []
        w0 = time.perf_counter()
        for k in range(warm, warm + n_cmd):
            it0 = time.perf_counter()
            req = Step.Request(ticks=tpc, with_command=True, command=cmd_msg(k, fb))
            fut = cli.call_async(req)
            if spin_main:
                ex.spin_until_future_complete(fut, timeout_sec=30.0)
                if not fut.done():
                    raise SystemExit(f"step {k} timed out")
            else:
                done.clear()
                fut.add_done_callback(lambda _f: done.set())
                if not done.wait(30.0):
                    raise SystemExit(f"step {k} timed out")
            res = fut.result()
            if not res.success:
                rejected += 1
            fb = res.feedback
            step_walls.append(time.perf_counter() - it0)
        wall = time.perf_counter() - w0
        t1_unix = time.time()
        if bridge_pid:
            c1 = (cpu_of(bridge_pid), proc_cpu_s(os.getpid()))
        # ticks actually stepped (a rejected request command does not step)
        sim_ticks = (fb.stamp_ns - fb0.stamp_ns) // TICK_NS
    else:  # realtime
        pub = node.create_publisher(MachineCommandMsg, f"{ns}/command", REALTIME_COMMAND_QOS)
        while state["fb"] is None or pub.get_subscription_count() < 1:
            if time.monotonic() > end:
                raise SystemExit("no feedback from the bridge")
            time.sleep(0.01)
        time.sleep(0.5)  # discovery settles
        if bridge_pid:
            c0 = (cpu_of(bridge_pid), proc_cpu_s(os.getpid()))
        if sens is not None:
            sens.arm()
        with lock:
            state["armed"] = True
        t0_unix = time.time()
        period = tpc * TICK_NS / 1e9
        t_next = time.monotonic()
        for k in range(n_cmd):
            with lock:
                fb = state["fb"]
            pub.publish(cmd_msg(k, fb))
            t_next += period
            d = t_next - time.monotonic()
            if d > 0:
                time.sleep(d)
        time.sleep(0.3)
        t1_unix = time.time()
        if bridge_pid:
            c1 = (cpu_of(bridge_pid), proc_cpu_s(os.getpid()))
        with lock:
            (s0, w0), (s1, w1) = state["first"], state["last"]
            fb = state["fb"]
        wall = w1 - w0
        sim_ticks = (s1 - s0) // TICK_NS
        rejected = int(fb.commands_rejected)
    boom, bucket = site_outputs(S, fb.names, fb.values) if site else outputs(fb.values)
    out = {"ticks": int(sim_ticks), "commands": n_cmd, "wall_s": wall, "rejected": rejected,
           "final_boom": boom, "final_bucket": bucket}
    if mode == "lockstep":
        out.update(step_wall_columns(step_walls))
    if sens is not None:
        out.update({"t0_unix": round(t0_unix, 3), "t1_unix": round(t1_unix, 3)})
        if c0 is not None and c1 is not None:
            out.update({"cpu_main_s": round(c1[0][0] - c0[0][0], 2),
                        "cpu_worker_s": round(c1[0][1] - c0[0][1], 2),
                        "cpu_client_s": round(c1[1] - c0[1], 2)})
        out.update(sens.result(wall, spin=(ex.spin_once if spin_main else None)))
    ex.shutdown(timeout_sec=2.0)
    if th.is_alive():
        th.join(timeout=5.0)
    node.destroy_node()
    rclpy.shutdown(context=ctx)
    return out


class SensorCounter:
    """Client side of a sensor run: subscribes to every sensor topic of the bridge (counting
    only) and records the receive age of the images in simulation time (stamp of the latest
    feedback topic message at receipt - image stamp). camera_rx: images received from the start
    of the stepping until 3 s after its end; camera_rx_wall_hz: those received during the
    stepping / its wall time. realtime: the bridge keeps publishing after the client's last
    command, so camera_published (bridge lifetime) is larger than camera_rx."""

    def __init__(self, node, mode: str, a: argparse.Namespace, state: dict, lock) -> None:
        from coaria_io_msgs.msg import SensorFrameInfo, SensorSync
        from sensor_msgs.msg import CameraInfo, Image, PointCloud2

        from coaria.adapters.ros2 import sensor_convert as sc
        from coaria.adapters.ros2.bridge import (
            CAMERA_RT_QOS,
            SENSOR_QOS,
            SYNC_QOS,
            camera_lockstep_qos,
        )
        self.state, self.lock = state, lock
        self.counts: dict[str, int] = {}
        self.ages: list[float] = []
        self.armed = False
        self.syncs: list = []
        ns = f"/{a.machine}"
        self.cams = [c for c in a.cameras.split(",") if c]
        qos = camera_lockstep_qos(TICK_NS, 20) if mode == "lockstep" else CAMERA_RT_QOS
        for c in (x for x in getattr(a, "depth_cameras", "").split(",") if x):
            node.create_subscription(Image, sc.camera_topic(ns, c, "depth"),
                                     lambda m, k=f"{c}/depth": self._count(k), qos)
        img_type, leaf = Image, "image_raw"
        tr = getattr(a, "camera_transport", "raw")
        if tr != "raw":  # counted under "<cam>/image_raw"
            from coaria.adapters.ros2.camera_encode import CameraTransport
            leaf = CameraTransport(tr).topic_leaf
            if tr in ("h264", "hevc"):
                from ffmpeg_image_transport_msgs.msg import FFMPEGPacket as img_type
            else:
                from sensor_msgs.msg import CompressedImage as img_type
        for c in self.cams:
            node.create_subscription(img_type, sc.camera_topic(ns, c, leaf),
                                     lambda m, c=c: self._img(c, m), qos)
            for leaf, typ in (("camera_info", CameraInfo), ("frame_info", SensorFrameInfo)):
                node.create_subscription(typ, sc.camera_topic(ns, c, leaf),
                                         lambda m, k=f"{c}/{leaf}": self._count(k), qos)
        lqos = camera_lockstep_qos(TICK_NS, a.lidar_hz) if mode == "lockstep" else CAMERA_RT_QOS
        for li in (x for x in a.lidars.split(",") if x):  # counted only (sensor_rx)
            node.create_subscription(PointCloud2, sc.lidar_topic(ns, li),
                                     lambda m, k=f"lidar_{li}": self._count(k), lqos)
        if a.machine_io_profile:
            from coaria.adapters.ros2.machine_io import convert
            from coaria.machine_io import load_bound
            _, suite = load_bound(a.machine_io_profile, None)
            for s in convert.produced(suite):
                node.create_subscription(convert.MSG_TYPES[s.type], convert.sensor_topic(ns, s),
                                         lambda m, k=s.name: self._count(k), SENSOR_QOS)
        if mode == "lockstep":
            topic = (f"{ns}/machine_io/sensor_sync" if a.machine_io_profile
                     else f"{ns}/sensors/sync")
            node.create_subscription(SensorSync, topic, self._sync, SYNC_QOS)

    def arm(self) -> None:
        with self.lock:
            self.armed = True
            self.counts = {}
            self.ages = []

    def _count(self, key: str) -> None:
        with self.lock:
            if self.armed:
                self.counts[key] = self.counts.get(key, 0) + 1

    def _img(self, cam: str, m) -> None:
        stamp = int(m.header.stamp.sec) * 1_000_000_000 + int(m.header.stamp.nanosec)
        with self.lock:
            if not self.armed:
                return
            key = f"{cam}/image_raw"
            self.counts[key] = self.counts.get(key, 0) + 1
            fb = self.state["fb"]
            if fb is not None:
                self.ages.append((fb.stamp_ns - stamp) / 1e6)

    def _sync(self, m) -> None:
        with self.lock:
            self.syncs.append(dict(zip(m.sensor_names, m.published, strict=True)))

    def result(self, wall: float, spin) -> dict:
        with self.lock:  # received during the stepping (for the rates)
            rx_run = sum(self.counts.get(f"{c}/image_raw", 0) for c in self.cams)
            run_counts = dict(self.counts)
        # give the last step's topics time to arrive (lockstep: published after the response)
        end = time.monotonic() + 3.0
        while time.monotonic() < end:
            if spin is not None:
                spin(timeout_sec=0.05)
            else:
                time.sleep(0.05)
        with self.lock:
            counts = dict(self.counts)
            ages = sorted(self.ages)
            last = self.syncs[-1] if self.syncs else {}
        rx = sum(counts.get(f"{c}/image_raw", 0) for c in self.cams)

        def pct(q):
            return round(ages[min(len(ages) - 1, int(q * len(ages)))], 1) if ages else ""
        imu = sum(v for k, v in counts.items() if k.startswith("imu"))
        return {"camera_rx": rx, "camera_rx_wall_hz": round(rx_run / wall, 2) if wall else "",
                "camera_rx_age_ms_p50": pct(0.5), "camera_rx_age_ms_p99": pct(0.99),
                "imu_rx": imu,
                "depth_rx": sum(v for k, v in counts.items() if k.endswith("/depth")),
                "sensor_rx": ";".join(f"{k}:{v}" for k, v in sorted(counts.items())),
                "sync_last": ";".join(f"{k}:{v}" for k, v in sorted(last.items())),
                # per topic, messages received during the stepping / its wall time (lockstep:
                # wall-clock rate at the achieved RTF; realtime: RTF 1, the sensor rate)
                "sensor_rx_hz": ";".join(f"{k}:{v / wall:.2f}" for k, v in
                                         sorted(run_counts.items())) if wall else ""}


# ------------------------------------------------------------------ main
def code_version() -> str:
    """Which bridge code ran: git HEAD (+ "-dirty" when src/ or scripts/ differ from it, or
    "nogit") and a hash of the ROS 2 adapter sources (src/coaria/adapters/ros2/*.py,
    the scene hosts of src/coaria/backends, src/coaria/backends/parts/*.py, src/coaria/machine_io/backend.py and
    ros2/coaria_bridge_cpp/src/*.cpp), which tells uncommitted variants apart. The image id does not: compose mounts the working tree."""
    root = Path(__file__).resolve().parents[1]
    h = hashlib.sha256()
    for f in sorted((root / "src/coaria/adapters/ros2").glob("*.py")):
        h.update(f.name.encode() + b"\0" + f.read_bytes())
    # the hosted backends' step / prepare_next_tick and the machine-I/O wrapper
    for rel in ("src/coaria/machine_io/backend.py", *(f"src/coaria/backends/{n}.py" for n in (
            "genesis_wl", "hosted_scene", "machine_scene", "scene_grains", "scene_physics", "scene_view",
            "sensor_handover", "wl_render_worker", "wl_scene", "wl_visuals"))):
        f = root / rel
        if f.is_file():
            h.update(rel.encode() + b"\0" + f.read_bytes())
    for f in sorted((root / "src/coaria/backends/parts").glob("*.py")):
        h.update(b"parts/" + f.name.encode() + b"\0" + f.read_bytes())
    # C++ front-end source (the binary in the image is built from it at image build)
    for f in sorted((root / "ros2/coaria_bridge_cpp/src").glob("*.cpp")):
        h.update(f.name.encode() + b"\0" + f.read_bytes())
    try:
        head = subprocess.run(["git", "-C", str(root), "rev-parse", "--short=7", "HEAD"],
                              capture_output=True, text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "-C", str(root), "status", "--porcelain", "--",
                                "src", "scripts", "ros2"],
                               capture_output=True, text=True, check=True).stdout.strip()
        rev = head + ("-dirty" if dirty else "")
    except (OSError, subprocess.CalledProcessError):
        rev = "nogit"
    return f"{rev}/ros2src:{h.hexdigest()[:8]}"



def check_append_header(path: Path, fields: list[str]) -> list[str]:
    """The columns to append with: `fields`, or `fields` without TIMING_FIELDS when the file
    has that older header (written before the timing columns). Refuses any other header."""
    if not path.exists():
        return fields
    with path.open(newline="") as f:
        header = next(csv.reader(f), None)
    old = [k for k in fields if k not in TIMING_FIELDS]
    if header == old and header != fields:
        print(f"--append: {path} has the header without the timing columns; keeping it "
              "(timing columns not written)", flush=True)
        return old
    if header != fields:
        raise SystemExit(f"--append: {path} has a different header ({header}); "
                         f"expected {fields}. Write to a new file instead.")
    return fields


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    p.add_argument("--client", default=None, choices=["direct", "lockstep", "realtime"],
                   help=argparse.SUPPRESS)
    p.add_argument("--modes", default="direct,lockstep,realtime")
    p.add_argument("--reps", type=int, default=3)
    p.add_argument("--ticks", type=int, default=3000, help="physics ticks per run (10 ms each)")
    p.add_argument("--ticks-per-command", type=int, default=2,
                   help="physics ticks per command (2: 50 Hz commands, the tracker default)")
    p.add_argument("--model", default="cad_wl",
                   help="cad_wl (default) or a site machine cad_backhoe | cad_backhoe20 | "
                        "cad_dozer | cad_truck (joint-level commands, see above)")
    p.add_argument("--machine", default=None,
                   help="site machines: bridge namespace (default backhoe, dozer, truck). The "
                        "wheel loader always uses wheel_loader")
    p.add_argument("--joint-converter", default="sample_skid_drive", choices=SITE_CONVERTERS,
                   help="site machines: converter (the test signal is built for its schema)")
    add_site_motion_args(p)  # --motion (old spellings --site-motion, --site-dynamics accepted)
    p.add_argument("--scenario", default="flat", choices=["pile", "flat"])
    p.add_argument("--rmw", default=os.environ.get("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp"))
    p.add_argument("--frontend", default="python", choices=["python", "cpp"],
                   help="bridge front-end: python (rclpy, default) or cpp (EXPERIMENTAL C++ "
                        "front-end + ROS-free physics host); the executor column "
                        "then reads 'cpp'")
    p.add_argument("--startup-s", type=float, default=600.0)
    p.add_argument("--client-wait", default="spin", choices=["event", "spin"],
                   help="lockstep client: spin = spin_until_future_complete in the main thread "
                        "(default, like the tracker's lockstep client); event = "
                        "executor thread + threading.Event (the original client)")
    p.add_argument("--spin-us", type=float, default=0.0,
                   help="--frontend cpp: lockstep polling before blocking")
    p.add_argument("--client-impl", default="python", choices=["python", "cpp"],
                   help="lockstep client: python (rclpy, default; --client-wait applies) or "
                        "cpp (coaria_lockstep_client, rclcpp; a different condition: no Python "
                        "client cost)")
    p.add_argument("--client-feedback-topic", default="keep", choices=["keep", "drop"],
                   help="lockstep client: keep the feedback topic subscription during the run "
                        "(original) or drop it after the first feedback (responses carry it)")
    p.add_argument("--no-lockstep-prepare", dest="lockstep_prepare", action="store_false",
                   help="bridge: --no-lockstep-prepare (no overlap of the next tick's "
                        "command-independent part with the round trip); the "
                        "executor column then ends with /noprep")
    p.add_argument("--no-tick-profile", dest="tick_profile", action="store_false",
                   help="do not pass --tick-profile to the bridge (on by default for the "
                        "bridge's late_* / be_* columns; off for bridge code without it)")
    p.add_argument("--cameras", default="", help="e.g. ego (default none)")
    p.add_argument("--camera-res", default="640x360")
    p.add_argument("--camera-transport", default="raw",
                   help="raw (default) | jpeg | png | zstd | h264 "
                        "| hevc; the client subscribes to that topic (counted as image_raw)")
    p.add_argument("--camera-quality", default="", help="passed to the bridge when set")
    p.add_argument("--camera-encoder", default="", help="passed to the bridge when set")
    p.add_argument("--depth-cameras", default="",
                   help="subset of --cameras with a depth image (default none)")
    add_render_mode_arg(p, "bridge render mode: auto (default) = render worker process for the "
                           "wheel loader; site machines: split in realtime, deferred in "
                           "lockstep / direct; deferred / split force one")
    p.add_argument("--lidars", default="", help="e.g. roof (default none)")
    p.add_argument("--lidar-hz", type=int, default=10)
    p.add_argument("--lidar-pattern", default="generic16")
    p.add_argument("--lidar-objects", default="off", choices=["off", "scene", "all"],
                   help="bodies the LiDAR sees besides the terrain")
    p.add_argument("--machine-io-profile", default="",
                   help="e.g. cad_wl_canonical (IMU, GNSS, encoders, wheel speed)")
    add_renamed_option(p, "--grains", "--rocks", type=int, default=None,
                   help="rigid grain pool size of the Genesis backend (default: material "
                        "default, 60 for soil; 0 = T0 only); recorded in the rock_pool sensor column")
    p.add_argument("--sensor-columns", action="store_true",
                   help="write the sensor columns (on with --cameras / --machine-io-profile)")
    p.add_argument("--bridge-pid", type=int, default=0, help=argparse.SUPPRESS)
    p.add_argument("--image", default=os.environ.get("COARIA_IMAGE_ID", ""),
                   help="image id for the CSV (default: $COARIA_IMAGE_ID)")
    p.add_argument("--out", default="outputs/bench/ros2_bridge_genesis_rtf.csv",
                   help="CSV to write (default outputs/bench/..., gitignored; hidden by a tmpfs "
                        "in the ROS containers, so give a mounted scratch path there)")
    p.add_argument("--append", action="store_true", help="append rows to --out")
    p.add_argument("--note", default="")
    p.add_argument("--warmup-commands", type=int, default=0,
                   help="untimed commands after connect, direct and lockstep (see above)")
    a = p.parse_args()
    check_renamed(p, a)
    resolve_render_mode(a)
    resolve_site_motion(p, a)
    a.camera_transport_args = ((["--camera-quality", a.camera_quality] if a.camera_quality
                                else [])
                               + (["--camera-encoder", a.camera_encoder] if a.camera_encoder
                                  else []))
    if (not is_site(a.model) and a.machine is not None
            and a.machine != default_namespace(a.model)):
        p.error("--machine is for site machines; the wheel loader always uses wheel_loader")
    if a.client_impl == "cpp" and a.warmup_commands > 0:
        # coaria_lockstep_client has no warm-up: the lockstep run would be un-warmed (and the
        # site signal phase would start at k = 0) while direct is warmed, so bridge_cost would
        # mix the two conditions
        p.error("--client-impl cpp has no --warmup-commands (use 0)")
    if a.machine is None:
        a.machine = default_namespace(a.model)
    sensors = bool(a.sensor_columns or a.cameras or a.machine_io_profile or a.lidars)
    fields = FIELDS + SENSOR_FIELDS if sensors else FIELDS
    if a.depth_cameras:
        fields = fields + DEPTH_FIELDS
    fields = fields + TIMING_FIELDS  # timing last (docs/ros2_internals.md §16.7.2)
    if a.append:
        fields = check_append_header(Path(a.out), fields)
    if a.client == "direct":
        print(json.dumps(run_direct(a)), flush=True)
        os._exit(0)
    if a.client:
        print(json.dumps(client(a.client, a.ticks, a.ticks_per_command, a.startup_s,
                                a.client_wait, a.client_feedback_topic == "keep", a)),
              flush=True)
        os._exit(0)  # skip rclpy / DDS teardown at exit (see bench_ros2_bridge.py)
    rows = []
    code = code_version()
    # site machines: the bridge builds no grain pool unless --grains is given (backend.py)
    grain_pool = (a.grains or 0) if is_site(a.model) else resolved_grain_pool(a.grains)
    model_col = f"{a.model}/{a.site_motion}" if is_site(a.model) else a.model
    lid_note = f"lidars={a.lidars}@{a.lidar_hz}Hz/{a.lidar_pattern}" if a.lidars else ""
    if a.lidars and a.lidar_objects != "off":
        lid_note += f"/objects={a.lidar_objects}"
    note = " ".join(x for x in (a.note, lid_note) if x)
    for rep in range(1, a.reps + 1):
        direct_res = None
        for mode in a.modes.split(","):
            res = run_direct_child(a) if mode == "direct" else run_client(a, mode)
            if mode == "direct":
                direct_res = res
            elif mode == "lockstep":  # bridge cost per step vs this rep's direct run
                res.update(bridge_cost_columns(res, direct_res))
            sim_s = res["ticks"] * TICK_NS / 1e9
            row = {"date": dt.date.today().isoformat(), "mode": mode, "rep": rep,
                   "model": model_col, "scenario": a.scenario,
                   "ticks_per_command": a.ticks_per_command, "sim_s": round(sim_s, 3),
                   "rtf": round(sim_s / res["wall_s"], 3),
                   "wall_ms_per_tick": round(1e3 * res["wall_s"] / res["ticks"], 3),
                   "code": code, "note": note, **res}
            if sensors:
                if a.depth_cameras:
                    row["depth_cameras"] = a.depth_cameras
                row.update({"cameras": a.cameras, "camera_res": a.camera_res if a.cameras else "",
                            "profile": a.machine_io_profile, "image": a.image,
                            "warmup": a.warmup_commands,
                            "rock_pool": grain_pool})
            if mode == "lockstep":  # client variant (lockstep only; see --client-wait)
                row["client"] = ("cpp-client/fb-topic-keep" if a.client_impl == "cpp" else
                                 f"{a.client_wait}/fb-topic-{a.client_feedback_topic}")
                if a.frontend == "cpp":
                    row["executor"] = f"cpp/spin{a.spin_us:g}"
                if not a.lockstep_prepare:
                    row["executor"] += "/noprep"
            for k in ("wall_s", "step_ms_mean", "step_ms_max", "connect_s", "overrun_rate"):
                if isinstance(row.get(k), float):
                    row[k] = round(row[k], 4)
            rows.append(row)
            print(", ".join(f"{k}={row.get(k, '')}" for k in fields if k not in ("date",)),
                  flush=True)
            if row.get("lidar_stats"):
                print(f"lidar_stats {json.dumps(row['lidar_stats'])}", flush=True)
    out = Path(a.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    new = not (a.append and out.exists())
    with out.open("w" if new else "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields, restval="", extrasaction="ignore")
        if new:
            w.writeheader()
        w.writerows(rows)
    print(f"wrote {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
