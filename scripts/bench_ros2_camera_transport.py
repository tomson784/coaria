#!/usr/bin/env python3
"""Camera transports of the ROS 2 SIM bridge: size, encode time, quality, latency, loss
(docs/ros2_sensors.md §15.8). Measurement only. Simulation only, SIM ROS
domain only.

Run inside coaria:ros2-camcomp with the WSL GPU overlay (Mesa D3D12 rendering, NVENC):
  docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml \\
      -f docker/compose.ros2-mio.wsl.yaml run --rm -v <scratch>:/scr mio \\
      python3 scripts/bench_ros2_camera_transport.py offline --res 1280x720 --out /scr/off.csv

offline: Genesis (direct, no ROS) renders `--frames` frames per camera while the machine drives
  (fixed command script `drive_values`); every configuration of `--configs` encodes the same
  frames in this process (one thread): bytes per frame, encode ms mean / p95 (wall time of the
  encode call: colour conversion + compression), PSNR / SSIM against the raw frame (decoded with
  PyAV / OpenCV / zlib in this process). One CSV row per (camera, configuration).
live: the bridge (`python -m coaria.adapters.ros2.bridge`, realtime, RTF 1 pacing) in its own
  process with `--camera-transport` etc.; this process sends the same command script on the
  command topic (50 Hz) and subscribes to the transport topic and frame_info (best effort,
  keep last 10), decodes every image (H.264 / HEVC in order) and stamps its receipt with
  time.perf_counter() (CLOCK_MONOTONIC, same clock as the bridge's `--camera-timing-log`).
  Reports: images received / published (loss = published in the window and never received),
  bytes per image, MB/s on the wire (payload only), encode ms (bridge, executor thread),
  capture -> publish -> receive latencies, decode errors, CPU (cores) of the bridge process, its
  render worker and this process, bridge overruns / ticks. One CSV row per run.
"""
from __future__ import annotations

import argparse
import csv
import itertools
import json
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

TICK_NS = 10_000_000
HZ = 20
CONFIGS = ("raw", "jpeg:50", "jpeg:75", "jpeg:90", "png:1", "zstd:1", "h264:libx264:23",
           "h264:libx264:28", "h264:h264_nvenc:28", "hevc:libx265:30", "hevc:hevc_nvenc:30")


def drive_values(k: int) -> dict[str, float]:
    """Command k (50 Hz) of the fixed driving script: forward / reverse every 4 s with
    steering, boom and bucket moving, so that the body-fixed camera moves (not a static view)."""
    t = k / 50.0
    fwd = int(t // 4) % 2 == 0
    return {"direction": 1.0 if fwd else -1.0, "accelerator": 0.45, "service_brake": 0.0,
            "parking_brake": 0.0, "steering": 0.6 if int(t // 2) % 2 == 0 else -0.6,
            "boom_lever": 0.5 if int(t // 3) % 2 == 0 else -0.5,
            "bucket_lever": 0.4 if int(t // 2.5) % 2 == 0 else -0.4}


def pct(v: list[float], q: float):
    if not v:
        return ""
    s = sorted(v)
    return round(s[min(len(s) - 1, int(q * len(s)))], 3)


def mean(v: list[float]):
    return round(sum(v) / len(v), 3) if v else ""


def parse_config(c: str) -> dict:
    """"jpeg:75" | "png:1" | "zstd:1" | "h264:libx264:28" | "raw"."""
    p = c.split(":")
    t = p[0]
    if t in ("h264", "hevc"):
        return {"transport": t, "encoder": p[1] if len(p) > 1 else "auto",
                "quality": int(p[2]) if len(p) > 2 else None}
    return {"transport": t, "quality": int(p[1]) if len(p) > 1 else None}


# ------------------------------------------------------------------ CPU of processes
def proc_cpu_s(pid: int) -> float:
    try:
        with open(f"/proc/{pid}/stat") as f:
            parts = f.read().rsplit(")", 1)[1].split()
    except OSError:
        return 0.0
    return (int(parts[11]) + int(parts[12])) / os.sysconf("SC_CLK_TCK")


def child_pids(pid: int) -> list[int]:
    out = []
    for d in os.listdir("/proc"):
        if d.isdigit():
            try:
                with open(f"/proc/{d}/stat") as f:
                    if int(f.read().rsplit(")", 1)[1].split()[1]) == pid:
                        out.append(int(d))
            except (OSError, ValueError, IndexError):
                pass
    return out


# ------------------------------------------------------------------ offline
def capture(a) -> dict[str, list]:
    """Frames rendered by Genesis (direct), per camera, while driving."""
    from coaria.adapters.ros2.backend import make_backend
    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
    cams = tuple(c for c in a.cameras.split(",") if c)
    w, h = (int(x) for x in a.res.split("x"))
    be = make_backend("genesis", TICK_NS, model=a.model, scenario=a.scenario, cameras=cams,
                      camera_res=(w, h), render_mode="async", render_wait=True)
    be.enable_frame_drain(64)
    be.connect()
    frames: dict[str, list] = {c: [] for c in cams}
    be.drain_frames()
    obs = be.observe()
    k = 0
    warm = int(a.warmup_s * 50)
    while min(len(v) for v in frames.values()) < a.frames:
        st = obs.machine.stamp
        be.send_command(S.command(st, st.ns + 100_000_000, k, **drive_values(k)))
        obs = be.step(2)
        for f, _t in be.drain_frames():
            if k >= warm and f.encoding == "rgb8":
                frames[f.name.removeprefix("camera_")].append(f.payload.copy())
        k += 1
    be.disconnect()
    return {c: v[:a.frames] for c, v in frames.items()}


def offline(a) -> list[dict]:
    import numpy as np

    from coaria.adapters.ros2 import camera_encode as ce
    t0 = time.perf_counter()
    frames = capture(a)
    cap_s = time.perf_counter() - t0
    if a.save_samples:
        import cv2
        for c, v in frames.items():
            cv2.imwrite(f"{a.save_samples}_{a.res}_{c}.png", v[len(v) // 2][:, :, ::-1])
    rows = []
    for cam, fr in frames.items():
        h, w, _ = fr[0].shape
        for cs in a.configs.split(","):
            cfg = parse_config(cs)
            t = cfg["transport"]
            sizes, enc_ms, ps, ss, keys = [], [], [], [], 0
            if t == "raw":
                sizes = [f.nbytes for f in fr]
                ps, ss = [float("inf")], [1.0]
                name = "rgb8"
            else:
                tr = ce.CameraTransport(t, cfg.get("quality"),
                                        encoder=cfg.get("encoder", "auto"))
                try:
                    enc = ce.make_encoder(tr, w, h, HZ)
                except Exception as e:  # noqa: BLE001 - e.g. NVENC not available here
                    rows.append({"camera": cam, "res": f"{w}x{h}", "config": cs,
                                 "error": f"{type(e).__name__}: {e}"[:200]})
                    continue
                name = getattr(enc, "encoder", t)
                dec = ce.VideoDecoder(f"{t};") if t in ("h264", "hevc") else None
                for f in fr:
                    out = enc.encode(f)
                    for e in out:
                        sizes.append(len(e.data))
                        enc_ms.append(1e3 * e.encode_s)
                        keys += e.keyframe
                        if dec is None:
                            d = ce.decode_compressed(e.format, e.data)
                        else:
                            got = dec.decode(e.data)
                            d = got[-1] if got else None
                        if d is not None:
                            ps.append(ce.psnr(d, f))
                            ss.append(ce.ssim(d, f))
                if hasattr(enc, "close"):
                    enc.close()
            fin = [p for p in ps if p != float("inf")]
            rows.append({
                "camera": cam, "res": f"{w}x{h}", "config": cs, "encoder": name,
                "frames": len(fr), "packets": len(sizes), "keyframes": keys,
                "bytes_mean": round(sum(sizes) / len(sizes)), "bytes_p95": pct(sizes, 0.95),
                "bytes_max": max(sizes), "ratio_vs_raw": round(fr[0].nbytes / (sum(sizes)
                                                                                / len(sizes)), 1),
                "mbps_at_20hz": round(8 * HZ * sum(sizes) / len(sizes) / 1e6, 3),
                "MBps_at_20hz": round(HZ * sum(sizes) / len(sizes) / 1e6, 4),
                "encode_ms_mean": mean(enc_ms), "encode_ms_p95": pct(enc_ms, 0.95),
                "psnr_mean": round(float(np.mean(fin)), 2) if fin else "inf",
                "psnr_min": round(float(np.min(fin)), 2) if fin else "inf",
                "ssim_mean": round(float(np.mean(ss)), 4), "ssim_min": round(float(np.min(ss)), 4),
                "decoded": len(ps) if t != "raw" else len(fr), "capture_s": round(cap_s, 1),
                "model": a.model, "scenario": a.scenario, "error": ""})
            print(json.dumps(rows[-1]), flush=True)
    return rows


# ------------------------------------------------------------------ live
def live(a) -> dict:
    import rclpy
    from coaria_io_msgs.msg import SensorFrameInfo
    from coaria_msgs.msg import MachineCommand as MachineCommandMsg
    from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions

    from coaria.adapters.ros2 import camera_encode as ce
    from coaria.adapters.ros2 import sensor_convert as sc
    from coaria.adapters.ros2.bridge import FEEDBACK_QOS, REALTIME_COMMAND_QOS
    from coaria.adapters.ros2.config import check_sim_domain
    from coaria.adapters.ros2.mapping import command_to_msg
    from coaria.core.contracts import ClockDomain, Stamp
    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S

    cams = [c for c in a.cameras.split(",") if c]
    tlog = f"/tmp/camcomp_timing_{os.getpid()}.csv"
    cmd = [sys.executable, "-m", "coaria.adapters.ros2.bridge", "--mode", "ros2_realtime",
           "--backend", "genesis", "--model", a.model, "--scenario", a.scenario,
           "--cameras", a.cameras, "--camera-res", a.res, "--camera-transport", a.transport,
           "--camera-timing-log", tlog, "--status-period", "1.0"]
    if a.tick_profile:
        cmd += ["--tick-profile"]
    if a.quality is not None:
        cmd += ["--camera-quality", str(a.quality)]
    if a.transport in ("h264", "hevc"):
        cmd += ["--camera-encoder", a.encoder, "--camera-gop-s", str(a.gop_s)]
        if a.bitrate_kbps:
            cmd += ["--camera-bitrate-kbps", str(a.bitrate_kbps)]
    br = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                          env=dict(os.environ, PYTHONUNBUFFERED="1"))
    lines: list[str] = []
    ready = threading.Event()

    def reader():
        for ln in br.stdout:
            lines.append(ln)
            if "ready after" in ln:
                ready.set()
    threading.Thread(target=reader, daemon=True).start()
    if not ready.wait(a.startup_s):
        br.kill()
        raise SystemExit("bridge not ready:\n" + "".join(lines[-40:]))

    domain = check_sim_domain()
    ctx = Context()
    rclpy.init(context=ctx, domain_id=domain, signal_handler_options=SignalHandlerOptions.NO)
    node = Node("coaria_camcomp_bench", context=ctx)
    qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10,
                     reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE)
    lock = threading.Lock()
    st = {"fb": None, "armed": False}
    fb_rx: list[float] = []  # receive times of the machine feedback in the timed window
    rx: dict[tuple, dict] = {}  # (cam, stamp_ns) -> {t_rx, bytes, dec_ms, ok}
    meta: set = set()
    decoders: dict = {}
    dec_err = {c: 0 for c in cams}
    video = a.transport in ("h264", "hevc")
    leaf = ce.CameraTransport(a.transport).topic_leaf
    if a.transport == "raw":
        from sensor_msgs.msg import Image as T
    elif video:
        from ffmpeg_image_transport_msgs.msg import FFMPEGPacket as T
    else:
        from sensor_msgs.msg import CompressedImage as T

    def on_img(cam, m):
        t_rx = time.perf_counter()
        stamp = int(m.header.stamp.sec) * 1_000_000_000 + int(m.header.stamp.nanosec)
        data = bytes(m.data)
        t0 = time.perf_counter()
        ok = True
        try:
            if a.transport == "raw":
                pass
            elif video:
                d = decoders.setdefault(cam, ce.VideoDecoder(m.encoding))
                if not m.flags & ce.AV_PKT_FLAG_KEY and not getattr(d, "started", False):
                    ok = False  # waiting for the first keyframe (as the ffmpeg subscriber)
                else:
                    d.started = True
                    ok = len(d.decode(data)) == 1
            else:
                ce.decode_compressed(m.format, data)
        except Exception:  # noqa: BLE001 - counted
            ok = False
        dms = 1e3 * (time.perf_counter() - t0)
        with lock:
            if st["armed"]:
                rx[(cam, stamp)] = {"t_rx": t_rx, "bytes": len(data), "dec_ms": dms, "ok": ok}
                if not ok:
                    dec_err[cam] += 1

    def on_meta(m):
        with lock:
            if st["armed"]:
                meta.add((m.sensor.removeprefix("camera_"), m.stamp_ns))

    def on_fb(m):
        t = time.perf_counter()
        with lock:
            st["fb"] = m
            if st["armed"]:
                fb_rx.append(t)
    for c in cams:
        node.create_subscription(T, sc.camera_topic("/wheel_loader", c, leaf),
                                 lambda m, c=c: on_img(c, m), qos)
        node.create_subscription(SensorFrameInfo, sc.camera_topic("/wheel_loader", c,
                                                                   "frame_info"), on_meta, qos)
    node.create_subscription(MachineFeedbackMsg, "/wheel_loader/feedback", on_fb, FEEDBACK_QOS)
    pub = node.create_publisher(MachineCommandMsg, "/wheel_loader/command",
                                REALTIME_COMMAND_QOS)
    ex = SingleThreadedExecutor(context=ctx)
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    end = time.monotonic() + 30
    while st["fb"] is None and time.monotonic() < end:
        time.sleep(0.01)
    k = 0

    def send(k):
        fb = st["fb"]
        s = Stamp(fb.stamp_ns, ClockDomain(fb.clock_domain), fb.epoch)
        pub.publish(command_to_msg(S.command(s, s.ns + 100_000_000, k, **drive_values(k))))
    t_next = time.perf_counter()
    for _ in range(int(a.warmup_s * 50)):  # warm-up (not timed)
        send(k)
        k += 1
        t_next += 0.02
        time.sleep(max(0.0, t_next - time.perf_counter()))
    me = os.getpid()
    wk = child_pids(br.pid)
    c0 = (proc_cpu_s(br.pid), sum(proc_cpu_s(p) for p in wk), proc_cpu_s(me))
    with lock:
        st["armed"] = True
    w0 = time.perf_counter()
    fb0 = st["fb"].stamp_ns
    for _ in range(int(a.duration_s * 50)):
        send(k)
        k += 1
        t_next += 0.02
        time.sleep(max(0.0, t_next - time.perf_counter()))
    w1 = time.perf_counter()
    fb1 = st["fb"].stamp_ns
    c1 = (proc_cpu_s(br.pid), sum(proc_cpu_s(p) for p in wk), proc_cpu_s(me))
    time.sleep(1.0)  # in-flight images
    with lock:
        st["armed"] = False
    ex.shutdown(timeout_sec=2.0)
    node.destroy_node()
    rclpy.shutdown(context=ctx)
    br.send_signal(signal.SIGTERM)
    try:
        br.wait(timeout=60)
    except subprocess.TimeoutExpired:
        br.kill()
    time.sleep(0.2)
    out_txt = "".join(lines)
    stats = {}
    for ln in lines:
        if "camera_stats " in ln:
            stats.update(json.loads(ln.split("camera_stats ", 1)[1]))
        if "tick_profile " in ln:
            tp = json.loads(ln.split("tick_profile ", 1)[1])
            stats.update({f"tp_{k_}": v for k_, v in tp.items()
                          if k_.startswith(("late_", "overrun_ms_"))})
        if "stopped after" in ln:
            stats["ticks"] = int(ln.split("stopped after ")[1].split()[0])
            for tok in ln.split():
                if tok.startswith("overruns="):
                    stats["overruns"] = int(tok.split("=")[1])
    # published images in the timed window (bridge timing log) vs received
    pubd = {}
    with open(tlog) as f:
        next(f)
        for ln in f:
            cam, _ep, _seq, stamp, tcap, tenc, tpub = ln.strip().split(",")
            pubd[(cam, int(stamp))] = (float(tcap), float(tenc), float(tpub))
    os.unlink(tlog)
    win = {k_: v for k_, v in pubd.items() if w0 <= v[2] <= w1}
    got = [k_ for k_ in win if k_ in rx]
    lost = len(win) - len(got)
    meta_win = [k_ for k_ in win if k_ in meta]
    e2e = [1e3 * (rx[k_]["t_rx"] - win[k_][0]) for k_ in got]
    p2r = [1e3 * (rx[k_]["t_rx"] - win[k_][2]) for k_ in got]
    c2p = [1e3 * (v[2] - v[0]) for v in win.values()]
    byts = [rx[k_]["bytes"] for k_ in got]
    wall = w1 - w0
    fbw = [t for t in fb_rx if w0 <= t <= w1]
    fb_gap = [1e3 * (b_ - a_) for a_, b_ in itertools.pairwise(fbw)]
    row = {"model": a.model, "res": a.res, "cameras": a.cameras, "transport": a.transport,
           "quality": stats.get("camera_quality", ""), "encoder": stats.get("camera_encoder",
                                                                              a.transport),
           "duration_s": round(wall, 2), "rtf": round((fb1 - fb0) / 1e9 / wall, 4),
           "ticks": stats.get("ticks", ""), "overruns": stats.get("overruns", ""),
           "published_win": len(win), "received": len(got), "lost": lost,
           "frame_info_rx": len(meta_win),
           "bytes_mean": round(sum(byts) / len(byts)) if byts else "",
           "MBps_rx": round(sum(byts) / wall / 1e6, 3),
           "encode_ms_mean": stats.get("camera_encode_ms_mean", ""),
           "encode_ms_p95": stats.get("camera_encode_ms_p95", ""),
           "convert_ms_mean": stats.get("camera_convert_ms_mean", ""),
           "publish_ms_mean": stats.get("camera_publish_ms_mean", ""),
           "cap_to_pub_ms_p50": pct(c2p, 0.5), "cap_to_pub_ms_p95": pct(c2p, 0.95),
           "pub_to_rx_ms_p50": pct(p2r, 0.5), "pub_to_rx_ms_p95": pct(p2r, 0.95),
           "pub_to_rx_ms_p99": pct(p2r, 0.99),
           "e2e_ms_p50": pct(e2e, 0.5), "e2e_ms_p95": pct(e2e, 0.95),
           "e2e_ms_p99": pct(e2e, 0.99),
           "decode_ms_mean": mean([rx[k_]["dec_ms"] for k_ in got]),
           "decode_errors": sum(dec_err.values()),
           "keyframes": stats.get("camera_keyframes", ""),
           "cpu_bridge": round((c1[0] - c0[0]) / wall, 3),
           "cpu_worker": round((c1[1] - c0[1]) / wall, 3),
           "cpu_client": round((c1[2] - c0[2]) / wall, 3),
           "render_skipped": stats.get("render_skipped", ""),
           "camera_overwritten": stats.get("camera_overwritten", ""),
           # the 100 Hz machine feedback as received here (best effort): rate and gaps
           "fb_rx_per_s": round(len(fbw) / wall, 2), "fb_gap_ms_p99": pct(fb_gap, 0.99),
           "fb_gap_ms_max": round(max(fb_gap), 2) if fb_gap else "",
           **{k_: v for k_, v in stats.items() if k_.startswith("tp_")}}
    print(json.dumps(row), flush=True)
    if not got:
        print(out_txt[-3000:], file=sys.stderr)
    return row


def write(rows: list[dict], path: str) -> None:
    """Append rows; the file is rewritten with the union of the columns when a row brings a
    column the header does not have (e.g. --tick-profile), so columns never shift."""
    old: list[dict] = []
    if Path(path).exists():
        with open(path, newline="") as f:
            old = list(csv.DictReader(f))
    keys: list[str] = []
    for r in old + rows:
        keys += [k for k in r if k not in keys]
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, restval="")
        w.writeheader()
        w.writerows(old + rows)


def main() -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    sub = p.add_subparsers(dest="cmd", required=True)
    for name in ("offline", "live"):
        s = sub.add_parser(name)
        s.add_argument("--model", default="cad_wl")
        s.add_argument("--scenario", default="pile")
        s.add_argument("--cameras", default="ego")
        s.add_argument("--res", default="640x360")
        s.add_argument("--warmup-s", type=float, default=2.0)
        s.add_argument("--out", default="")
    o = sub.choices["offline"]
    o.add_argument("--frames", type=int, default=100)
    o.add_argument("--configs", default=",".join(CONFIGS))
    o.add_argument("--save-samples", default="", help="path prefix of one PNG per camera")
    li = sub.choices["live"]
    li.add_argument("--transport", default="raw")
    li.add_argument("--quality", type=int, default=None)
    li.add_argument("--encoder", default="auto")
    li.add_argument("--bitrate-kbps", type=int, default=0)
    li.add_argument("--gop-s", type=float, default=1.0)
    li.add_argument("--duration-s", type=float, default=30.0)
    li.add_argument("--startup-s", type=float, default=600.0)
    li.add_argument("--note", default="")
    li.add_argument("--tick-profile", action="store_true",
                    help="pass --tick-profile to the bridge (late / overrun breakdown columns)")
    a = p.parse_args()
    if a.cmd == "offline":
        rows = offline(a)
    else:
        rows = [live(a)]
        rows[0]["note"] = a.note
    if a.out:
        write(rows, a.out)
    return 0


if __name__ == "__main__":
    sys.exit(main())
