"""Machine I/O end-to-end EVALUATION harness. SIM only, SIM ROS domain.

`python -m coaria.adapters.ros2.machine_io_eval --scenario straight|turn|implement|expiry
--profile ID|YAML [--backend genesis] [--model cad_wl] [--label L] [--out runs/machine_io_e2e]`

One scenario per process. In one process, each with its own rclpy Context, over DDS on the
SIM domain: the SIM bridge (realtime, the profile's RAW schema + sensor suite) -> sensor topics
-> the sample GNSS localizer -> the sample path follower / implement sequence -> intent topics
-> the controller node -> RAW `command` -> the bridge. The algorithm nodes are the shipped samples
and never see the ground truth.

Ground truth: the bridge publishes it on the evaluation namespace only with BOTH this harness'
`publish_eval_gt` and the environment COARIA_EVAL_GT=1 set by the caller (the harness refuses
to run without it). Only the evaluation recorder of this harness subscribes to it.

Measured per run (numbers are of THIS run, not targets): cross-track error and distance to the
goal of the truth, the sample localizer's error against the truth (same stamps), RAW command
latency (controller encode -> bridge apply, wall clock; and the command's age in simulation time
when applied), RTF and overruns of the realtime bridge, and (scenario expiry) what happens
when the controller stops: command state EXPIRED, the RAW fallback in effect, stopping time and
distance. The expiry fallback is a simulation convention.

The harness wraps two methods (`Channel.apply` of the bridge, `ControllerNode.on_command`) to time the
commands; it is evaluation code and lives outside the algorithm-side package
(`coaria.adapters.ros2.machine_io`).

Outputs: `<out>/<label>_ts.csv` (one row per command period of simulation time) and
`<out>/<label>_summary.json` (key `controller_counts`; summaries written before contract
0.4.0 have `encoder_counts`, read both with `controller_counts_of`).
"""
from __future__ import annotations

import argparse
import bisect
import csv
import json
import math
import os
import statistics
import sys
import threading
import time
from pathlib import Path as FsPath

from .config import EVAL_GT_ENV, EVAL_PREFIX, BridgeConfig, BridgeMode, DomainError

PATHS = {"straight": "examples/ros2_machine_io/straight.yaml",
         "turn": "examples/ros2_machine_io/l_path.yaml",
         "expiry": "examples/ros2_machine_io/expiry_straight.yaml"}
IMPLEMENT = "examples/ros2_machine_io/implement_cycle.yaml"
STATE_NAMES = {0: "NO_COMMAND", 1: "ACTIVE", 2: "EXPIRED"}
EXPIRY_CUT_SPEED = 1.2     # m/s (truth): cut the controller once the machine drives this fast
EXPIRY_CUT_DELAY_S = 1.0   # simulation seconds after reaching that speed
EXPIRY_TAIL_S = 6.0        # simulation seconds recorded after the cut
STOP_SPEED = 0.05          # m/s: "stopped" (truth)
GOAL_SETTLE_S = 2.0        # simulation seconds recorded after the follower reports done


def controller_counts_of(summary: dict) -> dict | None:
    """The controller's source counts of a `_summary.json` (new key `controller_counts`, old
    key `encoder_counts` before contract 0.4.0)."""
    v = summary.get("controller_counts")
    return v if v is not None else summary.get("encoder_counts")


def _pct(xs: list[float], q: float) -> float:
    if not xs:
        return float("nan")
    s = sorted(xs)
    k = min(len(s) - 1, max(0, round(q * (len(s) - 1))))
    return s[k]


def _wrap(a: float) -> float:
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class Recorder:
    """Evaluation-only subscriber: truth, feedback, the sample's estimate, intents, joints."""

    def __init__(self, machine: str, profile, suite) -> None:
        from .tracker import NodeHost
        self.host = NodeHost(f"coaria_eval_recorder_{machine}")
        self.ns = f"/{machine}"
        self.machine = machine
        self.profile, self.suite = profile, suite
        self.lock = threading.Lock()
        self.gt: dict[int, tuple[float, float, float, float]] = {}  # stamp -> x, y, yaw, v
        self.gt_stamps: list[int] = []
        self.est: dict[int, tuple[float, float, float]] = {}
        self.fb: list[tuple[int, int, tuple[float, ...], tuple[float, ...]]] = []
        self.twist: tuple[int, float, float] | None = None
        self.twists: dict[int, tuple[float, float]] = {}
        self.joints: dict[str, float] = {}
        self.joint_rows: dict[int, dict[str, float]] = {}

    def start(self) -> None:
        from coaria_msgs.msg import MachineFeedback as MachineFeedbackMsg
        from geometry_msgs.msg import TwistStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import JointState

        from .machine_io import convert
        from .machine_io.convert import time_to_ns
        from .qos import FEEDBACK_QOS, SENSOR_QOS
        n = self.host.start_host()

        def on_gt(m: Odometry) -> None:
            q = m.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            t = time_to_ns(m.header.stamp)
            with self.lock:
                self.gt[t] = (m.pose.pose.position.x, m.pose.pose.position.y, yaw,
                              m.twist.twist.linear.x)
                self.gt_stamps.append(t)

        def on_est(m: Odometry) -> None:
            q = m.pose.pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            with self.lock:
                self.est[time_to_ns(m.header.stamp)] = (m.pose.pose.position.x,
                                                        m.pose.pose.position.y, yaw)

        def on_fb(m) -> None:
            with self.lock:
                self.fb.append((int(m.stamp_ns), int(m.command_state),
                                tuple(m.applied_inputs), tuple(m.values)))

        def on_twist(m: TwistStamped) -> None:
            with self.lock:
                self.twists[time_to_ns(m.header.stamp)] = (m.twist.linear.x, m.twist.angular.z)

        n.create_subscription(Odometry, f"{EVAL_PREFIX}/{self.machine}/ground_truth/odom",
                              on_gt, 100)
        n.create_subscription(Odometry, f"{self.ns}/sample/odom", on_est, 100)
        n.create_subscription(MachineFeedbackMsg, f"{self.ns}/feedback", on_fb, FEEDBACK_QOS)
        n.create_subscription(TwistStamped, f"{self.ns}/intent/twist", on_twist, 100)
        for s in self.suite.sensors:
            if s.type == "joint_encoder" and s.param("joint") in ("boom", "bucket"):
                j = str(s.param("joint"))

                def on_joint(m: JointState, j=j) -> None:
                    with self.lock:
                        self.joints[j] = float(m.position[0])
                        self.joint_rows[time_to_ns(m.header.stamp)] = dict(self.joints)
                n.create_subscription(JointState, convert.sensor_topic(self.ns, s), on_joint,
                                      SENSOR_QOS)
        self.host.spin_in_thread()

    def stop(self) -> None:
        self.host.stop_host()

    def latest_gt(self) -> tuple[int, tuple[float, float, float, float]] | None:
        with self.lock:
            if not self.gt_stamps:
                return None
            t = self.gt_stamps[-1]
            return t, self.gt[t]


def run(a) -> int:
    from coaria.control.path_following import PathFollowerParams
    from coaria.machine_io import load_bound

    from .bridge import SimBridge
    from .machine_io.controller_node import ControllerNode
    from .machine_io.samples.gnss_localizer import LocalizerNode
    from .machine_io.samples.implement_sequence import ImplementSequenceNode, load_cycle
    from .machine_io.samples.path_follower import PathFollowerNode, load_path_file

    if os.environ.get(EVAL_GT_ENV) != "1":
        raise ValueError(f"the evaluation harness needs {EVAL_GT_ENV}=1 in the environment "
                         "(evaluation ground truth is opt-in twice)")
    profile, suite = load_bound(a.profile)
    cfg = BridgeConfig(machine=a.machine, mode=BridgeMode.REALTIME, backend=a.backend,
                       model=a.model, scenario="flat", device="cpu",
                       real_time_factor=a.rtf, machine_io_profile=a.profile,
                       publish_eval_gt=True)
    bridge = SimBridge(cfg)
    label = a.label or f"{a.model}_{profile.id}_{a.scenario}"
    print(f"eval[{label}]: connecting {a.backend} model={a.model} profile={profile.schema_id} "
          f"kind={getattr(profile.kind, 'value', profile.kind)} ...", flush=True)
    bridge.start()
    connect_s = bridge.connect_s
    be = bridge.backend
    fallback = tuple(profile.raw.fallback_inputs())

    # ---- command timing (evaluation wraps; no behaviour change)
    enc_wall: dict[int, float] = {}
    applied: list[tuple[int, float, int]] = []  # seq, wall, age_ns at apply
    orig_apply = bridge.channel.apply

    def timed_apply(cmd) -> bool:
        ok = orig_apply(cmd)
        if ok:
            applied.append((cmd.sequence, time.monotonic(), be.now.ns - cmd.stamp.ns))
        return ok
    bridge.channel.apply = timed_apply  # type: ignore[method-assign]

    nodes: list = []
    ctl = ControllerNode(a.machine, a.profile)

    def on_cmd(raw, info, fb) -> None:
        enc_wall[raw.sequence] = time.monotonic()
    ctl.on_command = on_cmd
    loc = LocalizerNode(a.machine, a.profile)
    nodes += [ctl, loc]
    fol = imp = None
    path_file = PATHS.get(a.scenario)
    if path_file:
        d = load_path_file(path_file)
        params = PathFollowerParams.articulated_loader(**dict(d.get("params") or {}))
        fol = PathFollowerNode(a.machine, d["waypoints"], frame=d.get("frame", "start"),
                               params=params)
        nodes.append(fol)
    if a.scenario == "implement":
        steps, loops = load_cycle(IMPLEMENT)
        imp = ImplementSequenceNode(a.machine, a.profile, steps, loops=loops)
        nodes.append(imp)
    rec = Recorder(a.machine, profile, suite)
    rec.start()

    phases: list[tuple[int, str]] = []
    st0 = bridge.stats()
    t0 = time.monotonic()
    cut_wall = cut_sim = None
    fast_since: int | None = None
    done_sim: int | None = None
    end_reason = "timeout"
    try:
        for n in nodes:
            n.start()
        while time.monotonic() - t0 < a.max_wall:
            time.sleep(0.05)
            g = rec.latest_gt()
            if imp is not None and imp.last is not None:
                if not phases or phases[-1][1] != imp.last.phase:
                    phases.append((g[0] if g else 0, imp.last.phase))
                if (imp.last.done or imp.last.failed) and g is not None:
                    if done_sim is None:
                        done_sim = g[0]
                    elif g[0] - done_sim > GOAL_SETTLE_S * 1e9:
                        end_reason = imp.last.phase
                        break
            if fol is not None and a.scenario != "expiry" and fol.done and g is not None:
                if done_sim is None:
                    done_sim = g[0]
                elif g[0] - done_sim > GOAL_SETTLE_S * 1e9:
                    end_reason = "goal"
                    break
            if a.scenario == "expiry" and g is not None:
                if cut_wall is None:
                    if g[1][3] >= EXPIRY_CUT_SPEED and fast_since is None:
                        fast_since = g[0]
                    if fast_since is not None and g[0] - fast_since >= EXPIRY_CUT_DELAY_S * 1e9:
                        cut_wall = time.monotonic()
                        ctl.stop()  # no more RAW commands from here on
                        cut_sim = g[0]
                        print(f"eval[{label}]: controller stopped at sim {g[0] / 1e9:.2f} s, "
                              f"v={g[1][3]:.2f} m/s", flush=True)
                elif g[0] - cut_sim > EXPIRY_TAIL_S * 1e9:
                    end_reason = "expiry_tail"
                    break
        wall = time.monotonic() - t0
        st1 = bridge.stats()
        counters = dict(be.counters)  # at the end of the scenario, before the nodes stop
    finally:
        for n in nodes:
            if n is not ctl or cut_wall is None:
                n.stop()
        time.sleep(0.2)
        rec.stop()
        health = be.sensor_health()
        overflow = bridge.frames_overflow
        bridge.stop()

    # ---------------------------------------------------------------- analysis
    with rec.lock:
        gt = dict(rec.gt)
        est = dict(rec.est)
        fbs = list(rec.fb)
        twists = dict(rec.twists)
        jrows = dict(rec.joint_rows)
    gts = sorted(gt)
    path = fol.pp.path if fol is not None and fol.pp is not None else None
    sim_s = (st1["ticks"] - st0["ticks"]) * cfg.tick_ns / 1e9
    summary: dict[str, object] = {
        "label": label, "model": a.model, "backend": a.backend, "profile": profile.schema_id,
        "kind": getattr(profile.kind, "value", str(profile.kind)), "suite": suite.full_id, "scenario": a.scenario,
        "end": end_reason, "connect_s": round(connect_s, 2), "wall_s": round(wall, 2),
        "sim_s": round(sim_s, 2), "rtf": round(sim_s / wall, 3) if wall > 0 else 0.0,
        "rtf_target": a.rtf, "overruns": st1["overruns"] - st0["overruns"],
        "resyncs": st1["resyncs"] - st0["resyncs"],
        "step_ms_mean": round(st1["step_ms_mean"], 3),
        "step_ms_max": round(st1["step_ms_max"], 3),
        "raw_accepted": counters["accepted"], "raw_rejected": counters["rejected"],
        "raw_expired": counters["expired"], "cmd_overwritten": st1["overwritten"],
        "sensor_acquired": sum(h["acquired"] for h in health.values()),
        "sensor_dropped": sum(h["dropped"] for h in health.values()),
        "sensor_queue_overflow": overflow, "gt_samples": len(gts),
        "controller_counts": dict(ctl.state.counts)}
    # command latency
    lat_wall = [1e3 * (w - enc_wall[s]) for s, w, _ in applied if s in enc_wall]
    age_ms = [age / 1e6 for _, _, age in applied]
    summary.update({"cmd_n": len(lat_wall),
                    "cmd_latency_ms_p50": round(_pct(lat_wall, 0.5), 2),
                    "cmd_latency_ms_p95": round(_pct(lat_wall, 0.95), 2),
                    "cmd_latency_ms_max": round(max(lat_wall), 2) if lat_wall else None,
                    "cmd_age_sim_ms_p50": round(_pct(age_ms, 0.5), 1),
                    "cmd_age_sim_ms_max": round(max(age_ms), 1) if age_ms else None})
    # localization error (same stamps)
    common = sorted(set(gt) & set(est))
    pe = [math.hypot(est[t][0] - gt[t][0], est[t][1] - gt[t][1]) for t in common]
    ye = [abs(_wrap(est[t][2] - gt[t][2])) for t in common]
    summary.update({"loc_n": len(common),
                    "loc_err_m_mean": round(statistics.fmean(pe), 4) if pe else None,
                    "loc_err_m_p95": round(_pct(pe, 0.95), 4) if pe else None,
                    "loc_err_m_max": round(max(pe), 4) if pe else None,
                    "loc_yaw_err_deg_max": round(math.degrees(max(ye)), 3) if ye else None})
    # path
    ct: dict[int, float] = {}
    if path is not None:
        for t in gts:
            _, lat = path.project(gt[t][0], gt[t][1])
            ct[t] = lat
        vals = [abs(v) for v in ct.values()]
        gx, gy = path.goal
        last = gt[gts[-1]] if gts else None
        summary.update({"follower_done": bool(fol.done),
                        "cross_track_m_max": round(max(vals), 3) if vals else None,
                        "cross_track_m_rms": round(math.sqrt(statistics.fmean(
                            [v * v for v in vals])), 3) if vals else None,
                        "goal_err_m": round(math.hypot(last[0] - gx, last[1] - gy), 3)
                        if last and a.scenario != "expiry" else None,
                        "path_goal": [round(gx, 3), round(gy, 3)]})
    # implement
    if imp is not None:
        summary.update({"implement_phase": imp.last.phase if imp.last else None,
                        "implement_phases": [(round(t / 1e9, 2), p) for t, p in phases]})
    # expiry
    if a.scenario == "expiry" and cut_sim is not None:
        last_ok = max((t for t, s, _, _ in fbs if s == 1), default=None)
        first_exp = min((t for t, s, _, _ in fbs if s == 2 and (last_ok is None or t > last_ok)),
                        default=None)
        fb_after = [(t, app) for t, s, app, _ in fbs if first_exp is not None and t >= first_exp]
        fallback_ok = bool(fb_after) and all(
            all(abs(x - y) < 1e-9 for x, y in zip(app, fallback, strict=True))
            for _, app in fb_after)
        stop_t = None
        if first_exp is not None:
            stop_t = next((t for t in gts if t >= first_exp and abs(gt[t][3]) < STOP_SPEED),
                          None)
        g_cut = gt[max((t for t in gts if t <= (first_exp or cut_sim)), default=gts[0])]
        g_stop = gt[stop_t] if stop_t is not None else None
        summary.update({
            "expiry_cut_sim_s": round(cut_sim / 1e9, 3),
            "expiry_last_active_sim_s": round(last_ok / 1e9, 3) if last_ok else None,
            "expiry_first_expired_sim_s": round(first_exp / 1e9, 3) if first_exp else None,
            "expiry_ttl_ms": profile.ttl_periods * 1e3 / profile.command_hz,
            "expiry_fallback_applied": fallback_ok,
            "expiry_fallback": list(fallback),
            "expiry_speed_at_expiry": round(g_cut[3], 3),
            "expiry_stop_time_s": round((stop_t - first_exp) / 1e9, 3)
            if stop_t is not None else None,
            "expiry_stop_distance_m": round(math.hypot(g_stop[0] - g_cut[0],
                                                       g_stop[1] - g_cut[1]), 3)
            if g_stop is not None else None})

    # ---------------------------------------------------------------- time series
    out = FsPath(a.out)
    out.mkdir(parents=True, exist_ok=True)
    period = profile.command_period_ns
    rows = []
    fb_by_t = {}
    for t, s, app, vals in fbs:
        if t % period == 0:
            fb_by_t[t] = (s, app, vals)
    tw_ts = sorted(twists)
    j_ts = sorted(jrows)
    raw_names = [c.name for c in profile.raw.inputs]
    out_names = [c.name for c in profile.raw.outputs]
    t_start = gts[0] if gts else 0

    def at_or_before(ts: list[int], t: int) -> int | None:
        i = bisect.bisect_right(ts, t) - 1
        return ts[i] if i >= 0 else None
    for t in gts:
        g = gt[t]
        e = est.get(t)
        tw = at_or_before(tw_ts, t)
        jt = at_or_before(j_ts, t)
        f = fb_by_t.get(t)
        r = {"t": round((t - t_start) / 1e9, 3), "gt_x": g[0], "gt_y": g[1], "gt_yaw": g[2],
             "gt_v": g[3], "est_x": e[0] if e else "", "est_y": e[1] if e else "",
             "est_yaw": e[2] if e else "",
             "loc_err": math.hypot(e[0] - g[0], e[1] - g[1]) if e else "",
             "cross_track": ct.get(t, ""),
             "intent_v": twists[tw][0] if tw is not None else "",
             "intent_w": twists[tw][1] if tw is not None else "",
             "state": STATE_NAMES.get(f[0], "") if f else ""}
        for i, nm in enumerate(raw_names):
            r[f"raw_{nm}"] = f[1][i] if f and len(f[1]) > i else ""
        for i, nm in enumerate(out_names):
            r[f"out_{nm}"] = f[2][i] if f and len(f[2]) > i else ""
        js = jrows.get(jt, {}) if jt is not None else {}
        if not js and f and "boom_angle" in out_names:
            js = {"boom": f[2][out_names.index("boom_angle")],
                  "bucket": f[2][out_names.index("bucket_angle")]}
        r["boom"] = js.get("boom", "")
        r["bucket"] = js.get("bucket", "")
        rows.append(r)
    if rows:
        with open(out / f"{label}_ts.csv", "w", newline="", encoding="utf-8") as fh:
            w = csv.DictWriter(fh, fieldnames=list(rows[0]))
            w.writeheader()
            for r in rows:
                w.writerow({k: (f"{v:.5g}" if isinstance(v, float) else v)
                            for k, v in r.items()})
    summary["t_start_sim_s"] = round(t_start / 1e9, 3)
    (out / f"{label}_summary.json").write_text(json.dumps(summary, indent=1) + "\n",
                                               encoding="utf-8")
    print("eval: " + json.dumps(summary), flush=True)
    ok = (a.scenario == "expiry" and summary.get("expiry_fallback_applied")
          and summary.get("expiry_stop_time_s") is not None) or \
         (a.scenario == "implement" and summary.get("implement_phase") == "done") or \
         (a.scenario in ("straight", "turn") and summary.get("follower_done"))
    return 0 if ok else 1


def main(argv: list[str] | None = None) -> int:
    from .backend import BACKENDS
    p = argparse.ArgumentParser(description="COARIA machine I/O E2E evaluation (ROS 2, SIM)")
    p.add_argument("--scenario", required=True, choices=["straight", "turn", "implement",
                                                          "expiry"])
    p.add_argument("--profile", default="wl_ecu_example")
    p.add_argument("--machine", default="wheel_loader")
    p.add_argument("--backend", default="genesis", choices=list(BACKENDS))
    p.add_argument("--model", default="cad_wl")
    p.add_argument("--rtf", type=float, default=1.0)
    p.add_argument("--max-wall", type=float, default=150.0, help="wall seconds (max)")
    p.add_argument("--label", default="")
    p.add_argument("--out", default="runs/machine_io_e2e")
    a = p.parse_args(argv)
    try:
        return run(a)
    except (DomainError, ValueError, FileNotFoundError) as e:
        print(f"eval refused: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
