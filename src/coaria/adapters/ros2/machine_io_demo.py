"""Machine I/O demo / evaluation harness. SIM only, SIM ROS domain.

`python -m coaria.adapters.ros2.machine_io_demo [--backend mock|genesis] [--profile ID]
[--path YAML] [--implement YAML] [--duration S] [--eval] [--model cad_wl] [--rtf 1]`

Runs in one process, each with its own rclpy Context, talking over DDS on the SIM domain:
the SIM bridge (realtime, the profile's RAW schema + sensor suite), the controller node, and the
sample nodes (GNSS localizer -> path follower; optional implement sequence). Prints a summary
at the end (sample pose, controller sources, bridge / machine I/O counters).

`--eval` (EVALUATION, this harness only): the bridge also publishes the ground truth on the
evaluation namespace (needs COARIA_EVAL_GT=1 in the CALLER's environment as well: the second
opt-in is never set here) and a recorder subscribes to it
to report the path cross-track error and the sample localizer's error. The algorithm nodes
never see it. All numbers it prints are measurements of this run, not targets.
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import threading
import time

from coaria.control.path_following import Path, yaw_from_quaternion

from .config import EVAL_GT_ENV, EVAL_PREFIX, BridgeConfig, BridgeMode, DomainError


def _cross_track(path: Path, x: float, y: float) -> float:
    _, lat = path.project(x, y)
    return abs(lat)


def run(a) -> int:
    from nav_msgs.msg import Odometry

    from .bridge import SimBridge
    from .machine_io.controller_node import ControllerNode
    from .machine_io.samples.gnss_localizer import LocalizerNode
    from .machine_io.samples.implement_sequence import ImplementSequenceNode, load_cycle
    from .machine_io.samples.path_follower import PathFollowerNode, load_path_file
    from .tracker import NodeHost

    if a.eval and os.environ.get(EVAL_GT_ENV) != "1":
        print(f"demo refused: --eval also needs {EVAL_GT_ENV}=1 in the environment (ground "
              "truth is opt-in twice)", file=sys.stderr)
        return 2
    cfg = BridgeConfig(machine=a.machine, mode=BridgeMode.REALTIME, backend=a.backend,
                       model=a.model, scenario=a.scenario, device="cpu",
                       real_time_factor=a.rtf, machine_io_profile=a.profile,
                       publish_eval_gt=a.eval)
    bridge = SimBridge(cfg)
    print(f"demo: connecting {a.backend} ({a.model if a.backend == 'genesis' else 'mock'}) "
          f"profile={a.profile} ...", flush=True)
    bridge.start()
    print(f"demo: bridge ready after {bridge.connect_s:.1f} s, schema={bridge.schema.id} "
          f"suite={bridge.io_suite.full_id}", flush=True)
    d = load_path_file(a.path)
    from coaria.control.path_following import PathFollowerParams
    params = PathFollowerParams.articulated_loader(**dict(d.get("params") or {}))
    nodes = [ControllerNode(a.machine, a.profile),
             LocalizerNode(a.machine, a.profile),
             PathFollowerNode(a.machine, d["waypoints"], frame=d.get("frame", "start"),
                              params=params)]
    if a.implement:
        steps, loops = load_cycle(a.implement)
        nodes.append(ImplementSequenceNode(a.machine, a.profile, steps, loops=loops))
    ctl, loc, fol = nodes[0], nodes[1], nodes[2]
    gt: list[tuple[int, float, float, float]] = []
    rec = None
    if a.eval:
        rec = NodeHost(f"coaria_eval_recorder_{a.machine}")
        rn = rec.start_host()
        lock = threading.Lock()

        def on_gt(m: Odometry) -> None:
            q = m.pose.pose.orientation
            with lock:
                gt.append((m.header.stamp.sec * 10**9 + m.header.stamp.nanosec,
                           m.pose.pose.position.x, m.pose.pose.position.y,
                           yaw_from_quaternion(q.x, q.y, q.z, q.w)))
        rn.create_subscription(Odometry, f"{EVAL_PREFIX}/{a.machine}/ground_truth/odom", on_gt,
                               100)
        rec.spin_in_thread()
    loc_err: list[float] = []
    t0 = time.monotonic()
    try:
        for n in nodes:
            n.start()
        while time.monotonic() - t0 < a.duration:
            time.sleep(0.5)
            if a.eval and loc.pose is not None and gt:
                g = gt[-1]
                loc_err.append(math.hypot(loc.pose.x - g[1], loc.pose.y - g[2]))
            if fol.done and (len(nodes) < 4 or (nodes[3].last is not None
                                               and (nodes[3].last.done
                                                    or nodes[3].last.failed))):
                break
        wall = time.monotonic() - t0
    finally:
        for n in nodes:
            n.stop()
        if rec is not None:
            rec.stop_host()
        st = bridge.stats()
        be = bridge.backend
        health = be.sensor_health()
        bridge.stop()
    print(f"demo: wall {wall:.1f} s, ticks {st['ticks']} (sim {st['ticks'] / 100:.1f} s), "
          f"overruns {st['overruns']}, step_ms_mean {st['step_ms_mean']:.3f}", flush=True)
    print(f"demo: raw accepted={be.counters['accepted']} rejected={be.counters['rejected']} "
          f"expired={be.counters['expired']}; controller counts={ctl.state.counts}", flush=True)
    print("demo: sensors " + ", ".join(f"{k}: {v['acquired']}/{v['dropped']}"
                                         for k, v in health.items() if v['acquired']
                                         or v['dropped']) + " (acquired/dropped)", flush=True)
    print(f"demo: follower done={fol.done} sent={fol.sent}; sample pose={loc.pose}",
          flush=True)
    if len(nodes) > 3:
        print(f"demo: implement phase={nodes[3].last.phase if nodes[3].last else None}",
              flush=True)
    if a.eval and gt and fol.pp is not None:
        path = fol.pp.path
        ct = [_cross_track(path, x, y) for _, x, y, _ in gt]
        gx, gy = path.goal
        print(f"demo (EVAL): cross-track max {max(ct):.2f} m over {len(gt)} truth samples; "
              f"final distance to goal {math.hypot(gt[-1][1] - gx, gt[-1][2] - gy):.2f} m; "
              f"sample localizer error max {max(loc_err) if loc_err else float('nan'):.3f} m "
              f"(0.5 s wall sampling)", flush=True)
    return 0 if fol.done else 1


def main(argv: list[str] | None = None) -> int:
    from .backend import BACKENDS
    p = argparse.ArgumentParser(description="COARIA machine I/O demo (ROS 2, SIM only)")
    p.add_argument("--machine", default="wheel_loader")
    p.add_argument("--backend", default="mock", choices=list(BACKENDS))
    p.add_argument("--model", default="cad_wl")
    p.add_argument("--scenario", default="flat", choices=["flat", "pile"])
    p.add_argument("--profile", default="wl_ecu_example")
    p.add_argument("--path", default="examples/ros2_machine_io/l_path.yaml")
    p.add_argument("--implement", default="", help="implement cycle YAML (needs boom / bucket "
                   "joint encoders in the suite)")
    p.add_argument("--duration", type=float, default=90.0, help="wall seconds (max)")
    p.add_argument("--rtf", type=float, default=1.0)
    p.add_argument("--eval", action="store_true", help="EVALUATION ground truth (see doc)")
    a = p.parse_args(argv)
    try:
        return run(a)
    except (DomainError, ValueError, FileNotFoundError) as e:
        print(f"demo refused: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
