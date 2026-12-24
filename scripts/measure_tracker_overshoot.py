"""Speed overshoot of the wheel loader `TargetTracker` on flat ground (Genesis cad_wl and Mock).

  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/measure_tracker_overshoot.py \
      --label after --out docs/bench/tracker_overshoot_cad_wl.csv [--append]

Reproduces the ext_topics expiry scenario without ROS: the tracker runs at 20 Hz (the external topic bridge
rate) with a 0.8 m/s target from t = 0.5 s, either alone ("drive") or while the boom is driven
to its upper limit by the bridge's position P law (kp 2 1/s, rate limited: "drive+boom", the
lift_joint command of the expiry scenario). Headless, CPU, SIM time, deterministic for a given
Genesis version. Logged at 25 Hz: target, inputs, engine speed, the wheel-based
`vehicle_speed` feedback and (Genesis only) the true forward speed of the base link and of
the wheel centres. Every value comes from PROVISIONAL drive parameters, not machine data.
`--label` names the controller version (the "before" rows were measured on the main of 2026-12-07 21:25).
"""
from __future__ import annotations

import argparse
import csv
import math
from pathlib import Path

import numpy as np

from coaria.adapters.ros2.ext_topics.mapping import position_rate
from coaria.backends.mock_machine import JOINT_LIMITS, MockMachineBackend
from coaria.control import TargetTracker
from coaria.core.contracts import Action
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
from coaria.machines.wheel_loader import WheelLoaderDriveParams

TICK_NS = 10_000_000  # 100 Hz physics
HZ = 20  # tracker rate (external topic bridge default)
T_STEP, T_END, V_T, KP = 0.5, 6.0, 0.8, 2.0
FIELDS = ["label", "backend", "case", "t", "v_target", "v_wheel", "v_base", "v_wheel_centres",
          "accelerator", "acc_hyd", "service_brake", "engine_speed", "boom_angle"]


def _np(x):
    return np.asarray(x.cpu() if hasattr(x, "cpu") else x, float)


def run(be, backend: str, case: str, label: str, lo_hi) -> list[dict]:
    obs = be.reset() if backend == "genesis" else be.observe()
    tr = TargetTracker()
    every = 100 // HZ
    up, down = WheelLoaderDriveParams().rate_at_full_flow["boom"]
    q_top = lo_hi[1] - 0.05
    rows, seq = [], 0
    for k in range(int(T_END * 100)):
        o = S.named(obs.machine.values, outputs=True)
        t = obs.stamp.ns / 1e9
        on = t >= T_STEP
        if k % every == 0:
            boom = position_rate(q_top, o["boom_angle"], KP, up, down) \
                if (on and case == "drive+boom") else 0.0
            st = obs.stamp
            a = Action(st, st.ns + 2 * every * TICK_NS, seq, V_T if on else 0.0, 0.0, boom, 0.0)
            seq += 1
            be.send_command(tr.command(obs.machine, a))
        if k % 4 == 0:
            v_base = v_wc = float("nan")
            if backend == "genesis":
                r = be.robot
                w, x, y, z = _np(r.get_quat()).ravel()
                yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                c, s = math.cos(yaw), math.sin(yaw)
                vel = _np(r.get_vel()).ravel()
                v_base = vel[0] * c + vel[1] * s
                lv = _np(be.scene.sim.rigid_solver.get_links_vel(be.wheel_links)).reshape(-1, 3)
                v_wc = float(np.mean(lv[:, 0] * c + lv[:, 1] * s))
            L = tr.last
            rows.append({"label": label, "backend": backend, "case": case, "t": f"{t:.2f}",
                         "v_target": V_T if on else 0.0,
                         "v_wheel": f"{o['vehicle_speed']:.4f}", "v_base": f"{v_base:.4f}",
                         "v_wheel_centres": f"{v_wc:.4f}",
                         "accelerator": f"{L.get('accelerator', 0.0):.3f}",
                         "acc_hyd": f"{L.get('acc_hyd', 0.0):.3f}",
                         "service_brake": f"{L.get('service_brake', 0.0):.3f}",
                         "engine_speed": f"{o['engine_speed']:.0f}",
                         "boom_angle": f"{o['boom_angle']:.4f}"})
        obs = be.step(1)
    return rows


def peak(rows, key):
    v = [float(r[key]) for r in rows]
    return max(v) if not all(math.isnan(x) for x in v) else float("nan")


ap = argparse.ArgumentParser()
ap.add_argument("--label", required=True)
ap.add_argument("--out", default="outputs/tracker_overshoot/tracker_overshoot_cad_wl.csv")
ap.add_argument("--append", action="store_true")
ap.add_argument("--no-genesis", action="store_true")
args = ap.parse_args()

out: list[dict] = []
mock = MockMachineBackend(tick_ns=TICK_NS)
mock.connect()
for case in ("drive", "drive+boom"):
    mock.reset()
    out += run(mock, "mock", case, args.label, JOINT_LIMITS["boom"])
if not args.no_genesis:
    from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
    g = GenesisWheelLoaderBackend(GenesisWLConfig(model="cad_wl", device="cpu",
                                                  control_mode="machine",
                                                  pile_center=(100.0, 0.0), cameras=(),
                                                  show_viewer=False, grain_pool=0))
    g.connect()
    try:
        for case in ("drive", "drive+boom"):
            out += run(g, "genesis", case, args.label, (float(g.arm_lo[1]), float(g.arm_hi[1])))
    finally:
        g.disconnect()
p = Path(args.out)
p.parent.mkdir(parents=True, exist_ok=True)
new = args.append and p.exists()
with open(p, "a" if new else "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=FIELDS)
    if not new:
        w.writeheader()
    w.writerows(out)
for be_ in ("mock", "genesis"):
    for case in ("drive", "drive+boom"):
        rs = [r for r in out if r["backend"] == be_ and r["case"] == case]
        if rs:
            print(f"{args.label} {be_:7s} {case:10s} peak v_wheel {peak(rs, 'v_wheel'):.3f}"
                  f"  v_base {peak(rs, 'v_base'):.3f}  end {float(rs[-1]['v_wheel']):.3f}")
