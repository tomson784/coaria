"""Does a velocity (joint_rate) command stall when the bucket digs into the pile?

  PYTHONPATH=src .venv/bin/python scripts/measure_dig_stall.py --case soil \
      --out docs/bench/dig_stall/soil.csv

Genesis cad_wl (CPU physics, no cameras), driven through the direct machine I/O path
(docs/machine_io.md section 8, no ROS): RAW `wl_joint_rate_example` commands (rad/s, m/s) ->
`MachineIoBackend` -> `servo_rate` low-level controller model -> canonical levers ->
`WheelLoaderDrive` (flow, relief, effort limit) -> Genesis joints with the effort limit as the
force range. The T0 resistance (`HeightfieldTerrain._reaction`) acts on the bucket
as an external wrench every tick; the rigid grain pool adds contacts.

Scripted test operator (a scenario harness, not a policy: it switches phases on the simulator's
edge position, which a real operator does not have; nothing of it reaches a policy):

1. prepare: boom to the dig height, bucket floor tilted 0.06 rad edge down (P on the RAW
   angle feedback, rates <= 0.3 rad/s);
2. approach: travel_speed 1.5 m/s until the edge is `--penetration` m past the pile toe;
3. curl: travel_speed 0.5 m/s (pushing) + constant bucket_rate (`--bucket-rate`) for
   `--curl-time` s;
4. raise: travel_speed 0.5 m/s + constant boom_rate (`--boom-rate`) for `--raise-time` s.

Per physics tick (100 Hz): commanded RAW rates, actual joint velocity / angle (simulator),
pump pressure (drive model estimate), joint load = |control force| / effort limit, T0
resistance parts and payload, vehicle speed. "Stall" = |actual rate| < 10 % of the commanded
rate for >= 0.2 s while the command is held, more than 0.5 s after the phase start (servo
deadtime, spool lag); a stall within 0.02 rad of the joint limit is a limit stop, not a dig
stall. All drive and resistance values are PROVISIONAL (not machine data).
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np

from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig, _np
from coaria.machine_io import MachineIoBackend, load_bound

TICK = 0.01
CMD_EVERY = 5  # ticks: 20 Hz commands (profile timing)
STALL_RATIO = 0.1
STALL_HOLD = 0.2  # s
SETTLE = 0.5  # s after the phase start before stall detection

CASES = {
    # name: GenesisWLConfig overrides
    "soil": {},
    "crushed_stone": {"material": "crushed_stone"},
    "soil_high": {"pile_height": 3.5, "pile_radius": 5.5, "pile_center": (14.0, 0.0)},
    "soil_t0": {"grain_pool": 0},
    "air": {"pile_center": (100.0, 0.0), "grain_pool": 0},
    # sanity: no pile, the "curl" phase dumps (bucket_rate < 0) the edge into the ground plane
    "ground": {"pile_center": (100.0, 0.0), "grain_pool": 0},
}

ap = argparse.ArgumentParser()
ap.add_argument("--case", default="soil", choices=sorted(CASES))
ap.add_argument("--penetration", type=float, default=1.0, help="m past the pile toe")
ap.add_argument("--bucket-rate", type=float, default=None,
                help="curl-phase bucket_rate (rad/s); default 0.5, -0.5 for --case ground")
ap.add_argument("--boom-rate", type=float, default=0.25)
ap.add_argument("--curl-time", type=float, default=3.0)
ap.add_argument("--raise-time", type=float, default=4.0)
ap.add_argument("--push-speed", type=float, default=0.5)
ap.add_argument("--dig-boom", type=float, default=0.04)
ap.add_argument("--out", default="outputs/dig_stall/soil.csv")
args = ap.parse_args()
if args.bucket_rate is None:
    args.bucket_rate = -0.5 if args.case == "ground" else 0.5

cfg = GenesisWLConfig(model="cad_wl", device="cpu", control_mode="machine", cameras=(),
                      show_viewer=False, resistance="simple", relaxation="axis",
                      **CASES[args.case])
g = GenesisWheelLoaderBackend(cfg)
prof, suite = load_bound("wl_joint_rate_example")
io = MachineIoBackend(g, prof, suite)
io.connect()
obs = io.reset(seed=0)
S = prof.raw
toe_x = cfg.pile_center[0] - cfg.pile_radius
lim_lo, lim_hi = np.asarray(g.arm_lo, float), np.asarray(g.arm_hi, float)
eff = g.drive.p.effort_limit
eff_arr = np.array([eff["steering"], eff["boom"], eff["bucket"]], float)


def p_rate(target: float, q: float, k: float = 2.0, lim: float = 0.3) -> float:
    return float(np.clip(k * (target - q), -lim, lim))


rows: list[dict] = []
phase, phase_t, seq, k = "prepare", 0.0, 0, 0
cmd = {"travel_speed": 0.0, "boom_rate": 0.0, "bucket_rate": 0.0}
T_MAX = {"prepare": 4.0, "approach": 15.0, "curl": args.curl_time, "raise": args.raise_time}
order = ["prepare", "approach", "curl", "raise"]
while True:
    fb = S.named(obs.machine.values, outputs=True) if obs.machine.values else {}
    if k % CMD_EVERY == 0:
        qb, qk = fb.get("boom_angle", 0.0), fb.get("bucket_angle", 0.0)
        edge_x = float(g.gt.edge_pos[0])
        nxt = phase_t >= T_MAX[phase]
        if phase == "prepare":
            cmd = {"travel_speed": 0.0, "boom_rate": p_rate(args.dig_boom, qb),
                   "bucket_rate": p_rate(-args.dig_boom - 0.06, qk)}
            nxt |= abs(qb - args.dig_boom) < 0.02 and abs(qb + qk + 0.06) < 0.03
        elif phase == "approach":
            cmd = {"travel_speed": 1.5, "boom_rate": 0.0, "bucket_rate": 0.0}
            nxt |= edge_x >= toe_x + args.penetration
        elif phase == "curl":
            cmd = {"travel_speed": args.push_speed, "boom_rate": 0.0,
                   "bucket_rate": args.bucket_rate}
        elif phase == "raise":
            cmd = {"travel_speed": args.push_speed, "boom_rate": args.boom_rate,
                   "bucket_rate": 0.0}
        if nxt:
            i = order.index(phase) + 1
            if i == len(order):
                break
            phase, phase_t = order[i], 0.0
            continue  # recompute the command of the new phase at this tick
        st = obs.stamp
        io.send_command(S.command(st, st.ns + 300_000_000, seq, articulation_rate=0.0, brake=0.0,
                                  parking=0.0, **cmd))
        seq += 1
    obs = io.step(1)
    k += 1
    phase_t += TICK
    r = g.robot
    q = _np(r.get_dofs_position())[g.arm_dofs]
    dq = _np(r.get_dofs_velocity())[g.arm_dofs]
    f = np.abs(_np(r.get_dofs_control_force(g.arm_dofs)))
    out = g.drive.last
    rep = g.gt.last
    fx, fy, fz, fw = g.sensor_taps().links["front_body"].quat_xyzw
    front_pitch = float(np.arcsin(np.clip(2 * (fw * fy - fz * fx), -1.0, 1.0)))
    rows.append({
        "t": round(k * TICK, 2), "phase": phase,
        "cmd_travel": cmd["travel_speed"], "cmd_boom": cmd["boom_rate"],
        "cmd_bucket": cmd["bucket_rate"],
        "boom": q[1], "bucket": q[2], "dq_boom": dq[1], "dq_bucket": dq[2],
        "load_boom": f[1] / eff_arr[1], "load_bucket": f[2] / eff_arr[2],
        "pump_bar": out.pump_pressure, "engine_rpm": out.engine_speed,
        "flow_boom": out.flows.get("boom", 0.0), "flow_bucket": out.flows.get("bucket", 0.0),
        "vehicle_speed": g._wheel_speed, "front_pitch": front_pitch,
        "edge_x": float(g.gt.edge_pos[0]), "edge_z": float(g.gt.edge_pos[2]),
        "F_total": float(np.linalg.norm(rep.force)),
        "F_cut": float(np.linalg.norm(rep.force_cut)),
        "F_passive": float(np.linalg.norm(rep.force_passive)),
        "F_weight": float(np.linalg.norm(rep.force_weight)),
        "cut_depth": float(g.terrain.depth_filtered),
        "payload_m3": g.gt.payload_volume, "rocks_in_bucket_m3": g.gt.rocks_in_bucket_volume,
        "active_rocks": g.gt.active_rocks,
    })
io.disconnect()

out_path = Path(args.out)
out_path.parent.mkdir(parents=True, exist_ok=True)
with out_path.open("w", newline="") as fh:
    w = csv.DictWriter(fh, fieldnames=list(rows[0]))
    w.writeheader()
    for row in rows:
        w.writerow({kk: (f"{v:.5g}" if isinstance(v, float) else v) for kk, v in row.items()})


def stall_report(ph: str, joint: str, j: int) -> dict:
    sel = [row for row in rows if row["phase"] == ph]
    if not sel:
        return {"phase": ph, "reached": False}
    t0 = sel[0]["t"]
    c = sel[0][f"cmd_{joint}"]
    run, first = 0.0, None
    for row in sel:
        if row["t"] - t0 < SETTLE:
            continue
        slow = abs(row[f"dq_{joint}"]) < STALL_RATIO * abs(c)
        run = run + TICK if slow else 0.0
        if run >= STALL_HOLD and first is None:
            first = row
    late = [row for row in sel if row["t"] - t0 >= SETTLE]
    # away from the joint stops (a stop holds the joint whatever the soil does)
    free = [row for row in late if min(abs(row[joint] - lim_lo[j]),
                                       abs(row[joint] - lim_hi[j])) >= 0.02]
    rate = np.array([row[f"dq_{joint}"] for row in late])
    rep = {"phase": ph, "joint": joint, "cmd": c, "t_phase0": t0,
           "mean_rate": float(rate.mean()), "min_rate": float(rate.min()),
           "max_pump_bar": max(row["pump_bar"] for row in sel),
           "max_load": max(row[f"load_{joint}"] for row in sel),
           "max_pump_bar_free": max((row["pump_bar"] for row in free), default=None),
           "max_load_free": max((row[f"load_{joint}"] for row in free), default=None),
           "min_rate_free": min((row[f"dq_{joint}"] * np.sign(c) for row in free),
                                default=None),
           "max_F_total_kN": max(row["F_total"] for row in sel) / 1e3,
           "max_F_cut_kN": max(row["F_cut"] for row in sel) / 1e3,
           "max_F_passive_kN": max(row["F_passive"] for row in sel) / 1e3,
           "payload_end_m3": sel[-1]["payload_m3"],
           "rocks_in_bucket_end_m3": sel[-1]["rocks_in_bucket_m3"],
           "angle_start": sel[0][joint], "angle_end": sel[-1][joint],
           "limit": [float(lim_lo[j]), float(lim_hi[j])],
           "edge_x_end": sel[-1]["edge_x"], "speed_mean": float(np.mean(
               [row["vehicle_speed"] for row in late]))}
    if first is not None:
        at_limit = min(abs(first[joint] - lim_lo[j]), abs(first[joint] - lim_hi[j])) < 0.02
        rep.update(stalled=True, stall_t=round(first["t"] - STALL_HOLD - t0, 2),
                   stall_angle=first[joint], stall_bar=first["pump_bar"],
                   stall_load=first[f"load_{joint}"], at_limit=bool(at_limit),
                   stall_F_total_kN=first["F_total"] / 1e3)
    else:
        rep["stalled"] = False
    return rep


summary = {"case": args.case, "material": cfg.material, "grain_pool_size": g.cfg.grain_pool,
           "pile": [cfg.pile_center, cfg.pile_radius, cfg.pile_height], "toe_x": toe_x,
           "args": vars(args), "phase_starts": {ph: next((row["t"] for row in rows
                                                         if row["phase"] == ph), None)
                                                for ph in order},
           "curl": stall_report("curl", "bucket", 2), "raise": stall_report("raise", "boom", 1)}
out_path.with_suffix(".json").write_text(json.dumps(summary, indent=1, default=float))
print(json.dumps(summary, indent=1, default=float))
