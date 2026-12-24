"""Dump truck over a step: rigid wheels vs suspension.

  PYTHONPATH=src .venv/bin/python scripts/bench_truck_step.py --out docs/bench/truck_step.csv

A fixed box (full width, `--length` m long, height h) on a plane; the truck drives over it at
`--speed` m/s on wheel velocity. Chassis vertical acceleration (from the base velocity, sampled
each physics step), pitch / roll rates, and the time per physics step are recorded.
"""
import argparse
import csv
import time
from pathlib import Path

import genesis as gs
import numpy as np

from coaria.robots.dump_truck import CAD_TRUCK, Suspension, suspension_params, truck_urdf

ap = argparse.ArgumentParser()
ap.add_argument("--heights", default="0.1,0.2,0.3")
ap.add_argument("--speed", type=float, default=2.0)
ap.add_argument("--length", type=float, default=2.0)
ap.add_argument("--payload", type=float, default=0.0, help="kg on the payload link")
ap.add_argument("--out", default="outputs/truck_step/truck_step.csv")
args = ap.parse_args()

gs.init(backend=gs.cpu, logging_level="warning")
spec = CAD_TRUCK
out = Path(args.out)
out.parent.mkdir(parents=True, exist_ok=True)
rows = []
for susp_on in (False, True):
    susp = Suspension() if susp_on else None
    urdf = Path("outputs/truck_step") / f"truck_{'susp' if susp_on else 'rigid'}.urdf"
    urdf.parent.mkdir(parents=True, exist_ok=True)
    urdf.write_text(truck_urdf(spec, suspension=susp))
    for h in [float(v) for v in args.heights.split(",")]:
        dt = 0.01
        scene = gs.Scene(sim_options=gs.options.SimOptions(dt=dt, substeps=2),
                         rigid_options=gs.options.RigidOptions(enable_self_collision=False),
                         show_viewer=False)
        scene.add_entity(gs.morphs.Plane())
        scene.add_entity(gs.morphs.Box(pos=(12.0 + args.length / 2, 0.0, h / 2),
                                       size=(args.length, 6.0, h), fixed=True))
        kw = {"links_to_keep": ["payload"]} if susp_on else {}
        ent = scene.add_entity(gs.morphs.URDF(file=str(urdf), pos=(0.0, 0.0, 0.02), **kw),
                               material=gs.materials.Rigid(friction=1.0))
        t0 = time.perf_counter()
        scene.build()
        build_s = time.perf_counter() - t0
        names = [j.name for j in ent.joints]
        wd = [ent.get_joint(n).dofs_idx_local[0] for n in names if n.startswith("wheel_")]
        ent.set_dofs_kv(np.full(len(wd), 2.0e4), wd)
        ent.set_dofs_force_range(np.full(len(wd), -1.6e4), np.full(len(wd), 1.6e4), wd)
        if susp_on:
            sp = suspension_params(spec, susp)
            sd = [ent.get_joint(f"susp_{k}_{s}").dofs_idx_local[0]
                  for k in range(len(spec.axles_x)) for s in ("left", "right")]
            k = np.array([sp[i]["k"] for i in range(len(sp)) for _ in range(2)])
            ent.set_dofs_stiffness(k, sd)
            ent.set_dofs_position(np.array([sp[i]["offset"] for i in range(len(sp))
                                            for _ in range(2)]), sd)
            if args.payload > 0:
                ent.set_links_mass(np.array([args.payload]), [ent.get_link("payload").idx_local])
        # settle, then drive
        for _ in range(150):
            scene.step()
        z_settle = float(np.asarray(ent.get_pos())[2])
        vz_prev, az, pitch, roll, zs = None, [], [], [], []
        w = args.speed / spec.wheel_radius
        steps = int((12.0 + args.length + 12.0) / args.speed / dt)
        ts = time.perf_counter()
        for _ in range(steps):
            ent.control_dofs_velocity(np.full(len(wd), w), wd)
            scene.step()
            v = np.asarray(ent.get_vel())
            om = np.asarray(ent.get_ang())
            if vz_prev is not None:
                az.append((v[2] - vz_prev) / dt)
            vz_prev = v[2]
            pitch.append(om[1])
            roll.append(om[0])
            zs.append(float(np.asarray(ent.get_pos())[2]))
        step_ms = 1000 * (time.perf_counter() - ts) / steps
        x_end = float(np.asarray(ent.get_pos())[0])
        row = {"suspension": int(susp_on), "step_h": h, "speed": args.speed,
               "payload_kg": args.payload, "z_settle": round(z_settle, 4),
               "max_abs_az": round(float(np.max(np.abs(az))), 2),
               "rms_az": round(float(np.sqrt(np.mean(np.square(az)))), 3),
               "max_abs_pitch_rate": round(float(np.max(np.abs(pitch))), 3),
               "max_abs_roll_rate": round(float(np.max(np.abs(roll))), 3),
               "max_z_rise": round(max(zs) - z_settle, 3),
               "crossed": int(x_end > 12.0 + args.length + 5.0),
               "step_ms": round(step_ms, 3), "build_s": round(build_s, 1)}
        print(row, flush=True)
        rows.append(row)
        scene.destroy() if hasattr(scene, "destroy") else None
with out.open("w", newline="") as f:
    wr = csv.DictWriter(f, fieldnames=list(rows[0]))
    wr.writeheader()
    wr.writerows(rows)
print("wrote", out)
