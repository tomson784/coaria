"""Probe: cad_wl (public model) URDF bucket digging a local MPM / PBD pile (experimental, single run).

The loader drives into a pile placed in front of the bucket edge, crowds, curls and holds. The particle domain
covers only the pile region (a local patch, not the whole site). With --solver none it measures the rigid cost
of the same machine alone (substep penalty, probe P8). Prints one JSON line and appends a CSV row.

T0 terrain, rocks and COARIA's bucket force model are NOT used here: this isolates Genesis coupling.
Run with scripts/granular_probe/run_probe.sh, one Genesis process at a time.
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import resource
import time
from pathlib import Path

import numpy as np

from coaria.backends.genesis_wl import _inside_profile, _quat_to_R
from coaria.cli_compat import add_renamed_option, check_renamed
from coaria.robots.wheel_loader import MODELS

CSV_FIELDS = ["probe", "solver", "material", "backend", "n_particles", "n_active", "substeps", "dt",
              "grid_density", "psize", "build_s", "first_step_s", "step_ms_mean", "step_ms_p50", "step_ms_p95",
              "rtf_100hz", "rss_mb", "gpu_mem_delta_mb", "render_ms", "coupling_ok", "notes"]


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--solver", default="mpm", choices=["mpm", "pbd_liquid", "none"])
    add_renamed_option(ap, "--machine", "--model", default="cad_wl", choices=["cad_wl"],
                       help="wheel loader (formerly --model)")
    ap.add_argument("--device", default="cpu", choices=["cpu", "gpu"])
    ap.add_argument("--gd", type=float, default=10.0)
    ap.add_argument("--psize", type=float, default=0.05)
    ap.add_argument("--substeps", type=int, default=5)
    ap.add_argument("--cpic", action="store_true")
    ap.add_argument("--robot-coup", type=int, default=1, help="needs_coup of the whole URDF entity")
    ap.add_argument("--hollow", type=int, default=1, help="hollow (plate) bucket collision as in rocky mode")
    ap.add_argument("--pile", default="2.4,2.2,0.8", help="pile lx,ly,lz in m (box, slumps)")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--render", type=int, default=0)
    ap.add_argument("--vis", default="particle", choices=["particle", "levelset"])
    ap.add_argument("--out", default="outputs/granular_probe")
    ap.add_argument("--csv", default="")
    ap.add_argument("--tag", default="")
    a = ap.parse_args()
    check_renamed(ap, a)

    import genesis as gs  # scripts only; Core never imports Genesis
    import torch

    spec = MODELS[a.machine]
    gs.init(backend=gs.cpu if a.device == "cpu" else gs.gpu, logging_level="warning", precision="32")
    dt = 0.01
    lx, ly, lz = (float(v) for v in a.pile.split(","))
    x0 = spec.edge_x0 + 0.4  # pile near face, ahead of the bucket edge in the dig pose
    pad = 3.0 / a.gd + 0.02 if a.solver == "mpm" else 0.05
    lo = (x0 - 0.8 - pad, -1.9 - pad, -pad)
    hi = (x0 + lx + 1.2 + pad, 1.9 + pad, 2.6 + pad)
    kw: dict = {"sim_options": gs.options.SimOptions(dt=dt, substeps=a.substeps), "show_viewer": False,
                "rigid_options": gs.options.RigidOptions(enable_self_collision=False)}
    pvis = gs.options.ParticleVisOptions(recon_backend="levelset")
    if a.solver == "mpm":
        kw["mpm_options"] = gs.options.MPMOptions(lower_bound=lo, upper_bound=hi, grid_density=a.gd,
                                                  particle_size=a.psize, enable_CPIC=a.cpic, vis=pvis)
    elif a.solver == "pbd_liquid":
        kw["pbd_options"] = gs.options.PBDOptions(lower_bound=lo, upper_bound=hi, particle_size=a.psize)
    scene = gs.Scene(**kw)
    scene.add_entity(gs.morphs.Plane(), material=gs.materials.Rigid(coup_friction=0.8))
    urdf = spec.urdf_path(Path(a.out) / "urdf", hollow_bucket=bool(a.hollow))
    robot = scene.add_entity(gs.morphs.URDF(file=str(urdf), pos=(0, 0, spec.spawn_height)),
                             material=gs.materials.Rigid(needs_coup=bool(a.robot_coup), coup_friction=0.5))
    mat = None
    if a.solver == "mpm":
        mat = gs.materials.MPM.Sand(rho=1600, friction_angle=35, sampler="regular")
    elif a.solver == "pbd_liquid":
        # Genesis 1.5.0 PBD Liquid: particle mass = rho (pbd_entity.py:478), so pass rho * V_particle
        mat = gs.materials.PBD.Liquid(rho=1600 * a.psize ** 3, sampler="regular")
    pile = None
    if mat is not None:
        surf = (gs.surfaces.Default(color=(0.55, 0.45, 0.3), vis_mode="particle") if a.vis == "particle"
                else gs.surfaces.Default(color=(0.55, 0.45, 0.3)))
        pile = scene.add_entity(gs.morphs.Box(pos=(x0 + lx / 2, 0, lz / 2 + 0.002), size=(lx, ly, lz)),
                                material=mat, surface=surf)
    cams = {}
    if a.render:
        for name in ("side", "top"):
            cams[name] = scene.add_camera(res=(640, 480), pos=(x0 - 1.5, -6.0, 2.8), lookat=(x0 + 0.3, 0, 0.6),
                                          fov=55, GUI=False)
    t0 = time.perf_counter()
    scene.build()
    build_s = time.perf_counter() - t0

    r = robot
    idx = lambda n: r.get_joint(n).dofs_idx_local[0]
    wheels = [idx(n) for n in spec.wheel_joints]
    arm = [idx(spec.steer_joint), idx(spec.boom_joint), idx(spec.bucket_joint)]
    r.set_dofs_kp(np.array([2e6, 2e7, 5e6]), arm)
    r.set_dofs_kv(np.array([2e5, 2e6, 5e5]), arm)
    r.set_dofs_force_range(np.full(3, -1e7), np.full(3, 1e7), arm)
    r.set_dofs_kv(np.full(len(wheels), 4e4), wheels)
    tq = 120e3 / 4 * spec.wheel_radius
    r.set_dofs_force_range(np.full(len(wheels), -tq), np.full(len(wheels), tq), wheels)
    blink = r.get_link(spec.bucket_link)

    def to_np(t):
        return t.detach().cpu().numpy() if hasattr(t, "detach") else np.asarray(t)

    def in_bucket(p):
        pos, rot = to_np(blink.get_pos()).ravel(), _quat_to_R(to_np(blink.get_quat()).ravel())
        pb = (p - pos) @ rot
        return _inside_profile(pb, spec.bucket, margin=0.0)

    boom_t, buck_t = 0.0, 0.0
    attack, dig_boom = 0.06, spec.dig_boom
    n_steps = int(a.seconds / dt)
    ts, phases = [], []
    frames_at = set(np.linspace(0, n_steps - 1, a.render).astype(int)) if a.render else set()
    render_ms = []
    tag = a.tag or f"wl_{a.solver}_{a.device}"
    first_step_s = None
    peak_in_bucket = 0
    # scripted dig (time based): prepare 1 s, approach 1 m/s 1.5 s, crowd 2 s, curl/lift 2 s, hold
    for i in range(n_steps):
        t = i * dt
        if t < 1.0:
            ph, v, boom_t, buck_t = "prepare", 0.0, dig_boom, -dig_boom - attack
        elif t < 2.5:
            ph, v = "approach", 1.0
        elif t < 4.5:
            ph, v = "crowd", 0.5
            boom_t += 0.12 * dt
            buck_t += 0.35 * dt
        elif t < 6.5:
            ph, v = "curl", 0.0
            boom_t = min(boom_t + 0.15 * dt, 0.35)
            buck_t = min(buck_t + 0.4 * dt, 0.8 - boom_t)
        else:
            ph, v = "hold", 0.0
        r.control_dofs_position(np.array([0.0, boom_t, buck_t]), arm)
        r.control_dofs_velocity(np.full(len(wheels), v / spec.wheel_radius), wheels)
        t1 = time.perf_counter()
        scene.step()
        if a.device == "gpu":
            torch.cuda.synchronize()
        ms = (time.perf_counter() - t1) * 1e3
        if first_step_s is None:
            first_step_s = ms / 1e3
        elif i >= 20:
            ts.append(ms)
        phases.append(ph)
        if i in frames_at and cams:
            from PIL import Image
            Path(a.out).mkdir(parents=True, exist_ok=True)
            bp = to_np(blink.get_pos()).ravel()
            # cameras follow the bucket: side view and a view from above-front into the bucket
            cams["side"].set_pose(pos=bp + np.array([-0.5, -5.5, 0.8]), lookat=bp + np.array([0.0, 0.0, -0.6]))
            cams["top"].set_pose(pos=bp + np.array([3.2, -1.8, 3.2]), lookat=bp + np.array([0.3, 0.0, 0.0]))
            for name, cam in cams.items():
                t2 = time.perf_counter()
                rgb = cam.render(rgb=True)[0]
                render_ms.append((time.perf_counter() - t2) * 1e3)
                Image.fromarray(np.asarray(rgb)).save(Path(a.out) / f"{tag}_{name}_f{i:04d}.jpg", quality=85)
        if pile is not None and i % 50 == 0 and t > 4.5:
            p = to_np(pile.get_particles_pos()).reshape(-1, 3)
            peak_in_bucket = max(peak_in_bucket, int(in_bucket(p).sum()))
    ts = np.array(ts)
    res: dict = {"probe": "wl", "solver": a.solver, "device": a.device,
                 "machine": a.machine, "model": a.machine,  # "model": the old key
                 "robot_coup": a.robot_coup, "build_s": round(build_s, 2),
                 "first_step_s": round(first_step_s or 0.0, 2), "step_ms_mean": round(float(ts.mean()), 3),
                 "step_ms_p50": round(float(np.median(ts)), 3), "step_ms_p95": round(float(np.percentile(ts, 95)), 3),
                 "rtf": round(dt * 1e3 / float(ts.mean()), 3)}
    for ph in ("approach", "crowd", "curl", "hold"):
        sel = [ms for ms, p in zip(ts, phases[-len(ts):], strict=True) if p == ph]
        if sel:
            res[f"ms_{ph}"] = round(float(np.mean(sel)), 2)
    base = to_np(r.get_pos()).ravel()
    res["base_x_travel_m"] = round(float(base[0]), 3)
    res["boom_bucket_q"] = [round(float(q), 3) for q in to_np(r.get_dofs_position(arm[1:])).ravel()]
    res["edge_z_end"] = None
    n_total = 0
    if pile is not None:
        p = to_np(pile.get_particles_pos()).reshape(-1, 3)
        n_total = len(p)
        fin = np.isfinite(p).all(1)
        inb = in_bucket(p) & fin
        res["nan_particles"] = int((~fin).sum())
        res["in_bucket_end"] = int(inb.sum())
        res["in_bucket_peak_after_crowd"] = peak_in_bucket
        res["in_bucket_frac"] = round(float(inb.mean()), 4)
        res["in_bucket_m3"] = round(float(inb.sum() * a.psize ** 3), 4)
        res["airborne_not_in_bucket"] = int(((p[:, 2] > 0.9) & ~inb & fin).sum())
        res["below_ground"] = int((p[:, 2] < -0.03).sum())
        pr = np.asarray(spec.bucket.profile_xz)
        area = 0.5 * abs(np.dot(pr[:, 0], np.roll(pr[:, 1], 1)) - np.dot(pr[:, 1], np.roll(pr[:, 0], 1)))
        res["bucket_profile_V_m3"] = round(float(area * spec.bucket.width), 3)
    res["n_particles"] = n_total
    res["rss_mb"] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1)
    if render_ms:
        res["render_ms_mean"] = round(float(np.mean(render_ms[1:] or render_ms)), 1)
    print("RESULT " + json.dumps(res), flush=True)
    if a.csv:
        keys = ("model", "robot_coup", "ms_approach", "ms_crowd", "ms_curl", "ms_hold", "base_x_travel_m",
                "boom_bucket_q", "in_bucket_end", "in_bucket_peak_after_crowd", "in_bucket_m3",
                "airborne_not_in_bucket", "below_ground", "nan_particles")
        notes = {k: res[k] for k in keys if k in res}
        coupling = ""
        if pile is not None:
            coupling = "yes" if res["in_bucket_end"] > 0.02 * n_total and res["nan_particles"] == 0 else "check"
        row = {"probe": "wl_bucket", "solver": a.solver,
               "material": type(mat).__name__ if mat is not None else "-", "backend": a.device,
               "n_particles": n_total, "n_active": n_total, "substeps": a.substeps, "dt": dt,
               "grid_density": a.gd if a.solver == "mpm" else "", "psize": a.psize if mat is not None else "",
               "build_s": res["build_s"], "first_step_s": res["first_step_s"], "step_ms_mean": res["step_ms_mean"],
               "step_ms_p50": res["step_ms_p50"], "step_ms_p95": res["step_ms_p95"], "rtf_100hz": res["rtf"],
               "rss_mb": res["rss_mb"], "gpu_mem_delta_mb": "", "render_ms": res.get("render_ms_mean", ""),
               "coupling_ok": coupling,
               "notes": (a.tag + " " if a.tag else "") + ("cpic " if a.cpic else "") + json.dumps(notes)}
        new = not os.path.exists(a.csv)
        with open(a.csv, "a", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=CSV_FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)


if __name__ == "__main__":
    main()
