"""Probe: Genesis 1.5.0 particle solvers pushed by a velocity-driven rigid blade (experimental).

One pile (MPM Sand, PBD Liquid / Particle / Elastic) on a coupled rigid floor box,
pushed in +x by a blade on a slide joint (velocity control, so the actuator force is the drag). Prints one
JSON line with timing, coupling checks and particle bookkeeping and optionally appends a CSV row.

Single run per invocation; numbers are machine- and load-dependent. Run one Genesis GPU process at a
time (results: docs/granular_entities.md §4), e.g.
    env -u PYTHONPATH PYTHONPATH=src LD_LIBRARY_PATH=/usr/lib/wsl/lib timeout 900 \
        python scripts/granular_probe/granular_probe_box.py --solver mpm --device cpu --gd 20 --psize 0.025
"""

from __future__ import annotations

import argparse
import csv
import json
import os
import resource
import subprocess
import tempfile
import time
from pathlib import Path

import numpy as np

BLADE_XML = """<mujoco><worldbody><body name="blade" pos="{x} 0 {z}">
<joint name="slide" type="slide" axis="1 0 0"/>
<geom type="box" size="0.025 {hy} {hz}" density="7800"/></body></worldbody></mujoco>"""

CSV_FIELDS = ["probe", "solver", "material", "backend", "n_particles", "n_active", "substeps", "dt",
              "grid_density", "psize", "build_s", "first_step_s", "step_ms_mean", "step_ms_p50", "step_ms_p95",
              "rtf_100hz", "rss_mb", "gpu_mem_delta_mb", "render_ms", "coupling_ok", "notes"]


def gpu_used_mb() -> float | None:
    try:
        out = subprocess.run(["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"],
                             capture_output=True, text=True, timeout=10, check=False).stdout
        return float(out.strip().splitlines()[0])
    except (OSError, ValueError, IndexError, subprocess.SubprocessError):
        return None


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--solver", default="mpm",
                    choices=["mpm", "mpm_elastoplastic", "pbd_liquid", "pbd_particle", "pbd_elastic", "none"])
    ap.add_argument("--device", default="cpu", choices=["cpu", "gpu"])
    ap.add_argument("--psize", type=float, default=0.05)
    ap.add_argument("--gd", type=float, default=20.0, help="MPM grid density (cells per m)")
    ap.add_argument("--substeps", type=int, default=10)
    ap.add_argument("--dt", type=float, default=0.01)
    ap.add_argument("--steps", type=int, default=200)
    ap.add_argument("--warmup", type=int, default=20)
    ap.add_argument("--pile", default="0.8,0.8,0.4", help="pile size lx,ly,lz (m)")
    ap.add_argument("--cpic", action="store_true")
    ap.add_argument("--pool", type=int, default=0, help="MPM: extra Nowhere pool budget (parked particles)")
    ap.add_argument("--pool-frac", type=float, default=0.0, help="MPM: fraction of the pool activated")
    ap.add_argument("--no-pile", action="store_true", help="MPM: pool only, no pile")
    ap.add_argument("--blade-speed", type=float, default=0.5)
    ap.add_argument("--render", type=int, default=0, help="number of frames rendered (640x480 rasterizer)")
    ap.add_argument("--vis", default="particle", choices=["particle", "recon", "levelset"])
    ap.add_argument("--out", default="outputs/granular_probe")
    ap.add_argument("--csv", default="")
    ap.add_argument("--tag", default="")
    a = ap.parse_args()

    import genesis as gs  # scripts only; Core never imports Genesis
    import torch

    mem0 = gpu_used_mb() if a.device == "gpu" else None
    gs.init(backend=gs.cpu if a.device == "cpu" else gs.gpu, logging_level="warning", precision="32")
    lx, ly, lz = (float(v) for v in a.pile.split(","))
    pad = 3.0 / a.gd + 0.02 if a.solver.startswith("mpm") else 0.05  # MPM keeps 3 dx of padding inside
    lo, hi = (-1.2 - pad, -0.8 - pad, -pad), (1.2 + pad, 0.8 + pad, 0.9 + pad)
    kw: dict = {"sim_options": gs.options.SimOptions(dt=a.dt, substeps=a.substeps), "show_viewer": False}
    s = a.solver
    pvis = gs.options.ParticleVisOptions(recon_backend="levelset" if a.vis == "levelset" else "splashsurf")
    if s.startswith("mpm"):
        kw["mpm_options"] = gs.options.MPMOptions(lower_bound=lo, upper_bound=hi, grid_density=a.gd,
                                                  particle_size=a.psize, enable_CPIC=a.cpic, vis=pvis)
    elif s.startswith("pbd"):
        kw["pbd_options"] = gs.options.PBDOptions(lower_bound=lo, upper_bound=hi, particle_size=a.psize)
    scene = gs.Scene(**kw)
    scene.add_entity(gs.morphs.Box(pos=(0, 0, -0.05), size=(2.6, 1.8, 0.1), fixed=True),
                     material=gs.materials.Rigid(coup_friction=0.8))
    with tempfile.NamedTemporaryFile("w", suffix=".xml", delete=False) as f:
        f.write(BLADE_XML.format(x=-lx / 2 - 0.35, z=0.02 + 0.3, hy=ly / 2 + 0.05, hz=0.3))
        blade_xml = f.name
    blade = scene.add_entity(gs.morphs.MJCF(file=blade_xml),
                             material=gs.materials.Rigid(coup_friction=0.5))
    if s == "mpm":
        mat = gs.materials.MPM.Sand(rho=1600, friction_angle=35, sampler="regular")
    elif s == "mpm_elastoplastic":
        mat = gs.materials.MPM.ElastoPlastic(rho=1600, sampler="regular")
    elif s == "pbd_liquid":
        # Genesis 1.5.0 PBD Liquid/Particle: particle mass = rho (pbd_entity.py:478,543), so pass rho * V_particle
        mat = gs.materials.PBD.Liquid(rho=1600 * a.psize ** 3, sampler="regular")
    elif s == "pbd_particle":
        mat = gs.materials.PBD.Particle(rho=1600 * a.psize ** 3, sampler="regular")
    elif s == "pbd_elastic":
        mat = gs.materials.PBD.Elastic()
    else:
        mat = None
    if a.vis == "particle":
        surf = gs.surfaces.Default(color=(0.55, 0.45, 0.3), vis_mode="particle")
    else:
        surf = gs.surfaces.Default(color=(0.55, 0.45, 0.3))
    pile = None
    if mat is not None and not a.no_pile:
        if s == "pbd_elastic":
            # granular-ish: a few small elastic blobs instead of one block
            pile = []
            r = 0.08
            for ix in range(int(lx / (2 * r))):
                for iy in range(int(ly / (2 * r))):
                    for iz in range(max(1, int(lz / (2 * r)))):
                        pile.append(scene.add_entity(
                            gs.morphs.Sphere(pos=(-lx / 2 + r + 2 * r * ix, -ly / 2 + r + 2 * r * iy,
                                                  r + 2 * r * iz + 0.005), radius=r * 0.95),
                            material=mat, surface=surf))
        else:
            pile = scene.add_entity(gs.morphs.Box(pos=(0, 0, lz / 2 + 0.002), size=(lx, ly, lz)),
                                    material=mat, surface=surf)
    pool = None
    if a.pool > 0:
        pool = scene.add_entity(gs.morphs.Nowhere(n_particles=a.pool), material=gs.materials.MPM.Sand(
            rho=1600, friction_angle=35), surface=gs.surfaces.Default(color=(0.4, 0.5, 0.3), vis_mode="particle"))
    cam = None
    if a.render > 0:
        cam = scene.add_camera(res=(640, 480), pos=(1.9, -2.1, 1.4), lookat=(0, 0, 0.15), fov=50, GUI=False)

    t0 = time.perf_counter()
    scene.build()
    build_s = time.perf_counter() - t0

    dof = blade.get_joint("slide").dofs_idx_local
    blade.set_dofs_kv(np.array([2e5]), dof)
    blade.set_dofs_force_range(np.array([-1e7]), np.array([1e7]), dof)

    # pool activation: a regular lattice column V = 0.3 x 0.3 x 0.3 m3 (or pool-frac of the budget)
    ledger = {}
    if pool is not None:
        n_act = round(a.pool_frac * a.pool)
        if n_act > 0:
            side = a.psize
            # regular lattice filling the footprint x [0.55, 1.05] x y [-0.7, 0.7] layer by layer
            nx, ny = int(0.5 / side), int(1.4 / side)
            k = np.arange(n_act)
            g = np.stack([k % nx, (k // nx) % ny, k // (nx * ny)], -1)
            pos = np.array([0.55, -0.7, 0.0]) + (g + 0.5) * side
            pos[:, 2] += 0.002
            idx = torch.arange(n_act, device=gs.device)
            t1 = time.perf_counter()
            pool.set_particles_pos(torch.tensor(pos, dtype=gs.tc_float, device=gs.device), idx)
            pool.set_particles_vel(torch.zeros((n_act, 3), dtype=gs.tc_float, device=gs.device), idx)
            pool.set_particles_active(torch.full((n_act,), gs.ACTIVE, dtype=gs.tc_int, device=gs.device), idx)
            act_ms = (time.perf_counter() - t1) * 1e3
            ledger["activate_ms"] = round(act_ms, 2)
            ledger["V_target_m3"] = n_act * side ** 3

    t1 = time.perf_counter()
    blade.control_dofs_velocity(np.array([a.blade_speed]), dof)
    scene.step()
    first_step_s = time.perf_counter() - t1

    def particles(ent):
        if ent is None:
            return None
        if isinstance(ent, list):
            return np.concatenate([e.get_particles_pos().cpu().numpy().reshape(-1, 3) for e in ent])
        return ent.get_particles_pos().cpu().numpy().reshape(-1, 3)

    p_init = particles(pile)
    ts, forces, render_ms = [], [], []
    frames_at = set(np.linspace(0, a.warmup + a.steps - 1, a.render).astype(int)) if a.render else set()
    outdir = Path(a.out)
    tag = a.tag or f"{s}_{a.device}_gd{a.gd:g}_ps{a.psize:g}"
    depth_center = None
    for i in range(a.warmup + a.steps):
        blade.control_dofs_velocity(np.array([a.blade_speed]), dof)
        t1 = time.perf_counter()
        scene.step()
        if a.device == "gpu":
            torch.cuda.synchronize()
        dt_ms = (time.perf_counter() - t1) * 1e3
        if i >= a.warmup:
            ts.append(dt_ms)
        forces.append(float(blade.get_dofs_control_force(dof).cpu().numpy().ravel()[0]))
        if i in frames_at and cam is not None:
            t2 = time.perf_counter()
            rgb, depth, _, _ = cam.render(rgb=True, depth=True)
            render_ms.append((time.perf_counter() - t2) * 1e3)
            outdir.mkdir(parents=True, exist_ok=True)
            from PIL import Image
            Image.fromarray(np.asarray(rgb)).save(outdir / f"{tag}_f{i:04d}.jpg", quality=85)
            d = np.asarray(depth)
            depth_center = float(np.median(d[200:280, 280:360]))

    ts = np.array(ts)
    p_end = particles(pile)
    bx = float(blade.get_dofs_position(dof).cpu().numpy().ravel()[0])
    blade_front = -lx / 2 - 0.35 + bx + 0.025
    res: dict = {"solver": s, "device": a.device, "build_s": round(build_s, 2), "first_step_s": round(first_step_s, 2),
                     "step_ms_mean": round(float(ts.mean()), 3), "step_ms_p50": round(float(np.median(ts)), 3),
                     "step_ms_p95": round(float(np.percentile(ts, 95)), 3),
                     "rtf": round(a.dt * 1e3 / float(ts.mean()), 3), "blade_travel_m": round(bx, 3),
                     "blade_front_x": round(blade_front, 3)}
    f = np.array(forces)
    res["drag_N_last50_mean"] = round(float(f[-50:].mean()), 1)
    res["drag_N_first10_mean"] = round(float(f[:10].mean()), 1)
    n_total = n_active = 0
    if p_end is not None:
        n_total = len(p_end)
        finite = np.isfinite(p_end).all(1)
        res["nan_particles"] = int((~finite).sum())
        act = np.ones(n_total, bool)
        if not isinstance(pile, list):
            act = pile.get_particles_active().cpu().numpy().ravel().astype(bool)
        n_active = int(act.sum())
        pe, pi = p_end[act & finite], p_init[act & finite]
        res["mean_dx_m"] = round(float((pe[:, 0] - pi[:, 0]).mean()), 4)
        res["frac_pushed_ahead"] = round(float((pe[:, 0] > blade_front - 0.01).mean()), 3)
        inside = ((pe[:, 0] > blade_front - 0.05 + 0.005) & (pe[:, 0] < blade_front - 0.005)
                  & (np.abs(pe[:, 1]) < ly / 2) & (pe[:, 2] > 0.02) & (pe[:, 2] < 0.62))
        res["inside_blade"] = int(inside.sum())
        res["below_floor"] = int((pe[:, 2] < -0.02).sum())
        res["behind_blade"] = int((pe[:, 0] < blade_front - 0.06).sum())
        res["frac_behind_blade"] = round(res["behind_blade"] / max(len(pe), 1), 3)
        # behind the blade within its span (leaked through / under), not flowed around its ends
        res["frac_behind_in_span"] = round(float(((pe[:, 0] < blade_front - 0.06)
                                                  & (np.abs(pe[:, 1]) < ly / 2 - 0.05)).mean()), 3)
        res["max_height_m"] = round(float(pe[:, 2].max()), 3)
        if not isinstance(pile, list):
            m = pile.get_mass().cpu().numpy().ravel()[0]
            res["mass_kg_reported"] = round(float(m), 3)
    if pool is not None:
        pact = pool.get_particles_active().cpu().numpy().ravel().astype(bool)
        pp = pool.get_particles_pos().cpu().numpy().reshape(-1, 3)
        ledger["pool_active"] = int(pact.sum())
        ledger["pool_V_from_count_m3"] = float(pact.sum() * a.psize ** 3)
        ledger["pool_active_nan"] = int((~np.isfinite(pp[pact])).any(1).sum())
        ledger["pool_mass_reported_kg"] = float(pool.get_mass().cpu().numpy().ravel()[0])
        ledger["pool_expected_mass_active_kg"] = float(pact.sum() * 1600 * a.psize ** 3)
        if pact.any():
            # bulk volume seen as a heightfield (0.1 m cells, top particle + psize/2) vs count * psize^3
            q = pp[pact]
            cell = np.floor(q[:, :2] / 0.1).astype(int)
            _, inv = np.unique(cell, axis=0, return_inverse=True)
            top = np.full(inv.max() + 1, -np.inf)
            np.maximum.at(top, inv.ravel(), q[:, 2])
            ledger["pool_V_heightfield_m3"] = round(float(((top + a.psize / 2) * 0.01).sum()), 5)
            ledger["pool_active_zmin_zmax"] = [round(float(pp[pact, 2].min()), 3), round(float(pp[pact, 2].max()), 3)]
        # deactivate again and check
        pool.set_particles_active(torch.full((a.pool,), gs.INACTIVE, dtype=gs.tc_int, device=gs.device))
        scene.step()
        ledger["pool_active_after_deactivate"] = int(pool.get_particles_active().cpu().numpy().sum())
        res["ledger"] = ledger
    res["n_particles"] = n_total + (a.pool if pool is not None else 0)
    res["n_active"] = n_active + (ledger.get("pool_active", 0) if pool is not None else 0)
    res["rss_mb"] = round(resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 1024, 1)
    if a.device == "gpu":
        m1 = gpu_used_mb()
        res["gpu_mem_delta_mb"] = None if (mem0 is None or m1 is None) else round(m1 - mem0, 0)
    if render_ms:
        res["render_ms_mean"] = round(float(np.mean(render_ms[1:] or render_ms)), 1)
        res["render_ms_first"] = round(render_ms[0], 1)
        res["depth_center_m"] = round(depth_center, 3) if depth_center is not None else None
    print("RESULT " + json.dumps(res), flush=True)

    if a.csv:
        notes = {k: res[k] for k in ("drag_N_last50_mean", "mean_dx_m", "frac_pushed_ahead", "frac_behind_blade",
                                     "frac_behind_in_span",
                                     "inside_blade", "max_height_m",
                                     "below_floor", "nan_particles", "blade_travel_m", "depth_center_m",
                                     "ledger") if k in res}
        coupling = ""
        if p_end is not None:
            coupling = "yes" if (res.get("mean_dx_m", 0) > 0.02 and res.get("inside_blade", 1) < 0.02 * max(
                n_active, 1) and res.get("frac_behind_in_span", 1) < 0.05 and res.get("nan_particles", 1) == 0) else "check"
        row = {"probe": "box", "solver": s, "material": type(mat).__name__ if mat is not None else "-",
                   "backend": a.device, "n_particles": res["n_particles"], "n_active": res["n_active"],
                   "substeps": a.substeps, "dt": a.dt, "grid_density": a.gd if s.startswith("mpm") else "",
                   "psize": a.psize, "build_s": res["build_s"], "first_step_s": res["first_step_s"],
                   "step_ms_mean": res["step_ms_mean"], "step_ms_p50": res["step_ms_p50"],
                   "step_ms_p95": res["step_ms_p95"], "rtf_100hz": res["rtf"], "rss_mb": res["rss_mb"],
                   "gpu_mem_delta_mb": res.get("gpu_mem_delta_mb", ""), "render_ms": res.get("render_ms_mean", ""),
                   "coupling_ok": coupling, "notes": (a.tag + " " if a.tag else "") + json.dumps(notes)}
        new = not os.path.exists(a.csv)
        with open(a.csv, "a", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=CSV_FIELDS)
            if new:
                w.writeheader()
            w.writerow(row)


if __name__ == "__main__":
    main()
