"""Probes for physical crawler / arm variants (background of docs/dynamics_scope.md).

Decides the crawler model and the actuation before any variant is implemented. Genesis 1.5.0,
CPU backend, 100 Hz physics, substeps 2. Each invocation runs one probe once and writes one
CSV in docs/bench/ (single run; numbers depend on the machine and its load).

  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/probes/crawler_probe.py p1
  ... p2 | p3 | p4 | p5 | p6

- p1: box crawler (two friction boxes) on the free-joint base VELOCITY control: frame of the
      linear dofs (world vs body), speed / yaw tracking, stability.
- p2: roller crawler on a plane: 3 / 5 / 7 rollers per side, cylinders vs spheres, backhoe
      (3.9 t) and dozer (11.8 t) masses and footprints (CAD URDF masses / COM / inertia,
      site_machines track length and gauge, track width from the CAD track meshes).
- p3: per-track support plates fitted to an analytic heightfield (windrow 0.8 m, 20 deg pile
      edge), as genesis_wl._update_support: impulses, sinkage, getting stuck.
- p4: CAD URDF inertia validity (positive definite, triangle inequality) and Genesis load of
      each CAD URDF as a free physical body (warnings, force ranges, behaviour over 2 s).
- p5: backhoe CAD URDF (fixed base) joint PD at 3.9 t: hold at full reach, swing, boom raise.
- p6: dozer pushing against a resisting force on the blade point (ramp to 1.5 W): stall, slip.

The crawler URDFs here are probe models, not the variants.
"""
from __future__ import annotations

import argparse
import csv
import logging
import sys
import time
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
OUT = REPO / "outputs" / "crawler_probe"
BENCH = REPO / "docs" / "bench"
DT, SUBSTEPS, G = 0.01, 2, 9.81
FRICTION = 0.8  # crawler and ground (provisional; steel shoe on soil 0.5..0.9)


# ---------------------------------------------------------------------------- CAD numbers
def cad_mass_props(name: str):
    """Whole-machine mass, COM and inertia about the COM (base frame, zero pose) from the CAD
    URDF (link inertias rotated to the base frame, parallel axis)."""
    from coaria.robots.cad_models import _origin, _parse, cad_model
    P = _parse(cad_model(name))
    items = []
    for n, lk in P.links.items():
        e = lk.find("inertial")
        if e is None:
            continue
        m = float(e.find("mass").get("value"))
        ii = e.find("inertia")
        g = {k: float(ii.get(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        I = np.array([[g["ixx"], g["ixy"], g["ixz"]], [g["ixy"], g["iyy"], g["iyz"]],
                      [g["ixz"], g["iyz"], g["izz"]]])
        T = P.world[n] @ _origin(e)
        items.append((m, T[:3, 3], T[:3, :3] @ I @ T[:3, :3].T))
    M = sum(m for m, _, _ in items)
    c = sum(m * p for m, p, _ in items) / M
    I = sum(R + m * ((p - c) @ (p - c) * np.eye(3) - np.outer(p - c, p - c)) for m, p, R in items)
    return M, c, I


# footprints: contact length and gauge from coaria.robots.site_machines (cad_backhoe 1.8 / 1.2,
# cad_dozer 2.6 / 1.9); track width from the CAD track meshes (backhoe track_link y +-0.75 with
# gauge 1.2 -> 0.30; dozer track_left y 0.67..1.23 -> 0.56); blade point (dozer): merged mesh
# front x 2.46, cutting edge about 0.3 m above the ground (blade link edge z -0.45).
MACHINES = {
    "backhoe": {"cad": "cad_backhoe", "L": 1.8, "gauge": 1.2, "tw": 0.30, "r": 0.15, "roller_mass": 30.0,
                    "body": (2.2, 1.5, 0.45), "blade": None},
    "dozer": {"cad": "cad_dozer", "L": 2.6, "gauge": 1.9, "tw": 0.56, "r": 0.20, "roller_mass": 80.0,
                  "body": (3.6, 2.5, 0.8), "blade": (2.46, 0.0, 0.3)},
}


def machine(name: str) -> dict:
    d = dict(MACHINES[name])
    M, c, I = cad_mass_props(d["cad"])
    d.update(mass=M, com=c, inertia=I, name=name)
    return d


def _inertial(m, com, I) -> str:
    return (f'<inertial><origin xyz="{com[0]:.4f} {com[1]:.4f} {com[2]:.4f}" rpy="0 0 0"/>'
            f'<mass value="{m:.3f}"/><inertia ixx="{I[0, 0]:.3f}" ixy="{I[0, 1]:.3f}" '
            f'ixz="{I[0, 2]:.3f}" iyy="{I[1, 1]:.3f}" iyz="{I[1, 2]:.3f}" izz="{I[2, 2]:.3f}"/>'
            '</inertial>')


def crawler_urdf(d: dict, n: int = 5, shape: str = "cylinder", box: bool = False) -> str:
    """Probe crawler: base origin on the ground at the track centre. `box`: two friction boxes
    (the tracks, 0.25 m high) on the chassis, no rollers. Otherwise n rollers per side on
    continuous joints (axis +y after the -90 deg roll, so positive = forward), shapes cylinder
    (width tw) or sphere (radius r), and a chassis box above the rollers (bottoming out)."""
    r, L, g, tw = d["r"], d["L"], d["gauge"], d["tw"]
    bx, by, bz = d["body"]
    rm = 0.0 if box else d["roller_mass"]
    m_ch = d["mass"] - 2 * n * rm * (not box)
    col = []
    if box:
        for y in (g / 2, -g / 2):
            col.append(f'<collision><origin xyz="0 {y:.3f} 0.125" rpy="0 0 0"/><geometry><box '
                       f'size="{L + 0.4:.3f} {tw:.3f} 0.25"/></geometry></collision>')
        z0 = 0.30
    else:
        z0 = 2 * r + 0.10
    col.append(f'<collision><origin xyz="0 0 {z0 + bz / 2:.3f}" rpy="0 0 0"/><geometry><box '
               f'size="{bx:.3f} {by:.3f} {bz:.3f}"/></geometry></collision>')
    links = [f'<link name="chassis">{"".join(col)}{_inertial(m_ch, d["com"], d["inertia"])}</link>']
    joints = []
    if not box:
        ia = rm * (3 * r * r + tw * tw) / 12
        iw = rm * r * r / 2 if shape == "cylinder" else 0.4 * rm * r * r
        geom = (f'<cylinder radius="{r:.3f}" length="{tw:.3f}"/>' if shape == "cylinder"
                else f'<sphere radius="{r:.3f}"/>')
        xs = np.linspace(-L / 2 + r, L / 2 - r, n) if n > 1 else np.zeros(1)
        for side, y in (("left", g / 2), ("right", -g / 2)):
            for k, x in enumerate(xs):
                nm = f"roller_{side}_{k}"
                if shape == "pair":  # two spheres across the track width (P7)
                    cols = "".join(f'<collision><origin xyz="0 0 {zz:.3f}" rpy="0 0 0"/>'
                                   f'<geometry><sphere radius="{r:.3f}"/></geometry></collision>'
                                   for zz in (-tw / 4, tw / 4))
                else:
                    cols = (f'<collision><origin xyz="0 0 0" rpy="0 0 0"/>'
                            f'<geometry>{geom}</geometry></collision>')
                links.append(f'<link name="{nm}">{cols}'
                             f'{_inertial(rm, np.zeros(3), np.diag([ia, ia, iw]))}</link>')
                joints.append(f'<joint name="{nm}" type="continuous"><origin xyz="{x:.3f} '
                              f'{y:.3f} {r:.3f}" rpy="-1.5707963 0 0"/><parent link="chassis"/>'
                              f'<child link="{nm}"/><axis xyz="0 0 1"/></joint>')
    return (f'<?xml version="1.0"?>\n<robot name="probe_{d["name"]}">' + "".join(links)
            + "".join(joints) + "</robot>\n")


# ---------------------------------------------------------------------------- genesis helpers
class WarnCount(logging.Handler):
    def __init__(self):
        super().__init__(logging.WARNING)
        self.msgs: list[str] = []

    def emit(self, rec):
        self.msgs.append(rec.getMessage()[:200])


WARN = WarnCount()


def init():
    import genesis as gs
    gs.init(backend=gs.cpu, logging_level="warning", seed=0)
    logging.getLogger("genesis").addHandler(WARN)
    return gs


def new_scene(gs, friction=FRICTION, ground="plane"):
    """ground: "plane", or "hf:<cell m>[:<x offset m>]" for a flat (all zero) collision
    heightfield of that cell size, 60 m square, shifted by the offset along x (P7)."""
    scene = gs.Scene(sim_options=gs.options.SimOptions(dt=DT, substeps=SUBSTEPS),
                     rigid_options=gs.options.RigidOptions(enable_self_collision=False),
                     show_viewer=False)
    if ground == "plane":
        scene.add_entity(gs.morphs.Plane(), material=gs.materials.Rigid(friction=friction))
    else:
        parts = ground.split(":")
        cell = float(parts[1])
        off = float(parts[2]) if len(parts) > 2 else 0.0
        n = round(60.0 / cell) + 1
        scene.add_entity(gs.morphs.Terrain(
            height_field=np.zeros((n, n)), horizontal_scale=cell, vertical_scale=0.01,
            pos=(-30.0 + off, -30.0, 0.0), visualization=False),
            material=gs.materials.Rigid(friction=friction))
    return scene


def write(path: Path, text: str) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text)
    return path


def yaw_of(q) -> float:
    w, x, y, z = (float(v) for v in q)
    return float(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))


def pitch_of(q) -> float:
    w, x, y, z = (float(v) for v in q)
    return float(np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)))


def a(x) -> np.ndarray:
    return np.asarray(x.cpu() if hasattr(x, "cpu") else x, dtype=float)


class Crawler:
    """Roller crawler wrapper: skid-steer command -> roller velocities."""

    def __init__(self, gs, scene, d, n, shape, pos=(0.0, 0.0, 0.02), yaw=0.0, tag=""):
        self.d, self.n = d, n
        p = write(OUT / f"{d['name']}_{n}{shape[0]}{tag}.urdf", crawler_urdf(d, n, shape))
        q = (np.cos(yaw / 2), 0.0, 0.0, np.sin(yaw / 2))
        self.ent = scene.add_entity(gs.morphs.URDF(file=str(p), pos=pos, quat=q),
                                    material=gs.materials.Rigid(friction=FRICTION))

    def post_build(self, drawbar=1.0, slip_rad=0.2):
        e, n, d = self.ent, self.n, self.d
        self.left = [e.get_joint(f"roller_left_{k}").dofs_idx_local[0] for k in range(n)]
        self.right = [e.get_joint(f"roller_right_{k}").dofs_idx_local[0] for k in range(n)]
        self.dofs = self.left + self.right
        self.links = [e.get_link(f"roller_{s}_{k}").idx_local for s in ("left", "right")
                      for k in range(n)]
        # actuation: total roller torque = drawbar * W * r (both tracks); kv saturates the
        # torque at slip_rad of roller speed error (provisional)
        self.tau = drawbar * d["mass"] * G * d["r"] / (2 * n)
        self.kv = self.tau / slip_rad
        e.set_dofs_kv(np.full(2 * n, self.kv), self.dofs)
        e.set_dofs_force_range(np.full(2 * n, -self.tau), np.full(2 * n, self.tau), self.dofs)

    def command(self, v, yaw_rate):
        r, g = self.d["r"], self.d["gauge"]
        wl, wr = (v - yaw_rate * g / 2) / r, (v + yaw_rate * g / 2) / r
        self.ent.control_dofs_velocity(np.array([wl] * self.n + [wr] * self.n), self.dofs)


class Recorder:
    """Per-step base pose from the simulator; speed / yaw rate by finite differences (frame
    free), vertical acceleration from the base z (second difference)."""

    def __init__(self, ent):
        self.ent, self.rows = ent, []

    def sample(self, t):
        p, q = a(self.ent.get_pos()), a(self.ent.get_quat())
        self.rows.append((t, *p, yaw_of(q), pitch_of(q)))

    def arr(self):
        return np.array(self.rows)


def kin_stats(R: np.ndarray, t0: float, t1: float) -> dict:
    t, x, y, z, yaw, _pitch = R.T
    yawu = np.unwrap(yaw)
    vx, vy = np.gradient(x, t), np.gradient(y, t)
    vfwd = vx * np.cos(yawu) + vy * np.sin(yawu)
    vlat = -vx * np.sin(yawu) + vy * np.cos(yawu)
    wz = np.gradient(yawu, t)
    az = np.gradient(np.gradient(z, t), t)
    m = (t >= t0) & (t < t1)
    return {"v_fwd": float(vfwd[m].mean()), "v_lat": float(vlat[m].mean()),
            "yaw_rate": float(wz[m].mean()), "az_rms": float(np.sqrt(np.mean(az[m] ** 2))),
            "az_max": float(np.abs(az[m]).max()), "z_mean": float(z[m].mean()),
            "z_std": float(z[m].std())}


def save(name: str, rows: list[dict]) -> None:
    BENCH.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    path = BENCH / f"crawler_probe_{name}.csv"
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.5g}" if isinstance(v, float) else v) for k, v in r.items()})
    print("wrote", path, flush=True)


def rnd(d: dict) -> dict:
    return {k: (round(v, 4) if isinstance(v, float) else v) for k, v in d.items()}


# ---------------------------------------------------------------------------- P1
def p1(args):
    """Box crawler, base dofs 0, 1 (linear x, y) and 5 (yaw) in VELOCITY mode, spawned at yaw
    90 deg. Phase A: dof0 = 1 m/s. Phase B: dof5 = 0.3 rad/s. Phase C: both. If the linear dofs
    were in the body frame, phase A moves along world +y and phase C draws a circle."""
    gs = init()
    rows = []
    for name in ("backhoe", "dozer"):
        d = machine(name)
        for fr in (FRICTION, 0.1):
            scene = new_scene(gs, friction=fr)
            p = write(OUT / f"{name}_box.urdf", crawler_urdf(d, box=True))
            yaw0 = np.pi / 2
            ent = scene.add_entity(
                gs.morphs.URDF(file=str(p), pos=(0, 0, 0.02),
                               quat=(np.cos(yaw0 / 2), 0, 0, np.sin(yaw0 / 2))),
                material=gs.materials.Rigid(friction=fr))
            scene.build()
            bd = list(ent.base_joint.dofs_idx_local)
            ctl = [bd[0], bd[1], bd[5]]
            M, Izz = d["mass"], d["inertia"][2, 2]
            kv = np.array([M / 0.1, M / 0.1, Izz / 0.1])  # 0.1 s time constant
            frange = np.array([2.0 * M * G, 2.0 * M * G, 2.0 * M * G * d["L"] / 2])
            ent.set_dofs_kv(kv, ctl)
            ent.set_dofs_force_range(-frange, frange, ctl)
            rec = Recorder(ent)
            t, step_s = 0.0, 0.0
            phases = [("settle", 1.0, (0.0, 0.0, 0.0)), ("A_vx", 4.0, (1.0, 0.0, 0.0)),
                      ("B_wz", 4.0, (0.0, 0.0, 0.3)), ("C_vx_wz", 6.0, (1.0, 0.0, 0.3))]
            marks, dofv = {}, {}
            nan = False
            for ph, dur, cmd in phases:
                t_start = t
                p0 = a(ent.get_pos())
                y0 = yaw_of(a(ent.get_quat()))
                dv = []
                for _ in range(round(dur / DT)):
                    ent.control_dofs_velocity(np.array(cmd), ctl)
                    s = time.perf_counter()
                    scene.step()
                    step_s += time.perf_counter() - s
                    t += DT
                    rec.sample(t)
                    dv.append(a(ent.get_dofs_velocity(bd)))
                p1_ = a(ent.get_pos())
                nan |= not np.all(np.isfinite(p1_))
                marks[ph] = (t_start, t, p1_ - p0, yaw_of(a(ent.get_quat())) - y0)
                dofv[ph] = np.array(dv)[len(dv) // 2:].mean(0)
            R = rec.arr()
            for ph, (t0, t1, dp, dyaw) in marks.items():
                if ph == "settle":
                    continue
                st = kin_stats(R, t0 + (t1 - t0) / 2, t1)
                rows.append(rnd({
                    "machine": name, "friction": fr, "phase": ph, "cmd": str(dict(
                        zip(("vx", "vy", "wz"), next(c for p_, _, c in phases if p_ == ph)))),
                    "dx_world": float(dp[0]), "dy_world": float(dp[1]), "dz": float(dp[2]),
                    "dyaw_deg": float(np.degrees(dyaw)), "v_fwd_body": st["v_fwd"],
                    "v_lat_body": st["v_lat"], "speed_world": float(np.hypot(*dp[:2]) / (t1 - t0)),
                    "yaw_rate": st["yaw_rate"], "dof_v0": float(dofv[ph][0]),
                    "dof_v1": float(dofv[ph][1]), "dof_w5": float(dofv[ph][5]),
                    "az_rms": st["az_rms"], "z_std": st["z_std"], "nan": int(nan),
                    "ms_per_step": 1000 * step_s / (len(R))}))
                print(rows[-1], flush=True)
    save("p1", rows)


# ---------------------------------------------------------------------------- P2
def drive_plan():
    # (name, duration, v, yaw_rate)
    return [("settle", 1.0, 0.0, 0.0), ("straight", 5.0, 1.0, 0.0),
            ("pivot", 4.0, 0.0, 0.3), ("arc", 4.0, 0.6, 0.2)]


def p2(args):
    gs = init()
    rows = []
    machines = args.machines.split(",")
    for name in machines:
        d = machine(name)
        for shape in args.shapes.split(","):
            for n in [int(v) for v in args.n.split(",")]:
                scene = new_scene(gs)
                cr = Crawler(gs, scene, d, n, shape)
                t_b = time.perf_counter()
                scene.build()
                build_s = time.perf_counter() - t_b
                cr.post_build()
                rec = Recorder(cr.ent)
                t, step_s, steps, ncont, fmax, marks = 0.0, 0.0, 0, [], 0.0, {}
                for ph, dur, v, wz in drive_plan():
                    t0 = t
                    for _ in range(round(dur / DT)):
                        cr.command(v, wz)
                        s = time.perf_counter()
                        scene.step()
                        step_s += time.perf_counter() - s
                        steps += 1
                        t += DT
                        rec.sample(t)
                        if steps % 5 == 0:
                            c = cr.ent.get_contacts()
                            ncont.append(len(a(c["geom_a"])))
                            fc = a(cr.ent.get_links_net_contact_force())[cr.links]
                            if ph != "settle":
                                fmax = max(fmax, float(np.linalg.norm(fc, axis=1).max()))
                    marks[ph] = (t0, t, v, wz)
                R = rec.arr()
                finite = bool(np.all(np.isfinite(R)))
                static_share = d["mass"] * G / (2 * n)
                row = {"machine": name, "mass_kg": d["mass"], "shape": shape, "n_per_side": n,
                       "build_s": build_s, "ms_per_step": 1000 * step_s / steps,
                       "contacts_mean": float(np.mean(ncont)), "contacts_max": int(np.max(ncont)),
                       "roller_fmax_over_static": fmax / static_share, "finite": int(finite),
                       "tau_limit_Nm": cr.tau, "kv": cr.kv}
                for ph, (t0, t1, v, wz) in marks.items():
                    if ph == "settle":
                        st = kin_stats(R, t0 + 0.5, t1)
                        row["z_settle"] = st["z_mean"]
                        continue
                    st = kin_stats(R, t0 + 0.4 * (t1 - t0), t1)  # tail of the phase
                    if v:
                        row[f"{ph}_v_ratio"] = st["v_fwd"] / v
                    row[f"{ph}_v"] = st["v_fwd"]
                    if wz:
                        row[f"{ph}_yaw_ratio"] = st["yaw_rate"] / wz
                    row[f"{ph}_yaw_rate"] = st["yaw_rate"]
                    row[f"{ph}_az_rms"] = st["az_rms"]
                    row[f"{ph}_az_max"] = st["az_max"]
                    row[f"{ph}_z_std_mm"] = 1000 * st["z_std"]
                rows.append(rnd(row))
                print(rows[-1], flush=True)
                if hasattr(scene, "destroy"):
                    scene.destroy()
    save(args.tag or "p2", rows)


# ---------------------------------------------------------------------------- P7
def p7(args):
    """Roller crawler standing / driving on a flat plane vs flat collision heightfields
    (the fleet's quarry field is a `gs.morphs.Terrain`): vertical acceleration, contacts."""
    gs = init()
    rows = []
    plan = [("settle", 1.0, 0.0, 0.0), ("stand", 4.0, 0.0, 0.0), ("straight", 5.0, 1.0, 0.0),
            ("pivot", 4.0, 0.0, 0.3)]
    for name in args.machines.split(","):
        d = machine(name)
        for shape in args.shapes.split(","):
            for ground in args.grounds.split(","):
                scene = new_scene(gs, ground=ground)
                cr = Crawler(gs, scene, d, args.n_rollers, shape, pos=(0.0, 0.0, 0.02))
                scene.build()
                cr.post_build()
                rec = Recorder(cr.ent)
                t, steps, marks, nc, sat = 0.0, 0, {}, {}, {}
                t_w = time.perf_counter()
                for ph, dur, v, wz in plan:
                    t0 = t
                    nc[ph], sat[ph] = [], 0
                    for _ in range(round(dur / DT)):
                        cr.command(v, wz)
                        scene.step()
                        steps += 1
                        t += DT
                        rec.sample(t)
                        c = cr.ent.get_contacts()
                        nc[ph].append(len(a(c["geom_a"])))
                        f = a(cr.ent.get_dofs_force(cr.dofs))
                        sat[ph] += int(np.sum(np.abs(f) >= 0.999 * cr.tau))
                    marks[ph] = (t0, t)
                R = rec.arr()
                row = {"machine": name, "shape": shape, "ground": ground,
                       "ms_per_step": 1000 * (time.perf_counter() - t_w) / steps,
                       "finite": int(np.all(np.isfinite(R)))}
                for ph, (t0, t1) in marks.items():
                    if ph == "settle":
                        continue
                    st = kin_stats(R, t0 + 0.5, t1)
                    row[f"{ph}_az_rms"] = st["az_rms"]
                    row[f"{ph}_az_max"] = st["az_max"]
                    row[f"{ph}_z_mm"] = 1000 * st["z_mean"]
                    row[f"{ph}_z_std_mm"] = 1000 * st["z_std"]
                    row[f"{ph}_v"] = st["v_fwd"]
                    row[f"{ph}_yaw_rate"] = st["yaw_rate"]
                    row[f"{ph}_contacts"] = float(np.mean(nc[ph]))
                    row[f"{ph}_contacts_min_max"] = f"{min(nc[ph])}-{max(nc[ph])}"
                    row[f"{ph}_sat_frac"] = sat[ph] / (len(nc[ph]) * 2 * cr.n)
                rows.append(rnd(row))
                print(rows[-1], flush=True)
                if args.dump:
                    np.save(OUT / f"p7_{name}_{shape}_{ground.replace(':', '_')}.npy", R)
                if hasattr(scene, "destroy"):
                    scene.destroy()
    save(args.tag or "p7", rows)


# ---------------------------------------------------------------------------- P3
def windrow(X, Y, x0=4.0, h=0.8, slope_deg=35.0, top=0.3):
    """Triangular-trapezoid ridge across the path (repose slopes, flat top `top` m)."""
    run = h / np.tan(np.radians(slope_deg))
    u = np.abs(X - (x0 + run + top / 2)) - top / 2
    return np.clip(h - np.maximum(u, 0) * h / run, 0.0, h)


def pile_edge(X, Y, x0=4.0, h=1.5, slope_deg=20.0):
    """Ramp at `slope_deg` from x0 up to a plateau of height h."""
    return np.clip((X - x0) * np.tan(np.radians(slope_deg)), 0.0, h)


class Plates:
    """One support box per track, moved every tick so that its top face is the least-squares
    line of the heightfield under the track, raised to cover the highest sample (as
    genesis_wl._update_support, with the track length and width instead of a wheel)."""

    def __init__(self, gs, scene, d, hfun, thick=0.5, threshold=0.03):
        self.d, self.h, self.thick, self.threshold = d, hfun, thick, threshold
        self.Lp = d["L"] + 2 * d["r"] + 0.4
        self.ents = [scene.add_entity(gs.morphs.Box(pos=(-50.0 - 5 * k, 30.0, -2.0),
                                                    size=(self.Lp, d["tw"] + 0.2, thick),
                                                    fixed=True),
                                      material=gs.materials.Rigid(friction=FRICTION))
                     for k in range(2)]
        self.jumps = []

    def update(self, ent, solver):
        d = self.d
        p, q = a(ent.get_pos()), a(ent.get_quat())
        yaw = yaw_of(q)
        fwd = np.array([np.cos(yaw), np.sin(yaw)])
        lat = np.array([-fwd[1], fwd[0]])
        s_ = np.linspace(-self.Lp / 2, self.Lp / 2, 13)
        out = []
        for k, side in enumerate((1.0, -1.0)):
            c = p[:2] + side * d["gauge"] / 2 * lat
            l_ = np.array([-d["tw"] / 2, 0.0, d["tw"] / 2])
            X = c[0] + s_[:, None] * fwd[0] + l_[None] * lat[0]
            Y = c[1] + s_[:, None] * fwd[1] + l_[None] * lat[1]
            hs = self.h(X, Y).max(axis=1)
            sm = s_ - s_.mean()
            slope = (hs - hs.mean()) @ sm / (sm @ sm)
            top = hs.mean() + np.max(hs - (hs.mean() + slope * sm))
            active = hs.max() > self.threshold
            th = np.arctan(np.clip(slope, -0.9, 0.9))
            ez = np.array([-np.cos(yaw) * np.sin(th), -np.sin(yaw) * np.sin(th), np.cos(th)])
            centre = np.array([c[0], c[1], top]) - 0.5 * self.thick * ez
            hy, ht = yaw / 2, -th / 2
            quat = np.array([np.cos(hy) * np.cos(ht), -np.sin(hy) * np.sin(ht),
                             np.cos(hy) * np.sin(ht), np.sin(hy) * np.cos(ht)])
            if not active:
                centre, quat = np.array([-50.0 - 5 * k, 30.0, -2.0]), np.array([1.0, 0, 0, 0])
            self.ents[k].set_pos(centre)
            self.ents[k].set_quat(quat)
            out.append(top if active else 0.0)
        return out


def p3(args):
    gs = init()
    rows = []
    terrains = {"windrow_0.8m": windrow, "pile_20deg": pile_edge}
    for name in args.machines.split(","):
        d = machine(name)
        for tname, hfun in terrains.items():
            scene = new_scene(gs)
            n = args.n_rollers
            cr = Crawler(gs, scene, d, n, args.shape, tag="p3")
            plates = Plates(gs, scene, d, hfun, threshold=args.plate_threshold)
            scene.build()
            cr.post_build()
            solver = scene.sim.rigid_solver
            rec = Recorder(cr.ent)
            v_cmd, t, step_s, steps = 0.8, 0.0, 0.0, 0
            x_goal = 4.0 + (3.0 if tname.startswith("windrow") else 4.2) + d["L"] + 2.0
            fmax, sink_max, last_prog, stuck_t, ztop_prev, plate_jump = 0.0, 0.0, (0.0, 0.0), None, None, 0.0
            static_share = d["mass"] * G / (2 * n)
            done_t = None
            while t < args.t_max:
                tops = plates.update(cr.ent, solver)
                if ztop_prev is not None:
                    plate_jump = max(plate_jump, max(abs(x - y) for x, y in zip(tops, ztop_prev)))
                ztop_prev = tops
                cr.command(v_cmd if t > 0.5 else 0.0, 0.0)
                s = time.perf_counter()
                scene.step()
                step_s += time.perf_counter() - s
                steps += 1
                t += DT
                rec.sample(t)
                fc = a(cr.ent.get_links_net_contact_force())[cr.links]
                fmax = max(fmax, float(np.linalg.norm(fc, axis=1).max()))
                # sinkage: terrain height under each roller minus the roller bottom
                rp = a(solver.get_links_pos([cr.ent.link_start + i for i in cr.links]))
                hh = hfun(rp[:, 0], rp[:, 1])
                sink_max = max(sink_max, float(np.max(hh - (rp[:, 2] - d["r"]))))
                x = float(a(cr.ent.get_pos())[0])
                if t - last_prog[0] >= 3.0:
                    if x - last_prog[1] < 0.2 and t > 1.0:
                        stuck_t = t
                        break
                    last_prog = (t, x)
                if x > x_goal:
                    done_t = t
                    break
            R = rec.arr()
            st = kin_stats(R, 1.0, t)
            tt, xs, ys, zs, yaws, pitches = R.T
            pr = np.gradient(np.unwrap(pitches), tt)
            azs = np.gradient(np.gradient(zs, tt), tt)
            k_az = int(np.argmax(np.abs(azs) * (tt > 1.0)))
            row = {"machine": name, "terrain": tname, "rollers": f"{n}{args.shape[0]}",
                   "reached": int(done_t is not None), "t_reach": done_t or -1.0,
                   "stuck_at_t": stuck_t or -1.0, "x_end": float(xs[-1]),
                   "lateral_drift": float(ys[-1]), "yaw_drift_deg": float(np.degrees(yaws[-1])),
                   "max_pitch_deg": float(np.degrees(np.abs(pitches).max())),
                   "max_pitch_rate": float(np.abs(pr).max()),
                   "az_rms": st["az_rms"], "az_max": st["az_max"],
                   "az_max_at_x": float(xs[k_az]), "h_under_base_at_az_max": float(hfun(
                       np.array([xs[k_az]]), np.array([ys[k_az]]))[0]),
                   "plate_threshold_m": args.plate_threshold,
                   "roller_fmax_over_static": fmax / static_share,
                   "max_sinkage_m": sink_max, "max_plate_top_jump_m": float(plate_jump),
                   "v_mean": float((xs[-1] - xs[50]) / max(tt[-1] - tt[50], 1e-6)),
                   "finite": int(np.all(np.isfinite(R))), "ms_per_step": 1000 * step_s / steps}
            rows.append(rnd(row))
            print(rows[-1], flush=True)
    save(args.tag or "p3", rows)


# ---------------------------------------------------------------------------- P4
def inertia_report(name: str) -> list[dict]:
    from coaria.robots.cad_models import cad_model
    m = cad_model(name)
    root = ET.parse(m.source).getroot()
    out = []
    for lk in root.findall("link"):
        e = lk.find("inertial")
        if e is None:
            out.append({"model": name, "link": lk.get("name"), "mass": 0.0, "status": "no_inertial"})
            continue
        mass = float(e.find("mass").get("value"))
        ii = e.find("inertia")
        g = {k: float(ii.get(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        I = np.array([[g["ixx"], g["ixy"], g["ixz"]], [g["ixy"], g["iyy"], g["iyz"]],
                      [g["ixz"], g["iyz"], g["izz"]]])
        ev = np.sort(np.linalg.eigvalsh(I))
        pd = bool(ev[0] > 0)
        tri = bool(ev[2] <= ev[0] + ev[1] + 1e-9 * max(ev[2], 1e-12))
        # ratio: how far the triangle inequality is from failing (< 1: violated)
        tri_ratio = float((ev[0] + ev[1]) / ev[2]) if ev[2] > 0 else float("nan")
        st = "ok" if (pd and tri and mass > 0) else ("not_pd" if not pd else
                                                     ("triangle" if not tri else "zero_mass"))
        out.append({"model": name, "link": lk.get("name"), "mass": mass, "eig_min": ev[0],
                    "eig_max": ev[2], "tri_ratio": tri_ratio, "status": st})
    return out


def p4(args):
    rows = []
    names = ("cad_backhoe", "cad_dozer", "cad_truck", "cad_wl")
    for n in names:
        rows += [rnd(r) for r in inertia_report(n)]
    for r in rows:
        if r["status"] != "ok":
            print("inertia:", r, flush=True)
    save("p4_inertia", rows)
    if args.no_genesis:
        return
    gs = init()
    from coaria.robots.cad_models import cad_model, write_urdf
    load = []
    for n in names:
        m = cad_model(n)
        path = write_urdf(m, OUT / "cad")
        from coaria.robots.cad_models import merged_mesh
        z_spawn = 0.3 - float(merged_mesh(m).bounds[0][2])  # lowest point 0.3 m above ground
        WARN.msgs.clear()
        scene = new_scene(gs)
        t_b = time.perf_counter()
        ent = scene.add_entity(gs.morphs.URDF(file=str(path), pos=(0.0, 0.0, z_spawn)),
                               material=gs.materials.Rigid(friction=FRICTION))
        scene.build()
        build_s = time.perf_counter() - t_b
        warns_build = list(WARN.msgs)
        bd = set(ent.base_joint.dofs_idx_local)
        dofs = [i for i in range(ent.n_dofs) if i not in bd]
        fr = a(ent.get_dofs_force_range(dofs)[1])  # (lower, upper) -> upper
        # passive (no control): every actuated dof in FORCE mode with zero force (default)
        z0 = float(a(ent.get_pos())[2])
        vmax, finite = 0.0, True
        jn = {}
        for j in ent.joints:
            for i in j.dofs_idx_local:
                jn[i] = j.name
        q0 = a(ent.get_dofs_position(dofs))
        for _ in range(200):
            scene.step()
            v = a(ent.get_dofs_velocity())
            finite &= bool(np.all(np.isfinite(v)))
            vmax = max(vmax, float(np.abs(v).max()) if finite else float("inf"))
        q1 = a(ent.get_dofs_position(dofs))
        dq = np.abs(q1 - q0)
        worst = int(np.argmax(dq))
        load.append(rnd({
            "model": n, "mass_genesis": float(ent.get_mass()), "n_links": ent.n_links,
            "n_geoms": ent.n_geoms, "n_dofs": ent.n_dofs, "build_s": build_s,
            "force_upper_min": float(fr.min()) if len(fr) else -1.0,
            "force_upper_max": float(fr.max()) if len(fr) else -1.0,
            "z_spawn": z_spawn, "z_start": z0, "z_after_2s": float(a(ent.get_pos())[2]), "max_dof_vel": vmax,
            "finite": int(finite), "max_joint_drift_rad": float(dq.max()),
            "max_drift_joint": jn.get(dofs[worst], "?"),
            "warnings_build": len(warns_build), "warnings_total": len(WARN.msgs),
            "warning_samples": " | ".join(dict.fromkeys(warns_build + WARN.msgs))[:600]}))
        print(load[-1], flush=True)
    save("p4_load", load)


# ---------------------------------------------------------------------------- P5
def p5(args):
    gs = init()
    from coaria.robots.cad_models import cad_model, write_urdf
    path = write_urdf(cad_model("cad_backhoe"), OUT / "cad")
    scene = new_scene(gs)
    ent = scene.add_entity(gs.morphs.URDF(file=str(path), fixed=True),
                           material=gs.materials.Rigid(friction=FRICTION))
    scene.build()
    act = ["swing_joint", "boom_joint", "arm_joint", "bucket_joint"]
    ad = [ent.get_joint(j).dofs_idx_local[0] for j in act]
    passive = [i for j in ent.joints if j.name not in act for i in j.dofs_idx_local]
    lo = a(ent.get_dofs_limit(ad)[0]) if hasattr(ent, "get_dofs_limit") else None
    hi = a(ent.get_dofs_limit(ad)[1]) if hasattr(ent, "get_dofs_limit") else None
    bucket = ent.get_link("bucket_link")
    swing = ent.get_link("swing_link")
    # full reach: pose (boom, arm, bucket) on a grid within the limits maximising the
    # horizontal distance of the bucket link from the swing axis
    best = None
    for b in np.linspace(lo[1], hi[1], 7):
        for am in np.linspace(lo[2], hi[2], 7):
            ent.set_dofs_position(np.array([0.0, b, am, 0.0]), ad)
            pb, ps = a(bucket.get_pos()), a(swing.get_pos())
            reach = float(np.hypot(*(pb - ps)[:2]))
            if best is None or reach > best[0]:
                best = (reach, b, am, float(pb[2]))
    reach, qb, qa, _zb = best
    q_reach = np.array([0.0, qb, qa, 0.0])
    ent.set_dofs_position(q_reach, ad)
    Mm = a(ent.get_mass_mat())
    Mii = np.array([Mm[i, i] for i in ad])
    wn, zeta = args.wn, 1.0
    kp, kv = Mii * wn ** 2, 2 * zeta * Mii * wn
    fr_default = a(ent.get_dofs_force_range(ad)[1])
    ent.set_dofs_kp(kp, ad)
    ent.set_dofs_kv(kv, ad)
    if passive:
        ent.set_dofs_damping(np.full(len(passive), args.passive_damping), passive)
    rows = []
    print({"reach_m": reach, "q_reach": q_reach.tolist(), "Mii": Mii.tolist(),
           "kp": kp.tolist(), "kv": kv.tolist(), "force_range_default": fr_default.tolist()},
          flush=True)

    def run(label, dur, target_fn, frange):
        ent.set_dofs_force_range(-frange, frange, ad)
        errs, taus, pq = [], [], []
        t = 0.0
        step_s = 0.0
        for _ in range(round(dur / DT)):
            tgt = target_fn(t)
            ent.control_dofs_position(tgt, ad)
            s = time.perf_counter()
            scene.step()
            step_s += time.perf_counter() - s
            t += DT
            errs.append(a(ent.get_dofs_position(ad)) - target_fn(t))
            taus.append(a(ent.get_dofs_control_force(ad)))
            if passive:
                pq.append(a(ent.get_dofs_position(passive)))
        E, T_ = np.array(errs), np.array(taus)
        tail = E[-50:]
        row = {"case": label, "force_range": "default_urdf" if np.allclose(frange, fr_default)
               else f"{frange.max():.3g}", "finite": int(np.all(np.isfinite(E))),
               "ms_per_step": 1000 * step_s / len(E)}
        for k, j in enumerate(act):
            jj = j.replace("_joint", "")
            row[f"{jj}_err_max_deg"] = float(np.degrees(np.abs(E[:, k]).max()))
            row[f"{jj}_err_ss_deg"] = float(np.degrees(np.abs(tail[:, k]).mean()))
            row[f"{jj}_tau_max"] = float(np.abs(T_[:, k]).max())
            row[f"{jj}_tau_ss"] = float(np.abs(T_[-50:, k]).mean())
        if pq:
            P = np.array(pq)
            row["passive_range_max_deg"] = float(np.degrees(np.ptp(P, axis=0).max()))
        rows.append(rnd(row))
        print(rows[-1], flush=True)

    big = np.full(4, 1e7)
    # 1. default URDF effort (1000) at full reach
    ent.set_dofs_position(q_reach, ad, zero_velocity=True)
    run("hold_full_reach", 3.0, lambda t: q_reach, fr_default)
    # 2. unlimited: hold, then swing 0 -> 90 deg at 0.7 rad/s, then boom up at 0.4 rad/s
    ent.set_dofs_position(q_reach, ad, zero_velocity=True)
    run("hold_full_reach", 3.0, lambda t: q_reach, big)

    def swing_t(t):
        q = q_reach.copy()
        q[0] = min(0.7 * t, np.pi / 2)
        return q
    run("swing_90deg_0.7rads_full_reach", 4.5, swing_t, big)
    qs = swing_t(10.0)

    def boom_t(t):
        q = qs.copy()
        q[1] = min(qb + 0.4 * t, hi[1])
        return q
    run("boom_up_0.4rads", 4.0, boom_t, big)
    # 3. a force range sized from the measured holding torques (x1.5)
    need = np.array([max(rows[1][f"{j.replace('_joint', '')}_tau_max"],
                         rows[2][f"{j.replace('_joint', '')}_tau_max"]) for j in act])
    sized = np.maximum(1.5 * need, 1e3)
    ent.set_dofs_position(q_reach, ad, zero_velocity=True)
    run("swing_90deg_sized_1.5x", 4.5, swing_t, sized)
    rows[-1]["sized_range"] = " ".join(f"{v:.3g}" for v in sized)
    for r in rows:
        r.update({"reach_m": round(reach, 3), "wn": wn, "kp": " ".join(f"{v:.3g}" for v in kp),
                  "kv": " ".join(f"{v:.3g}" for v in kv)})
    save("p5", rows)


# ---------------------------------------------------------------------------- P6
def p6(args):
    """Dozer crawler at 0.8 m/s; a force against the travel at the blade point (world -x,
    applied each step on the chassis at the blade position) ramps from 0 to 1.5 W over
    `ramp` s. Stall: forward speed < 0.05 m/s. Slip: mean roller rim speed minus travel."""
    gs = init()
    d = machine("dozer")
    rows, series = [], []
    for drawbar in [float(v) for v in args.drawbar.split(",")]:
        scene = new_scene(gs)
        cr = Crawler(gs, scene, d, args.n_rollers, args.shape, tag="p6")
        scene.build()
        cr.post_build(drawbar=drawbar)
        W = d["mass"] * G
        chassis = cr.ent.base_link.idx_local
        t, v_cmd, stall_F, prev_x = 0.0, 0.8, None, None
        step_s = 0.0
        while t < 2.0 + args.ramp:
            F = 0.0 if t < 2.0 else 1.5 * W * min((t - 2.0) / args.ramp, 1.0)
            p, q = a(cr.ent.get_pos()), a(cr.ent.get_quat())
            yaw = yaw_of(q)
            fwd = np.array([np.cos(yaw), np.sin(yaw), 0.0])
            bp = p + np.array([d["blade"][0] * fwd[0], d["blade"][0] * fwd[1], d["blade"][2]])
            if F > 0:
                cr.ent.apply_links_external_wrench(force=(-F * fwd)[None], pos=bp[None],
                                                   links_idx_local=[chassis])
            cr.command(v_cmd, 0.0)
            s = time.perf_counter()
            scene.step()
            step_s += time.perf_counter() - s
            t += DT
            x = float(a(cr.ent.get_pos()) @ fwd)
            v = 0.0 if prev_x is None else (x - prev_x) / DT
            prev_x = x
            w = a(cr.ent.get_dofs_velocity(cr.dofs))
            tau = a(cr.ent.get_dofs_control_force(cr.dofs))
            pitch = pitch_of(a(cr.ent.get_quat()))
            series.append((drawbar, t, F / W, v, float(w.mean() * d["r"]),
                           float(np.abs(tau).mean() / cr.tau), np.degrees(pitch)))
            if stall_F is None and t > 2.5 and v < 0.05:
                stall_F = F / W
        S = np.array([r for r in series if r[0] == drawbar])
        _, _tt, f, v, rim, sat, pit = S.T
        vs = np.convolve(v, np.ones(10) / 10, mode="same")
        def at(frac, f=f, vs=vs, rim=rim, sat=sat):
            k = np.argmin(np.abs(f - frac))
            return float(vs[k]), float(rim[k] - vs[k]), float(sat[k])
        row = {"drawbar_limit_W": drawbar, "friction": FRICTION, "rollers": f"{args.n_rollers}{args.shape[0]}",
               "stall_at_F_over_W": stall_F if stall_F is not None else -1.0,
               "ms_per_step": 1000 * step_s / len(S), "max_pitch_deg": float(np.abs(pit).max()),
               "finite": int(np.all(np.isfinite(S)))}
        for frac in (0.0, 0.3, 0.5, 0.7, 0.9, 1.2, 1.5):
            vv, slip, s_ = at(frac)
            row[f"v@{frac}W"] = vv
            row[f"slip@{frac}W"] = slip
            row[f"torque_sat@{frac}W"] = s_
        rows.append(rnd(row))
        print(rows[-1], flush=True)
    save("p6", rows)
    path = BENCH / "crawler_probe_p6_series.csv"
    with path.open("w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["drawbar_limit_W", "t", "F_over_W", "v", "rim_speed", "torque_sat", "pitch_deg"])
        for r in series[::5]:
            w.writerow([f"{x:.4g}" for x in r])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("probe", choices=["p1", "p2", "p3", "p4", "p5", "p6", "p7"])
    ap.add_argument("--machines", default="backhoe,dozer")
    ap.add_argument("--shapes", default="cylinder,sphere")
    ap.add_argument("--n", default="3,5,7")
    ap.add_argument("--n-rollers", type=int, default=5)
    ap.add_argument("--shape", default="cylinder")
    ap.add_argument("--t-max", type=float, default=25.0)
    ap.add_argument("--wn", type=float, default=20.0)
    ap.add_argument("--passive-damping", type=float, default=200.0)
    ap.add_argument("--drawbar", default="1.0,0.7")
    ap.add_argument("--ramp", type=float, default=12.0)
    ap.add_argument("--plate-threshold", type=float, default=0.03)
    ap.add_argument("--grounds", default="plane,hf:1.5,hf:0.5,hf:0.25,hf:1.5:0.75")
    ap.add_argument("--dump", action="store_true")
    ap.add_argument("--tag", default="")
    ap.add_argument("--no-genesis", action="store_true")
    args = ap.parse_args()
    globals()[args.probe](args)


if __name__ == "__main__":
    sys.exit(main())
