"""Checks of a custom machine package (kind "custom") for `coaria.machines.check`.

- `custom_report`: the locomotion, and per driven joint its drive mode, speed and effort against
  the static holding torque (gravity of the lumped links, empty and with a full bucket) over a
  grid of joint poses; the tool capacity (T0, free) at the zero pose and at each joint's limits
  (a side-dump bucket loses it when it tilts sideways, `[tool] side_pour`).
- `custom_figure`: side views (zero pose, a raised pose), a front view (joints that turn about
  the forward axis at 80 % of their upper limit) and the tool section.
- `run_custom`: `--run S`: a joint-level step procedure through `SiteJointBackend` (kinematic,
  or dynamic on the Genesis CPU scene when a joint is in torque mode): hold with no command,
  then each joint in turn (position: a target, velocity: a rate, torque: a torque, then the
  command expires and the joint must hold), then the drive in reverse (away from the [demo]
  piles; articulated: also a turn at a fixed articulation angle). It prints what was commanded and
  what was measured (joint encoders of the feedback, no ground truth in the commands).

The numbers are what a developer compares against their own machine; they are not pass / fail
limits of COARIA except where a line says "WRONG".
"""
from __future__ import annotations

import itertools
import math
from pathlib import Path

import numpy as np

FULL_DENSITY = 1800.0  # kg/m3: bulk density of the "full bucket" load in the torque table
GRID = 5  # joint values per joint in the holding-torque grid


def _driven(spec) -> tuple[list[str], list[str]]:
    roles = list(spec.joints)
    return roles, [spec.joints[r] for r in roles]


def holding_table(spec, density: float = FULL_DENSITY) -> dict:
    """role -> (max |holding torque| empty, with a full bucket) over a grid of joint values
    (each driven joint at GRID values over its range, at most 5 ** 5 poses), base level. The
    full bucket: its struck capacity x density at the outline's centroid."""
    from coaria.backends.site_physical import holding_torques, lump_groups, parse_inertials
    kin = spec.kinematics()
    roles, driven = _driven(spec)
    _, props = lump_groups(kin, parse_inertials(spec.urdf_text()), driven)
    g = spec.tool.geometry if spec.tool is not None else None
    m_full = g.struck_capacity * density if g is not None else 0.0
    c = np.asarray(g.profile_xz, float).mean(0) if g is not None else np.zeros(2)
    axes = []
    for jn in driven:
        lo, hi = kin.limits(jn)
        lo, hi = (max(lo, -math.pi), min(hi, math.pi))
        axes.append(np.linspace(lo, hi, GRID))
    worst_e, worst_f = np.zeros(len(driven)), np.zeros(len(driven))
    combos = itertools.islice(itertools.product(*axes), GRID ** 5)
    for vals in combos:
        q = dict(zip(driven, (float(v) for v in vals), strict=True))
        tau = holding_torques(kin, driven, q, np.eye(4), props)
        worst_e = np.maximum(worst_e, np.abs(tau))
        if g is not None:
            T = kin.link_transform(spec.tool.link, q)
            x = T[:3, :3] @ np.array([c[0], 0.0, c[1]]) + T[:3, 3]
            tau_f = holding_torques(kin, driven, q, np.eye(4), props,
                                    [(spec.tool.link, x, np.array([0, 0, -9.81 * m_full]))])
            worst_f = np.maximum(worst_f, np.abs(tau_f))
    return {r: (float(worst_e[i]), float(worst_f[i])) for i, r in enumerate(roles)}


def tool_capacity(spec, q: dict) -> float:
    """Free T0 capacity (m3) of the tool at joint values q, base level (the payload the bucket
    holds in that attitude, `HeightfieldTerrain.bucket_capacity(confined=False)`)."""
    from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain
    T = spec.kinematics().link_transform(spec.tool.link, q)
    t = HeightfieldTerrain(4.0, 4.0, 0.5, (-2.0, -2.0), MATERIALS["crushed_stone"])
    return float(t.bucket_capacity(spec.tool.geometry, BucketPose(T[:3, 3], T[:3, :3],
                                                                np.zeros(3)), confined=False))


def custom_report(spec, pkg) -> tuple[list[str], bool]:
    from coaria.backends.site_physical import parse_inertials
    kin = spec.kinematics()
    lo_ = pkg.locomotion
    rows = [f"  locomotion {lo_['type']}: " + ", ".join(
        f"{k} {v}" for k, v in lo_.items() if k != "type")]
    if lo_["type"] == "articulated":
        rows.append(f"    base = the URDF root on the ground at the hinge; yaw rate of the base "
                    f"= v sin(steer) / ({lo_['front_length']} cos(steer) + "
                    f"{lo_['rear_length']}); the dynamic model stands two rollers per side in for "
                    f"the wheels (x = +-{lo_['front_length']:.2f} m)")
    mass = sum(m for m, _, _ in parse_inertials(spec.urdf_text()).values())
    rows.append(f"  mass from the URDF inertials: {mass:.0f} kg")
    tab = holding_table(spec)
    rows.append(f"  per joint: mode, speed, effort, and the largest static holding torque over a "
                f"{GRID}-value grid of every joint (empty / full bucket at "
                f"{FULL_DENSITY:.0f} kg/m3):")
    ok = True
    for role, jn in spec.joints.items():
        d = pkg.drive[role]
        j = kin.joints[jn]
        u = "N" if j.type == "prismatic" else "N m"
        e, f = tab[role]
        need = 1.5 * f
        verdict = ("OK" if d["effort"] >= need else
                   f"LOW: below 1.5 x the full-bucket holding torque ({need:.0f} {u})")
        if d["mode"] == "torque":
            verdict += ("; your controller must send at least the holding torque to keep the "
                        "joint still (no feed-forward in torque mode)")
        rows.append(f"    {role:<10} {d['mode']:<8} speed {spec.joint_speed[role]:.2f}  effort "
                    f"{d['effort']:.0f} {u}  hold empty {e:.0f} / full {f:.0f} {u}  {verdict}")
        if j.type == "prismatic":
            rows.append("      (prismatic: kinematic model only for now)")
    if spec.tool is not None:
        g = spec.tool.geometry
        q0 = {jn: 0.0 for jn in spec.joints.values()}
        T = kin.link_transform(spec.tool.link, q0)
        e = T[:3, :3] @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]]) + T[:3, 3]
        rows.append(f"  tool {spec.tool.link}: struck capacity {g.struck_capacity:.3f} m3, edge "
                    f"at x {e[0]:.2f} z {e[2]:+.2f} m at the zero pose, side_pour "
                    f"{'yes' if g.side_pour else 'no'}")
        rows.append(f"    free capacity (T0) at the zero pose {tool_capacity(spec, q0):.3f} m3; "
                    "each joint at its limits (others 0):")
        for role, jn in spec.joints.items():
            lo, hi = kin.limits(jn)
            vals = [v for v in (lo, hi) if math.isfinite(v)]
            caps = ", ".join(f"{v:+.2f}: {tool_capacity(spec, {**q0, jn: v}):.3f}" for v in vals)
            rows.append(f"      {role:<10} {caps} m3")
    return rows, ok


# ------------------------------------------------------------------------------ figure
def _front_view(ax, spec, q: dict, title: str) -> None:
    """Front view (seen from +x: the machine's left, +y, on the right of the picture)."""
    from matplotlib.collections import PolyCollection

    from coaria.robots.cad_models import cad_model, merged_mesh
    mesh = merged_mesh(cad_model(spec.cad), q)
    v, f = np.asarray(mesh.vertices), np.asarray(mesh.faces)
    col = np.asarray(mesh.visual.vertex_colors)[f[:, 0], :3] / 255.0
    order = np.argsort(v[f].mean(axis=1)[:, 0])  # rear (small x) first: seen from the front
    ax.add_collection(PolyCollection(v[f][order][:, :, [1, 2]], facecolors=col[order],
                                     edgecolors=col[order], linewidths=0.2))
    kin = spec.kinematics()
    for role, jn in spec.joints.items():
        T = kin.link_transform(kin.joints[jn].child, q)
        ax.plot(T[1, 3], T[2, 3], "o", color="crimson", ms=4)
        ax.annotate(role, (T[1, 3], T[2, 3]), textcoords="offset points", xytext=(4, 4),
                    fontsize=8, color="crimson")
    ax.axhline(0.0, color="0.6", lw=0.8)
    ax.set_aspect("equal")
    ax.autoscale_view()
    ax.set_title(title, fontsize=10)
    ax.set_xlabel("y left [m] (seen from the front)")
    ax.set_ylabel("z up [m]")


def figure_poses(spec) -> tuple[dict, dict]:
    """(raised pose for the side view: joints turning about the lateral axis at 50 % of their
    upper limit; tilt for the front view, drawn in the raised pose: joints turning about the
    forward axis at 80 %), as role -> value."""
    kin = spec.kinematics()
    side, front = {}, {}
    for role, jn in spec.joints.items():
        j = kin.joints[jn]
        a = np.abs(np.asarray(j.axis, float) / np.linalg.norm(j.axis))
        hi = kin.limits(jn)[1]
        hi = hi if math.isfinite(hi) else 0.5
        if a[1] > 0.9:
            side[role] = round(0.5 * hi, 3)
        elif a[0] > 0.9:
            front[role] = round(0.8 * hi, 3)
    return side, front


def custom_figure(spec, out: Path, init: dict | None = None) -> Path:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from coaria.machines.check import _side_view, _tool_view
    side, front = figure_poses(spec)
    if init:
        side = {**side, **init}
    q0 = {jn: 0.0 for jn in spec.joints.values()}
    qs = {**q0, **{spec.joints[r]: v for r, v in side.items()}}
    qf = {**qs, **{spec.joints[r]: v for r, v in front.items()}}  # tilted in the raised pose
    fig, axs = plt.subplots(2, 2, figsize=(14, 9.5))
    _side_view(axs[0, 0], spec, q0, f"{spec.name}: zero pose (seen from the right, -y)")
    _side_view(axs[0, 1], spec, qs, f"raised pose {side}")
    _front_view(axs[1, 0], spec, qf, f"front view, raised pose and {front or '(no joint about x)'}")
    if spec.tool is not None:
        _tool_view(axs[1, 1], spec)
    else:
        axs[1, 1].axis("off")
    fig.tight_layout()
    out.mkdir(parents=True, exist_ok=True)
    p = out / "check.png"
    fig.savefig(p, dpi=100)
    plt.close(fig)
    return p


# ------------------------------------------------------------------------------ --run
class _Driver:
    """Sends joint-level commands at 20 Hz through a SiteJointBackend (expiry 0.2 s)."""

    def __init__(self, be, budget_s: float) -> None:
        self.be, self.S = be, be.schema
        self.seq = 0
        self.obs = be.observe()
        self.t_end = budget_s
        self.ticks = be.sim.cfg.physics_hz // 20

    @property
    def t(self) -> float:
        return self.obs.machine.stamp.ns * 1e-9

    def out(self, name: str) -> float:
        fb = self.obs.machine
        return float(fb.values[self.S.output_index(name)])

    def run(self, seconds: float, values: dict | None) -> bool:
        """`values` (input name -> value, the rest neutral) for `seconds`; None: no command
        (the last one expires, the fallback / hold applies). False when out of time."""
        for _ in range(max(1, round(seconds * 20))):
            if self.t >= self.t_end:
                return False
            if values is not None:
                st = self.obs.machine.stamp
                self.seq += 1
                self.be.send_command(self.S.command(st, st.ns + 200_000_000, self.seq,
                                                    **values))
            self.obs = self.be.step(self.ticks)
        return True


def run_custom(name: str, seconds: float, motion: str) -> dict:
    """The joint-level step procedure of a custom machine (see the module doc). Returns the
    rows printed and the dynamic summary (None when kinematic)."""
    import time

    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_joint import SiteJointBackend
    from coaria.backends.site_scenarios import build_scenario
    cfg, _ = build_scenario(name, device="cpu", motion=motion)
    sim = SiteSimulator(cfg)
    be = SiteJointBackend(sim)
    t0 = time.perf_counter()
    be.connect()
    d = _Driver(be, seconds)
    spec, kin = sim.spec, sim.kin
    modes = sim.joint_modes()
    rows = []
    q_start = {jn: d.out(f"{jn}_position") for jn in spec.joints.values()}
    d.run(1.0, None)
    drift = max(abs(d.out(f"{jn}_position") - q_start[jn]) for jn in spec.joints.values())
    rows.append(f"  no command, 1.0 s: largest joint drift {drift:.4f} rad (held)")
    for role, jn in spec.joints.items():
        mode = modes[role]
        lo, hi = kin.limits(jn)
        q0 = d.out(f"{jn}_position")
        if mode == "position":
            goal = float(np.clip(q0 + 0.5 * (hi - q0), lo, hi))
            t_need = abs(goal - q0) / spec.joint_speed[role]
            ok = d.run(t_need + 1.5, {jn: goal})
            q1 = d.out(f"{jn}_position")
            rows.append(f"  {role:<10} position target {goal:+.3f} rad from {q0:+.3f} "
                        f"(speed {spec.joint_speed[role]} rad/s, {t_need + 1.5:.1f} s): reached "
                        f"{q1:+.3f}, error {q1 - goal:+.4f} rad")
            ok = ok and d.run(t_need + 1.5, {jn: float(np.clip(q0, lo, hi))})
        elif mode == "velocity":
            rate = 0.5 * spec.joint_speed[role] * (1 if hi - q0 > q0 - lo else -1)
            ok = d.run(1.0, {jn: rate})
            q1 = d.out(f"{jn}_position")
            rows.append(f"  {role:<10} velocity {rate:+.3f} rad/s for 1.0 s: moved {q1 - q0:+.4f}"
                        f" rad (expected {rate:+.3f} less the start-up)")
            ok = ok and d.run(1.0, {jn: -rate})
        else:
            effort = float(spec.extra["drive"][role]["effort"])
            tau = 0.1 * effort * (1 if hi - q0 > q0 - lo else -1)
            ok = d.run(0.5, {jn: tau})
            q1 = d.out(f"{jn}_position")
            d.run(1.0, None)  # the command expires within 0.2 s: the hold begins there
            qa = d.out(f"{jn}_position")
            d.run(0.5, None)
            qb = d.out(f"{jn}_position")
            rows.append(f"  {role:<10} torque {tau:+.0f} N m for 0.5 s: moved {q1 - q0:+.4f} rad;"
                        f" expired, held: after 1.0 s at {qa:+.4f} rad, then {qb - qa:+.4f} rad "
                        "in the next 0.5 s")
            ok = ok and d.run(0.5, {jn: -0.5 * tau})
            d.run(1.5, None)
        if not ok:
            rows.append("  (out of time: give a longer --run)")
            break
    lay = be.layout
    if lay.steering != "none" and d.t < d.t_end:
        x0, y0, yaw0 = sim.x, sim.y, sim.yaw
        w = -0.3 * lay.limit  # in reverse: away from the [demo] piles ahead
        drives = {n: w for n in lay.names}
        d.run(2.0, drives)
        dist = math.hypot(sim.x - x0, sim.y - y0)
        rows.append(f"  drive {lay.names} {w:+.2f} rad/s (reverse) for 2.0 s: travelled "
                    f"{dist:.2f} m (no slip: {abs(2.0 * w * lay.radius):.2f} m less the ramp), yaw "
                    f"{math.degrees(sim.yaw - yaw0):+.2f} deg")
        if lay.steering == "articulated" and d.t < d.t_end:
            from coaria.backends.site_joint import articulated_yaw_rate
            steer = lay.steer_joint
            pos = modes_of(spec, steer, modes) == "position"
            d.run(1.5, {**drives, steer: 0.3 if pos else 0.2})  # turn the front frame
            yaw0 = sim.yaw
            d.run(2.0, {**drives, steer: 0.3 if pos else 0.0})  # hold the angle, drive on
            g = d.out(f"{steer}_position")
            wr = (sim.yaw - yaw0) / 2.0
            exp = articulated_yaw_rate(lay, w * lay.radius, g)
            rows.append(f"  articulated turn at steer {g:+.3f} rad: yaw rate {wr:+.3f} rad/s "
                        f"(kinematics {exp:+.3f})")
    summary = sim.dynamic_summary()
    if summary is not None:
        rows.append(f"  dynamic: torque max {summary['joint_torque_max_Nm']} N m, saturated "
                    f"ticks {summary['joint_saturated_ticks']}, torque commands clamped "
                    f"{summary.get('torque_clamped_ticks')}, hold ticks "
                    f"{summary.get('hold_ticks')}, roll max {summary['roll_max_deg']} deg, "
                    f"pitch max {summary['pitch_max_deg']} deg")
    be.disconnect()
    return {"rows": rows, "summary": summary, "sim_s": d.t,
            "wall_s": time.perf_counter() - t0}


def modes_of(spec, joint: str, modes: dict) -> str:
    """Drive mode of a URDF joint name (modes by role)."""
    for role, jn in spec.joints.items():
        if jn == joint:
            return modes[role]
    return "velocity"


__all__ = ["custom_figure", "custom_report", "figure_poses", "holding_table", "run_custom",
           "tool_capacity"]
