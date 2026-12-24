"""Figures for docs/ext_topics_bridge.md (ROS-free, CPU only, no Genesis, no Docker).

Run from the repository root:

    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/ext_topics.py            # all figures
    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/ext_topics.py fig_ttl    # one figure

Writes PNG files to docs/images/ext_topics/:

- topics.png               (fig_topics)   schematic topic graph, graphviz `dot` (模式図)
- joint_mapping.png        (fig_joint_map) external <-> COARIA joint ranges from mapping.py
- articulation_geometry.png (fig_steering) cad_wl articulated geometry and R(gamma)
- command_ttl.png          (fig_ttl)      CommandBook TTL with the kinematic excavator adapter
- odom_gamma_dot.png       (fig_odom)     odometry with / without the articulation-rate term

Behaviour plots use the real COARIA code (coaria.adapters.ros2.ext_topics.mapping / machines, the
Mock wheel loader backend, PurePursuit). Labels are English (no CJK font on the host); the
Japanese captions are in docs/ext_topics_bridge.md. Only public models are used (cad_backhoe, cad_wl).
"""
from __future__ import annotations

import csv
import math
import subprocess
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs" / "images" / "ext_topics"
DPI = 110

# reference categorical palette (fixed order) + text inks
BLUE, ORANGE, AQUA, YELLOW, MAGENTA, GREEN, VIOLET, RED = (
    "#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647")
INK, INK2, GRID = "#191919", "#666666", "#e3e3e3"

plt.rcParams.update({
    "font.size": 14, "axes.titlesize": 15, "axes.labelsize": 14, "legend.fontsize": 12,
    "xtick.labelsize": 12, "ytick.labelsize": 12, "axes.edgecolor": INK2,
    "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True,
    "grid.color": GRID, "grid.linewidth": 0.8, "axes.spines.top": False,
    "axes.spines.right": False, "lines.linewidth": 2.0, "savefig.facecolor": "white",
})


def _save(fig, name: str) -> Path:
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / name
    fig.savefig(p, dpi=DPI, bbox_inches="tight", pil_kwargs={"optimize": True})
    plt.close(fig)
    print(f"wrote {p.relative_to(ROOT)} ({p.stat().st_size / 1024:.0f} KB)")
    return p


# ---------------------------------------------------------------------------- D1 topics
def fig_topics() -> Path:
    """Schematic (模式図) of the external topics around the bridge. Names and QoS follow
    docs/ext_topics_bridge.md §2 and bridge.py; nothing is measured."""
    dot = r'''
digraph G {
  rankdir=TB; nodesep=0.5; ranksep=0.9; pad=0.2; dpi=@DPI@;
  node [shape=box, style="rounded,filled", fontname="DejaVu Sans", fontsize=20,
        color="#666666", fillcolor="#f4f4f4", margin="0.25,0.12"];
  edge [fontname="DejaVu Sans", fontsize=18, color="#666666", penwidth=1.6];

  samples [label="ext_topics samples\n(path_follower, front_controller,\ndig_and_drive)",
           fillcolor="#e3f0fd", color="#257de0"];
  bridge  [label="external topic bridge\nstamp + seq + TTL 0.3 s\n(CommandBook)",
           fillcolor="#fde8dc", color="#f47230"];
  site    [label="SiteSimulator\ncad_backhoe\n(kinematic)"];
  tracker [label="TargetTracker\n20 Hz"];
  wl      [label="Genesis cad_wl\n(machine mode)"];

  samples -> bridge [label="front_cmd\ncmd_vel\ntrack_cmd\nemg_stop_cmd\n[RELIABLE,\nKEEP_LAST 10]"];
  bridge -> site    [label="excavator"];
  bridge -> tracker [label="wheel loader"];
  tracker -> wl     [label="MachineCommand"];
  samples -> bridge [label="joint_states, odom_pose,\nglobal_pose (GNSS = truth)\n[RELIABLE, 50 Hz]\n/clock [100 Hz]\next_topics_bridge_status\n[TRANSIENT_LOCAL, 1 Hz]",
                     color="#00b894", fontcolor="#191919", penwidth=2.2, dir=back];
  {rank=same; site; tracker;}
}
'''.replace("@DPI@", str(DPI))
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / "topics.png"
    subprocess.run(["dot", "-Tpng", "-o", str(p)], input=dot.encode(), check=True)
    print(f"wrote {p.relative_to(ROOT)} ({p.stat().st_size / 1024:.0f} KB)")
    return p


# ---------------------------------------------------------------------------- D2 joints
def fig_joint_map() -> Path:
    """External range vs COARIA range of each joint on a common rad axis, with the mapping
    native = sign * ext + offset drawn as lines between the bars."""
    from coaria.adapters.ros2.ext_topics.machines import (
        EXCAVATOR_INIT,
        ExtTopicsMachineConfig,
        make_adapter,
    )
    from coaria.adapters.ros2.ext_topics.mapping import EXCAVATOR_JOINTS, WHEEL_LOADER_JOINTS
    from coaria.robots.kinematics import URDFKinematics
    from coaria.robots.wheel_loader import MODELS

    exc = make_adapter(ExtTopicsMachineConfig(kind="excavator", scenario="flat"))
    exc.connect()  # kinematic site simulator, no Genesis scene
    native_ex = {m.native: tuple(exc.sim.kin.limits(exc.roles[m.native]))
                 for m in EXCAVATOR_JOINTS}
    init_ex = {"swing": 0.0, **EXCAVATOR_INIT}
    s = MODELS["cad_wl"]  # joint stops of the simulator copy of the cad_wl URDF
    k = URDFKinematics(s.urdf_path(ROOT / "outputs" / "docs_figures" / "urdf"))
    native_wl = {"boom": tuple(k.limits(s.boom_joint)), "bucket": tuple(k.limits(s.bucket_joint)),
                 "articulation": tuple(k.limits(s.steer_joint))}

    rows = [("Excavator (cad_backhoe)", EXCAVATOR_JOINTS, native_ex, init_ex),
            ("Wheel loader (cad_wl, COARIA extension: identity)", WHEEL_LOADER_JOINTS,
             native_wl, None)]
    fig, axes = plt.subplots(2, 1, figsize=(8.6, 9.6),
                             gridspec_kw={"height_ratios": [4, 3]})
    for ax, (title, maps, native, init) in zip(axes, rows):
        n = len(maps)
        for i, m in enumerate(maps):
            y = (n - 1 - i) * 1.0
            lo, hi = native[m.native]
            olo, ohi = m.ext_limits(lo, hi)
            yo, yc = y + 0.17, y - 0.17
            ax.barh(yo, ohi - olo, left=olo, height=0.2, color=BLUE, alpha=0.85)
            ax.barh(yc, hi - lo, left=lo, height=0.2, color=ORANGE, alpha=0.85)
            # mapping of the external ends onto the COARIA axis
            for xo in (olo, ohi):
                ax.annotate("", xy=(m.to_native(xo), yc + 0.1), xytext=(xo, yo - 0.1),
                            arrowprops={"arrowstyle": "->", "color": INK2, "lw": 1.3})
            tag = f"sign {int(m.sign):+d}"
            if m.offset:
                tag += f", offset {m.offset:+.1f}"
            ax.text(1.02, y, f"{m.ext_name}\n({m.native}, {tag})", transform=ax.get_yaxis_transform(),
                    va="center", ha="left", fontsize=12, color=INK)
            if init is not None:
                qn = init[m.native]
                ax.plot([m.to_ext(qn)], [yo], "v", color=INK, ms=10, zorder=5)
                ax.plot([qn], [yc], "v", color=INK, ms=10, zorder=5)
        ax.set_yticks([])
        ax.set_xlim(-3.4, 3.4)
        ax.set_ylim(-0.6, n - 0.4)
        ax.axvline(0, color=INK2, lw=0.8)
        ax.set_title(title, loc="left")
        ax.set_xlabel("angle (rad)")
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    axes[0].legend(handles=[Patch(color=BLUE, label="external range"),
                            Patch(color=ORANGE, label="COARIA range"),
                            Line2D([], [], color=INK, marker="v", ls="", ms=10,
                                   label="initial pose")],
                   loc="upper left", bbox_to_anchor=(0.0, -0.13), ncol=3, frameon=False)
    fig.tight_layout()
    fig.subplots_adjust(right=0.68, hspace=0.45)
    exc.disconnect()
    return _save(fig, "joint_mapping.png")


# ---------------------------------------------------------------------------- D3 steering
def fig_steering() -> Path:
    """cad_wl articulated geometry at gamma = 40 deg with the rear-axle turning circle, and
    R(gamma) from mapping.articulated_curvature."""
    import numpy as np

    from coaria.adapters.ros2.ext_topics.mapping import articulated_curvature
    from coaria.machines.wheel_loader import ARTICULATION_LIMIT_RAD
    from coaria.machines.wheel_loader_io import geometry_from_model

    def geom(model):
        g_ = geometry_from_model(model)
        return g_.hinge_to_front_axle_m, g_.rear_axle_to_hinge_m  # L_f, L_r

    g = ARTICULATION_LIMIT_RAD
    lf, lr = geom("cad_wl")
    R = 1.0 / articulated_curvature(g, lf, lr)

    fig, (a1, a2) = plt.subplots(2, 1, figsize=(8.0, 11.5),
                                 gridspec_kw={"height_ratios": [1.15, 1]})
    # left: rear axle at origin heading +x, hinge at (lr, 0), front body turned by g
    rear = np.array([0.0, 0.0])
    hinge = np.array([lr, 0.0])
    front = hinge + lf * np.array([math.cos(g), math.sin(g)])
    c = np.array([0.0, R])  # instantaneous centre on the rear-axle line
    t = np.linspace(-math.pi / 2 - 0.9, -math.pi / 2 + 1.35, 200)
    a1.plot(c[0] + R * np.cos(t), c[1] + R * np.sin(t), color=AQUA, ls="--", lw=2,
            label=f"rear-axle path, R = {R:.2f} m")
    w = 0.9  # axle half-width (drawing only)
    for p, h in ((rear, 0.0), (front, g)):
        n = np.array([-math.sin(h), math.cos(h)])
        a1.plot(*np.c_[p - w * n, p + w * n], color=INK, lw=4, solid_capstyle="round")
    a1.plot(*np.c_[rear, hinge], color=BLUE, lw=5, label=f"rear body  L_r = {lr:.2f} m")
    a1.plot(*np.c_[hinge, front], color=ORANGE, lw=5, label=f"front body L_f = {lf:.2f} m")
    a1.plot(*hinge, "o", color=INK, ms=9)
    a1.annotate("hinge", hinge, xytext=(hinge[0] - 0.4, hinge[1] - 1.0), fontsize=13,
                arrowprops={"arrowstyle": "-", "color": INK2})
    # axle lines to the centre
    a1.plot(*np.c_[rear, c], color=INK2, lw=1, ls=":")
    a1.plot(*np.c_[front, c], color=INK2, lw=1, ls=":")
    a1.plot(*c, "+", color=INK, ms=14, mew=2)
    arc = np.linspace(0, g, 30)
    a1.plot(hinge[0] + 0.8 * np.cos(arc), hinge[1] + 0.8 * np.sin(arc), color=INK, lw=1.2)
    a1.text(hinge[0] + 1.0, hinge[1] - 0.45, f"γ = {math.degrees(g):.0f}°", fontsize=13)
    a1.set_aspect("equal")
    a1.set_xlim(-3.2, 7.2)
    a1.set_ylim(-1.6, R + 0.8)
    a1.set_xlabel("x (m)")
    a1.set_ylabel("y (m)")
    a1.set_title("cad_wl at the limit (top view)", loc="left")
    a1.text(c[0] + 0.25, c[1] + 0.15, "turn centre", fontsize=12, color=INK2)
    a1.legend(loc="upper right", fontsize=12, framealpha=0.95)

    gd = np.linspace(5, 40, 200)
    for model, col in (("cad_wl", BLUE),):
        f, r_ = geom(model)
        Rg = [1.0 / articulated_curvature(math.radians(x), f, r_) for x in gd]
        a2.plot(gd, Rg, color=col, label=model)
        r40 = Rg[-1]
        a2.plot([40], [r40], "o", color=col, ms=8)
        a2.annotate(f"{r40:.2f} m", (40, r40), xytext=(28, r40 - 3),
                    fontsize=13, arrowprops={"arrowstyle": "-", "color": INK2})
    a2.axvline(math.degrees(g), color=INK2, ls="--", lw=1.2)
    a2.text(math.degrees(g) - 0.6, 14, "clip ±40°", rotation=90, ha="right", va="top",
            fontsize=12, color=INK2)
    a2.set_xlim(5, 45)
    a2.set_ylim(0, 32)
    a2.set_xlabel("articulation angle γ (deg)")
    a2.set_ylabel("turning radius R (m)")
    a2.set_title("R = (L_f + L_r cos γ) / sin γ", loc="left")
    a2.legend(loc="upper right")
    fig.tight_layout()
    return _save(fig, "articulation_geometry.png")


# ---------------------------------------------------------------------------- D4 TTL
def fig_ttl() -> Path:
    """One run of the kinematic excavator adapter (cad_backhoe, flat, no cameras) driven
    through CommandBook (TTL 0.3 s, position mode), as the bridge's physics thread does."""
    from coaria.adapters.ros2.ext_topics.machines import (
        TICK_NS,
        ExtTopicsMachineConfig,
        make_adapter,
    )
    from coaria.adapters.ros2.ext_topics.mapping import CommandBook, FrontMode, parse_joint_cmd

    ttl_ns = 300_000_000
    a = make_adapter(ExtTopicsMachineConfig(kind="excavator", scenario="flat"))
    a.connect()
    book = CommandBook(ttl_ns, FrontMode.POSITION)

    # scenario (simulation time, s)
    boom_stream = (0.5, 2.0, 0.4)        # boom_joint to 0.4 rad at 10 Hz from 0.5 s to 2.0 s
    arm_once = (3.5, 0.6)                # one arm_joint message at 3.5 s (target 0.6 rad)
    emg = (5.5, 7.0)                     # emg_stop true .. false
    boom_stream2 = (5.0, 8.5, -0.5)      # boom_joint back to -0.5 at 10 Hz, through the emg

    T = 10.0
    n = int(T * 1e9 / TICK_NS)
    rec = {"t": [], "boom": [], "arm": [], "boom_on": [], "arm_on": []}
    sent = {"boom": [], "boom_drop": [], "arm": []}
    for k in range(n):
        now = k * TICK_NS
        t = now / 1e9
        if k % 10 == 0:  # 10 Hz publisher
            if abs(t - emg[0]) < 1e-9:
                book.set_emg(True)
            if abs(t - emg[1]) < 1e-9:
                book.set_emg(False)
            for t0, t1, x in (boom_stream, boom_stream2):
                if t0 - 1e-9 <= t < t1 - 1e-9:
                    seq = book.put_front(parse_joint_cmd(["boom_joint"], 0, [x], [],
                                                         a.front, FrontMode.POSITION), now)
                    sent["boom" if seq is not None else "boom_drop"].append(t)
            if abs(t - arm_once[0]) < 1e-9:
                book.put_front(parse_joint_cmd(["arm_joint"], 0, [arm_once[1]], [],
                                               a.front, FrontMode.POSITION), now)
                sent["arm"].append(t)
        cmd = book.resolve(now)
        s = a.step(cmd)
        pos = dict(zip(s.names, s.position))
        rec["t"].append(s.t_ns / 1e9)
        rec["boom"].append(pos["boom_joint"])
        rec["arm"].append(pos["arm_joint"])
        rec["boom_on"].append("boom_joint" in cmd.front)
        rec["arm_on"].append("arm_joint" in cmd.front)
    a.disconnect()
    print("book summary:", {k: v for k, v in book.summary().items()
                            if k in ("received_front", "expired_front", "discarded_emg")})

    fig, axes = plt.subplots(2, 1, figsize=(9.5, 7.2), sharex=True)
    for ax, j, col, targets in ((axes[0], "boom", BLUE,
                                 [(boom_stream[0], boom_stream[1], boom_stream[2]),
                                  (boom_stream2[0], boom_stream2[1], boom_stream2[2])]),
                                (axes[1], "arm", ORANGE,
                                 [(arm_once[0], arm_once[0] + 0.3, arm_once[1])])):
        ax.axvspan(*emg, color=RED, alpha=0.12, lw=0)
        on = rec[f"{j}_on"]
        # shade where an entry is in force
        t0 = None
        for t, o in zip(rec["t"] + [T + 1], on + [False]):
            if o and t0 is None:
                t0 = t
            elif not o and t0 is not None:
                ax.axvspan(t0, t, color=AQUA, alpha=0.18, lw=0)
                t0 = None
        for ts, te, x in targets:
            ax.hlines(x, ts, te, colors=INK2, linestyles="--", lw=1.5)
        ax.plot(rec["t"], rec[j], color=col, label=f"{j}_joint (joint_states)")
        ax.set_ylabel(f"{j}_joint (rad)")
        lo, hi = ax.get_ylim()
        lo -= 0.12 * (hi - lo)  # room for the message rug below the targets
        ax.set_ylim(lo, hi)
        rug = lo + 0.04 * (hi - lo)
        if j == "boom":
            ax.plot(sent["boom"], [rug] * len(sent["boom"]), "|", color=INK, ms=12, mew=1.5)
            ax.plot(sent["boom_drop"], [rug] * len(sent["boom_drop"]), "x", color=RED, ms=7)
        else:
            ax.plot(sent["arm"], [rug] * len(sent["arm"]), "|", color=INK, ms=16, mew=2.5)
    axes[0].text(2.3, 0.12, "0.3 s after the last\nmessage: holds here", fontsize=12, color=INK)
    axes[0].text(emg[0] + 0.05, 0.25, "emg_stop\n(msgs dropped)", fontsize=12, color=RED)
    axes[1].text(arm_once[0] + 0.4, 1.20, "one message only:\nstops after 0.3 s,\n"
                 "short of target 0.6", fontsize=12, color=INK)
    axes[0].set_title("front_cmd (position, 10 Hz) and the 0.3 s TTL", loc="left")
    axes[1].set_xlabel("simulation time (s)")
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    axes[1].legend(handles=[Line2D([], [], color=INK, marker="|", ls="", ms=12, mew=1.5,
                                   label="message sent"),
                            Line2D([], [], color=INK2, ls="--", label="target"),
                            Patch(color=AQUA, alpha=0.35, label="command in force"),
                            Patch(color=RED, alpha=0.25, label="emg_stop true")],
                   loc="upper left", bbox_to_anchor=(0.0, -0.22), ncol=2, frameon=False)
    axes[1].set_xlim(0, T)
    fig.tight_layout()
    return _save(fig, "command_ttl.png")


# ---------------------------------------------------------------------------- D5 odometry
def _mock_turn():
    """Mock wheel loader adapter (no physics, no pose) on the wheel_loader_path.yaml route,
    closed loop with PurePursuit on its own odometry. Returns per-tick v, gamma, gamma_dot and
    the two odometries (with / without the gamma_dot term)."""
    from coaria.adapters.ros2.ext_topics.machines import (
        TICK_NS,
        ExtTopicsMachineConfig,
        make_adapter,
    )
    from coaria.adapters.ros2.ext_topics.mapping import (
        CommandBook,
        DeadReckoning,
        FrontMode,
        articulated_yaw_rate,
    )
    from coaria.control.path_following import PathFollowerParams, Pose2D, PurePursuit

    a = make_adapter(ExtTopicsMachineConfig(kind="wheel_loader", backend="mock"))
    a.connect()
    book = CommandBook(300_000_000, FrontMode.POSITION)
    pp = PurePursuit([(0.0, 0.0), (3.0, 0.0), (7.0, -3.0), (7.0, -9.0)],
                     PathFollowerParams.articulated_loader(cruise_speed=1.5,
                                                           min_turn_radius=5.0,
                                                           goal_tolerance=0.8))
    no_term = DeadReckoning()
    out = {"t": [], "x": [], "y": [], "yaw": [], "x0": [], "y0": [], "yaw0": [], "gamma": []}
    dt = TICK_NS / 1e9
    for k in range(int(30.0 / dt)):
        now = k * TICK_NS
        if k % 10 == 0:
            o = a.odom
            c = pp.update(Pose2D(o.x, o.y, o.yaw), 0.1)
            book.put_drive(c.linear, c.angular, now, "cmd_vel")
            if c.done and abs(a.odom.v) < 1e-3:
                break
        a.step(book.resolve(now))
        q = a._native_q()
        v = a._fb("vehicle_speed")
        no_term.update(v, articulated_yaw_rate(v, q["articulation"], 0.0, a.l_front,
                                               a.l_rear), dt)
        o = a.odom
        for key, val in (("t", (k + 1) * dt), ("x", o.x), ("y", o.y), ("yaw", o.yaw),
                         ("x0", no_term.x), ("y0", no_term.y), ("yaw0", no_term.yaw),
                         ("gamma", q["articulation"])):
            out[key].append(val)
    a.disconnect()
    return out, (a.l_front, a.l_rear)


def fig_odom() -> Path:
    """Mock wheel loader (cad_wl lengths) on the planned route of the E2E path scenario
    (docs/bench/ext_topics_e2e_paths.csv, the route only): odometry with vs without the
    gamma_dot term, and the heading difference over time."""
    import numpy as np

    with open(ROOT / "docs" / "bench" / "ext_topics_e2e_paths.csv", newline="") as f:
        path = [(float(r["x"]), float(r["y"])) for r in csv.DictReader(f)
                if r["machine"] == "wheel_loader" and r["scenario"] == "path"]

    m, _ = _mock_turn()
    t = np.array(m["t"])
    dyaw = np.unwrap(np.array(m["yaw0"])) - np.unwrap(np.array(m["yaw"]))
    print(f"mock: end heading diff without-with {dyaw[-1]:+.3f} rad, max |diff| "
          f"{np.abs(dyaw).max():.3f} rad, end gamma {m['gamma'][-1]:+.3f} rad, end pos diff "
          f"{math.hypot(m['x0'][-1] - m['x'][-1], m['y0'][-1] - m['y'][-1]):.2f} m")

    fig = plt.figure(figsize=(8.0, 10.5))
    gs = fig.add_gridspec(2, 1, height_ratios=[1.35, 1])
    a2, a3 = fig.add_subplot(gs[0, 0]), fig.add_subplot(gs[1, 0])
    px, py = zip(*path)
    a2.plot(px, py, color=GRID, lw=6, solid_capstyle="round", label="planned path")
    a2.set_aspect("equal")
    a2.set_xlim(-1.5, 9.5)
    a2.set_ylim(-10.5, 2.0)
    a2.set_xlabel("x (m)")
    a2.set_ylabel("y (m)")
    a2.plot(m["x"], m["y"], color=BLUE, label="odom with γ̇ (reference)")
    a2.plot(m["x0"], m["y0"], color=ORANGE, ls="--", label="odom without γ̇")
    a2.set_title("(a) Mock (cad_wl lengths)", loc="left")
    a2.legend(loc="lower left", fontsize=11)
    a3.plot(t, dyaw, color=ORANGE, label="heading: without − with")
    a3.plot(t, m["gamma"], color=INK2, lw=1.5, ls=":", label="articulation γ")
    a3.axhline(0, color=INK2, lw=0.8)
    a3.set_xlabel("time (s)")
    a3.set_ylabel("rad")
    a3.set_title("(b) Mock: heading offset", loc="left")
    a3.legend(loc="upper left", fontsize=12)
    fig.tight_layout()
    return _save(fig, "odom_gamma_dot.png")


FIGS = {f.__name__: f for f in (fig_topics, fig_joint_map, fig_steering, fig_ttl, fig_odom)}

if __name__ == "__main__":
    names = sys.argv[1:] or list(FIGS)
    for name in names:
        FIGS[name]()
