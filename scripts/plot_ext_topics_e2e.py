"""Plots of the external-topic end-to-end CSVs (docs/bench/ext_topics_e2e_*.csv) -> docs/images/ext_topics_e2e_*.png.

    python scripts/plot_ext_topics_e2e.py [--bench docs/bench] [--out docs/images]

Needs matplotlib (host .venv). Reads only the CSVs written by coaria.adapters.ros2.ext_topics.e2e.
"""
from __future__ import annotations

import argparse
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

BLUE, ORANGE, AQUA, YELLOW = "#257de0", "#f47230", "#00b894", "#f2a600"
JOINT_COLORS = [BLUE, ORANGE, AQUA, YELLOW]
INK, INK2 = "#191919", "#666666"
# machines drawn: these CSVs hold the excavator run; the cad_wl run is in ext_topics_e2e_cad_wl_*.csv
# and is not drawn
MACHINES = ("excavator",)


def _read(path: Path) -> list[dict]:
    with open(path) as f:
        return list(csv.DictReader(f))


def _style(ax, title: str) -> None:
    ax.set_title(title, fontsize=10, color=INK, loc="left")
    ax.grid(True, color="#e5e5e5", linewidth=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)


def plot_paths(bench: Path, out: Path) -> Path:
    pose, paths = _read(bench / "ext_topics_e2e_pose.csv"), _read(bench / "ext_topics_e2e_paths.csv")
    cases = [(m, sc) for m in MACHINES for sc in ("path", "dig_and_drive")]
    fig, axes = plt.subplots(1, len(cases), figsize=(3.75 * len(cases) + 1.0, 4.2))
    for ax, (m, sc) in zip(axes, cases):
        pts = [(float(r["x"]), float(r["y"])) for r in paths
               if r["machine"] == m and r["scenario"] == sc]
        rows = [r for r in pose if r["machine"] == m and r["scenario"] == sc]
        if pts:
            ax.plot(*zip(*pts), "--", color=INK2, linewidth=1.5, label="path (waypoints)")
            ax.plot(*zip(*pts), "o", color=INK2, markersize=4)
        if rows:
            ax.plot([float(r["global_x"]) for r in rows], [float(r["global_y"]) for r in rows],
                    color=BLUE, linewidth=2, label="global_pose (sim GNSS)")
            ax.plot([float(r["odom_world_x"]) for r in rows],
                    [float(r["odom_world_y"]) for r in rows], color=ORANGE, linewidth=1.5,
                    label="odom_pose (dead reckoning)")
        ax.set_aspect("equal", adjustable="datalim")
        _style(ax, f"{m} / {sc}")
        ax.set_xlabel("x [m] (world)", fontsize=8, color=INK2)
    axes[0].set_ylabel("y [m] (world)", fontsize=8, color=INK2)
    axes[0].legend(fontsize=7, frameon=False, loc="lower left")
    fig.suptitle("External topic bridge + pure pursuit sample: path vs. pose (single run, RTF 1)",
                 fontsize=11, color=INK)
    fig.tight_layout()
    p = out / "ext_topics_e2e_paths.png"
    fig.savefig(p, dpi=110)
    plt.close(fig)
    return p


def plot_joints(bench: Path, out: Path) -> Path:
    rows = _read(bench / "ext_topics_e2e_joints.csv")
    cases = [(m, sc) for m in MACHINES for sc in ("front_position", "front_velocity")]
    fig, axes = plt.subplots(len(MACHINES), 2, figsize=(13, 3.5 * len(MACHINES)), squeeze=False)
    for ax, (m, sc) in zip(axes.ravel(), cases):
        series = defaultdict(list)
        for r in rows:
            if r["machine"] == m and r["scenario"] == sc:
                series[r["joint"]].append((float(r["t"]), float(r["reference"]),
                                           float(r["measured"])))
        t_start = min((v[0][0] for v in series.values()), default=0.0)
        for (j, v), c in zip(series.items(), JOINT_COLORS):
            t = [x[0] - t_start for x in v]
            ax.plot(t, [x[1] for x in v], "--", color=c, linewidth=1.2)
            ax.plot(t, [x[2] for x in v], color=c, linewidth=2, label=j)
        _style(ax, f"{m} / {sc} (dashed: reference, solid: joint_states)")
        ax.set_xlabel("t [s] (sim)", fontsize=8, color=INK2)
        ax.set_ylabel("angle [rad] (external side)", fontsize=8, color=INK2)
        ax.legend(fontsize=7, frameon=True, framealpha=0.85, edgecolor="none", ncol=2, loc="best")
    fig.suptitle("Front sequence samples on the external topic bridge (single run, RTF 1)", fontsize=11,
                 color=INK)
    fig.tight_layout()
    p = out / "ext_topics_e2e_joints.png"
    fig.savefig(p, dpi=110)
    plt.close(fig)
    return p


def plot_expiry(bench: Path, out: Path) -> Path:
    rows = _read(bench / "ext_topics_e2e_expiry.csv")
    summary = _read(bench / "ext_topics_e2e_summary.csv")
    ttl = next((float(r["value"]) for r in summary if r["metric"] == "ttl_setting"), 0.3)
    fig, axes = plt.subplots(1, 2, figsize=(12, 3.8))
    for m, c in ((m, c) for m, c in (("excavator", BLUE), ("wheel_loader", ORANGE)) if m in MACHINES):
        rr = [r for r in rows if r["machine"] == m]
        t = [float(r["t_after_last_cmd"]) for r in rr]
        axes[0].plot(t, [float(r["global_v"]) for r in rr], color=c, linewidth=2, label=m)
        axes[1].plot(t, [float(r["joint_delta"]) for r in rr], color=c, linewidth=2,
                     label=f"{m} ({'boom_joint' if m == 'excavator' else 'lift_joint'})")
    for ax, title, yl in ((axes[0], "speed (global_pose twist)", "v [m/s]"),
                          (axes[1], "joint angle relative to the last command", "dq [rad]")):
        ax.axvline(0.0, color=INK2, linewidth=1)
        ax.axvline(ttl, color=INK2, linewidth=1, linestyle=":")
        ax.text(0.02, ax.get_ylim()[1] * 0.92, "last cmd", fontsize=7, color=INK2)
        ax.text(ttl + 0.02, ax.get_ylim()[1] * 0.80, f"TTL {ttl:g} s", fontsize=7, color=INK2)
        _style(ax, title)
        ax.set_xlabel("t after the last command [s] (sim)", fontsize=8, color=INK2)
        ax.set_ylabel(yl, fontsize=8, color=INK2)
        ax.legend(fontsize=7, frameon=False, loc="lower right")
    fig.suptitle("Command expiry: cmd_vel and position front_cmd streamed at 10 Hz, then stopped",
                 fontsize=11, color=INK)
    fig.tight_layout()
    p = out / "ext_topics_e2e_expiry.png"
    fig.savefig(p, dpi=110)
    plt.close(fig)
    return p


def main() -> None:
    a = argparse.ArgumentParser()
    a.add_argument("--bench", default="docs/bench")
    a.add_argument("--out", default="docs/images")
    args = a.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    for f in (plot_paths, plot_joints, plot_expiry):
        print(f(Path(args.bench), out))


if __name__ == "__main__":
    main()
