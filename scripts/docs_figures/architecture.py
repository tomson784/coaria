"""Figures for docs/architecture.md (schematic diagrams).

    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/architecture.py

Writes docs/images/architecture/{layers,rates,async_render_timeline}.png. The rates are read
from coaria.core.config.RunConfig defaults. The async timeline is a pure schematic: its bar
lengths are illustrative, not measurements.
"""
from __future__ import annotations

from _style import INK, INK2, C, plt, save
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch

DOC = "architecture"


# ---------------------------------------------------------------------------- C01 layers
def fig_layers():
    fig, ax = plt.subplots(figsize=(9.0, 6.4))
    ax.set_xlim(0, 100)
    ax.set_ylim(-5, 72)
    ax.axis("off")
    rings = [  # (x0, y0, x1, y1, fill, title, subtitle)
        (2, 2, 70, 70, "#f3f3f3", "coaria.adapters.ros2", "rclpy, coaria_msgs (ROS nodes only)"),
        (6, 6, 66, 58, "#e3eefb", "coaria.backends", "NumPy, trimesh; Genesis imported lazily"),
        (10, 10, 62, 46, "#d2f2ea", "terrain   robots   policies   rendering",
         "NumPy at import (trimesh, PIL, numba lazy)"),
        (14, 13, 58, 34, "#fdeccd", "core   machines   control", "stdlib only (check tool: NumPy)"),
    ]
    for x0, y0, x1, y1, fill, title, sub in rings:
        ax.add_patch(FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle="round,pad=0,rounding_size=2.5",
                                    fc=fill, ec=INK2, lw=1.5))
        ax.text((x0 + x1) / 2, y1 - 3.4, title, ha="center", va="center", fontsize=13,
                fontweight="bold", family="monospace" if "coaria" in title else None)
        ax.text((x0 + x1) / 2, y1 - 7.6, sub, ha="center", va="center", fontsize=11.5, color=INK2)
    ax.text(36, 19.5, "contracts: Stamp, Observation, Action,\nMachineCommand / Feedback, protocols",
            ha="center", va="center", fontsize=11, color=INK)
    # external frameworks
    ext = [("Genesis 1.5", 54, "#e3eefb", True, "lazy import"),
           ("ROS 2 / rclpy", 66, "#f3f3f3", True, "adapters only"),
           ("torch", 22, "white", False, "lazy (particles)"),
           ("LeRobot", 10, "white", False, "not started")]
    for name, y, fill, used, note in ext:
        ax.add_patch(FancyBboxPatch((77, y - 5), 22, 10, boxstyle="round,pad=0,rounding_size=1.5",
                                    fc=fill, ec=INK if used else "#aaaaaa", lw=1.5,
                                    ls="-" if used else "--"))
        ax.text(88, y + 2, name, ha="center", va="center", fontsize=12.5,
                color=INK if used else "#999999", fontweight="bold")
        ax.text(88, y - 2.4, note.replace("\n", " "), ha="center", va="center", fontsize=10, color=INK2)
    for (x, y), (tx, ty) in (((66, 54), (77, 54)), ((70, 66), (77, 66))):
        ax.add_patch(FancyArrowPatch((x, y), (tx, ty), arrowstyle="-|>", mutation_scale=18,
                                     ls="--", lw=1.8, color=INK))
    ax.text(2, -1.5, "outer rings may import inner ones, never the reverse", ha="left",
            va="top", fontsize=11.5, color=INK2, style="italic")
    save(fig, DOC, "layers.png")


# ---------------------------------------------------------------------------- C02 rates
def fig_rates():
    from coaria.core.config import RunConfig
    rc = RunConfig()
    T = 200  # ms shown
    rows = [("physics", rc.physics_hz, True), ("control (policy)", rc.control_hz, True),
            ("terrain relax", rc.terrain_hz, True), ("camera", rc.camera_hz, True),
            ("IMU (sensor suite)", rc.imu_hz, False), ("LiDAR (backends)", rc.lidar_hz, False)]
    fig, ax = plt.subplots(figsize=(9.0, 4.2))
    for k, (name, hz, impl) in enumerate(rows):
        y = len(rows) - 1 - k
        per = 1000 / hz
        ts = [i * per for i in range(int(T / per) + 1)]
        col = C[k] if impl else "#9a9a9a"
        ax.vlines(ts, y - 0.32, y + 0.32, color=col, lw=2.4 if impl else 1.8,
                  linestyles="solid" if impl else (0, (2, 2)))
        ax.text(T + 4, y, f"{hz} Hz", va="center", fontsize=12, color=col if impl else INK2,
                fontweight="bold")
    ax.set_yticks(range(len(rows)))
    ax.set_yticklabels([r[0] for r in rows][::-1], fontsize=12.5)
    ax.set_xlim(-3, T + 22)
    ax.set_ylim(-0.7, len(rows) - 0.4)
    ax.set_xlabel(f"simulated time [ms]  (one tick = {1000 // rc.physics_hz} ms)")
    ax.grid(axis="y")
    ax.set_xticks(range(0, T + 1, 50))
    for x in range(0, T + 1, 50):
        ax.axvline(x, color="#cccccc", lw=0.8, zorder=0)
    ax.set_title("RunConfig defaults: every rate divides the physics rate", loc="left", fontsize=13.5)
    ax.text(0, -0.65, "dashed grey = not run by this loop (sensor suite / backend rates)", fontsize=10.5,
            color=INK2, va="bottom")
    save(fig, DOC, "rates.png")


# ---------------------------------------------------------------------------- C03 async timeline
# Illustrative lengths in wall ms (not measured): a control step without rendering, the extra
# time of an in-step render, and one frame in the render worker (longer than the physics step,
# so that waiting and skipping both show).
PHYS_MS, RENDER_MS, WORKER_MS = 22.0, 30.0, 34.0


def fig_async_timeline():
    phys, r_sync, w_wait, w_drop = PHYS_MS, RENDER_MS, WORKER_MS, WORKER_MS
    W = 160  # wall ms shown
    fig, axes = plt.subplots(3, 1, figsize=(9.0, 7.0), sharex=True)
    titles = ["sync: render inside the step",
              "async, render_wait=True: wait for the previous frame",
              "async-drop: skip the camera tick while the worker is busy"]
    for ax, title in zip(axes, titles):
        ax.set_title(title, loc="left", fontsize=12.5)
        ax.set_yticks([1, 0])
        ax.set_yticklabels(["physics", "render\nworker"])
        ax.set_ylim(-0.6, 1.6)
        ax.grid(axis="y")

    def bar(ax, y, t0, d, col, txt="", hatch=None):
        ax.barh(y, d, left=t0, height=0.6, color=col, edgecolor="white", lw=1.5, hatch=hatch)
        if txt and d > 9:
            ax.text(t0 + d / 2, y, txt, ha="center", va="center", fontsize=9.5, color="white",
                    fontweight="bold")

    # sync
    t, k = 0.0, 0
    while t < W:
        bar(axes[0], 1, t, phys, C[0], f"k={k}")
        bar(axes[0], 1, t + phys, r_sync, C[1], "render")
        t += phys + r_sync
        k += 1
    # async wait: step k sends snapshot k at its end; before sending k+1, wait for frame k
    t, busy_until, k = 0.0, 0.0, 0
    while t < W:
        bar(axes[1], 1, t, phys, C[0], f"k={k}")
        t += phys
        if busy_until > t:  # wait for the previous frame
            bar(axes[1], 1, t, busy_until - t, "#cccccc", "wait")
            axes[1].plot(busy_until, 0.62, marker="v", color=C[2], ms=9)
            t = busy_until
        bar(axes[1], 0, t, w_wait, C[1], f"frame {k}")
        axes[1].annotate("", (t, 0.3), (t, 0.7), arrowprops={"arrowstyle": "-|>", "color": INK, "lw": 1.2})
        busy_until = t + w_wait
        k += 1
    # async drop
    t, busy_until, k = 0.0, 0.0, 0
    while t < W:
        bar(axes[2], 1, t, phys, C[0], f"k={k}")
        t += phys
        if busy_until > t:
            axes[2].plot(t, 1.45, marker="x", color=C[7], ms=10, mew=2.5)
        else:
            bar(axes[2], 0, t, w_drop, C[1], f"frame {k}")
            axes[2].annotate("", (t, 0.3), (t, 0.7), arrowprops={"arrowstyle": "-|>", "color": INK, "lw": 1.2})
            busy_until = t + w_drop
            axes[2].plot(busy_until, 0.62, marker="v", color=C[2], ms=9)
        k += 1
    from matplotlib.lines import Line2D
    from matplotlib.patches import Patch
    handles = [Line2D([], [], ls="", marker=">", color=INK, ms=8, label="snapshot sent"),
               Line2D([], [], ls="", marker="v", color=C[2], ms=9, label="frame arrives (stamp = snapshot)"),
               Line2D([], [], ls="", marker="x", color=C[7], ms=10, mew=2.5, label="camera tick skipped"),
               Patch(color="#cccccc", label="physics waits")]
    fig.legend(handles=handles, loc="lower center", ncol=2, fontsize=11, bbox_to_anchor=(0.5, -0.07))
    axes[-1].set_xlabel("wall-clock time [ms], illustrative lengths   (k = control step, 50 ms of sim time each)")
    axes[-1].set_xlim(0, W)
    fig.tight_layout()
    save(fig, DOC, "async_render_timeline.png")


if __name__ == "__main__":
    fig_layers()
    fig_rates()
    fig_async_timeline()
