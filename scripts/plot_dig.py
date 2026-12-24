"""Plots for a run_dig.py output directory: motion / control, terrain change, real-time metrics.

  .venv/bin/python scripts/plot_dig.py outputs/dig/cad_wl_soil
"""
import csv
import json
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

PHASE_COLORS = {"prepare": "#d9d9d9", "approach": "#c6dbef", "crowd": "#fdd0a2",
                "curl": "#fdae6b", "reverse": "#c7e9c0", "dump_raise": "#dadaeb",
                "dump": "#bcbddc", "done": "#f0f0f0"}


def load(out: Path):
    with open(out / "log.csv") as f:
        rows = list(csv.DictReader(f))
    return columns(rows), json.loads((out / "report.json").read_text())


def machine_of(rep: dict) -> str:
    """The machine of a run: report "machine", else "model" (reports before the rename)."""
    return rep.get("machine") or rep["model"]


def columns(rows: list[dict]) -> dict:
    """CSV rows -> {column: values}. Numeric columns become float arrays; text columns such
    as phase and patch_state ("none" | "idle" | "active") stay lists of str."""
    d = {}
    for k in rows[0] if rows else ():
        vals = [r[k] for r in rows]
        try:
            d[k] = np.array([float(v) for v in vals])
        except ValueError:
            d[k] = vals
    if "rocks_s" in d and "grains_s" not in d:  # logs written before contract 0.4.0
        d["grains_s"] = d.pop("rocks_s")
    return d


def shade(ax, d):
    t, ph = d["t"], d["phase"]
    start = 0
    for i in range(1, len(ph) + 1):
        if i == len(ph) or ph[i] != ph[start]:
            ax.axvspan(t[start], t[min(i, len(t) - 1)], color=PHASE_COLORS.get(ph[start], "w"),
                       alpha=0.5, lw=0)
            start = i


def phase_legend(fig):
    from matplotlib.patches import Patch
    fig.legend(handles=[Patch(color=c, label=p) for p, c in PHASE_COLORS.items()],
               loc="lower center", ncol=8, fontsize=8, frameon=False)


def motion(out: Path, d, rep):
    fig, axs = plt.subplots(4, 2, figsize=(14, 13))
    t = d["t"]
    ax = axs[0, 0]
    ph = d["phase"]
    for p, c in PHASE_COLORS.items():
        m = np.array([x == p for x in ph])
        if m.any():
            ax.plot(d["x"][m], d["y"][m], ".", ms=3, color=c if p != "done" else "k", label=p)
    ax.plot(d["edge_x"], np.interp(d["edge_x"], d["x"], d["y"]) * 0 + d["y"], alpha=0)
    hi = out / "height_initial.npy"
    if hi.exists():
        h0 = np.load(hi)
        h1 = np.load(out / "height_final.npy")
        o, s = rep.get("terrain_origin", [-4, -10]), rep.get("terrain_size", [24, 20])
        ext = [o[0], o[0] + s[0], o[1], o[1] + s[1]]
        ax.contour(np.linspace(ext[0], ext[1], h0.shape[0]),
                   np.linspace(ext[2], ext[3], h0.shape[1]), h0.T, levels=[0.05, 1.0, 2.0],
                   colors="0.5", linewidths=0.8)
        ax.contour(np.linspace(ext[0], ext[1], h1.shape[0]),
                   np.linspace(ext[2], ext[3], h1.shape[1]), h1.T, levels=[0.05, 1.0, 2.0],
                   colors="tab:red", linewidths=0.8)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("Base (rear body) trajectory; pile contours grey=initial red=final")
    ax.grid(alpha=0.3)

    def ts(ax, keys, labels, title, ylabel, styles=None):
        shade(ax, d)
        for i, (k, lab) in enumerate(zip(keys, labels, strict=True)):
            ax.plot(t, d[k], (styles or ["-"] * 9)[i], label=lab, lw=1.3)
        ax.set_title(title)
        ax.set_ylabel(ylabel)
        ax.set_xlabel("sim time [s]")
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8, loc="upper right")
    ts(axs[0, 1], ["v_cmd", "v_target", "v"], ["command", "ramped target", "actual"],
       "Vehicle speed", "m/s", ["--", ":", "-"])
    ts(axs[1, 0], ["steer_cmd", "steer_target", "steer"], ["command", "rate-limited", "actual"],
       "Articulation angle", "rad", ["--", ":", "-"])
    ts(axs[1, 1], ["boom_target", "boom"], ["target (integrated rate cmd)", "actual"],
       "Boom angle", "rad", [":", "-"])
    tw = axs[1, 1].twinx()
    tw.plot(t, d["boom_rate_cmd"], color="tab:gray", lw=0.8, alpha=0.7)
    tw.set_ylabel("rate cmd [rad/s]", color="tab:gray")
    ts(axs[2, 0], ["bucket_target", "bucket"], ["target (integrated rate cmd)", "actual"],
       "Bucket angle (relative to boom, + curl)", "rad", [":", "-"])
    tw = axs[2, 0].twinx()
    tw.plot(t, d["bucket_rate_cmd"], color="tab:gray", lw=0.8, alpha=0.7)
    tw.set_ylabel("rate cmd [rad/s]", color="tab:gray")
    ts(axs[2, 1], ["edge_x", "edge_z"], ["edge x", "edge z"], "Cutting edge position (world)",
       "m")
    ax = axs[3, 0]
    shade(ax, d)
    ax.plot(t, d["payload_kg"], label="payload ledger [kg]")
    if d["rocks_in_bucket_kg"].max() > 0:
        ax.plot(t, d["payload_kg"] + d["rocks_in_bucket_kg"], label="+ rigid grains in bucket")
    ax.set_ylabel("kg")
    ax.set_xlabel("sim time [s]")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper left")
    ax.set_title(f"Bucket load (peak {rep['max_load_kg']:.0f} kg)")
    tw = ax.twinx()
    tw.plot(t, d["capacity_m3"], "--", color="tab:green", lw=0.9)
    tw.set_ylabel("attitude capacity [m3]", color="tab:green")
    ts(axs[3, 1], ["terrain_force_N"], ["|T0 terrain force| before 250 kN clamp"],
       "Terrain force on bucket (rigid-rock contacts not included)", "N")
    tw = axs[3, 1].twinx()
    tw.plot(t, d["wheel_support_max_m"], color="tab:brown", lw=0.9)
    tw.set_ylabel("max wheel support height [m]", color="tab:brown")
    fig.suptitle(f"{machine_of(rep)} / {rep['material']} — scripted dig cycle", fontsize=14)
    phase_legend(fig)
    fig.tight_layout(rect=(0, 0.03, 1, 0.97))
    fig.savefig(out / "plot_motion.png", dpi=110)
    plt.close(fig)


def realtime(out: Path, d, rep):
    period = rep["control_period_s"]
    t = d["t"]
    fig, axs = plt.subplots(3, 1, figsize=(13, 11))
    ax = axs[0]
    shade(ax, d)
    ax.plot(t, 1e3 * d["wall_step_s"], lw=1, label="wall time per control step")
    ax.axhline(1e3 * period, color="r", ls="--", label=f"real-time budget {1e3 * period:.0f} ms")
    ax.set_ylabel("ms")
    top = max(3 * 1e3 * period, 1.5e3 * np.percentile(d["wall_step_s"], 99))
    ax.set_ylim(0, top)
    if 1e3 * d["wall_step_s"].max() > top:
        i = int(np.argmax(d["wall_step_s"]))
        ax.annotate(f"max {1e3 * d['wall_step_s'][i]:.0f} ms", (t[i], top * 0.95),
                    fontsize=8, color="r")
    ax.set_title(f"Wall time per 20 Hz control step (5 physics ticks); overrun "
                 f"{100 * rep['overrun_fraction']:.1f}%")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    ax = axs[1]
    shade(ax, d)
    win = 20
    rtf = period / np.convolve(d["wall_step_s"], np.ones(win) / win, mode="same")
    ax.plot(t, rtf, label="RTF (1 s moving window)")
    ax.set_yscale("log")
    ax.axhline(1.0, color="r", ls="--", label="real time")
    ax.set_ylabel("RTF")
    ax.set_title(f"Real-time factor; whole run RTF = {rep['rtf']:.2f}")
    ax.legend(fontsize=8)
    ax.grid(alpha=0.3)
    ax = axs[2]
    keys = ["physics_s", "terrain_s", "support_s", "grains_s", "vis_s", "render_s"]
    stack = np.vstack([1e3 * d[k] for k in keys])
    other = np.clip(1e3 * d["wall_step_s"] - stack.sum(0), 0, None)
    ax.stackplot(t, *stack, other, labels=[k[:-2] for k in keys] + ["policy/log/other"])
    ax.axhline(1e3 * period, color="r", ls="--")
    ax.set_ylim(0, top)
    ax.set_ylabel("ms per control step")
    ax.set_xlabel("sim time [s]")
    ax.set_title("Breakdown (physics=Genesis step, terrain=T0 cut/relax, support=wheel patches,"
                 " grains=rigid grain pool, vis=debug-mesh redraw, render=cameras)")
    ax.legend(fontsize=8, loc="upper right", ncol=4)
    ax.grid(alpha=0.3)
    cams = ",".join(rep["cameras"]) or "none"
    fig.suptitle(f"{machine_of(rep)} / {rep['material']} — real-time performance "
                 f"(cameras: {cams}, {rep['camera_res'][0]}x{rep['camera_res'][1]})")
    phase_legend(fig)
    fig.tight_layout(rect=(0, 0.03, 1, 0.97))
    fig.savefig(out / "plot_realtime.png", dpi=110)
    plt.close(fig)


def terrain(out: Path, rep):
    hi = out / "height_initial.npy"
    if not hi.exists():
        return
    h0, h1 = np.load(hi), np.load(out / "height_final.npy")
    o, s = rep.get("terrain_origin", [-4, -10]), rep.get("terrain_size", [24, 20])
    ext = [o[0], o[0] + s[0], o[1], o[1] + s[1]]
    fig, axs = plt.subplots(1, 3, figsize=(16, 4.8))
    for ax, img, title, cmap in ((axs[0], h0, "initial height [m]", "terrain"),
                                 (axs[1], h1, "final height [m]", "terrain"),
                                 (axs[2], h1 - h0, "change [m] (blue=cut, red=deposit)", "bwr")):
        lim = np.abs(img).max() if cmap == "bwr" else None
        im = ax.imshow(img.T, origin="lower", extent=ext, cmap=cmap,
                       vmin=-lim if lim else None, vmax=lim)
        ax.set_title(title)
        ax.set_xlabel("x [m]")
        ax.set_ylabel("y [m]")
        fig.colorbar(im, ax=ax, shrink=0.8)
    fig.tight_layout()
    fig.savefig(out / "plot_terrain.png", dpi=110)
    plt.close(fig)


def main(path: str) -> None:
    out = Path(path)
    d, rep = load(out)
    motion(out, d, rep)
    realtime(out, d, rep)
    terrain(out, rep)
    print("plots:", *sorted(p.name for p in out.glob("plot_*.png")))


if __name__ == "__main__":
    main(sys.argv[1])
