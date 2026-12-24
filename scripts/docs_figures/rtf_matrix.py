"""Figures for docs/rtf_matrix.md, read from docs/bench/rtf_matrix.csv (all 279 runs; heatmaps use A-* main rows).

  .venv/bin/python scripts/docs_figures/rtf_matrix.py

This script never imports Genesis; it only reads the CSV. The heatmaps use the first run
(run_kind == "main") of the plan's A-dig / A-site / A-fleet conditions (cad_wl with the pool,
site machines with --grains 0, fleet with cell 0.1); other groups share the same camera key and are
left out. Colour is diverging around RTF = 1 on a log2 scale (blue = faster
than real time, red = slower, grey = real time); cells that were not measured are hatched and
marked "n/a". Labels are English (no Japanese font assumed); the doc captions are Japanese.
Writes docs/images/rtf_matrix/*.png (each <= 300 KB).
"""
from __future__ import annotations

import csv
import math
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.colors import LinearSegmentedColormap, TwoSlopeNorm

ROOT = Path(__file__).resolve().parents[2]
BENCH = ROOT / "docs" / "bench"
CSV = BENCH / "rtf_matrix.csv"
# the heatmap labels use the model name of the dig scene
SCENE_ALIAS = {"dig": "cad_wl"}
OUT = ROOT / "docs" / "images" / "rtf_matrix"
MAX_BYTES = 300 * 1024
# diverging pair (blue <-> red) with a neutral grey midpoint at RTF = 1
CMAP = LinearSegmentedColormap.from_list("rtf", ["#ec4647", "#efefef", "#257de0"])
NORM = TwoSlopeNorm(vmin=-2.0, vcenter=0.0, vmax=2.0)  # log2(RTF): 0.25 .. 4
INK, INK_LIGHT = "#191919", "#ffffff"


def read(path) -> list[dict]:
    with open(path) as fh:
        rows = [r for r in csv.DictReader(fh) if r["status"] == "ok"]
    for r in rows:
        r["scene"] = SCENE_ALIAS.get(r["scene"], r["scene"])
    return rows


HEATMAP_GROUPS = ("A-dig", "A-site", "A-fleet")


def load_main() -> dict:
    rows = [r for r in read(CSV) if r["run_kind"] == "main" and r["group"] in HEATMAP_GROUPS]
    m = {}
    for r in rows:
        key = (r["scene"], r["ncam"], r["res"], r["render"], r["quality"], r["device"],
               r["camera_hz"])
        assert key not in m, f"duplicate heatmap key {key}: {m[key]['run_id']}, {r['run_id']}"
        m[key] = r
    return m


def get(m, scene, n, res="640x360", render="sync", q="fast", dev="cpu", hz="20"):
    if n == 0:
        res, q, render = "-", "-", "-"
    return m.get((scene, str(n), res, render, q, dev, hz))


def heatmap(ax, grid, rows, cols, title):
    for i, line in enumerate(grid):
        for j, r in enumerate(line):
            if r is None:
                ax.add_patch(plt.Rectangle((j, i), 1, 1, facecolor="#ffffff", edgecolor="#bbbbbb",
                                           hatch="///", linewidth=0))
                ax.text(j + 0.5, i + 0.5, "n/a", ha="center", va="center", color="#777777",
                        fontsize=8)
                continue
            if r == "-":
                ax.add_patch(plt.Rectangle((j, i), 1, 1, facecolor="#f7f7f7", linewidth=0))
                continue
            rtf = float(r["rtf"])
            v = math.log2(max(rtf, 1e-3))
            ax.add_patch(plt.Rectangle((j, i), 1, 1, facecolor=CMAP(NORM(v)), linewidth=0))
            ink = INK_LIGHT if abs(v) > 1.3 else INK
            ax.text(j + 0.5, i + 0.42, f"{rtf:.2f}", ha="center", va="center", color=ink,
                    fontsize=10, fontweight="bold")
            ax.text(j + 0.5, i + 0.72, f"p99 {float(r['step_p99_ms']):.0f} ms", ha="center",
                    va="center", color=ink, fontsize=7)
    # 2px surface gaps between cells
    for j in range(len(cols) + 1):
        ax.axvline(j, color="#ffffff", linewidth=2)
    for i in range(len(rows) + 1):
        ax.axhline(i, color="#ffffff", linewidth=2)
    ax.set_xlim(0, len(cols))
    ax.set_ylim(len(rows), 0)
    ax.set_xticks([j + 0.5 for j in range(len(cols))], cols, fontsize=8)
    ax.set_yticks([i + 0.5 for i in range(len(rows))], rows, fontsize=8)
    ax.tick_params(length=0)
    ax.xaxis.tick_top()
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_title(title, fontsize=10, loc="left", pad=28)


def colorbar(fig, ax):
    sm = plt.cm.ScalarMappable(norm=NORM, cmap=CMAP)
    cb = fig.colorbar(sm, ax=ax, fraction=0.03, pad=0.02)
    ticks = [-2, -1, 0, 1, 2]
    cb.set_ticks(ticks, labels=[f"{2 ** t:g}" for t in ticks], fontsize=7)
    cb.set_label("RTF (log scale; >= 1 is real time)", fontsize=8)
    cb.outline.set_visible(False)


def save(fig, name):
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / name
    for dpi in (130, 110, 90):
        fig.savefig(p, dpi=dpi, bbox_inches="tight", facecolor="white")
        if p.stat().st_size <= MAX_BYTES:
            break
    plt.close(fig)
    print(p, p.stat().st_size // 1024, "KB")


def fig_cad_wl(m):
    cols = [f"{q}\n{mode}" for q in ("fast", "balanced", "photo") for mode in ("sync", "async")]
    rows, grid = ["no camera"], [[get(m, "cad_wl", 0) or None] + ["-"] * 5]
    for n in (1, 2, 4):
        for res in ("640x360", "1280x720"):
            rows.append(f"{n} cam {res}")
            grid.append([get(m, "cad_wl", n, res, mode, q) for q in ("fast", "balanced", "photo")
                         for mode in ("sync", "async")])
    fig, ax = plt.subplots(figsize=(8.6, 5.2))
    heatmap(ax, grid, rows, cols, "cad_wl (Genesis rigid, CPU backend), camera 20 Hz, 15 s: RTF")
    colorbar(fig, ax)
    save(fig, "cad_wl_heatmap.png")


def fig_scenes(m):
    cols = ["no camera", "1 cam", "2 cam", "4 cam"]
    scenes = [("cad_wl", "cad_wl sync"), ("cad_wl_async", "cad_wl async"),
              ("cad_backhoe", "cad_backhoe"), ("cad_dozer", "cad_dozer"),
              ("cad_truck", "cad_truck"), ("fleet", "fleet (cad)")]
    rows, grid = [], []
    for key, label in scenes:
        rows.append(label)
        line = []
        for n in (0, 1, 2, 4):
            if key == "cad_wl_async":
                line.append("-" if n == 0 else get(m, "cad_wl", n, render="async"))
            else:
                line.append(get(m, key, n))
        if key == "fleet":
            line[2] = "-"  # fleet has no 2-camera set in the sweep
        if key in ("cad_dozer", "cad_truck"):
            line[2], line[3] = "-", "-"  # only 0 / 1 camera in the sweep
        grid.append(line)
    fig, ax = plt.subplots(figsize=(6.4, 4.4))
    heatmap(ax, grid, rows, cols, "All scenes, 640x360, quality fast, camera 20 Hz: RTF")
    colorbar(fig, ax)
    save(fig, "scenes_heatmap.png")


def main():
    m = load_main()
    fig_cad_wl(m)
    fig_scenes(m)


if __name__ == "__main__":
    main()
