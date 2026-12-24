"""Shared look for the documentation figures (read on phones: ~800 px wide, large text).

English labels in the images (no Japanese font is installed for matplotlib on the build PC);
the Japanese captions are in the markdown.
"""
from __future__ import annotations

import os
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
IMAGES = ROOT / "docs" / "images"
SCRATCH = Path(os.environ.get("COARIA_FIG_SCRATCH", ROOT / "outputs" / "docs_figures"))

# categorical order (fixed, never cycled)
C = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
INK, INK2, GRID = "#191919", "#666666", "#dddddd"
DPI = 110

plt.rcParams.update({
    "font.size": 13, "axes.titlesize": 15, "axes.labelsize": 13, "xtick.labelsize": 12,
    "ytick.labelsize": 12, "legend.fontsize": 12, "axes.edgecolor": INK2,
    "axes.labelcolor": INK, "xtick.color": INK2, "ytick.color": INK2, "text.color": INK,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
    "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 2.0,
    "figure.dpi": DPI, "savefig.dpi": DPI, "legend.frameon": False,
})


def save(fig, doc: str, name: str) -> Path:
    out = IMAGES / doc / name
    out.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out, bbox_inches="tight", pad_inches=0.15, facecolor="white")
    plt.close(fig)
    # shrink the PNG (palette); keeps plots crisp. Fails loudly if PIL is missing.
    from PIL import Image
    im = Image.open(out).convert("RGB")
    im.quantize(colors=128, method=Image.Quantize.MEDIANCUT).save(out, optimize=True)
    print(f"{out.relative_to(ROOT)}  {out.stat().st_size / 1024:.0f} KB")
    return out


def phase_colors(phases) -> dict:
    """Phase -> colour, in order of first appearance (fixed palette; greys past 8)."""
    out = {}
    for ph in phases:
        if ph not in out:
            k = len(out)
            out[ph] = C[k] if k < len(C) else ["#999999", "#bbbbbb", "#555555", "#777777"][(k - 8) % 4]
    return out


def gantt(ax, log, t_end, colors, label=True, min_label=1.2):
    """log: [(t, phase)] sorted; one row of coloured spans."""
    for k, (t0, ph) in enumerate(log):
        t1 = log[k + 1][0] if k + 1 < len(log) else t_end
        ax.axvspan(t0, t1, color=colors[ph], alpha=0.85, lw=0)
        if label and t1 - t0 >= min_label:
            ax.text((t0 + t1) / 2, 0.5, ph, ha="center", va="center", fontsize=10,
                    color="white", fontweight="bold", transform=ax.get_xaxis_transform(),
                    rotation=90 if t1 - t0 < 3.5 else 0)
    ax.set_yticks([])
    ax.grid(False)
    ax.set_xlim(0, t_end)


def phase_legend(ax, colors, ncol=4):
    """Colour key of a phase band, placed above it (names of narrow spans stay readable)."""
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(color=c, label=p) for p, c in colors.items()], ncol=ncol,
              loc="lower left", bbox_to_anchor=(0.0, 1.0), fontsize=11, handlelength=1.2,
              columnspacing=1.0, borderaxespad=0.2)
