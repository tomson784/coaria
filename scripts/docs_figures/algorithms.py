"""Figures for docs/algorithms.md, generated from the real COARIA code (no Genesis).

  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/algorithms.py [names]

Writes docs/images/algorithms/*.png|jpg. With no names every figure is made. Every figure is
one deterministic run of NumPy / pure-Python parts of COARIA (T0 terrain, vessel load, drive
model, Mock machine, target tracker, camera model, URDF kinematics of the public
assets/models backhoe). Values are PROVISIONAL model parameters, not machine data.
Labels are in English (no Japanese font is assumed); the captions in the docs are Japanese.
"""
from __future__ import annotations

import argparse
import csv
import dataclasses
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import itertools

import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT / "docs" / "images" / "algorithms"

# categorical palette (fixed order) and text inks
C = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
INK, INK2, GRID = "#191919", "#666666", "#e3e3e3"
SOIL, SOIL_DARK = "#c9a77c", "#8a6a45"
DPI = 110

plt.rcParams.update({
    "font.size": 13, "axes.titlesize": 14, "axes.labelsize": 13, "legend.fontsize": 11.5,
    "xtick.labelsize": 12, "ytick.labelsize": 12, "axes.edgecolor": "#999999",
    "axes.labelcolor": INK, "text.color": INK, "xtick.color": INK2, "ytick.color": INK2,
    "axes.grid": True, "grid.color": GRID, "grid.linewidth": 0.8, "axes.axisbelow": True,
    "axes.spines.top": False, "axes.spines.right": False, "lines.linewidth": 2.0,
    "legend.frameon": False, "figure.dpi": DPI, "savefig.dpi": DPI,
})


def save(fig, name: str) -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / name
    fig.savefig(p, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    if p.suffix == ".png":  # palette quantisation keeps line plots small
        from PIL import Image
        im = Image.open(p).convert("RGB")
        im.quantize(colors=128, method=Image.Quantize.MEDIANCUT).save(p, optimize=True)
    print(f"{p.relative_to(ROOT)}  {p.stat().st_size / 1024:.0f} KB")


def rot_y(pitch: float) -> np.ndarray:
    """Bucket link rotation for a curl angle `pitch` (curl positive, as in the tests)."""
    c, s = np.cos(pitch), np.sin(pitch)
    return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


def posed_xz(geom, origin, R, pts=None) -> np.ndarray:
    """World x-z of bucket-frame x-z points (y = 0)."""
    p = np.asarray(geom.profile_xz if pts is None else pts, float)
    w = np.stack([p[:, 0], np.zeros(len(p)), p[:, 1]], 1) @ R.T + origin
    return w[:, [0, 2]]


def cad_wl_bucket():
    from coaria.robots.wheel_loader import MODELS
    return MODELS["cad_wl"].bucket


# The scripted bucket key frames below were written for a bucket whose cutting edge is at
# (1.29, -0.75) m in the bucket frame (the bucket of an earlier generated loader). They are
# shifted by the edge offset of the bucket used, so that its cutting edge follows the same path.
KEY_EDGE_XZ = (1.29, -0.75)


def key_shift(geom) -> tuple[float, float]:
    """(dx, dz) to add to the key-frame origin x / z for the bucket `geom`."""
    return KEY_EDGE_XZ[0] - geom.edge_xz[0], KEY_EDGE_XZ[1] - geom.edge_xz[1]


def cad_site_specs() -> dict:
    # the assets/models machines (public CAD, no Genesis)
    from coaria.robots.site_machines import _cad_specs
    return _cad_specs()


# ------------------------------------------------------------------------------------------
# A01 / A03: one scripted cad_wl bucket pass through a soil pile
def bucket_pass():
    """Scripted pose of the cad_wl bucket (100 Hz): approach, crowd, curl, lift + back, dump.
    Returns the terrain, per-tick records and three section snapshots."""
    from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain
    geom = cad_wl_bucket()
    t = HeightfieldTerrain(12.0, 8.0, 0.1, (0.0, -4.0), MATERIALS["soil"])
    t.add_pile((7.5, 0.0), 3.0, 1.5, 0.5, 2.0)
    dt = 0.01
    # key frames: (time s, origin x, origin z, curl rad, phase)
    keys = [(0.0, 1.5, 0.83, -0.05, "approach"), (2.5, 4.5, 0.83, -0.05, "crowd"),
            (5.0, 6.3, 1.0, 0.15, "curl"), (5.8, 6.5, 1.0, 1.0, "lift"),
            (8.8, 3.5, 2.9, 1.0, "dump"), (10.3, 3.5, 2.9, -0.90, "hold"),
            (12.5, 3.5, 2.9, -0.90, "end")]
    sx, sz = key_shift(geom)
    keys = [(k[0], k[1] + sx, k[2] + sz, *k[3:]) for k in keys]
    kt = np.array([k[0] for k in keys])
    n = round(keys[-1][0] / dt)
    j0 = int((0.0 - t.y0) / t.cell)
    h_init = t.height[:, j0].copy()
    v0 = t.total_volume()
    g0 = t.ground_volume()
    rec = {k: [] for k in ("t", "ground", "payload", "outside", "cap", "err", "force",
                           "spilled", "pushed")}
    snaps_at = {230: None, 420: None, 560: None}  # ticks for the section figure
    hist = []  # height sections of the last 0.2 s
    prev_edge = None
    spilled = pushed = 0.0
    for k in range(n + 1):
        tt = k * dt
        i = min(int(np.searchsorted(kt, tt, side="right")) - 1, len(keys) - 2)
        a, b = keys[i], keys[i + 1]
        f = (tt - a[0]) / (b[0] - a[0])
        x, z, q = (a[1] + f * (b[1] - a[1]), a[2] + f * (b[2] - a[2]), a[3] + f * (b[3] - a[3]))
        R = rot_y(q)
        o = np.array([x, 0.0, z])
        edge = o + R @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
        vel = np.zeros(3) if prev_edge is None else (edge - prev_edge) / dt
        prev_edge = edge
        pose = BucketPose(o, R, vel)
        hist.append(t.height[:, j0].copy())
        hist = hist[-21:]
        rep = t.interact(geom, pose, dt)
        if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
            t.relax_local(edge, half=3.0)
        if k % 5 == 0:  # terrain_hz 20 with physics 100 Hz
            t.relax(iterations=2)
        spilled += rep.spilled
        pushed += rep.pushed
        rec["t"].append(tt)
        rec["ground"].append(t.ground_volume() - g0)
        rec["payload"].append(t.payload_volume)
        rec["outside"].append(t.outside_volume)
        rec["cap"].append(rep.capacity)
        rec["err"].append(abs(t.total_volume() - v0) / v0)
        rec["force"].append(float(np.linalg.norm(rep.force)))
        rec["spilled"].append(spilled)
        rec["pushed"].append(pushed)
        if k in snaps_at:
            snaps_at[k] = {"t": tt, "before": hist[0], "after": t.height[:, j0].copy(),
                               "poly": posed_xz(geom, o, R), "edge": edge, "phase": a[4]}
    rec = {k: np.asarray(v) for k, v in rec.items()}
    return t, geom, keys, rec, snaps_at, h_init


PHASE_COL = {"approach": "#eef4fc", "crowd": "#fdf0e8", "curl": "#fbe2d3", "lift": "#e8f6f1",
             "dump": "#efecfb", "hold": "#f5f5f5"}


def shade_phases(ax, keys, label=False):
    for a, b in itertools.pairwise(keys):
        ax.axvspan(a[0], b[0], color=PHASE_COL[a[4]], lw=0, zorder=0)
        if label:
            ax.text(0.5 * (a[0] + b[0]), 1.02, a[4], transform=ax.get_xaxis_transform(),
                    ha="center", va="bottom", fontsize=11, color=INK2)


def fig_ledger(data):
    _t, _geom, keys, r, _, _ = data
    fig, axs = plt.subplots(3, 1, figsize=(8.2, 9.0), sharex=True,
                            gridspec_kw={"height_ratios": [1.5, 1, 1]})
    ax = axs[0]
    shade_phases(ax, keys, label=True)
    cap = np.minimum(r["cap"], 6.0)
    ax.plot(r["t"], cap, color=INK2, lw=1.6, ls="--", label="capacity C (clipped at 6)")
    ax.plot(r["t"], r["payload"], color=C[0], label="payload")
    ax.plot(r["t"], -r["ground"], color=C[1], lw=2.4, ls=(0, (1, 1.5)),
            label="taken from ground (-dV_ground)")
    ax.plot(r["t"], r["spilled"], color=C[6], lw=1.6, label="spilled (cumulative)")
    ax.set_ylabel("volume [m³]")
    ax.set_ylim(-0.2, 6.3)
    ax.legend(loc="upper left", ncol=2, fontsize=10.5)
    ax = axs[1]
    shade_phases(ax, keys)
    ax.semilogy(r["t"], np.maximum(r["err"], 1e-18), color=C[2], lw=1.4)
    ax.set_ylabel("|total - V0| / V0")
    ax.set_ylim(1e-18, 1e-9)
    ax.text(0.02, 0.88, "test bound 1e-9 = top of axis", transform=ax.transAxes, color=INK2,
            fontsize=11)
    ax = axs[2]
    shade_phases(ax, keys)
    ax.plot(r["t"], r["force"] / 1e3, color=C[7], lw=1.4, label="|StepReport.force|")
    ax.axhline(250, color=INK, lw=1.2, ls="--")
    ax.text(0.2, 255, "250 kN clamp (Genesis WL only)", va="bottom", fontsize=11, color=INK)
    ax.set_ylabel("force [kN]")
    ax.set_xlabel("time [s]")
    ax.set_ylim(0, max(300, r["force"].max() / 1e3 * 1.1))
    fig.align_ylabels(axs)
    fig.suptitle("T0 ledger: scripted cad_wl bucket pass through a soil pile", y=0.995)
    fig.tight_layout()
    save(fig, "ledger_pass.png")
    i = int(np.argmax(r["payload"]))
    print(f"  peak payload {r['payload'][i]:.2f} m3 at {r['t'][i]:.2f} s, spilled total "
          f"{r['spilled'][-1]:.2f}, pushed total {r['pushed'][-1]:.2f}, "
          f"max rel err {r['err'].max():.1e}, max |F| {r['force'].max() / 1e3:.0f} kN, "
          f"end payload {r['payload'][-1]:.3f}, outside {r['outside'][-1]:.3f}")


def fig_cut_section(data):
    t, _geom, _keys, _r, snaps, h_init = data
    xs = t.xs
    fig, axs = plt.subplots(3, 1, figsize=(8.2, 8.4), sharex=True)
    for ax, (k, s) in zip(axs, snaps.items()):
        ax.fill_between(xs, 0, s["after"], step="mid", color=SOIL, lw=0, zorder=1)
        cut = s["before"] - s["after"] > 1e-6
        ax.fill_between(xs, s["after"], s["before"], where=cut, step="mid", color=C[7],
                        alpha=0.55, lw=0, zorder=2, label="cut in the last 0.2 s")
        ax.plot(xs, h_init, color=INK2, lw=1.2, ls="--", label="pile before the pass", zorder=3)
        ax.step(xs, s["after"], where="mid", color=SOIL_DARK, lw=1.4, zorder=3,
                label="surface now")
        P = np.vstack([s["poly"], s["poly"][:1]])
        ax.fill(P[:, 0], P[:, 1], color=C[0], alpha=0.12, zorder=4)
        ax.plot(P[:, 0], P[:, 1], color=C[0], lw=2.0, zorder=5, label="bucket profile")
        ax.plot(*s["edge"][[0, 2]], "o", color=C[0], ms=8, zorder=6)
        ax.set_title(f"t = {s['t']:.1f} s ({s['phase']})", loc="left", fontsize=13)
        ax.set_aspect("equal")
        ax.set_ylim(-0.2, 2.6)
        ax.set_xlim(3.0, 11.0)
        ax.set_ylabel("z [m]")
    axs[0].legend(loc="upper right", fontsize=10.5, ncol=2)
    axs[-1].set_xlabel("x [m]  (section y = 0)")
    fig.tight_layout()
    save(fig, "cut_section.png")


# ------------------------------------------------------------------------------------------
# A02: tool profiles
def fig_bucket_profiles():
    from coaria.robots.wheel_loader import MODELS
    tools = [("cad_wl bucket", MODELS["cad_wl"].bucket)]
    cad = cad_site_specs()
    for name, label in (("cad_backhoe", "cad_backhoe bucket"),
                        ("cad_backhoe20", "cad_backhoe20 bucket"), ("cad_dozer", "cad_dozer blade")):
        if name in cad:
            tools.append((label, cad[name].tool.geometry))
    fig, axs = plt.subplots(2, 2, figsize=(8.2, 8.2))
    for ax, (label, g) in zip(axs.flat, tools):
        P = np.asarray(g.profile_xz)
        Q = np.vstack([P, P[:1]])
        ax.fill(Q[:, 0], Q[:, 1], color=C[0], alpha=0.15)
        ax.plot(Q[:, 0], Q[:, 1], color=C[0], lw=2)
        ax.plot(P[:, 0], P[:, 1], "o", color=C[0], ms=4)
        e, lp = np.asarray(g.edge_xz), np.asarray(g.lip_xz)
        ax.plot([e[0], lp[0]], [e[1], lp[1]], color=C[1], lw=2, ls="--")
        ax.plot(*e, "o", color=C[7], ms=9, zorder=5)
        ax.plot(*lp, "s", color=C[6], ms=8, zorder=5)
        span = float(np.ptp(P, axis=0).max())
        off = 0.06 * span
        ax.annotate("edge", e, xytext=(e[0] + off, e[1] - off), color=C[7], fontsize=12,
                    va="top")
        left = lp[0] < 0  # label away from the link-frame axes
        ax.annotate("lip", lp, xytext=(lp[0] + (-off if left else off), lp[1] + off * 0.3),
                    color=C[6], fontsize=12, ha="right" if left else "left")
        # frame axes at the link origin
        L = 0.22 * span
        for d, txt in (((L, 0), "x"), ((0, L), "z")):
            ax.annotate("", (d[0], d[1]), (0, 0),
                        arrowprops={"arrowstyle": "-|>", "color": INK, "lw": 1.5})
            ax.text(d[0] * 1.12, d[1] * 1.12, txt, fontsize=12, ha="center", va="center")
        ax.plot(0, 0, "+", color=INK, ms=10)
        ax.set_title(f"{label}\nV_struck {g.struck_capacity:.2f} m³, W {g.width:.2f} m, "
                     f"{g.mode}", fontsize=12.5)
        ax.set_aspect("equal")
        lo, hi = np.minimum(P.min(0), 0), np.maximum(P.max(0), 0)
        pad = 0.18 * span
        ax.set_xlim(lo[0] - pad, hi[0] + pad)
        ax.set_ylim(lo[1] - pad, hi[1] + pad)
        ax.tick_params(labelsize=11)
    for ax in axs[:, 0]:
        ax.set_ylabel("z [m] (link frame)")
    for ax in axs[1]:
        ax.set_xlabel("x [m] (link frame)")
    for ax in axs.flat[len(tools):]:
        ax.axis("off")
    fig.tight_layout()
    save(fig, "bucket_profiles.png")


# ------------------------------------------------------------------------------------------
# A04: capacity vs curl
def fig_capacity():
    from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain
    geom = cad_wl_bucket()
    o = np.array([5.0, 0.0, 1.5])
    pitches = np.radians(np.linspace(-60, 60, 241))
    curves = {}
    for label, level in (("free (no pile in front)", None), ("pile surface at origin z", 0.0),
                         ("pile surface 0.4 m above origin", 0.4)):
        t = HeightfieldTerrain(10.0, 6.0, 0.1, (0.0, -3.0), MATERIALS["soil"])
        if level is not None:
            t.height[:] = o[2] + level
        c = [t.bucket_capacity(geom, BucketPose(o, rot_y(p))) for p in pitches]
        curves[label] = np.asarray(c)
    deg = np.degrees(pitches)
    fig, ax = plt.subplots(figsize=(8.2, 6.0))
    free = curves["free (no pile in front)"]
    ax.plot(deg, free, color=INK, lw=2.4, label="C_free (struck + heap)")
    for (label, c), col in zip(list(curves.items())[1:], (C[0], C[1])):
        ax.plot(deg, c, color=col, lw=2, ls="--", label=f"C, {label}")
    c = curves["pile surface 0.4 m above origin"]
    ax.fill_between(deg, free, c, where=c > free + 1e-9, color=C[1], alpha=0.10, lw=0)
    ax.axhline(geom.struck_capacity, color=INK2, lw=1.2, ls=":")
    ax.text(5, geom.struck_capacity + 0.06, f"V_struck {geom.struck_capacity:.2f} m³",
            color=INK2, fontsize=11.5)
    ax.text(-22, 0.9, "between C_free and a dashed curve:\nburied (confined > free),\n"
            "no forward spill", fontsize=11.5, color=INK2, ha="center")
    ax.set_xlabel("bucket attitude about y [deg]  (0: floor level, + curl, - dump)")
    ax.set_ylabel("capacity [m³]")
    ax.set_xlim(-60, 60)
    ax.set_ylim(0, 1.15 * max(float(c.max()) for c in curves.values()))
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.17), ncol=1, fontsize=11.5)
    ax.set_title("cad_wl bucket capacity vs attitude (bucket_capacity)")
    fig.tight_layout()
    save(fig, "capacity_vs_pitch.png")


# ------------------------------------------------------------------------------------------
# A05: tool modes
def fig_tool_modes():
    from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain
    base = cad_wl_bucket()
    layer, depth, pitch, dt = 0.4, 0.3, -0.05, 0.01
    R = rot_y(pitch)
    ez = (R @ np.array([base.edge_xz[0], 0.0, base.edge_xz[1]]))[2]
    oz = layer - depth - ez
    runs = {}
    for mode in ("attitude", "drive", "push"):
        g = dataclasses.replace(base, mode=mode)
        t = HeightfieldTerrain(14.0, 8.0, 0.1, (0.0, -4.0), MATERIALS["soil"])
        t.height[:] = layer
        h0 = t.height.copy()
        for k in range(601):  # 1 m/s for 6 s
            o = np.array([1.0 + k * dt, 0.0, oz])
            e = o + R @ np.array([g.edge_xz[0], 0.0, g.edge_xz[1]])
            rep = t.interact(g, BucketPose(o, R, np.array([1.0, 0.0, 0.0])), dt)
            if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
                t.relax_local(e, half=3.0)
            if k % 5 == 0:
                t.relax(iterations=2)
        berm = float(np.maximum(t.height - h0, 0).sum()) * t.cell_area
        runs[mode] = (t, h0, t.payload_volume, berm, posed_xz(g, o, R))
        print(f"  {mode}: payload {t.payload_volume:.2f} m3, berm {berm:.2f} m3")
    fig = plt.figure(figsize=(8.4, 6.6))
    gs = fig.add_gridspec(2, 3, height_ratios=[1.3, 1], hspace=0.3, wspace=0.08)
    lim = 0.6
    for i, (mode, (t, h0, pay, berm, _)) in enumerate(runs.items()):
        ax = fig.add_subplot(gs[0, i])
        d = (t.height - h0).T
        im = ax.imshow(d, origin="lower", cmap="RdBu", vmin=-lim, vmax=lim,
                       extent=(t.x0, t.x0 + t.nx * t.cell, t.y0, t.y0 + t.ny * t.cell))
        ax.set_xlim(3, 11)
        ax.set_ylim(-3, 3)
        ax.set_title(f"{mode}\npayload {pay:.1f} m³\nberm {berm:.1f} m³", fontsize=12.5)
        ax.grid(False)
        ax.set_xlabel("x [m]")
        if i:
            ax.set_yticklabels([])
        else:
            ax.set_ylabel("y [m]")
    cax = fig.add_axes([0.92, 0.52, 0.015, 0.30])
    cb = fig.colorbar(im, cax=cax)
    cb.set_label("Δh [m]  (red cut, blue added)", fontsize=11)
    ax = fig.add_subplot(gs[1, :])
    t, h0, _, _, poly = runs["push"]
    j0 = int((0.0 - t.y0) / t.cell)
    ax.fill_between(t.xs, 0, t.height[:, j0], step="mid", color=SOIL, lw=0)
    ax.step(t.xs, t.height[:, j0], where="mid", color=SOIL_DARK, lw=1.4,
            label="push: section y = 0")
    ax.axhline(layer, color=INK2, lw=1.2, ls="--", label="surface before")
    P = np.vstack([poly, poly[:1]])
    ax.plot(P[:, 0], P[:, 1], color=C[0], lw=2, label="tool at the end")
    # repose slope reference from the berm crest
    k = int(np.argmax(t.height[:, j0]))
    xc, zc = t.xs[k], t.height[k, j0]
    tan = np.tan(np.radians(t.material.repose_angle_deg))
    xr = np.linspace(xc, xc + (zc - layer) / tan, 10)
    ax.plot(xr, zc - tan * (xr - xc), color=C[7], lw=2, ls=":",
            label=f"tan φ ({t.material.repose_angle_deg:.0f}°) from the crest")
    ax.set_aspect("equal")
    ax.set_xlim(4, 12)
    ax.set_ylim(-0.2, zc + 1.1)
    ax.set_xlabel("x [m]")
    ax.set_ylabel("z [m]")
    ax.legend(loc="upper right", fontsize=10.5, ncol=2)
    fig.suptitle("Same straight cut (cad_wl bucket, 0.3 m deep, 1 m/s, 6 s), three modes",
                 y=0.99, fontsize=13.5)
    save(fig, "tool_modes.png")


# ------------------------------------------------------------------------------------------
# A08: relaxation
def fig_relax():
    from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain

    def column():
        t = HeightfieldTerrain(6.0, 6.0, 0.1, (-3.0, -3.0), MATERIALS["soil"],
                               relaxation="axis")
        c = t.nx // 2
        t.height[c - 5:c + 5, c - 5:c + 5] = 1.0  # 1 m x 1 m column, 1 m high
        return t

    def max_slope(t):
        return max(np.abs(np.diff(t.height, axis=0)).max(),
                   np.abs(np.diff(t.height, axis=1)).max()) / t.cell

    tan = np.tan(np.radians(MATERIALS["soil"].repose_angle_deg))
    tg = column()
    v0 = tg.total_volume()
    j0 = tg.ny // 2
    snaps, slope_g, err = {0: tg.height[:, j0].copy()}, [max_slope(tg)], 0.0
    for k in range(1, 201):
        tg.relax()  # 2 iterations, r = 0.25
        slope_g.append(max_slope(tg))
        err = max(err, abs(tg.total_volume() - v0) / v0)
        if k in (1, 5, 50):
            snaps[k] = tg.height[:, j0].copy()
    tl = column()
    slope_l, loc = [max_slope(tl)], {}
    for k in range(1, 201):
        tl.relax_local((0.0, 0.0), half=3.0)  # up to 12 iterations, r = 0.4
        slope_l.append(max_slope(tl))
        err = max(err, abs(tl.total_volume() - v0) / v0)
        if k in (1,):
            loc[k] = tl.height[:, j0].copy()
    fig, axs = plt.subplots(2, 1, figsize=(8.2, 8.0), gridspec_kw={"height_ratios": [1.2, 1]})
    ax = axs[0]
    xs = tg.xs
    for (k, h), col in zip(snaps.items(), (INK2, C[0], C[2], C[6])):
        ax.step(xs, h, where="mid", color=col, lw=2, label=f"relax() x{k}")
    for (k, h), ls in zip(loc.items(), ("--", ":")):
        ax.step(xs, h, where="mid", color=C[1], lw=2, ls=ls, label=f"relax_local() x{k}")
    hz = snaps[50]
    kc = int(np.argmax(hz))
    xc, zc = xs[kc] + tg.cell / 2, hz[kc]
    xr = np.array([xc, xc + zc / tan])
    ax.plot(xr, zc - tan * (xr - xc), color=C[7], lw=1.5, ls=(0, (4, 3)))
    ax.text(xr[1] - 0.1, 0.35, f"tan φ = {tan:.2f}", color=C[7], fontsize=11.5)
    ax.set_xlim(-1.6, 1.6)
    ax.set_ylim(0, 1.08)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]  (section y = 0, 1 m column at start)")
    ax.set_ylabel("z [m]")
    ax.legend(loc="upper left", fontsize=10.5, bbox_to_anchor=(1.0, 1.0))
    ax = axs[1]
    n = np.arange(len(slope_g))
    ax.plot(n, slope_g, color=C[0], label="relax() (r 0.25, 2 iterations / call)")
    ax.plot(n, slope_l, color=C[1], label="relax_local() (r 0.4, up to 12 / call)")
    ax.axhline(tan, color=C[7], lw=1.2, ls="--")
    ax.text(200, tan + 0.15, "tan φ", color=C[7], ha="right", fontsize=11.5)
    ax.set_xscale("log")
    ax.set_yscale("log")
    ax.set_xlim(1, 200)
    ax.set_xlabel("number of calls")
    ax.set_ylabel("max |slope| between cells")
    ax.legend(loc="upper right", fontsize=10.5)
    ax.text(0.3, 0.5, f"total volume: max relative change {err:.0e}", transform=ax.transAxes,
            fontsize=11, color=INK2)
    fig.tight_layout()
    save(fig, "relax.png")
    print(f"  slope after 200: global {slope_g[-1]:.3f}, local {slope_l[-1]:.3f}; err {err:.1e}")


# ------------------------------------------------------------------------------------------
# A11: truck bed load
def fig_vessel():
    from coaria.robots.dump_truck import CAD_TRUCK
    from coaria.terrain.heightfield import MATERIALS
    from coaria.terrain.vessel import VesselLoad
    s = CAD_TRUCK
    v = VesselLoad(s.bed_box, MATERIALS["soil"])
    half = cad_wl_bucket().width / 2 - 0.15  # spill line across the bucket width (_spill_sink)
    y_edge, dt, rate, pass_vol = 0.3, 0.01, 4.0, 3.0
    maps, cents = [], []
    for x_c in (0.9, -0.9):  # pass 1 at bed_x +0.9, pass 2 at -0.9 (truck_loading)
        a = np.array([x_c - half, y_edge])
        b = np.array([x_c + half, y_edge])
        lim = s.bed_x[1] - 0.15  # inner points (margin 0.05 + cell)
        a, b = np.clip(a, -lim, lim), np.clip(b, -lim, lim)
        left, k = pass_vol, 0
        while left > 1e-12 or k % 5:
            out = min(rate * dt, left)
            if out > 0:
                v.add_segment(a, b, out)
            left -= out
            if k % 5 == 0 and v.volume > 0:
                v.hf.relax(iterations=3, rate=0.3)  # genesis_wl terrain tick (20 Hz)
            k += 1
        for _ in range(40):  # 2 s more at 20 Hz before the next pass
            v.hf.relax(iterations=3, rate=0.3)
        maps.append(v.hf.height.copy() - v.floor)
        cents.append(v.centroid())
    (x0, x1), (y0, y1), _ = s.bed_box
    fig, axs = plt.subplots(2, 1, figsize=(8.2, 6.6))
    vmax = max(m.max() for m in maps)
    for i, (ax, m, c) in enumerate(zip(axs, maps, cents)):
        im = ax.imshow(m.T, origin="lower", extent=(x0, x1, y0, y1), cmap="YlOrBr", vmin=0,
                       vmax=vmax)
        ax.plot(c[0], c[1], "X", color=INK, ms=14, mec="white", mew=1.8)
        ax.annotate(f"centroid x {c[0]:+.2f} m, z {c[2]:.2f} m", (c[0], c[1]),
                    xytext=(0.02, 1.04), textcoords="axes fraction", fontsize=11.5, color=INK)
        for xc in (0.9, -0.9):
            ax.axvline(xc, color=INK2, lw=1, ls=":")
        ax.set_title(f"after pass {i + 1}   ({(i + 1) * pass_vol:.0f} m³ in the bed)",
                     loc="right", fontsize=12.5)
        ax.grid(False)
        ax.set_ylabel("bed y [m]")
    axs[-1].set_xlabel("bed x [m]  (dotted: aim points ±0.9 m)")
    fig.tight_layout()
    cb = fig.colorbar(im, ax=axs, shrink=0.8, pad=0.02)
    cb.set_label("load height above floor [m]")
    save(fig, "vessel_load.png")
    print(f"  bed volume {v.volume:.4f} m3 (deposited {2 * pass_vol})")


# ------------------------------------------------------------------------------------------
# A12: wheel support
def fig_wheel_support():
    from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain
    r_w = 0.8  # cad_wl wheel radius
    cases = []
    t = HeightfieldTerrain(12.0, 6.0, 0.1, (0.0, -3.0), MATERIALS["soil"])
    t.add_pile((7.0, 0.0), 3.0, 1.5, 0.5, 2.0)
    cases.append(("pile toe (wheel at x 4.3 m)", t, np.array([4.3, 0.2])))
    t2 = HeightfieldTerrain(12.0, 6.0, 0.1, (0.0, -3.0), MATERIALS["soil"])
    t2.height[t2.xs > 5.0, :] = 1.5  # a 1.5 m cut face (e.g. left by digging)
    cases.append(("1.5 m vertical face (wheel at x 4.9 m)", t2, np.array([4.9, 0.2])))
    fig, axs = plt.subplots(2, 1, figsize=(8.2, 7.6))
    s_ = np.linspace(-0.9, 0.9, 9)
    for ax, (title, t, c) in zip(axs, cases):
        f = np.array([1.0, 0.0])
        lat = np.array([-f[1], f[0]])
        X = c[0] + s_[:, None] * f[0] + np.array([-0.25, 0, 0.25])[None] * lat[0]
        Y = c[1] + s_[:, None] * f[1] + np.array([-0.25, 0, 0.25])[None] * lat[1]
        hs = t.heights_at(X, Y).max(axis=1)
        # genesis_wl._update_support
        sm = s_ - s_.mean()
        m = float((hs - hs.mean()) @ sm / (sm @ sm))
        a = float(hs.mean() + np.max(hs - (hs.mean() + m * sm)))
        a2, m2, _ = t.support_plane(c, f, 0.9, 0.25)
        assert abs(a - a2) < 1e-9 and abs(m - m2) < 1e-9
        th = np.arctan(np.clip(m, -0.9, 0.9))
        xs = np.linspace(c[0] - 2.5, c[0] + 2.5, 300)
        hline = t.heights_at(xs, np.full_like(xs, c[1]))
        ax.fill_between(xs, 0, hline, color=SOIL, lw=0, step="mid")
        ax.plot(c[0] + s_, hs, "o", color=INK, ms=7, label="9 samples (max of 3 columns)",
                zorder=5)
        ss = np.linspace(-1.1, 1.1, 2)
        ax.plot(c[0] + ss, hs.mean() + m * ss, color=C[0], lw=1.6, ls="--",
                label="least-squares line")
        ax.plot(c[0] + ss, a + m * ss, color=C[1], lw=1.6, ls=":", label="raised to cover all")
        # support box: top through (c, a) with pitch arctan(clip(m))
        u = np.array([np.cos(th), np.sin(th)])
        nrm = np.array([-np.sin(th), np.cos(th)])
        top = np.array([[c[0], a]]) + np.array([[-1.1], [1.1]]) * u
        box = np.vstack([top, top[::-1] - 0.5 * nrm])
        ax.fill(box[:, 0], box[:, 1], color=C[6], alpha=0.25, lw=0)
        ax.plot(top[:, 0], top[:, 1], color=C[6], lw=3, label="support box top")
        ax.text(0.02, 0.95, f"slope {m:.2f} → box pitch {np.degrees(th):.0f}°"
                + (" (clipped at 0.9)" if abs(m) > 0.9 else ""), transform=ax.transAxes,
                fontsize=12, va="top")
        wc = np.array([c[0], a]) + r_w * nrm
        ax.add_patch(plt.Circle(wc, r_w, fill=False, color=INK2, lw=1.5, ls="--"))
        ax.set_aspect("equal")
        ax.set_xlim(c[0] - 2.0, c[0] + 2.0)
        ax.set_ylim(-0.1, max(2.0, a + 2 * r_w + 0.1))
        ax.set_title(title, loc="left", fontsize=13)
        ax.set_ylabel("z [m]")
    axs[-1].set_xlabel("x along the wheel heading [m]  (dashed circle: wheel r 0.65 m)")
    fig.tight_layout(rect=(0, 0.07, 1, 1))
    h, lb = axs[0].get_legend_handles_labels()
    fig.legend(h, lb, loc="lower center", ncol=2, fontsize=11)
    save(fig, "wheel_support.png")


# ------------------------------------------------------------------------------------------
# A16 / A17: drive model
def _inputs(**kw):
    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
    v = list(S.neutral_inputs())
    for k, x in kw.items():
        v[S.input_index(k)] = x
    return tuple(v)


def fig_valve():
    from coaria.machines.wheel_loader import WheelLoaderDrive, WheelLoaderDriveParams
    p = WheelLoaderDriveParams()
    d = WheelLoaderDrive(p)
    u = np.linspace(-1, 1, 401)
    phi = [d._spool_flow(x) for x in u]
    # spool lag: boom lever step 0 -> 1 at t = 0.1 s
    d.reset()
    ts, sp, dt = [], [], 0.002
    for k in range(200):
        tt = k * dt
        d.update(_inputs(boom_lever=1.0 if tt >= 0.1 else 0.0), dt)
        ts.append(tt)
        sp.append(d.spool["boom"])
    # delivered flows, all levers full, settled engine
    flows = {}
    for label, acc in (("idle (800 rpm)", 0.0), ("full pedal (2100 rpm)", 1.0)):
        d.reset()
        for _ in range(500):
            out = d.update(_inputs(accelerator=acc, steering=1.0, boom_lever=1.0,
                                   bucket_lever=1.0), 0.01)
        flows[label] = (out.pump_flow, dict(out.flows), out.engine_speed)
    fig = plt.figure(figsize=(8.4, 8.4))
    gs = fig.add_gridspec(2, 2, height_ratios=[1, 1.15], hspace=0.45, wspace=0.3)
    ax = fig.add_subplot(gs[0, 0])
    ax.plot(u, phi, color=C[0])
    ax.axvspan(-p.dead_band, p.dead_band, color=GRID, lw=0)
    ax.text(0, 0.55, f"dead band\n±{p.dead_band}", ha="center", fontsize=11, color=INK2)
    ax.plot(u, u, color=INK2, lw=1, ls=":")
    ax.set_xlabel("spool position u")
    ax.set_ylabel("flow fraction φ(u)")
    ax.set_title(f"valve curve (γ {p.gain_exp})", fontsize=13)
    ax = fig.add_subplot(gs[0, 1])
    ts = np.asarray(ts)
    ax.plot(ts, [1.0 if x >= 0.1 else 0.0 for x in ts], color=INK2, lw=1.2, ls="--",
            label="lever")
    ax.plot(ts, sp, color=C[1], label="spool")
    ax.axvline(0.1 + p.valve_tau, color=C[1], lw=1, ls=":")
    ax.text(0.1 + p.valve_tau + 0.01, 0.2, f"τv {p.valve_tau} s", fontsize=11, color=C[1])
    ax.set_xlabel("time [s]")
    ax.set_title("spool lag (boom lever step)", fontsize=13)
    ax.legend(loc="lower right", fontsize=11)
    ax = fig.add_subplot(gs[1, :])
    ch = ("steering", "boom", "bucket")
    xb = np.arange(3)
    for i, ((label, (qp, fl, rpm)), col) in enumerate(zip(flows.items(), (C[0], C[1]))):
        vals = [abs(fl[c]) for c in ch]
        ax.bar(xb + (i - 0.5) * 0.36, vals, 0.34, color=col,
               label=f"{label}: pump {qp:.0f} L/min")
        for x, val in zip(xb + (i - 0.5) * 0.36, vals):
            ax.text(x, val + 3, f"{val:.0f}", ha="center", fontsize=11)
    for x, c in zip(xb, ch):
        ax.plot([x - 0.4, x + 0.4], [p.full_flow[c]] * 2, color=INK, lw=1.5, ls="--")
    ax.text(2.42, p.full_flow["bucket"], "full-lever\ndemand", fontsize=10.5, va="center",
            color=INK)
    ax.set_xticks(xb, ["steering\n(priority)", "boom", "bucket"])
    ax.set_ylabel("delivered flow [L/min]")
    ax.set_ylim(0, 275)
    ax.set_xlim(-0.6, 2.85)
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper left", fontsize=11)
    ax.set_title("all three levers full: steering first, the rest shared by demand",
                 fontsize=13)
    save(fig, "drive_valve_flow.png")
    for k, (qp, fl, rpm) in flows.items():
        print(f"  {k}: rpm {rpm:.0f}, pump {qp:.1f}, flows " +
              ", ".join(f"{c} {fl[c]:.1f}" for c in ch))


def fig_traction():
    from coaria.machines.wheel_loader import WheelLoaderDrive, WheelLoaderDriveParams
    p = WheelLoaderDriveParams()
    d = WheelLoaderDrive(p)
    v = np.linspace(-1, 12, 261)
    fig, axs = plt.subplots(1, 2, figsize=(8.6, 4.6), gridspec_kw={"width_ratios": [1.2, 1]})
    ax = axs[0]
    for acc, col in zip((0.0, 0.5, 1.0), (C[2], C[1], C[0])):
        d.reset()
        for _ in range(600):
            d.update(_inputs(accelerator=acc, direction=1.0), 0.01)
        F = [d.update(_inputs(accelerator=acc, direction=1.0), 1e-9, vehicle_speed=x)
             .tractive_force for x in v]
        ax.plot(v, np.asarray(F) / 1e3, color=col,
                label=f"accelerator {acc:g}" + (" (creep)" if acc == 0 else ""))
    ax.axhline(p.brake_force / 1e3, color=C[7], lw=1.4, ls="--")
    ax.text(11.8, p.brake_force / 1e3 + 3, "full brake", ha="right", color=C[7], fontsize=11)
    fr = p.rolling_coeff * p.mass * 9.81 / 1e3
    ax.axhline(fr, color=INK2, lw=1.4, ls=":")
    ax.text(11.8, fr + 5, f"rolling {fr:.1f} kN", ha="right", color=INK2, fontsize=11)
    ax.set_xlabel("vehicle speed [m/s]")
    ax.set_ylabel("force [kN]")
    ax.set_title("tractive force, forward", fontsize=13)
    ax.set_xlim(-1, 12)
    ax.set_ylim(0, 200)
    ax.legend(loc="upper right", fontsize=10.5, bbox_to_anchor=(1.0, 0.92))
    ax = axs[1]
    for label, extra, loads, col in (("no hydraulic load", {}, None, C[0]),
                                     ("boom + bucket at relief", {"boom_lever": 1.0,
                                      "bucket_lever": 1.0}, {"boom": 1.0, "bucket": 1.0}, C[1])):
        d.reset()
        ts, rpm = [], []
        for k in range(500):
            tt = k * 0.01
            out = d.update(_inputs(accelerator=1.0 if tt >= 0.5 else 0.0, **extra), 0.01,
                           loads=loads)
            ts.append(tt)
            rpm.append(out.engine_speed)
        ax.plot(ts, rpm, color=col, label=label)
    ax.axhline(p.max_rpm, color=INK2, lw=1, ls=":")
    ax.text(4.9, p.max_rpm - 70, f"droop up to {p.droop_rpm:.0f} rpm", ha="right",
            color=C[1], fontsize=11, va="top")
    ax.set_xlabel("time [s]  (pedal 0 → 1 at 0.5 s)")
    ax.set_ylabel("engine speed [rpm]")
    ax.set_title(f"engine response (τe {p.engine_tau} s)", fontsize=13)
    ax.legend(loc="lower right", fontsize=10.5)
    fig.tight_layout()
    save(fig, "drive_traction_engine.png")


# ------------------------------------------------------------------------------------------
# A19: camera image post-processing
def fig_camera_model():
    from PIL import Image

    from coaria.rendering.camera_model import CameraModel, CameraModelRanges
    # the published image is a 2 x 2 grid of four cameras: take one camera (bottom left)
    full = np.asarray(Image.open(ROOT / "docs/images/wl_cad_wl_crowd.jpg").convert("RGB"))
    hh, ww = full.shape[0] // 2, full.shape[1] // 2
    src = np.ascontiguousarray(full[hh:2 * hh, 0:ww])
    tiles = [("input render", src),
             ("mild, nominal", CameraModel(CameraModelRanges.mild().nominal(),
                                           rng=np.random.default_rng(0)).process(src))]
    for seed in (1, 2):
        rng = np.random.default_rng(seed)
        p = CameraModelRanges.full().sample(rng)
        im = CameraModel(p, rng=np.random.default_rng(seed + 100)).process(src)
        tiles.append(((f"full, draw {seed}: EV {p.exposure_ev:+.2f}, k1 {p.k1:.3f}, "
                      f"R/B {p.wb_gain[0]:.2f}/{p.wb_gain[2]:.2f}"), im))
    from PIL import ImageDraw, ImageFont
    h, w = src.shape[:2]
    canvas = Image.new("RGB", (2 * w + 8, 2 * h + 8), "white")
    try:
        font = ImageFont.truetype("DejaVuSans.ttf", 22)
    except OSError:
        font = ImageFont.load_default()
    for k, (label, im) in enumerate(tiles):
        t = Image.fromarray(im).resize((w, h), Image.LANCZOS)
        dr = ImageDraw.Draw(t)
        bb = dr.textbbox((10, 8), label, font=font)
        dr.rectangle((bb[0] - 6, bb[1] - 4, bb[2] + 6, bb[3] + 4), fill=(0, 0, 0))
        dr.text((10, 8), label, fill="white", font=font)
        canvas.paste(t, ((k % 2) * (w + 8), (k // 2) * (h + 8)))
    if canvas.width > 1280:  # keep renders <= 1280 px wide
        canvas = canvas.resize((1280, round(canvas.height * 1280 / canvas.width)), Image.LANCZOS)
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / "camera_model_variants.jpg"
    canvas.save(p, quality=85, optimize=True)
    print(f"{p.relative_to(ROOT)}  {p.stat().st_size / 1024:.0f} KB")


# ------------------------------------------------------------------------------------------
# A21: backhoe IK
def _excavator_ik():
    from coaria.policies.site_scripts import ExcavatorIK, ExcavatorScenario
    spec = cad_site_specs()["cad_backhoe"]
    ik = ExcavatorIK(spec)
    # cad_backhoe scenario (backends/site_scenarios.py), first cycle, drag phase path
    sc = ExcavatorScenario(pile_center=(3.6, 0.0), pile_radius=2.0, pile_height=1.1,
                           pile_top_radius=0.5, dump_r=3.2, dump_z=2.3, depth0=0.25,
                           depth_step=0.2, dig_r0=3.9, dig_r1=2.2, dig_speed=0.5, size=0.55,
                           bucket_angles=(-0.2, 1.0, 1.6, -0.6, 1.4), home_rz=(2.6, 1.4))
    k = sc.size

    def surface(r):
        dd = abs(r - sc.pile_center[0])
        return sc.pile_height * float(np.clip((sc.pile_radius - dd)
                                              / (sc.pile_radius - sc.pile_top_radius), 0, 1))

    L = sc.dig_r0 - 0.1 * k - sc.dig_r1
    q = np.array([0.4, -0.6, 1.2])  # init_joints of the scenario
    out = []
    for f in np.linspace(0, 1, 5):
        r = sc.dig_r0 - 0.1 * k - f * L
        z = max(surface(r + 0.6 * k) - sc.depth0 + 0.9 * k - 0.2 * k * f, 0.6 * k)
        b = sc.bucket_angles[0] + (sc.bucket_angles[1] - sc.bucket_angles[0]) * f
        q = ik.solve(r, z, b, q)
        _, pin = ik.fk(q)
        out.append((r, z, q.copy(), pin))
    return spec, ik, out, surface


def fig_excavator_ik_plot():
    spec, ik, sols, surface = _excavator_ik()
    kin = ik.k
    j = spec.joints
    geom = spec.tool.geometry
    child = {r: kin.joints[j[r]].child for r in ("boom", "arm", "bucket")}
    fig, ax = plt.subplots(figsize=(8.2, 6.8))
    rr = np.linspace(-0.5, 6.0, 300)
    ax.fill_between(rr, 0, [surface(x) for x in rr], color=SOIL, lw=0, alpha=0.8)
    ax.axhline(0, color=SOIL_DARK, lw=1)
    cols = [C[0], C[2], C[5], C[1], C[6]]
    for i, ((r, z, q, pin), col) in enumerate(zip(sols, cols)):
        d = {j["boom"]: q[0], j["arm"]: q[1], j["bucket"]: q[2]}
        pts = [kin.link_transform(child[n], d)[:3, 3][[0, 2]] for n in ("boom", "arm", "bucket")]
        Tb = kin.link_transform(child["bucket"], d)
        P = np.asarray(geom.profile_xz)
        W = (np.stack([P[:, 0], np.zeros(len(P)), P[:, 1], np.ones(len(P))], 1) @ Tb.T)[:, [0, 2]]
        W = np.vstack([W, W[:1]])
        pts = np.asarray(pts)
        ax.plot(pts[:, 0], pts[:, 1], "-o", color=col, lw=3, ms=6, alpha=0.9,
                label=f"{i + 1}: r {r:.2f}, z {z:.2f} m (err {np.hypot(*(pin - [r, z])) * 1e3:.1f} mm)")
        ax.plot(W[:, 0], W[:, 1], color=col, lw=1.6)
        ax.plot(r, z, "x", color=INK, ms=11, mew=2.2, zorder=6)
    ax.plot([], [], "x", color=INK, ms=11, mew=2.2, label="bucket pin target")
    ax.set_aspect("equal")
    ax.set_xlim(-0.6, 5.2)
    ax.set_ylim(-0.3, 3.0)
    ax.set_xlabel("r [m] from the swing axis")
    ax.set_ylabel("z [m]")
    ax.legend(loc="upper center", fontsize=10.5, bbox_to_anchor=(0.5, -0.14), ncol=2)
    ax.set_title("cad_backhoe: ExcavatorIK along the drag\n(joints boom - arm - bucket pin, "
                 "bucket outline)", fontsize=13)
    fig.tight_layout()
    save(fig, "excavator_ik.png")
    for r, z, q, pin in sols:
        print(f"  target ({r:.2f}, {z:.2f}) pin ({pin[0]:.3f}, {pin[1]:.3f}) q {np.round(q, 3)}")


# ------------------------------------------------------------------------------------------
# A23: TargetTracker on the Mock
def fig_tracker_step():
    from coaria.backends.mock_machine import MockMachineBackend
    from coaria.control import TargetTracker
    from coaria.core.contracts import Action
    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
    be = MockMachineBackend()
    be.connect()
    obs = be.observe()
    tr = TargetTracker()
    period = 20_000_000

    def target(tt):
        v = 1.5 if 1 <= tt < 9 else (-1.0 if 9 <= tt < 16 else 0.0)
        art = 0.4 if 3 <= tt < 12 else 0.0  # below the Mock limit (ARTICULATION_LIMIT_RAD, 40 deg)
        boom = 0.2 if 2 <= tt < 5 else (-0.2 if 6 <= tt < 9 else 0.0)
        return v, art, boom, 0.0

    log = []
    for n in range(int(20 / 0.02)):
        st = obs.stamp
        tt = st.ns / 1e9
        a = Action(st, st.ns + 1_000_000_000, n + 1, *target(tt))
        cmd = tr.command(obs.machine, a)
        be.send_command(cmd)
        o = S.named(obs.machine.values, outputs=True)
        log.append((tt, *target(tt), o["vehicle_speed"], o["articulation_angle"],
                    o["boom_angle"], tr.last["boom_rate_est"], tr.last["accelerator"],
                    tr.last["service_brake"], tr.last["direction"], tr.last["boom_lever"]))
        obs = be.step(period // be.tick_ns)
    L = np.asarray(log)
    t = L[:, 0]
    fig, axs = plt.subplots(4, 1, figsize=(8.2, 9.6), sharex=True)
    ax = axs[0]
    ax.plot(t, L[:, 1], color=INK2, lw=1.6, ls="--", label="target")
    ax.plot(t, L[:, 5], color=C[0], label="Mock")
    ax.set_ylabel("speed [m/s]")
    ax.legend(loc="upper right", fontsize=10.5)
    k = int(np.argmax(L[:, 5]))
    ax.annotate(f"step overshoot {L[k, 5] - 1.5:+.2f}", (t[k], L[k, 5]), xytext=(0.0, -0.9),
                fontsize=11, arrowprops={"arrowstyle": "-", "color": INK2})
    w = (t > 3) & (t < 5)
    k2 = int(np.flatnonzero(w)[np.argmax(L[w, 5])])
    ax.annotate(f"engine up for boom flow {L[k2, 5] - 1.5:+.2f}", (t[k2], L[k2, 5]),
                xytext=(3.2, 0.55), fontsize=11, arrowprops={"arrowstyle": "-", "color": INK2})
    ax.set_ylim(-1.6, 2.4)
    ax = axs[1]
    ax.plot(t, L[:, 2], color=INK2, lw=1.6, ls="--")
    ax.plot(t, L[:, 6], color=C[2])
    ax.set_ylabel("articulation\n[rad]")
    ax = axs[2]
    ax.plot(t, L[:, 3], color=INK2, lw=1.6, ls="--")
    ax.plot(t, L[:, 8], color=C[6])
    ax.set_ylabel("boom rate\n[rad/s]")
    ax = axs[3]
    ax.plot(t, L[:, 9], color=C[0], lw=1.6, label="accelerator")
    ax.plot(t, L[:, 10], color=C[7], lw=1.6, label="brake")
    ax.step(t, L[:, 11], where="post", color=INK, lw=1.4, ls=":", label="direction")
    ax.plot(t, L[:, 12], color=C[6], lw=1.4, ls="--", label="boom lever")
    ax.set_ylabel("inputs")
    ax.set_ylim(-1.15, 1.15)
    ax.legend(loc="upper center", ncol=4, fontsize=10.5, bbox_to_anchor=(0.5, -0.32))
    ax.set_xlabel("time [s]  (control 50 Hz, Mock 100 Hz)")
    # brake before reverse
    kb = np.flatnonzero((t >= 9) & (t < 12) & (L[:, 11] == 0) & (L[:, 10] > 0))
    if len(kb):
        for a_ in axs:
            a_.axvspan(t[kb[0]], t[kb[-1]] + 0.02, color=C[7], alpha=0.25, lw=0)
        axs[3].annotate("neutral + brake before reverse", (t[kb[-1]], 0.62),
                        xytext=(10.5, 0.55), fontsize=10.5, color=C[7],
                        arrowprops={"arrowstyle": "-", "color": C[7]})
    fig.align_ylabels(axs)
    fig.tight_layout()
    save(fig, "tracker_step_mock.png")
    print(f"  max speed {L[:, 5].max():.3f}; final speed {L[-1, 5]:.3f}")


# ------------------------------------------------------------------------------------------
# A11.1: machine-level response of the Genesis cad_wl (scripts/measure_machine_response.py CSV)
CAD_WL_DRIVE_MASS = 20526.1  # kg, measure_machine_response.py "drive model mass"


def fig_machine_response():
    from coaria.backends.mock_machine import MockMachineBackend
    from coaria.core.machine import WHEEL_LOADER_SCHEMA as S
    from coaria.machines.wheel_loader import WheelLoaderDriveParams
    with open(ROOT / "docs/bench/machine_response_cad_wl.csv", newline="") as fh:
        rows = list(csv.DictReader(fh))
    tests = {}
    for r in rows:
        tests.setdefault(r["test"], []).append(r)
    IN = [c.name for c in S.inputs]
    # measure_machine_response.py gives the mock the Genesis drive parameters: URDF mass
    # (printed by that script)
    params = WheelLoaderDriveParams(mass=CAD_WL_DRIVE_MASS)

    def replay(rs):
        m = MockMachineBackend(tick_ns=10_000_000, params=params)
        m.connect()
        obs = m.observe()
        out = []
        for seq, r in enumerate(rs, 1):
            st = obs.stamp
            vals = {c: float(r[f"in_{c}"]) for c in IN}
            m.send_command(S.command(st, st.ns + 100_000_000, seq, **vals))
            obs = m.step(2)  # 20 ms at 100 Hz
            out.append(S.named(obs.machine.values, outputs=True))
        return out

    panels = [("accelerator_step", "vehicle_speed", "accelerator step (forward, full pedal)",
               "speed [m/s]"),
              ("service_brake", "vehicle_speed", "service brake from 5 m/s", "speed [m/s]"),
              ("boom_raise", "boom_angle", "boom lever +1 then release", "boom [rad]"),
              ("steering_left", "articulation_angle", "steering +1 (standing)",
               "articulation [rad]")]
    fig, axs = plt.subplots(2, 2, figsize=(8.4, 7.2))
    for ax, (name, out, title, yl) in zip(axs.flat, panels):
        rs = tests[name]
        t = np.array([float(r["t"]) for r in rs])
        g = np.array([float(r[out]) for r in rs])
        mk = np.array([o[out] for o in replay(rs)])
        ph = np.array([int(r["phase"]) for r in rs])
        t0 = t[np.argmax(ph >= 1)] - 0.02
        ax.plot(t - t0, g, color=C[0], lw=2.2, label="Genesis cad_wl (CPU)")
        ax.plot(t - t0, mk, color=C[1], lw=2, ls="--", label="Mock (point mass)")
        if name == "boom_raise":
            t2 = t[np.argmax(ph >= 2)] - 0.02 - t0
            ax.axvline(t2, color=INK2, lw=1, ls=":")
            ax.text(t2 + 0.05, 0.05, "release", color=INK2, fontsize=11)
        ax.axvline(0, color=INK2, lw=1, ls=":")
        ax.set_title(title, fontsize=12.5)
        ax.set_ylabel(yl)
        ax.set_xlabel("time from the step [s]")
    axs[0, 0].legend(loc="lower right", fontsize=10.5)
    fig.tight_layout()
    save(fig, "machine_response_cad_wl.png")


# ------------------------------------------------------------------------------------------
# tracker overshoot on the Genesis cad_wl (scripts/measure_tracker_overshoot.py CSV)
def fig_tracker_overshoot():
    """Travel feedforward (force demand + engine model): 0.8 m/s with the boom raised (20 Hz).

    Uses the ``label == "after"`` rows of the bench CSV (the current tracker).
    """
    with open(ROOT / "docs/bench/tracker_overshoot_cad_wl.csv", newline="") as fh:
        rows = [r for r in csv.DictReader(fh)
                if r["case"] == "drive+boom" and r["label"] == "after"]

    def col(backend, key):
        rs = [r for r in rows if r["backend"] == backend]
        return np.array([float(r["t"]) for r in rs]), np.array([float(r[key]) for r in rs])

    fig, axs = plt.subplots(2, 1, figsize=(5.6, 6.4), sharex=True)
    ax = axs[0]
    t, vt = col("genesis", "v_target")
    ax.plot(t, vt, color=INK2, lw=1.6, ls="--", label="target")
    t, vb = col("genesis", "v_base")
    ax.plot(t, vb, color=C[0], lw=2.2, label="Genesis cad_wl: base link (true)")
    t, vw = col("genesis", "v_wheel")
    ax.plot(t, vw, color=C[2], lw=1.4, ls="-.", label="Genesis cad_wl: wheel speed (feedback)")
    tm, vm = col("mock", "v_wheel")
    ax.plot(tm, vm, color=C[1], lw=1.6, ls=":", label="Mock")
    k = int(np.argmax(vb))
    ax.annotate(f"peak {vb[k]:.2f} m/s", (t[k], vb[k]), xytext=(t[k] + 1.0, vb[k] + 0.08),
                fontsize=11, arrowprops={"arrowstyle": "-", "color": INK2})
    ax.set_title("tracker: force demand + engine model", fontsize=12.5)
    ax.set_ylim(-0.05, 1.45)
    ax = axs[1]
    for key, c_, ls, name in (("accelerator", C[0], "-", "accelerator"),
                              ("acc_hyd", C[6], "--", "engine for boom flow"),
                              ("service_brake", C[7], "-", "brake")):
        t, y = col("genesis", key)
        ax.plot(t, y, color=c_, lw=1.6, ls=ls, label=name)
    ax.set_xlabel("time [s]  (tracker 20 Hz)")
    axs[0].set_ylabel("speed [m/s]")
    axs[1].set_ylabel("inputs (Genesis)")
    axs[0].legend(loc="lower right", fontsize=9.5)
    axs[1].legend(loc="center right", fontsize=9.5)
    fig.align_ylabels(axs)
    fig.tight_layout()
    save(fig, "tracker_overshoot_cad_wl.png")


# ------------------------------------------------------------------------------------------
# joint_rate command into the pile (scripts/measure_dig_stall.py, Genesis cad_wl CSV)
def fig_dig_stall():
    cases = [("soil", "soil, pile 2.2 m, edge 1.0 m in"),
             ("soil_high", "soil, pile 3.5 m, edge 2.5 m in")]
    fig, axs = plt.subplots(5, 2, figsize=(11.5, 12.5), sharex="col")
    for col, (name, title) in enumerate(cases):
        with open(ROOT / f"docs/bench/dig_stall_cad_wl/{name}.csv", newline="") as fh:
            rows = list(csv.DictReader(fh))
        ph = np.array([r["phase"] for r in rows])
        a = {k: np.array([float(r[k]) for r in rows]) for k in rows[0] if k != "phase"}
        t0 = a["t"][np.argmax(ph == "curl")]
        sel = a["t"] >= t0 - 2.0
        t = a["t"][sel] - t0
        v = {k: x[sel] for k, x in a.items()}
        phs = ph[sel]
        bounds = [(t[0], "approach")] + [(t[i], phs[i]) for i in range(1, len(t))
                                         if phs[i] != phs[i - 1]] + [(t[-1], "")]
        for i, ax in enumerate(axs[:, col]):
            for (x0, p), (x1, _) in itertools.pairwise(bounds):
                ax.axvspan(x0, x1, color=PHASE_COL.get("lift" if p == "raise" else p, "#f5f5f5"),
                           lw=0, zorder=0)
                if i == 0:
                    ax.text(0.5 * (x0 + x1), 1.02, p, transform=ax.get_xaxis_transform(),
                            ha="center", va="bottom", fontsize=11, color=INK2)
        ax = axs[0, col]
        ax.plot(t, v["cmd_bucket"], color=C[0], lw=1.5, ls="--", label="bucket_rate command")
        ax.plot(t, v["dq_bucket"], color=C[0], lw=1.2, label="bucket rate (sim)")
        ax.plot(t, v["cmd_boom"], color=C[1], lw=1.5, ls="--", label="boom_rate command")
        ax.plot(t, v["dq_boom"], color=C[1], lw=1.2, label="boom rate (sim)")
        ax.set_ylabel("joint rate [rad/s]")
        ax.set_title(title, fontsize=12.5, pad=22)
        ax = axs[1, col]
        ax.plot(t, v["pump_bar"], color=C[6], lw=1.2, label="pump pressure (estimate)")
        ax.axhline(280, color=C[7], lw=1, ls=":")
        ax.text(t[0] + 0.1, 283, "relief 280 bar", color=INK2, fontsize=10.5, va="bottom")
        ax.set_ylim(0, 320)
        ax.set_ylabel("pressure [bar]")
        ax = axs[2, col]
        ax.plot(t, v["F_total"] / 1e3, color=INK, lw=1.2, label="total (before clamp)")
        ax.plot(t, v["F_cut"] / 1e3, color=C[2], lw=1.2, label="cut + fill")
        ax.plot(t, v["F_passive"] / 1e3, color=C[3], lw=1.2, label="passive")
        ax.axhline(250, color=C[7], lw=1, ls=":")
        ax.text(t[-1] - 0.1, 253, "clamp 250 kN", color=INK2, fontsize=10.5, va="bottom",
                ha="right")
        ax.set_ylabel("T0 resistance [kN]")
        ax = axs[3, col]
        ax.plot(t, v["bucket"], color=C[0], lw=1.6, label="bucket angle")
        ax.plot(t, v["boom"], color=C[1], lw=1.6, label="boom angle")
        ax.axhline(0.698, color=C[0], lw=1, ls=":")  # cad_wl bucket limit (URDF)
        ax.set_ylabel("angle [rad]")
        ax = axs[4, col]
        ax.plot(t, v["vehicle_speed"], color=C[5], lw=1.2, label="vehicle speed")
        ax.plot(t, v["cmd_travel"], color=C[5], lw=1.5, ls="--", label="travel_speed command")
        ax.plot(t, v["payload_m3"], color=SOIL_DARK, lw=1.6, label="T0 payload [m3]")
        ax.set_ylabel("m/s, m3")
        ax.set_xlabel("time from the curl command [s]")
    for i in range(5):
        axs[i, 1].legend(loc="upper left", bbox_to_anchor=(1.01, 1.0), fontsize=10)
    fig.tight_layout()
    save(fig, "joint_rate_dig_stall.png")


FIGS = {
    "bucket_profiles": fig_bucket_profiles, "capacity": fig_capacity,
    "tool_modes": fig_tool_modes, "relax": fig_relax, "vessel": fig_vessel,
    "wheel_support": fig_wheel_support, "valve": fig_valve, "traction": fig_traction,
    "camera_model": fig_camera_model, "excavator_ik": fig_excavator_ik_plot,
    "tracker_step": fig_tracker_step, "machine_response": fig_machine_response,
    "tracker_overshoot": fig_tracker_overshoot, "dig_stall": fig_dig_stall,
}


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("names", nargs="*",
                    help="ledger, cut_section, " + ", ".join(FIGS) + " (default: all)")
    args = ap.parse_args()
    names = args.names or ["ledger", "cut_section", *FIGS]
    if {"ledger", "cut_section"} & set(names):
        data = bucket_pass()
        if "ledger" in names:
            fig_ledger(data)
        if "cut_section" in names:
            fig_cut_section(data)
    for n in names:
        if n in FIGS:
            FIGS[n]()
        elif n not in ("ledger", "cut_section"):
            sys.exit(f"unknown figure {n}")
    assert "genesis" not in sys.modules, "figures must not import Genesis"


if __name__ == "__main__":
    main()
