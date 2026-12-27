"""Figures for the terrain / material explainer (docs/images/terrain_materials/*.png). CPU only.

    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/terrain_materials.py [names]

Names: layers, ledger_flow, params, column_cut, relax, reaction, grain_pool, conveyor (also
writes vessel_heap), tiles, rates. With no names every figure is made. The old figure name
rock_pool (before contract 0.4.0) is still accepted for grain_pool; the file keeps its name
rock_pool_sizes.png.

Every plot is computed with the real COARIA code (no Genesis is imported; checked at the end):
  - coaria.terrain.heightfield (MATERIALS, HeightfieldTerrain.interact / relax / _reaction)
  - coaria.terrain.vessel.VesselLoad, coaria.backends.genesis_site.SiteSimulator (headless: no
    camera, so no Genesis scene is built) with the cad_truck scenario of site_scenarios
  - coaria.backends.scene_assets (rock_mesh, TerrainTiles), coaria.rendering.shading
  - the GrainPool radius / bulk-volume formulas and spawn limits as written in
    coaria.backends.genesis_wl.GrainPool (re-computed here; GrainPool itself needs Genesis)
The two diagrams (layers, ledger_flow) and the rate chart are drawn from the source code
(function names are given on the figures). Values are provisional model parameters.
"""
from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
from pathlib import Path

import numpy as np
from _style import IMAGES, INK, INK2, ROOT, C, plt, save

DOC = "terrain_materials"
OUT = IMAGES / DOC
SOIL, SOIL_DARK = "#c9a77c", "#8a6a45"
MAT_COL = {"soil": C[1], "crushed_stone": C[0], "coarse_rock": C[6]}
# role colours of the diagrams: ledger (COARIA model), Genesis physics, display only
LEDGER, PHYS, DISP = "#257de0", "#f47230", "#999999"
BRIDGE = "#8a5cd0"  # COARIA code that writes / reads Genesis state (support boxes, GrainPool)


# ---------------------------------------------------------------------------- helpers
def rot_y(pitch: float) -> np.ndarray:
    """Bucket link rotation for a curl angle `pitch` (same convention as algorithms.py)."""
    c, s = np.cos(pitch), np.sin(pitch)
    return np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])


def posed_xz(prof, origin, R) -> np.ndarray:
    p = np.asarray(prof, float)
    w = np.stack([p[:, 0], np.zeros(len(p)), p[:, 1]], 1) @ R.T + origin
    return w[:, [0, 2]]


# The scripted bucket key frames below were written for a bucket whose cutting edge is at
# (1.29, -0.75) m in the bucket frame (the bucket of an earlier generated loader). They are
# shifted by the edge offset of the bucket used, so that its cutting edge follows the same path.
KEY_EDGE_XZ = (1.29, -0.75)


def key_shift(geom) -> tuple[float, float]:
    """(dx, dz) to add to the key-frame origin x / z for the bucket `geom`."""
    return KEY_EDGE_XZ[0] - geom.edge_xz[0], KEY_EDGE_XZ[1] - geom.edge_xz[1]


def wl_terrain(material: str = "soil"):
    """The pile of the Genesis wheel-loader backend (GenesisWLConfig defaults), CPU only."""
    from coaria.backends.genesis_wl import GenesisWLConfig
    from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain
    c = GenesisWLConfig()
    t = HeightfieldTerrain(c.terrain_size[0], c.terrain_size[1], c.cell, c.terrain_origin,
                           MATERIALS[material])
    t.add_pile(c.pile_center, c.pile_radius, c.pile_height, c.pile_top_radius, c.pile_length)
    return t, c


def dot_png(src: str, name: str) -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    out = OUT / name
    with tempfile.NamedTemporaryFile("w", suffix=".dot", delete=False) as f:
        f.write(src)
    subprocess.run(["/usr/bin/dot", "-Tpng", "-Gdpi=110", f.name, "-o", str(out)], check=True)
    Path(f.name).unlink()
    from PIL import Image
    im = Image.open(out).convert("RGB")
    im.quantize(colors=128, method=Image.Quantize.MEDIANCUT).save(out, optimize=True)
    print(f"{out.relative_to(ROOT)}  {out.stat().st_size / 1024:.0f} KB  {im.size}")


# ---------------------------------------------------------------------------- 1 layers
def fig_layers():
    """Which representation is used: Material.grain / display_stone_diameter x backend."""
    from coaria.terrain.heightfield import MATERIALS
    grains = " / ".join(k for k, m in MATERIALS.items() if m.grain is not None)
    stones = " / ".join(k for k, m in MATERIALS.items() if m.display_stone_diameter is not None)
    src = f"""digraph G {{
  rankdir=TB; nodesep=0.3; ranksep=0.4; bgcolor=white;
  node [shape=box, style="rounded,filled", fontname="Helvetica", fontsize=14, margin="0.15,0.07"];
  edge [fontname="Helvetica", fontsize=12, color="#555555"];
  mat [label="Material (heightfield.MATERIALS)\ngrain = GrainSpec: {grains}", fillcolor="#f3f3f3"];
  wl [label="genesis_wl (wheel loader) / fleet / site\ngrain_pool None = 60 (default; fleet: one\npool shared by both tools; site: run_site.py)", fillcolor="#e8e8e8"];
  wl0 [label="genesis_wl / fleet / site\ngrain_pool=0 (--grains 0, opt-out;\nSiteConfig default)\nor particle modes (mpm / pbd / cut)", fillcolor="#e8e8e8"];
  mat -> wl; mat -> wl0;
  T0a [label="T0 heightfield\n+ payload scalar", fillcolor="#d6e6fa", color="{LEDGER}", penwidth=2];
  T0c [label="T0 heightfield\n+ payload scalar", fillcolor="#d6e6fa", color="{LEDGER}", penwidth=2];
  rp [label="+ rigid grain pool: <= 60\nconvex grains (Genesis) take\npart of the cut / spill volume;\nsoil: cohesive bonds\n(+ viscous damping)", fillcolor="#fde3d3", color="{PHYS}", penwidth=2];
  vis [label="+ display stones on the\nsurface and in the bucket\n(display_stone_diameter: {stones})", fillcolor="#eeeeee", color="{DISP}", style="rounded,filled,dashed", penwidth=2];
  conv [label="site dump truck only (cad_truck):\nconveyor belt + stream rocks\n= display only; feed = scalar\n0.25 m3/s (any material)", fillcolor="#eeeeee", color="{DISP}", style="rounded,filled,dashed", penwidth=2];
  wl -> T0a; wl0 -> T0c; T0a -> rp; T0a -> vis [style=dotted]; T0c -> vis [style=dotted]; T0a -> conv [style=dotted]; T0c -> conv [style=dotted];
  subgraph cluster_key {{ label="colour key"; fontname="Helvetica"; fontsize=12; color="#bbbbbb";
    k1 [label="COARIA ledger model", fillcolor="#d6e6fa", color="{LEDGER}", penwidth=2, fontsize=12];
    k2 [label="Genesis rigid physics", fillcolor="#fde3d3", color="{PHYS}", penwidth=2, fontsize=12];
    k3 [label="display only", fillcolor="#eeeeee", color="{DISP}", style="rounded,filled,dashed", penwidth=2, fontsize=12];
    k1 -> k2 -> k3 [style=invis]; }}

}}"""
    dot_png(src, "material_layers.png")


# ---------------------------------------------------------------------------- 1b ledger flow
def fig_ledger_flow():
    """Volume transfers between the ledger parts (function names from the source)."""
    from matplotlib.patches import FancyArrowPatch, FancyBboxPatch
    fig, ax = plt.subplots(figsize=(12.0, 8.6))
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 100)
    ax.axis("off")
    ax.add_patch(FancyBboxPatch((1, 40), 98, 59, boxstyle="round,pad=0,rounding_size=2",
                                fc="#f7fbff", ec=LEDGER, lw=1.5))
    ax.text(3, 97.5, "HeightfieldTerrain.total_volume() = ground + payload + dynamic + outside "
            "(exact to 1e-9)\noutside_volume = deposits / pushes that fall off the grid "
            "(not drawn)", fontsize=11, color=LEDGER, va="top")
    boxes = {  # key: (x, y, w, h, fill, edge, dashed, text)
        "ground": (17, 58, 30, 14, "#d6e6fa", LEDGER, False,
                   "ground (heightfield)\ncell^2 * sum(h - base)\ninside: _push_ahead, relax"),
        "payload": (84, 58, 26, 11, "#d6e6fa", LEDGER, False,
                    "bucket payload\npayload_volume (scalar)"),
        "rocks": (50, 85, 38, 9, "#fde3d3", PHYS, False,
                  "rigid grains in flight: dynamic_volume\n(GrainPool, genesis_wl default)"),
        "vessel": (60, 13, 30, 11, "#d6e6fa", LEDGER, False,
                   "truck bed / vessel: VesselLoad\n(own heightfield, own ledger)"),
        "feed": (14, 13, 24, 11, "#eeeeee", DISP, True,
                 "conveyor feed (outside\nthe ledger: fed_volume)"),
    }
    for x, y, w, h, fc, ec, dashed, txt in boxes.values():
        ax.add_patch(FancyBboxPatch((x - w / 2, y - h / 2), w, h,
                                    boxstyle="round,pad=0,rounding_size=1.5", fc=fc, ec=ec,
                                    lw=2, ls="--" if dashed else "-"))
        ax.text(x, y, txt.replace("\\n", "\n"), ha="center", va="center", fontsize=11.5)

    def arrow(a, b, rad, col, txt, tx, ty, ha="center", ls="-"):
        ax.add_patch(FancyArrowPatch(a, b, connectionstyle=f"arc3,rad={rad}", arrowstyle="-|>",
                                     mutation_scale=18, lw=1.8, color=col, ls=ls))
        ax.text(tx, ty, txt, color=col, fontsize=10.5, ha=ha, va="center",
                bbox={"fc": "white", "ec": "none", "alpha": 0.85, "pad": 1.0})

    arrow((32, 61), (71, 61), -0.2, LEDGER, "interact: cut -> to_payload (<= capacity)", 51, 68.5)
    arrow((71, 55), (32, 55), -0.2, LEDGER, "spill <= 4 m3/s * dt if payload > capacity\n"
          "(_deposit at the cutting edge)", 51, 46.5)
    arrow((6, 65), (31, 87), -0.3, PHYS, "cut_sink:\n<= 0.5 x cut,\n0.6 grains / tick", 3, 80,
          ha="left")
    arrow((38, 80.5), (24, 65), 0.05, PHYS, "update: landed / rest /\nlost -> deposit r 0.25 m",
          31, 75.5)
    arrow((94, 63.5), (69, 87), 0.3, PHYS, "spill_sink:\n<= 4 grains\n/ call", 97.5, 80,
          ha="right")
    arrow((62, 80.5), (78, 63.5), -0.05, PHYS, "settle in bucket\n-> payload", 70.5, 75.5)
    arrow((84, 52.5), (70, 18.5), -0.15, LEDGER, "spill while the edge\nis over the bed\n"
          "(_spill_sink /\ntruck_spill_sink)", 88, 30)
    arrow((47, 18.5), (24, 51), -0.2, LEDGER, "site dump truck, tip > 0.35 rad:\nremove 1.8*(tip-0.35)*dt\n"
          "-> deposit at the lip", 44, 33)
    arrow((26, 13), (45, 13), 0.0, INK2, "landing_point in bed:\nadd flow * dt", 35.5, 4)
    arrow((10, 18.5), (10, 51), 0.0, INK2, "misses the bed:\ndeposit\n(spilled_feed)", 12, 30,
          ha="left", ls="--")
    from matplotlib.lines import Line2D
    ax.legend(handles=[Line2D([], [], color=LEDGER, lw=2, label="COARIA ledger transfer"),
                       Line2D([], [], color=PHYS, lw=2, label="via Genesis rigid grains"),
                       Line2D([], [], color=INK2, lw=2, label="conveyor inflow (site)")],
              loc="lower right", bbox_to_anchor=(1.0, -0.02), fontsize=10.5, ncol=1)
    save(fig, DOC, "ledger_flow.png")

# ---------------------------------------------------------------------------- 2 params
def fig_params():
    from coaria.terrain.heightfield import MATERIALS
    names = list(MATERIALS)
    m = [MATERIALS[k] for k in names]
    sphi = np.sin(np.radians([x.repose_angle_deg for x in m]))
    rows = [("loose bulk density [kg/m3]", [x.density for x in m], "{:.0f}"),
            ("angle of repose [deg]", [x.repose_angle_deg for x in m], "{:.0f}"),
            ("max step / cell: tan(phi) * 0.1 m [m]",
             [np.tan(np.radians(x.repose_angle_deg)) * 0.1 for x in m], "{:.3f}"),
            ("cut_resistance [kN/m2]", [x.cut_resistance / 1e3 for x in m], "{:.0f}"),
            ("fill_resistance [kN/m3]", [x.fill_resistance / 1e3 for x in m], "{:.0f}"),
            ("Kp = (1+sin phi)/(1-sin phi), phi = repose", list((1 + sphi) / (1 - sphi)), "{:.2f}")]
    fig, axs = plt.subplots(2, 3, figsize=(11.5, 6.6))
    for ax, (title, vals, fmt) in zip(axs.ravel(), rows):
        cols = [MAT_COL[k] for k in names]
        b = ax.bar(range(3), vals, color=cols, width=0.62)
        for r, v in zip(b, vals):
            ax.text(r.get_x() + r.get_width() / 2, v, fmt.format(v), ha="center", va="bottom",
                    fontsize=12)
        ax.set_xticks(range(3), [n.replace("_", "\n") for n in names], fontsize=11.5)
        ax.set_title(title, fontsize=12.5, loc="left")
        ax.set_ylim(0, max(vals) * 1.2)
        ax.grid(axis="x", visible=False)
    rd = ", ".join(f"{x.name}: {x.display_stone_diameter if x.display_stone_diameter else 'None'} / porosity "
                   f"{x.porosity:g}" for x in m)
    fig.text(0.01, -0.01, f"display_stone_diameter [m] / porosity -> {rd}", fontsize=11, color=INK2)
    fig.text(0.01, -0.045, "Cohesion exists only as GrainSpec bonds of the rigid pool "
             "(soil); no moisture or grain-size distribution field. Values are provisional "
             "(not calibrated).", fontsize=11, color=INK2)
    fig.tight_layout()
    save(fig, DOC, "materials_params.png")


# ---------------------------------------------------------------------------- 3 column cut
def fig_column_cut():
    from coaria.robots.wheel_loader import MODELS
    from coaria.terrain.heightfield import BucketPose
    geom = MODELS["cad_wl"].bucket
    R = rot_y(-0.05)  # crowd attitude of the scripted pass in algorithms.py
    sx, sz = key_shift(geom)
    o = np.array([10.5 + sx, 0.0, 0.83 + sz])
    cases = []
    for pre in (0.0, 3.0):
        t, _ = wl_terrain("soil")
        t.payload_volume = pre
        before = t.height.copy()
        rep = t.interact(geom, BucketPose(o, R), 0.01)
        cases.append((pre, before, t.height.copy(), rep, t))
    t = cases[0][4]
    j0 = int(np.floor((0.0 - t.y0) / t.cell))
    xs = t.xs
    poly = posed_xz(geom.profile_xz, o, R)
    fig = plt.figure(figsize=(12.5, 9.4))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.0, 1.05], width_ratios=[1.35, 1])
    for col, (pre, before, after, rep, tc) in enumerate(cases):
        ax = fig.add_subplot(gs[0, col]) if col == 0 else fig.add_subplot(gs[1, 0])
        hb, ha = before[:, j0], after[:, j0]
        ax.bar(xs, hb, width=t.cell, color="#e9dcc8", edgecolor="#b9a283", lw=0.4,
               label="column before (0.1 m)")
        ax.bar(xs, ha, width=t.cell, color=SOIL, edgecolor=SOIL_DARK, lw=0.4,
               label="column after")
        cut = (hb - ha) > 1e-9
        ax.bar(xs[cut], (hb - ha)[cut], bottom=ha[cut], width=t.cell, color=C[7], alpha=0.55,
               lw=0, label="removed")
        add = (ha - hb) > 1e-9
        if add.any():
            ax.bar(xs[add], (ha - hb)[add], bottom=hb[add], width=t.cell, color=C[2],
                   alpha=0.8, lw=0, label="pushed ahead")
        P = np.vstack([poly, poly[:1]])
        ax.plot(P[:, 0], P[:, 1], color=C[0], lw=2.2, label="bucket profile (y = 0)")
        ax.set_xlim(8.6, 14.6)
        ax.set_ylim(0, 3.3)
        ax.set_aspect("equal")
        ax.set_xlabel("x [m]  (section y = 0)")
        ax.set_ylabel("z [m]")
        ax.set_title(("(a) empty bucket" if pre == 0 else "(b) bucket already holding 3 m3")
                     + ": one interact() call\n"
                     f"capacity {rep.capacity:.2f} m3; removed {rep.cut_volume:.2f} -> payload "
                     f"{rep.to_payload:.2f}, pushed {rep.pushed:.2f} m3", loc="left",
                     fontsize=12)
        if col == 0:
            ax.legend(loc="upper left", bbox_to_anchor=(0.0, -0.17), ncol=3, fontsize=10.5)
        ax.annotate("material above the profile top\nis removed with its column",
                    xy=(11.45, 1.72), xytext=(8.7, 2.75), fontsize=10.5, color=C[7],
                    arrowprops={"arrowstyle": "->", "color": C[7]})
    # plan view of case (b): cells removed / pushed with the 0.1 m grid
    pre, before, after, rep, tc = cases[1]
    ax = fig.add_subplot(gs[:, 1])
    i = (xs >= 9.0) & (xs <= 14.6)
    jj = (t.ys >= -2.6) & (t.ys <= 2.6)
    dh = (after - before)[np.ix_(i, jj)]
    X0, Y0 = xs[i][0] - t.cell / 2, t.ys[jj][0] - t.cell / 2
    ext = (Y0, Y0 + jj.sum() * t.cell, X0 + i.sum() * t.cell, X0)
    v = np.nanmax(np.abs(dh))
    ye = np.append(t.ys[jj] - t.cell / 2, t.ys[jj][-1] + t.cell / 2)
    xe = np.append(xs[i] - t.cell / 2, xs[i][-1] + t.cell / 2)
    im = ax.pcolormesh(ye, xe, dh, cmap="RdBu", vmin=-v, vmax=v, shading="flat")
    ax.set_xlim(ext[0], ext[1])
    ax.set_ylim(ext[2], ext[3])
    ax.set_aspect("equal")
    for g in np.arange(X0, X0 + i.sum() * t.cell + 1e-6, t.cell):
        ax.axhline(g, color="#cccccc", lw=0.3)
    for g in np.arange(Y0, Y0 + jj.sum() * t.cell + 1e-6, t.cell):
        ax.axvline(g, color="#cccccc", lw=0.3)
    # footprint (bucket width x profile extent)
    px = poly[:, 0]
    ax.plot([-geom.width / 2, geom.width / 2, geom.width / 2, -geom.width / 2, -geom.width / 2],
            [px.min(), px.min(), px.max(), px.max(), px.min()], color=C[0], lw=2)
    ax.axvline(0.0, color=INK2, lw=1, ls="--")
    ax.set_xlabel("y [m]")
    ax.set_ylabel("x [m]")
    ax.grid(False)
    ax.set_title("(c) plan view of case (b), 0.1 m cells:\nred = cut, blue = pushed ahead\n"
                 "box = bucket footprint\ndashed = section y = 0", loc="left", fontsize=11.5)
    fig.colorbar(im, ax=ax, orientation="horizontal", shrink=0.85, pad=0.08,
                 label="h_after - h_before [m]")
    fig.tight_layout()
    save(fig, DOC, "column_cut.png")
    for pre, _b, _a, rep, tc in cases:
        print(f"  pre {pre}: cut {rep.cut_volume:.3f} payload {rep.to_payload:.3f} "
              f"pushed {rep.pushed:.3f} cap {rep.capacity:.3f} ledger "
              f"{tc.total_volume():.6f}")


# ---------------------------------------------------------------------------- 4 relax
def fig_relax():
    from coaria.terrain.heightfield import MATERIALS, HeightfieldTerrain
    res = {}
    for name, mat in MATERIALS.items():
        t = HeightfieldTerrain(6.0, 6.0, 0.1, (-3.0, -3.0), mat,
                               relaxation="axis")
        c = t.nx // 2
        t.height[c - 4:c + 4, c - 4:c + 4] = 1.5  # 0.8 m x 0.8 m column, 1.5 m high
        v0 = t.total_volume()
        calls = 0
        while calls < 5000:
            t.relax(iterations=2)  # the global call (rate 0.25)
            calls += 1
            ex = max(np.abs(np.diff(t.height, axis=0)).max(),
                     np.abs(np.diff(t.height, axis=1)).max()) - np.tan(
                np.radians(mat.repose_angle_deg)) * t.cell
            if ex < 1e-4:
                break
        res[name] = (t, calls, abs(t.total_volume() - v0) / v0)
    fig, axs = plt.subplots(1, 2, figsize=(13.0, 5.6), gridspec_kw={"width_ratios": [1.45, 1]})
    ax = axs[0]
    for name, (t, calls, err) in res.items():
        j0 = t.ny // 2
        tan = np.tan(np.radians(t.material.repose_angle_deg))
        diag = np.abs(np.diff(np.diag(t.height))).max() / (t.cell * np.sqrt(2))
        ax.step(t.xs, t.height[:, j0], where="mid", color=MAT_COL[name], lw=2,
                label=f"{name}: tan(phi) {tan:.2f}; max slope along x "
                      f"{np.abs(np.diff(t.height[:, j0])).max() / t.cell:.2f}, along the "
                      f"diagonal {diag:.2f}; {calls} calls, |dV/V| {err:.0e}")
        k = int(np.argmax(t.height[:, j0]))
        x0, z0 = t.xs[k] + t.cell / 2, t.height[k, j0]
        xx = np.array([x0, x0 + z0 / tan])
        ax.plot(xx, z0 - tan * (xx - x0), color=MAT_COL[name], lw=1.4, ls=(0, (3, 2)))
    ax.set_xlim(-1.4, 1.4)
    ax.set_ylim(0, 1.05)
    ax.set_xlabel("x [m]  (section y = 0; start: 0.8 x 0.8 m column, 1.5 m high)")
    ax.set_ylabel("z [m]")
    ax.legend(loc="upper left", bbox_to_anchor=(0.0, -0.16), fontsize=10)
    ax.set_title("converged relax() (rate 0.25, 2 iterations / call)\n"
                 "dashed: tan(phi) from the peak", loc="left", fontsize=12)
    ax = axs[1]
    t = res["soil"][0]
    lv = np.linspace(0.05, t.height.max(), 7)
    X, Y = np.meshgrid(t.xs, t.ys, indexing="ij")
    cs = ax.contour(X, Y, t.height, levels=lv, colors=MAT_COL["soil"], linewidths=1.3)
    ax.clabel(cs, fmt="%.2f", fontsize=9)
    r = 1.2
    ax.plot([r, 0, -r, 0, r], [0, r, 0, -r, 0], color=INK2, lw=1, ls="--")
    ax.set_xlim(-1.6, 1.6)
    ax.set_ylim(-1.6, 1.6)
    ax.set_aspect("equal")
    ax.set_xlabel("x [m]")
    ax.set_ylabel("y [m]")
    ax.set_title("soil, plan view: contours [m]\nstep limit per x / y neighbour only\n"
                 "-> diamond heap (dashed: |x|+|y| = const)", loc="left", fontsize=11.5)
    fig.tight_layout()
    save(fig, DOC, "relax_materials.png")
    for name, (t, calls, err) in res.items():
        j0 = t.ny // 2
        d = t.height[:, j0]
        s = np.abs(np.diff(d)) / t.cell
        diag = np.abs(np.diff(np.diag(t.height))) / (t.cell * np.sqrt(2))
        print(f"  {name}: calls {calls} max slope x {s.max():.3f} tan "
              f"{np.tan(np.radians(t.material.repose_angle_deg)):.3f} diag {diag.max():.3f} "
              f"peak {t.height.max():.3f} err {err:.1e}")


# ---------------------------------------------------------------------------- 5 reaction
def fig_reaction():
    from coaria.backends.genesis_wl import GenesisWLConfig
    from coaria.robots.wheel_loader import MODELS
    from coaria.terrain.heightfield import MATERIALS, BucketPose, HeightfieldTerrain, StepReport
    geom = MODELS["cad_wl"].bucket
    clamp = GenesisWLConfig().max_terrain_force / 1e3
    opening = float(np.hypot(geom.lip_xz[0] - geom.edge_xz[0], geom.lip_xz[1] - geom.edge_xz[1]))

    def force(mat, depth=0.0, hs=0.0, payload=0.0, v=(1.0, 0.0, 0.0)):
        t = HeightfieldTerrain(1.0, 1.0, 0.1, material=mat)
        t.payload_volume = payload
        pose = BucketPose(np.zeros(3), np.eye(3), np.asarray(v, float))
        # dt = 0.1 s: the tau 0.1 s low-pass reaches its input in one call (steady state)
        return t._reaction(geom, pose, StepReport(contact_depth=depth, surcharge_height=hs),
                           0.1)

    fig, axs = plt.subplots(1, 3, figsize=(13.0, 4.6))
    d = np.linspace(0.0, 0.8, 81)
    H = np.linspace(0.0, opening, 81)
    V = np.linspace(0.0, 5.0, 51)
    for name, mat in MATERIALS.items():
        col = MAT_COL[name]
        f0 = [np.linalg.norm(force(mat, depth=x)[:2]) / 1e3 for x in d]
        f1 = [np.linalg.norm(force(mat, depth=x, payload=geom.struck_capacity)[:2]) / 1e3
              for x in d]
        axs[0].plot(d, f0, color=col, label=name)
        axs[0].plot(d, f1, color=col, ls="--")
        fp = [np.linalg.norm(force(mat, hs=x)[:2]) / 1e3 for x in H]
        axs[1].plot(H, fp, color=col, label=name)
        fw = [-force(mat, payload=x, v=(0, 0, 0))[2] / 1e3 for x in V]
        axs[2].plot(V, fw, color=col, label=name)
    for ax in axs:
        ax.axhline(clamp, color=C[7], lw=1.2, ls="--")
        ax.text(ax.get_xlim()[0], clamp + 5, f" {clamp:.0f} kN clamp (genesis_wl only)",
                color=C[7], fontsize=10, va="bottom")
        ax.set_ylim(0, 300)
        ax.set_ylabel("force [kN]")
    axs[0].set_xlabel("filtered cut depth d_f [m]")
    axs[0].set_title("cutting: cut_res*W*d_f + fill_res*V\n(|v| = 1 m/s; dashed: V = struck "
                     f"{geom.struck_capacity:.2f} m3)", loc="left", fontsize=11.5)
    axs[1].set_xlabel("filtered surcharge height Hs [m]")
    axs[1].set_title("passive (full + buried bucket):\n0.5*Kp*rho*g*Hs^2*W, Hs <= "
                     f"{opening:.2f} m", loc="left", fontsize=11.5)
    axs[2].set_xlabel("payload volume V [m3]")
    axs[2].set_title("payload weight: V*rho*g (-z)", loc="left", fontsize=11.5)
    axs[2].axvline(geom.struck_capacity, color=INK2, lw=1, ls=":")
    axs[2].text(geom.struck_capacity, 285, " struck", color=INK2, fontsize=10, va="top")
    axs[2].legend(loc="upper left", bbox_to_anchor=(0.0, 0.78), fontsize=10.5)
    axs[0].annotate("fill term only while\nd_f > 1e-4 m (cutting)", xy=(0.012, 58),
                    xytext=(0.38, 6), fontsize=10, color=INK2,
                    bbox={"fc": "white", "ec": "none", "alpha": 0.9},
                    arrowprops={"arrowstyle": "->", "color": INK2})
    fig.text(0.01, -0.03, f"cad_wl bucket, W = {geom.width:.2f} m. Values from "
             "HeightfieldTerrain._reaction (provisional, not calibrated). Applied to the bucket "
             "link only in genesis_wl; site / fleet machines log it (kinematic).", fontsize=10.5,
             color=INK2)
    fig.tight_layout()
    save(fig, DOC, "reaction_terms.png")


# ---------------------------------------------------------------------------- 6 rock pool
def fig_rock_pool():
    """Rigid grain pool per material: sizes, ledger vs rigid mass, soil bonds."""
    from coaria.backends.genesis_wl import (
        DEFAULT_GRAIN_POOL,
        GenesisWLConfig,
        grain_pool_draws,
        grain_unit_solids,
    )
    from coaria.terrain.grain_cohesion import cohesion_forces, equivalent_radius
    from coaria.terrain.heightfield import MATERIALS
    c = GenesisWLConfig()
    n = DEFAULT_GRAIN_POOL
    fig, axs = plt.subplots(1, 3, figsize=(13.5, 4.6))
    lim = 0.0
    notes = []
    for k, name in enumerate(("soil", "crushed_stone", "coarse_rock")):
        mat = MATERIALS[name]
        g = mat.grain
        # GrainPool.__init__: grain_pool_draws (rng(seed + 11)); mesh i uses shape i % 6
        r, _ = grain_pool_draws(g, n, c.seed)
        unit = grain_unit_solids(g.shape)[np.arange(n) % 6]
        vol = g.bulk_volume(r, unit)  # GrainPool.vol (ledger bulk volume)
        rigid = g.rigid_density(mat.density) * unit * r ** 3  # Genesis: rho x mesh volume
        ledger = vol * mat.density
        axs[0].hist(2 * r * 100, bins=np.linspace(5, 21, 17), color=C[k], alpha=0.7,
                    edgecolor="white", label=f"{name} ({g.shape})")
        axs[1].scatter(ledger, rigid, s=14, color=C[k], zorder=3,
                       label=f"{name}: rigid/ledger {np.median(rigid / ledger):.2f}")
        lim = max(lim, ledger.max(), rigid.max())
        notes.append(f"{name} {vol.sum():.3f} m3")
    ax = axs[0]
    ax.set_xlabel("grain diameter 2r [cm]")
    ax.set_ylabel("grains")
    ax.legend(loc="upper right", fontsize=9.5)
    ax.set_title(f"pool of {n} per material (seed {c.seed} + 11)", loc="left", fontsize=11.5)
    ax = axs[1]
    lim *= 1.08
    ax.plot([0, lim], [0, lim], color=INK2, lw=1, ls="--")
    ax.set_xlim(0, lim)
    ax.set_ylim(0, lim)
    ax.set_xlabel("ledger mass = bulk vol x bulk density [kg]")
    ax.set_ylabel("rigid mass = mesh vol x rho [kg]")
    ax.legend(loc="upper left", fontsize=9.5)
    ax.set_title("ledger vs rigid-body mass per grain", loc="left", fontsize=11.5)
    # soil bonds: two median clods, force on one vs gap (terrain/grain_cohesion.py)
    ax = axs[2]
    g = MATERIALS["soil"].grain
    r0 = float(np.mean(g.diameter)) / 2
    u0 = float(grain_unit_solids(g.shape).mean())
    a0 = float(equivalent_radius(r0, u0))
    m0 = MATERIALS["soil"].density * u0 * r0 ** 3
    gaps = np.linspace(-0.005, 1.5 * g.cohesion_range, 120)
    f = [cohesion_forces(np.array([[0, 0, 0], [2 * a0 + x, 0, 0]]), np.zeros((2, 3)),
                         np.full(2, a0), np.full(2, m0), g.cohesion, g.cohesion_range, 0.0,
                         0.01)[0, 0] for x in gaps]
    ax.plot(gaps * 100, f, color=C[0], label=f"bond, cohesion {g.cohesion / 1e3:.1f} kPa")
    ax.axhline(m0 * 9.81, color=INK2, lw=1, ls="--")
    ax.text(gaps[-1] * 100, m0 * 9.81, " clod weight", color=INK2, fontsize=10, ha="right",
            va="bottom")
    ax.set_xlabel("gap between volume-equivalent spheres [cm]")
    ax.set_ylabel("attraction on one clod [N]")
    ax.legend(loc="upper right", fontsize=9.5)
    ax.set_title(f"soil clods: range {g.cohesion_range * 100:.0f} cm, viscous "
                 f"{g.viscous_damping:.0f} 1/s", loc="left", fontsize=11.5)
    fig.text(0.01, -0.06, "Pool bulk volume: " + ", ".join(notes) + ". Spawn limits "
             f"(GrainPool.cut_sink): {c.grain_spawn_rate / c.physics_hz:.1f} grains / tick, volume "
             f"<= {c.grain_cut_fraction} x cut; spill_sink <= 4 grains / call. Formulas only, "
             "Genesis not run\n(rigid mass assumes Genesis mass = rho x mesh volume; not read from "
             "Genesis). Bond values visually tuned, not calibrated.", fontsize=10.5, color=INK2)
    fig.tight_layout()
    save(fig, DOC, "rock_pool_sizes.png")
    print(f"  soil clod r {r0:.3f} a_eq {a0:.3f} m {m0:.3f} kg, bond "
          f"{max(f):.2f} N vs weight {m0 * 9.81:.2f} N")


def _conveyor_run():
    sys.path.insert(0, str(Path(__file__).parent))
    from coaria.backends.genesis_site import SiteSimulator
    from coaria.backends.site_scenarios import build_scenario
    cfg, pol = build_scenario("cad_truck", motion="kinematic")
    sim = SiteSimulator(cfg)  # no cameras: step() never builds a Genesis scene
    st = sim.state()
    rec = {k: [] for k in ("t", "fed", "vessel", "spilled", "x", "tip", "conv")}
    log, snap, side = [], None, None
    ticks = cfg.physics_hz // 20
    for _ in range(20 * 150):
        sim.send(pol.act(st))
        st = sim.step(ticks)
        g = sim.gt
        for k, v in (("t", st.t), ("fed", g.fed_volume), ("vessel", g.vessel_volume),
                     ("spilled", g.spilled_feed), ("x", st.x),
                     ("tip", -st.joints["vessel"]), ("conv", st.conveyor_on)):
            rec[k].append(v)
        if not log or log[-1][1] != pol.phase:
            log.append((st.t, pol.phase))
        if side is None and pol.phase == "load" and pol.phase_t >= 8.0:
            side = {"t": st.t, "V": sim.vessel_T(), "land": sim.landing_point(),
                    "stream": sim.stream_points(160, phase=(st.t * 3.1) % 1.0),
                    "h": sim.vessel.hf.height.copy()}
        if snap is None and pol.phase == "haul":
            snap = {"t": st.t, "h": sim.vessel.hf.height.copy(), "vol": sim.vessel.volume,
                    "centroid": sim.vessel.centroid()}
        if pol.phase == "done" and pol.phase_t > 1.5:
            break
    return sim, cfg, {k: np.asarray(v) for k, v in rec.items()}, log, side, snap


def fig_conveyor():
    from _style import gantt, phase_colors

    from coaria.robots.dump_truck import CAD_TRUCK
    sim, cfg, rec, log, side, snap = _conveyor_run()
    cv = cfg.conveyor
    head, tail = np.asarray(cv.head), np.asarray(cv.tail)
    L = float(np.linalg.norm(head - tail))
    u = (head - tail) / L
    # display rocks on the belt at the snapshot time: ConveyorFlow with the random
    # data of SceneView.build (rng(seed + 3): terrain noise first, then the rock table)
    rng = np.random.default_rng(cfg.seed + 3)
    rng.normal(0, 1, (sim.terrain.nx, sim.terrain.ny))
    m = 600
    rr = rng.uniform(0.05, 0.09, m)
    rng.integers(0, 6, m)
    rng.uniform(0, 2 * np.pi, m)
    jit = rng.normal(0, 1, (m, 3))
    side_v = np.cross([0.0, 0.0, 1.0], u)
    side_v /= np.linalg.norm(side_v)
    nb, ns = 260, 160
    s_ = (np.arange(nb) * (L / nb) + cv.belt_speed * side["t"]) % L
    belt = tail + np.outer(s_, u) + np.outer(jit[:nb, 0] * 0.18, side_v) + np.array([0, 0, 0.08])
    st = side["stream"] + jit[nb:nb + ns] * np.array([0.12, 0.12, 0.05])
    V = side["V"]
    Rv, ov = V[:3, :3], V[:3, 3]
    vb = sim.spec.extra["vessel_box"]
    _, (by0, by1), floor = vb
    fig = plt.figure(figsize=(12.5, 10.6))
    gsp = fig.add_gridspec(3, 1, height_ratios=[1.35, 0.1, 0.85], hspace=0.3)
    ax = fig.add_subplot(gsp[0])
    # world y-z side view (belt runs along +y)
    ax.plot([tail[1], head[1]], [tail[2], head[2]], color="#444444", lw=6, solid_capstyle="round",
            label="belt (tail -> head)", zorder=2)
    from matplotlib.collections import PatchCollection
    from matplotlib.patches import Circle
    for pts, rad, fc, ec, lab in ((belt, rr[:nb], C[3], "#7a5a00",
                                   "display rocks on belt (260, r 0.05-0.09 m, to scale)"),
                                  (st, rr[nb:nb + ns], C[4], "#8a3a5a",
                                   "display rocks in stream (160)")):
        ax.add_collection(PatchCollection([Circle((p[1], p[2]), r_) for p, r_ in zip(pts, rad)],
                                          fc=fc, ec=ec, lw=0.4, zorder=3))
        ax.scatter([], [], s=60, color=fc, ec=ec, label=lab)
    sp = side["stream"]
    order = np.argsort(sp[:, 1])
    ax.plot(sp[order, 1], sp[order, 2], color=C[7], lw=1.8, ls="--", zorder=4,
            label="ballistic path, no drag (stream_points)")
    land = side["land"]
    ax.plot(land[1], land[2], marker="X", ms=13, color=C[7], zorder=5,
            label="landing_point: flow*dt added here")
    # vessel cross-section at the landing x (bed frame -> world)
    pv = Rv.T @ (land - ov)
    i_x = int(np.clip(np.floor((pv[0] - sim.vessel.hf.x0) / sim.vessel.hf.cell), 0,
                      sim.vessel.hf.nx - 1))
    rim = floor + CAD_TRUCK.side_height
    box = np.array([[pv[0], by0, rim], [pv[0], by0, floor], [pv[0], by1, floor],
                    [pv[0], by1, rim]])
    bw = box @ Rv.T + ov
    ax.plot(bw[:, 1], bw[:, 2], color=INK, lw=2.5, label="bed floor + sides (section)")
    hy = sim.vessel.hf.ys
    surf = np.stack([np.full(len(hy), pv[0]), hy, side["h"][i_x]], 1) @ Rv.T + ov
    flo = np.stack([np.full(len(hy), pv[0]), hy, np.full(len(hy), floor)], 1) @ Rv.T + ov
    ax.fill_between(surf[:, 1], flo[:, 2], surf[:, 2], color=SOIL, alpha=0.9, step="mid",
                    label=f"VesselLoad heights at that x (t = {side['t']:.0f} s)")
    ax.set_xlim(tail[1] - 0.8, by1 + ov[1] + 1.5)
    ax.set_ylim(0, 5.2)
    ax.set_aspect("equal")
    ax.set_xlabel("y [m]  (world; side view along the belt, x = 2 m)")
    ax.set_ylabel("z [m]")
    ax.set_title(f"cad_truck conveyor at t = {side['t']:.1f} s: belt {cv.belt_speed} m/s, "
                 f"flow {cv.flow} m3/s (scalar)", loc="left", fontsize=12.5)
    ax.legend(loc="upper left", fontsize=9.8, ncol=2)
    ax.text(0.99, 0.03, "rocks = display only (one RockInstancer debug mesh):\n"
            "not rigid bodies, not in the ledger", transform=ax.transAxes, ha="right",
            va="bottom", fontsize=10.5, color=C[7], bbox={"fc": "white", "ec": C[7], "alpha": 0.9})
    # timeline
    t = rec["t"]
    cols = phase_colors([p for _, p in log])
    axb = fig.add_subplot(gsp[1])
    gantt(axb, log, t[-1], cols, label=True, min_label=4.0)
    axb.set_xticklabels([])
    ax2 = fig.add_subplot(gsp[2])
    ax2.plot(t, rec["fed"], color=C[0], label="fed_volume (conveyor inflow)")
    ax2.plot(t, rec["vessel"], color=C[1], ls="--", label="vessel volume (VesselLoad)")
    ax2.plot(t, rec["spilled"], color=C[7], label="spilled_feed (missed the bed)")
    ax2.set_ylabel("volume [m3]")
    ax2.set_xlabel("simulation time [s]")
    leg = ax2.legend(loc="center left", fontsize=10.5)
    from matplotlib.patches import Patch
    ax2.add_artist(leg)
    ax2.legend(handles=[Patch(color=c, label=p) for p, c in cols.items()], loc="upper left",
               ncol=len(cols), fontsize=9.5, handlelength=1.0, columnspacing=0.8,
               title="phase band colours", title_fontsize=9.5)
    ax2.set_ylim(-0.2, 5.6)
    ax3 = ax2.twinx()
    ax3.plot(t, rec["tip"], color=INK2, lw=1.2, ls=":")
    ax3.set_ylabel("bed tip [rad] (dotted)", color=INK2)
    ax3.grid(False)
    ax3.spines["right"].set_visible(True)
    ax2.set_xlim(0, t[-1])
    save(fig, DOC, "conveyor_ballistics.png")
    print(f"  phases {[(round(a, 1), b) for a, b in log]}; fed {rec['fed'][-1]:.3f} spilled "
          f"{rec['spilled'][-1]:.4f}; landing {np.round(side['land'], 2)}")
    fig_vessel_heap(sim, snap)


def fig_vessel_heap(sim, snap):
    from coaria.robots.dump_truck import CAD_TRUCK
    h = sim.vessel.hf
    floor = sim.vessel.floor
    rim = floor + CAD_TRUCK.side_height
    d = snap["h"] - floor
    fig = plt.figure(figsize=(12.5, 8.6))
    gsp = fig.add_gridspec(2, 2, height_ratios=[1.0, 0.9], width_ratios=[1.6, 1])
    ax = fig.add_subplot(gsp[0, :])
    ext = (h.x0, h.x0 + h.nx * h.cell, h.y0, h.y0 + h.ny * h.cell)
    im = ax.imshow(d.T, origin="lower", extent=ext, cmap="YlOrBr", aspect="equal",
                   interpolation="nearest")
    over = d > CAD_TRUCK.side_height
    if over.any():
        X, Y = np.meshgrid(h.xs, h.ys, indexing="ij")
        ax.contour(X, Y, d, levels=[CAD_TRUCK.side_height], colors=[C[7]], linewidths=2)
    ax.set_xlabel("bed x [m] (bed link frame)")
    ax.set_ylabel("bed y [m]")
    ax.grid(False)
    ax.set_title(f"cad_truck VesselLoad after loading (t = {snap['t']:.1f} s, "
                 f"{snap['vol']:.2f} m3): load depth above floor; red line = side height "
                 f"{CAD_TRUCK.side_height} m", loc="left", fontsize=11.5)
    fig.colorbar(im, ax=ax, shrink=0.8, label="h - floor [m]")
    j0 = int(np.argmax(d.max(0)))
    ax.axhline(h.ys[j0], color=INK2, lw=1, ls="--")
    i0 = int(np.argmax(d.max(1)))
    ax.axvline(h.xs[i0], color=INK2, lw=1, ls=":")
    ax1 = fig.add_subplot(gsp[1, 0])
    ax1.fill_between(h.xs, floor, snap["h"][:, j0], step="mid", color=SOIL)
    ax1.step(h.xs, snap["h"][:, j0], where="mid", color=SOIL_DARK)
    ax1.axhline(rim, color=C[7], lw=1.5, ls="--", label="rim = floor + 0.72 m")
    ax1.axhline(floor, color=INK, lw=1.5, label="floor")
    ax1.set_xlabel(f"bed x [m]  (section y = {h.ys[j0]:.2f}, dashed above)")
    ax1.set_ylabel("z [m] (bed frame)")
    ax1.legend(loc="upper right", fontsize=10)
    ax1.set_xlim(ext[0], ext[1])
    ax2 = fig.add_subplot(gsp[1, 1])
    ax2.fill_between(h.ys, floor, snap["h"][i0], step="mid", color=SOIL)
    ax2.step(h.ys, snap["h"][i0], where="mid", color=SOIL_DARK)
    ax2.axhline(rim, color=C[7], lw=1.5, ls="--")
    ax2.axhline(floor, color=INK, lw=1.5)
    for yb in (ext[2], ext[3]):
        ax2.plot([yb, yb], [floor, rim], color=INK, lw=3)
    ax2.set_xlabel(f"bed y [m]  (section x = {h.xs[i0]:.2f}, dotted above)")
    ax2.set_xlim(ext[2] - 0.2, ext[3] + 0.2)
    top = max(float(snap["h"].max()), rim) + 0.15
    ax1.set_ylim(floor - 0.05, top)
    ax2.set_ylim(floor - 0.05, top)
    fig.text(0.01, -0.02, "Site dump truck (genesis_site): the walls are the grid border only; "
             "relaxation stays inside, nothing spills over the side height (the genesis_wl and "
             "fleet trucks cap the rim cells).\nSide height from CAD_TRUCK (fleet spec); the site "
             "dump truck spec itself has no side height.", fontsize=10.5, color=INK2)
    fig.tight_layout()
    save(fig, DOC, "vessel_heap.png")
    print(f"  vessel: vol {snap['vol']:.3f}, max depth {d.max():.3f} m (side "
          f"{CAD_TRUCK.side_height}), cells above side {int(over.sum())}, centroid "
          f"{np.round(snap['centroid'], 3)}")


# ---------------------------------------------------------------------------- 9 tiles
def fig_tiles():
    from coaria.backends.scene_assets import TerrainTiles
    from coaria.rendering.shading import fractal_noise, terrain_colors
    from coaria.robots.wheel_loader import MODELS
    from coaria.terrain.heightfield import BucketPose
    t, c = wl_terrain("crushed_stone")
    geom = MODELS["cad_wl"].bucket
    tiles = TerrainTiles(t.height.shape)
    first = tiles.dirty(t.height)
    h0 = t.height.copy()
    # scripted cad_wl pass into the GenesisWLConfig pile (bucket_pass of algorithms.py, moved
    # to this pile): crowd, curl, lift + back up, dump onto the floor
    keys = [(0.0, 7.0, 0.83, -0.05), (2.5, 10.0, 0.83, -0.05), (5.0, 11.8, 1.0, 0.15),
            (5.8, 12.0, 1.0, 1.0), (8.8, 7.5, 2.9, 1.0), (10.3, 7.5, 2.9, -0.9),
            (12.5, 7.5, 2.9, -0.9)]
    sx, sz = key_shift(geom)
    keys = [(k[0], k[1] + sx, k[2] + sz, k[3]) for k in keys]
    kt = np.array([k[0] for k in keys])
    dt, prev = 0.01, None
    for k in range(round(keys[-1][0] / dt) + 1):
        tt = k * dt
        i = min(int(np.searchsorted(kt, tt, side="right")) - 1, len(keys) - 2)
        a, b = keys[i], keys[i + 1]
        f = (tt - a[0]) / (b[0] - a[0])
        x, z, q = (a[j] + f * (b[j] - a[j]) for j in (1, 2, 3))
        R = rot_y(q)
        o = np.array([x, 0.0, z])
        e = o + R @ np.array([geom.edge_xz[0], 0.0, geom.edge_xz[1]])
        vel = np.zeros(3) if prev is None else (e - prev) / dt
        prev = e
        rep = t.interact(geom, BucketPose(o, R, vel), dt)
        if rep.cut_volume > 0 or rep.pushed > 0 or rep.spilled > 0:
            t.relax_local(e, half=3.0)
        if k % 5 == 0:
            t.relax(iterations=2)
    dirty = tiles.dirty(t.height)
    nx, ny = t.height.shape
    rng = np.random.default_rng(c.seed + 3)
    noise = rng.normal(0, 1, (nx, ny))
    fn = fractal_noise((nx, ny), np.random.default_rng(c.seed + 11))
    kw = {"noise": noise, "pile_height": c.pile_height, "h0": h0}
    col0 = terrain_colors(t.height, t.base, t.cell, t.material.color, **kw)
    col1 = terrain_colors(t.height, t.base, t.cell, t.material.color, detail=True, fnoise=fn,
                          **kw)
    ext = (t.x0, t.x0 + nx * t.cell, t.y0, t.y0 + ny * t.cell)
    fig, axs = plt.subplots(1, 3, figsize=(15.0, 5.2))
    ax = axs[0]
    dh = t.height - h0
    v = max(float(np.abs(dh).max()), 1e-3)
    ax.imshow(dh.T, origin="lower", extent=ext, cmap="RdBu", vmin=-v, vmax=v,
              interpolation="nearest")
    for key, (si, sj) in dirty:
        x0, x1 = t.x0 + si.start * t.cell, t.x0 + (si.stop - 1) * t.cell
        y0, y1 = t.y0 + sj.start * t.cell, t.y0 + (sj.stop - 1) * t.cell
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec=INK, lw=2.0,
                                   zorder=5))
    for _, (si, sj) in first:
        x0 = t.x0 + si.start * t.cell
        y0 = t.y0 + sj.start * t.cell
        ax.add_patch(plt.Rectangle((x0, y0), (si.stop - 1 - si.start) * t.cell,
                                   (sj.stop - 1 - sj.start) * t.cell, fill=False, ec="#bbbbbb",
                                   lw=0.6))
    ax.set_title(f"height change after one pass (red cut,\nblue deposit); black = "
                 f"{len(dirty)} of {len(first)} tiles redrawn", loc="left", fontsize=11.5)
    ax.set_xlim(2, 20)
    ax.set_ylim(-9, 9)
    for ax_, col, ttl in ((axs[1], col0, "terrain_colors, detail=False\n(fast preset)"),
                          (axs[2], col1, ("terrain_colors, detail=True\n(balanced / photo / "
                                           "raytrace)"))):
        ax_.imshow(np.transpose(col, (1, 0, 2)), origin="lower", extent=ext,
                   interpolation="nearest")
        ax_.set_title(ttl, loc="left", fontsize=11.5)
        ax_.set_xlim(6.5, 15.5)
        ax_.set_ylim(-4.5, 4.5)
    for ax_ in axs:
        ax_.set_xlabel("x [m]")
        ax_.set_ylabel("y [m]")
        ax_.grid(False)
    fig.text(0.01, -0.03, "TerrainTiles: 32 x 32 cells (3.2 m) per debug mesh, redrawn when a "
             "height changed by > 1e-4 m. Colours are vertex colours (display only, no physics). "
             "crushed_stone, GenesisWLConfig pile, cad_wl bucket (CPU).", fontsize=10.5, color=INK2)
    fig.tight_layout()
    save(fig, DOC, "tiles_dirty.png")
    print(f"  tiles {len(dirty)}/{len(first)}, ledger rel err "
          f"{abs(t.total_volume() - (h0 - t.base).sum() * t.cell_area) / t.total_volume():.1e}")


# ---------------------------------------------------------------------------- 10 rates
def fig_rates():
    """Which work runs on which 100 Hz physics tick (10 ticks = one 0.1 s window).
    From genesis_wl.step, machine_scene.MachineScene.advance and
    genesis_fleet.FleetSimulator.step (its scene is a MachineScene; terrain_hz = camera_hz = control 20 Hz defaults)."""
    n = 10
    every = 5
    rows = {
        "genesis_wl (order in step())": [
            ("interact (cut / fill / push / spill)", LEDGER, range(n)),
            ("relax_local (only on ticks with a change)", LEDGER, range(n), "change"),
            ("relax() whole grid + bed relax", LEDGER, [k for k in range(n) if k % every == 0]),
            ("_update_support (4 wheel boxes)", BRIDGE, range(n)),
            ("GrainPool.update (with a grain pool)", BRIDGE,
             [k for k in range(n) if k % every == 0]),
            ("scene.step (Genesis rigid, 2 substeps)", PHYS, range(n)),
            ("display meshes + camera render", DISP, [k for k in range(n) if (k + 1) % every == 0]),
        ],
        "site (kinematic, --grains 0; order in MachineScene.advance)": [
            ("machine kinematics (no Genesis step)", DISP, range(n)),
            ("interact", LEDGER, range(n)),
            ("relax_local (change only)", LEDGER, range(n), "change"),
            ("dump truck only: feed + vessel relax", LEDGER, range(n)),
            ("relax() whole grid", LEDGER, [k for k in range(n) if k % every == 0]),
            ("display meshes + camera render", DISP, [k for k in range(n) if (k + 1) % every == 0]),
        ],
        "fleet (kinematic, --grains 0; order in MachineScene.advance)": [
            ("excavator: interact", LEDGER, range(n)),
            ("excavator: relax_local", LEDGER, range(n), "change"),
            ("loader: interact", LEDGER, range(n)),
            ("loader: relax_local", LEDGER, range(n), "change"),
            ("truck bed relax", LEDGER, [k for k in range(n) if k % every == 0]),
            ("relax() whole grid", LEDGER, [k for k in range(n) if k % every == 0]),
            ("trucks: wheel supports", BRIDGE, range(n)),
            ("trucks: scene.step (Genesis rigid)", PHYS, range(n)),
            ("display meshes + camera render", DISP, [k for k in range(n) if (k + 1) % every == 0]),
        ],
    }
    total = sum(len(v) for v in rows.values()) + len(rows)
    fig, ax = plt.subplots(figsize=(12.5, 0.36 * total + 1.4))
    y = 0
    yt, yl = [], []
    for back, items in rows.items():
        ax.text(-0.6, -y, back, fontsize=13, fontweight="bold", va="center", ha="left")
        y += 1
        for it in items:
            label, col, ks = it[0], it[1], list(it[2])
            hollow = len(it) > 3
            for k in ks:
                ax.add_patch(plt.Rectangle((k + 0.08, -y - 0.32), 0.84, 0.64,
                                           fc="white" if hollow else col, ec=col, lw=1.6,
                                           hatch="///" if hollow else None))
            yt.append(-y)
            yl.append(label)
            y += 1
    ax.set_yticks(yt, yl, fontsize=11)
    ax.set_xticks(np.arange(n) + 0.5, [f"{k}\n{k * 10} ms" for k in range(n)], fontsize=10.5)
    ax.set_xlim(-0.6, n)
    ax.set_ylim(-y + 0.4, 0.8)
    ax.grid(False)
    ax.spines["left"].set_visible(False)
    ax.set_xlabel("physics tick (100 Hz)")
    from matplotlib.patches import Patch
    ax.legend(handles=[Patch(fc=LEDGER, label="COARIA terrain / ledger"),
                       Patch(fc=PHYS, label="Genesis physics"),
                       Patch(fc=BRIDGE, label="COARIA code setting / reading Genesis state"),
                       Patch(fc=DISP, label="display / kinematics"),
                       Patch(fc="white", ec=LEDGER, hatch="///", label="only when cut / push / "
                             "spill happened")],
              loc="lower left", bbox_to_anchor=(0.0, 1.0), ncol=3, fontsize=10.5)
    fig.tight_layout()
    save(fig, DOC, "rates_timeline.png")


FIGS = {"layers": fig_layers, "ledger_flow": fig_ledger_flow, "params": fig_params,
        "column_cut": fig_column_cut, "relax": fig_relax, "reaction": fig_reaction,
        "grain_pool": fig_rock_pool, "conveyor": fig_conveyor, "tiles": fig_tiles,
        "rates": fig_rates}
FIG_ALIASES = {"rock_pool": "grain_pool"}  # old figure name


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("names", nargs="*", help=", ".join(FIGS))
    a = ap.parse_args()
    for old in set(a.names) & set(FIG_ALIASES):
        print(f"warning: figure name {old!r} is deprecated, use {FIG_ALIASES[old]!r}",
              file=sys.stderr)
    a.names = [FIG_ALIASES.get(n, n) for n in a.names]
    bad = [n for n in a.names if n not in FIGS]
    if bad:
        ap.error(f"unknown figure(s) {bad}; choose from {list(FIGS)}")
    for n in a.names or FIGS:
        print(f"[{n}]")
        FIGS[n]()
    assert "genesis" not in sys.modules, "Genesis must not be imported by the CPU figures"
    print("genesis imported:", "genesis" in sys.modules)


if __name__ == "__main__":
    main()
