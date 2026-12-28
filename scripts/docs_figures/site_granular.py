"""Figures and the comparison table for the site machines' particle mode (docs/granular_entities.md §6).

  # 1) collect the run outputs (outputs/videos/site_granular/<machine>/<machine>_<variant>/) into the CSV
  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/site_granular.py csv
  # 2) draw the figures (rtf/contents read the CSV + log.csv; frames read site_<view>.mp4)
  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/site_granular.py [rtf contents frames]

Never imports Genesis; it only reads what scripts/run_site.py wrote. Run the Genesis runs one
at a time (docs/granular_entities.md §6). Every number is ONE run (no
variance). Labels are English (no Japanese font assumed); the doc captions are Japanese.
Writes docs/bench/site_granular_compare.csv and docs/images/granular/site_*.png|jpg (each <= 300 KB).
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT / "outputs" / "videos" / "site_granular"
CSV = ROOT / "docs" / "bench" / "site_granular_compare.csv"
OUT = ROOT / "docs" / "images" / "granular"
MAX_BYTES = 300 * 1024
TICKS_PER_STEP = 5  # 100 Hz physics / 20 Hz control
CELL_M = 0.1  # site heightfield cell (genesis_site default)

MACHINES = ("cad_dozer", "cad_backhoe", "cad_truck")
VARIANTS = ("t0_cpu", "t0_gpu", "mpm", "mpm_nocam", "mpm_ss3", "mpm_ss2")
LABEL = {"t0_cpu": "T0 (CPU)", "t0_gpu": "T0 (GPU)", "mpm": "MPM (GPU)",
         "mpm_nocam": "MPM, no camera", "mpm_ss3": "MPM, substeps 3",
         "mpm_ss2": "MPM, substeps 2"}
COLOR = {"t0_cpu": "#8a8a8a", "t0_gpu": "#257de0", "mpm": "#f47230", "mpm_nocam": "#f2a600",
         "mpm_ss3": "#ee7fac", "mpm_ss2": "#6a4ce2"}
INK, INK2, GRID = "#191919", "#666666", "#e3e3e3"
DPI = 110
plt.rcParams.update({
    "font.size": 12, "axes.titlesize": 13, "axes.labelsize": 12, "legend.fontsize": 11,
    "axes.edgecolor": "#999999", "axes.labelcolor": INK, "text.color": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True, "grid.color": GRID,
    "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False,
    "lines.linewidth": 2.0, "legend.frameon": False, "figure.dpi": DPI, "savefig.dpi": DPI,
})

FIELDS = ["machine", "variant", "scene", "device", "cameras", "substeps", "sim_s", "wall_s", "rtf",
          "step_ms_mean", "step_ms_p99", "physics_ms_tick", "terrain_ms_tick", "machine_ms_tick",
          "vis_ms_tick", "render_ms_tick", "patch_ms_tick", "proxy_drive_ms_tick", "build_s",
          "particles_max", "converted_m3", "to_held_m3", "to_ground_m3", "to_outside_m3",
          "hold_per_cycle_m3", "bed_left_m3", "moved_m3", "centroid_dx_m", "proxy_pos_err_max_mm",
          "proxy_ang_err_max_deg", "ledger_checks", "ledger_errors", "ledger_rel_err_max",
          "volume_rel_error", "nonfinite_max", "gpu_base_mb", "gpu_peak_mb", "rss_peak_mb",
          "exit", "runs"]


def run_dir(machine: str, variant: str) -> Path:
    return RUNS / machine / f"{machine}_{variant}"


def _mem() -> dict:
    out = {}
    p = RUNS / "mem.txt"
    if p.exists():
        for line in p.read_text().splitlines():
            parts = line.split()
            out[(parts[0], parts[1])] = dict(x.split("=", 1) for x in parts[2:] if "=" in x)
    return out


def _log(machine: str, variant: str) -> list[dict]:
    p = run_dir(machine, variant) / "log.csv"
    return list(csv.DictReader(p.open())) if p.exists() else []


def bucket_contents(lc: list[dict]) -> np.ndarray:
    """T0 payload + particles the tool holds (privileged GroundTruth), m^3."""
    return np.array([float(r["payload_m3"]) + float(r["particle_held_m3"] or 0) for r in lc])


def bed_contents(lc: list[dict]) -> np.ndarray:
    """T0 vessel ledger + particles in the bed (privileged GroundTruth), m^3."""
    return np.array([float(r["vessel_m3"]) + float(r["particle_held_m3"] or 0) for r in lc])


def hold_per_cycle(lc: list[dict]) -> list[float]:
    """Backhoe: what the bucket carries at the start of each swing (max over swing_dump)."""
    out, cur = [], None
    v = bucket_contents(lc)
    for r, x in zip(lc, v):
        if r["phase"] == "swing_dump":
            cur = max(cur or 0.0, x)
        elif cur is not None:
            out.append(cur)
            cur = None
    if cur is not None:
        out.append(cur)
    return out


def _centroid_dx(h0: np.ndarray, h1: np.ndarray, x0: float) -> float:
    """x shift (m) of the material centroid over the whole field (heights above 0)."""
    x = x0 + CELL_M * (np.arange(h0.shape[0]) + 0.5)

    def cx(h):
        w = h.clip(0).sum(1)
        return float((w * x).sum() / max(w.sum(), 1e-12))
    return round(cx(h1) - cx(h0), 3)


def collect() -> None:
    mem = _mem()
    rows = []
    for m in MACHINES:
        for v in VARIANTS:
            d = run_dir(m, v)
            log = RUNS / m / f"{v}.log"
            if not log.exists():
                continue
            ex = log.read_text().strip().splitlines()[-1]
            rep = d / "report.json"
            if not rep.exists():
                rows.append({"machine": m, "variant": v, "exit": ex, "runs": 0})
                continue
            r = json.loads(rep.read_text())
            lc = _log(m, v)
            ticks = max(len(lc) * TICKS_PER_STEP, 1)
            tm = r["timing_s"]
            pm = r.get("particle_mode") or {}
            pp = pm.get("patch") or {}
            prox = pm.get("proxies") or []
            mk = mem.get((v, m), {})

            def ms(k, tm=tm, ticks=ticks):
                return round(1e3 * tm.get(k, 0.0) / ticks, 2)
            h0, h1 = np.load(d / "height_initial.npy"), np.load(d / "height_final.npy")
            row = {
                "machine": m, "variant": v, "scene": r.get("granular_scene") or "",
                "device": r["device"], "cameras": "+".join(r["cameras"]) or "none",
                "substeps": pm.get("substeps", ""), "sim_s": round(r["sim_s"], 2),
                "wall_s": round(r["wall_s"], 2), "rtf": round(r["rtf"], 3),
                "step_ms_mean": round(r["step_wall_ms"]["mean"], 1),
                "step_ms_p99": round(r["step_wall_ms"]["p99"], 1),
                "physics_ms_tick": ms("physics"), "terrain_ms_tick": ms("terrain"),
                "machine_ms_tick": ms("machine"), "vis_ms_tick": ms("vis"),
                "render_ms_tick": ms("render"),
                # "granular" in genesis_site timing includes the proxy drive, not scene.step()
                "patch_ms_tick": round(ms("granular") - sum(p.get("drive_ms", 0.0)
                                                            for p in prox) / ticks, 2)
                if pm else 0.0,
                "proxy_drive_ms_tick": round(sum(p.get("drive_ms", 0.0) for p in prox) / ticks, 2),
                "build_s": round(r["build_s"], 1),
                "particles_max": max((int(x["particles_active"] or 0) for x in lc), default=0),
                "converted_m3": round(pp.get("converted_m3", 0.0), 4),
                "to_held_m3": round(pp.get("to_held_m3", 0.0), 4),
                "to_ground_m3": round(pp.get("to_ground_m3", 0.0), 4),
                "to_outside_m3": round(pp.get("to_outside_m3", 0.0), 4),
                "hold_per_cycle_m3": "/".join(f"{x:.3f}" for x in hold_per_cycle(lc))
                if m == "cad_backhoe" else "",
                "bed_left_m3": round(float(bed_contents(lc)[-1]), 4) if m == "cad_truck" else "",
                # half the summed |dh| over the field: material moved (cut = fill when conserved)
                "moved_m3": round(0.5 * float(np.abs(h1 - h0).sum()) * CELL_M ** 2, 3)
                if m != "cad_truck" else "",
                "centroid_dx_m": _centroid_dx(h0, h1, r["terrain_origin"][0])
                if m != "cad_truck" else "",
                "proxy_pos_err_max_mm": round(1e3 * max((p["pos_err_max_m"] for p in prox),
                                                        default=0.0), 3) if prox else "",
                "proxy_ang_err_max_deg": round(max(p["ang_err_max_deg"] for p in prox), 4)
                if prox else "",
                "ledger_checks": pm.get("ledger_checks", ""),
                "ledger_errors": pm.get("ledger_errors", ""),
                "ledger_rel_err_max": f"{pm['ledger_rel_err_max']:.2e}" if pm else "",
                "volume_rel_error": f"{r['volume_rel_error']:.2e}",
                "nonfinite_max": pm.get("nonfinite_max", ""),
                "gpu_base_mb": mk.get("base_mb", ""), "gpu_peak_mb": mk.get("peak_mb", ""),
                "rss_peak_mb": round(int(mk["rss_kb"]) / 1024) if mk.get("rss_kb") else "",
                "exit": ex, "runs": 1,
            }
            rows.append(row)
    CSV.parent.mkdir(parents=True, exist_ok=True)
    with CSV.open("w", newline="") as f:
        w = csv.DictWriter(f, FIELDS, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print(f"{CSV.relative_to(ROOT)}  {len(rows)} rows")


def _rows() -> list[dict]:
    return [r for r in csv.DictReader(CSV.open()) if r.get("rtf")]


def _report(p: Path) -> None:
    kb = p.stat().st_size / 1024
    assert kb * 1024 <= MAX_BYTES, f"{p} is {kb:.0f} KB (> 300 KB)"
    print(f"{p.relative_to(ROOT)}  {kb:.0f} KB")


def save(fig, name: str) -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / name
    fig.savefig(p, bbox_inches="tight", pad_inches=0.12, facecolor="white")
    plt.close(fig)
    im = Image.open(p).convert("RGB")
    im.quantize(colors=128, method=Image.Quantize.MEDIANCUT).save(p, optimize=True)
    _report(p)


def fig_rtf() -> None:
    """RTF and wall time per physics tick per machine and variant (two panels)."""
    rows = _rows()
    names = [f"{r['machine'].removeprefix('cad_')} - {LABEL[r['variant']]}" for r in rows]
    y = np.arange(len(rows))[::-1].astype(float)
    # gap between machines
    gap, prev = 0.0, None
    for i, r in enumerate(rows):
        if prev is not None and r["machine"] != prev:
            gap += 0.6
        y[i] -= gap
        prev = r["machine"]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 0.45 * len(rows) + 2.0), sharey=True)
    parts = [("physics_ms_tick", 1.0), ("proxy_drive_ms_tick", 0.75), ("terrain_ms_tick", 0.55),
             ("patch_ms_tick", 0.4), ("render_ms_tick", 0.25)]
    for yi, r in zip(y, rows):
        c = COLOR[r["variant"]]
        a1.barh(yi, float(r["rtf"]), color=c, height=0.62)
        a1.text(float(r["rtf"]) + 0.03, yi, f"{float(r['rtf']):.2f}", va="center", fontsize=11)
        total = float(r["step_ms_mean"]) / TICKS_PER_STEP
        vals = [max(float(r[k] or 0), 0.0) for k, _ in parts]
        vals.append(max(total - sum(vals), 0.0))
        x0 = 0.0
        for w, alpha in zip(vals, [a for _, a in parts] + [0.1]):
            a2.barh(yi, w, left=x0, color=c, alpha=alpha, height=0.62, edgecolor="white",
                    linewidth=1.5)
            x0 += w
        a2.text(x0 + 0.3, yi, f"{x0:.1f}", va="center", fontsize=11)
    a1.axvline(1.0, color=INK2, lw=1.2, ls="--")
    a1.text(1.02, y[0] + 0.5, "RTF = 1", color=INK2, fontsize=10)
    a1.set_yticks(y, names)
    a1.set_xlabel("RTF (sim time / wall time, whole run)")
    a2.set_xlabel("ms per physics tick: physics | proxy | terrain | patch | render | other")
    a1.set_title("RTF (side + closeup 640x360 @ 20 Hz, sync)", loc="left")
    a2.set_title("Time per physics tick (opacity = stage)", loc="left")
    fig.text(0.01, -0.02, "single run each - genesis-world 1.5.0, 100 Hz "
             "physics, MPM psize 0.05, grid 10, substeps 5 unless noted, no ROS",
             color=INK2, fontsize=10)
    fig.tight_layout()
    save(fig, "site_granular_rtf.png")


def fig_contents() -> None:
    """Backhoe bucket and truck bed contents over time: T0 vs MPM (privileged GroundTruth)."""
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(12, 3.9))
    for v in ("t0_cpu", "mpm", "mpm_ss3", "mpm_ss2"):
        lc = _log("cad_backhoe", v)
        if lc:
            t = np.array([float(r["t"]) for r in lc])
            a1.plot(t, bucket_contents(lc), color=COLOR[v], label=LABEL[v],
                    lw=2.0 if v in ("t0_cpu", "mpm") else 1.3)
    a1.set_title("cad_backhoe: bucket contents (small_pile)", loc="left")
    a1.set_ylabel("m$^3$")
    a1.set_xlabel("sim time (s)")
    a1.legend(loc="upper right", fontsize=10)
    for v in ("t0_cpu", "mpm"):
        lc = _log("cad_truck", v)
        if lc:
            t = np.array([float(r["t"]) for r in lc])
            k = t >= 44.0
            a2.plot(t[k], bed_contents(lc)[k], color=COLOR[v], label=LABEL[v])
    a2.set_title("cad_truck: bed contents during the dump", loc="left")
    a2.set_xlabel("sim time (s)")
    a2.legend(loc="upper right", fontsize=10)
    fig.text(0.01, -0.03, "T0 ledger (payload / vessel) + particles held by the tool proxy "
             "(privileged GroundTruth, not a policy input). Uncalibrated; single run each.",
             color=INK2, fontsize=10)
    fig.tight_layout()
    save(fig, "site_granular_contents.png")


def _font(size: int):
    for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",):
        if Path(f).exists():
            return ImageFont.truetype(f, size)
    return ImageFont.load_default()


# frame times (s) per machine: picked from the phase log (same sim time in every variant)
FRAME_T = {
    "cad_dozer": [("push", 4.0), ("push", 7.0), ("raise", 9.5), ("done", 18.5)],
    "cad_backhoe": [("dig", 4.0), ("curl", 6.5), ("swing", 8.5), ("dump", 11.0)],
    "cad_truck": [("tip", 48.0), ("tip", 51.0), ("tip", 55.0), ("drive_off", 62.0)],
}


# the views used in the doc (the side view shows the dozer's travel and the dump pile best)
FRAME_VIEWS = [("cad_dozer", "side"), ("cad_backhoe", "closeup"), ("cad_truck", "side"),
               ("cad_truck", "closeup")]


def _frame(machine: str, variant: str, view: str, t: float) -> Image.Image | None:
    import imageio.v3 as iio
    p = run_dir(machine, variant) / f"site_{view}.mp4"
    if not p.exists():
        return None
    i = round(t * 20) - 1  # one frame per control step (20 Hz), first at t = 0.05
    for k, fr in enumerate(iio.imiter(p)):
        if k == i:
            return Image.fromarray(fr)
    return None


def fig_frames(machine: str, view: str = "closeup") -> None:
    """Rows = T0 / MPM, columns = FRAME_T[machine]."""
    cols = FRAME_T[machine]
    variants = ("t0_cpu", "mpm")
    tw, th, lab, head = 384, 216, 120, 30
    sheet = Image.new("RGB", (lab + tw * len(cols), head + th * len(variants)), "white")
    d = ImageDraw.Draw(sheet)
    f = _font(16)
    for j, (ph, t) in enumerate(cols):
        d.text((lab + j * tw + 8, 6), f"{ph}  t = {t:.1f} s", fill=INK, font=f)
    for i, v in enumerate(variants):
        d.text((8, head + i * th + th // 2 - 10), LABEL[v].split(" (")[0], fill=INK, font=f)
        for j, (_, t) in enumerate(cols):
            im = _frame(machine, v, view, t)
            if im is not None:
                sheet.paste(im.convert("RGB").resize((tw, th), Image.LANCZOS),
                            (lab + j * tw, head + i * th))
    p = OUT / f"site_frames_{machine}_{view}.jpg"
    OUT.mkdir(parents=True, exist_ok=True)
    q = 85
    while True:
        sheet.save(p, quality=q, optimize=True)
        if p.stat().st_size <= MAX_BYTES or q <= 40:
            break
        q -= 5
    _report(p)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("names", nargs="*", default=["rtf", "contents", "frames"])
    a = ap.parse_args()
    for n in a.names:
        if n == "csv":
            collect()
        elif n == "rtf":
            fig_rtf()
        elif n == "contents":
            fig_contents()
        elif n == "frames":
            for m, view in FRAME_VIEWS:
                fig_frames(m, view)
        else:
            raise SystemExit(f"unknown figure {n}")


if __name__ == "__main__":
    main()
