"""Figures and the comparison table for docs/granular_entities.md (T0 vs Genesis MPM/PBD).

  # 1) collect the run outputs (outputs/videos/granular/<variant>/<model>_soil/) into the CSV
  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/granular.py csv
  # 2) draw the figures (rtf/bucket read the CSV + log.csv; frames read the frame_*.png)
  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/granular.py [rtf bucket frames]
  # 3) coarse-particle sheets (§8.2): 6 closeup frames, 3x2, from the run_dig.py runs in
  #    outputs/docs_shots/granular_coarse_p<psize>/ (cad_wl, plant cad; not part of "all")
  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/granular.py coarse_sheet

This script never imports Genesis; it only reads what scripts/run_dig.py wrote. Run the Genesis
runs one at a time (see docs/granular_entities.md §4). Every number is
ONE run (no variance). Labels are English (no Japanese font assumed); the doc captions are Japanese.
Writes docs/bench/granular_compare.csv and docs/images/granular/*.png|jpg (each <= 300 KB).
The frames sheet is drawn for cad_wl only (T0 and MPM rows; PBD is not shown in demos).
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
RUNS = ROOT / "outputs" / "videos" / "granular"
CSV = ROOT / "docs" / "bench" / "granular_compare.csv"
OUT = ROOT / "docs" / "images" / "granular"
MAX_BYTES = 300 * 1024
TICKS_PER_STEP = 5  # 100 Hz physics / 20 Hz control

# (variant dir, model, short label) in display order
ORDER = [("t0_gpu", "cad_wl"), ("mpm", "cad_wl")]
MODELS = {m for _, m in ORDER}
LABEL = {"t0_cpu": "T0 (CPU)", "t0_gpu": "T0 (GPU)", "mpm": "MPM.Sand", "pbd": "PBD.Liquid"}
# categorical colour follows the variant (entity), fixed order; T0 cpu/gpu share the T0 hue
COLOR = {"t0_cpu": "#8a8a8a", "t0_gpu": "#257de0", "mpm": "#f47230", "pbd": "#00b894"}
INK, INK2, GRID = "#191919", "#666666", "#e3e3e3"
DPI = 110
plt.rcParams.update({
    "font.size": 12, "axes.titlesize": 13, "axes.labelsize": 12, "legend.fontsize": 11,
    "axes.edgecolor": "#999999", "axes.labelcolor": INK, "text.color": INK,
    "xtick.color": INK2, "ytick.color": INK2, "axes.grid": True, "grid.color": GRID,
    "axes.axisbelow": True, "axes.spines.top": False, "axes.spines.right": False,
    "lines.linewidth": 2.0, "legend.frameon": False, "figure.dpi": DPI, "savefig.dpi": DPI,
})

FIELDS = ["variant", "model", "material", "scene", "device", "cameras", "render", "sim_s", "wall_s",
          "rtf", "step_ms_mean", "step_ms_p99", "physics_ms_tick", "terrain_ms_tick",
          "render_ms_tick", "granular_ms_tick", "build_s", "particles_max", "activations",
          "converted_last_m3", "converted_cum_m3",
          "max_particles_in_bucket_m3", "to_payload_m3", "to_ground_m3", "to_outside_m3",
          "max_load_kg", "ledger_max_rel_err", "volume_rel_error", "outside_m3",
          "activate_ms", "release_ms", "gpu_base_mb", "gpu_peak_mb",
          "rss_peak_mb", "exit", "runs"]


def run_dir(variant: str, model: str) -> Path:
    return RUNS / variant / f"{model}_soil"


def _mem() -> dict:
    out = {}
    p = RUNS / "mem.txt"
    if p.exists():
        for line in p.read_text().splitlines():
            parts = line.split()
            kv = dict(x.split("=", 1) for x in parts[2:] if "=" in x)
            out[(parts[0], parts[1])] = kv
    return out


def collect() -> None:
    mem = _mem()
    rows = []
    for v, m in ORDER:
        d = run_dir(v, m)
        rep = d / "report.json"
        log = RUNS / v / f"{m}.log"
        ex = log.read_text().strip().splitlines()[-1] if log.exists() else "missing"
        if not rep.exists():
            rows.append({"variant": v, "model": m, "exit": ex, "runs": 0})
            continue
        r = json.loads(rep.read_text())
        lc = list(csv.DictReader((d / "log.csv").open()))
        ticks = max(len(lc) * TICKS_PER_STEP, 1)
        tm = r["timing_s"]
        pp = r.get("particle_patch") or {}
        mk = mem.get((v, m), {})
        pa = [int(x.get("particles_active") or 0) for x in lc]

        def ms(k, tm=tm, ticks=ticks):
            return round(1e3 * tm.get(k, 0.0) / ticks, 2)
        rows.append({
            "variant": v, "model": m, "material": r["material"],
            "scene": r.get("granular_scene") or "standard", "device": r["device"],
            "cameras": "+".join(r["cameras"]), "render": r["render"],
            "sim_s": r["sim_s"], "wall_s": round(r["wall_s"], 2), "rtf": round(r["rtf"], 3),
            "step_ms_mean": round(r["step_wall_ms"]["mean"], 1),
            "step_ms_p99": round(r["step_wall_ms"]["p99"], 1),
            "physics_ms_tick": ms("physics"), "terrain_ms_tick": ms("terrain"),
            "render_ms_tick": ms("render"), "granular_ms_tick": ms("granular"),
            "build_s": round(r["build_s"], 1), "particles_max": max(pa) if pa else 0,
            # run_dig.py resets twice (connect + reset): converted_cum_m3 sums both activations
            "activations": pp.get("activations", 0),
            "converted_last_m3": round(pp.get("converted_last_m3", 0.0), 4),
            "converted_cum_m3": round(pp.get("converted_m3", 0.0), 4),
            "max_particles_in_bucket_m3": round(r.get("max_particles_in_bucket_m3", 0.0), 4),
            "to_payload_m3": round(pp.get("to_payload_m3", 0.0), 4),
            "to_ground_m3": round(pp.get("to_ground_m3", 0.0), 4),
            "to_outside_m3": round(pp.get("to_outside_m3", 0.0), 4),
            "max_load_kg": round(r["max_load_kg"], 1),
            "ledger_max_rel_err": f"{r.get('ledger_max_rel_err', 0.0):.2e}",
            "volume_rel_error": f"{r['volume_rel_error']:.2e}", "outside_m3": r["outside_m3"],
            "activate_ms": "/".join(f"{x:.1f}" for x in pp.get("activate_ms", [])),
            "release_ms": "/".join(f"{x:.1f}" for x in pp.get("release_ms", [])),
            "gpu_base_mb": mk.get("base_mb", ""), "gpu_peak_mb": mk.get("peak_mb", ""),
            "rss_peak_mb": round(int(mk["rss_kb"]) / 1024) if mk.get("rss_kb") else "",
            "exit": ex, "runs": 1,
        })
    CSV.parent.mkdir(parents=True, exist_ok=True)
    with CSV.open("w", newline="") as f:
        w = csv.DictWriter(f, FIELDS, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print(f"{CSV.relative_to(ROOT)}  {len(rows)} rows")


def _rows() -> list[dict]:
    return [r for r in csv.DictReader(CSV.open()) if r.get("rtf")]


def save(fig, name: str) -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / name
    fig.savefig(p, bbox_inches="tight", pad_inches=0.12)
    plt.close(fig)
    if p.suffix == ".png":
        im = Image.open(p).convert("RGB")
        im.quantize(colors=128, method=Image.Quantize.MEDIANCUT).save(p, optimize=True)
    _report(p)


def _report(p: Path) -> None:
    kb = p.stat().st_size / 1024
    assert kb * 1024 <= MAX_BYTES, f"{p} is {kb:.0f} KB (> 300 KB)"
    print(f"{p.relative_to(ROOT)}  {kb:.0f} KB")


def fig_rtf() -> None:
    """RTF and wall time per physics tick (one axis each, two panels)."""
    rows = [r for r in _rows() if r["model"] in MODELS]
    names = [f"{LABEL[r['variant']]} - {r['model']}" for r in rows]
    y = np.arange(len(rows))[::-1]
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(11.5, 0.5 * len(rows) + 1.6), sharey=True)
    for yi, r in zip(y, rows):
        c = COLOR[r["variant"]]
        a1.barh(yi, float(r["rtf"]), color=c, height=0.62)
        a1.text(float(r["rtf"]) + 0.04, yi, f"{float(r['rtf']):.2f}", va="center", fontsize=11)
        parts = [("physics_ms_tick", 1.0), ("terrain_ms_tick", 0.6), ("granular_ms_tick", 0.4),
                 ("render_ms_tick", 0.25)]
        total = float(r["step_ms_mean"]) / TICKS_PER_STEP
        vals = [float(r[k]) for k, _ in parts]
        vals.append(max(total - sum(vals), 0.0))  # support springs, visual sync, control, logging
        x0 = 0.0
        for w, alpha in zip(vals, [a for _, a in parts] + [0.1]):
            a2.barh(yi, w, left=x0, color=c, alpha=alpha, height=0.62, edgecolor="white",
                    linewidth=1.5)
            x0 += w
        a2.text(x0 + 0.3, yi, f"{x0:.1f}", va="center", fontsize=11)
    a1.axvline(1.0, color=INK2, lw=1.2, ls="--")
    a1.text(1.02, y[-1] - 0.45, "RTF = 1", color=INK2, fontsize=10)
    a1.set_yticks(y, names)
    a1.set_xlabel("RTF (sim time / wall time, whole run)")
    a2.set_xlabel("ms per physics tick: physics | terrain | patch | render | other")
    a1.set_title("RTF (2 cameras 640x360 @ 20 Hz, sync render)", loc="left")
    a2.set_title("Time per physics tick (opacity = stage)", loc="left")
    fig.text(0.01, -0.02, "single run each - genesis-world 1.5.0, "
             "100 Hz physics, substeps 2, no ROS", color=INK2, fontsize=10)
    fig.tight_layout()
    save(fig, "granular_rtf.png")


def fig_bucket() -> None:
    """Material in the bucket over time: T0 payload + particles inside the bucket (kg)."""
    fig, ax0 = plt.subplots(1, 1, figsize=(6.2, 3.9))
    axes = [ax0]
    for ax, model in zip(axes, ("cad_wl",)):
        for v, m in ORDER:
            if m != model or v == "t0_cpu":
                continue
            p = run_dir(v, m) / "log.csv"
            if not p.exists():
                continue
            lc = list(csv.DictReader(p.open()))
            t = np.array([float(x["t"]) for x in lc])
            kg = np.array([float(x["payload_kg"]) + float(x.get("particles_in_bucket_kg") or 0)
                           for x in lc])
            ax.plot(t, kg, color=COLOR[v], label=LABEL[v])
            i = int(np.argmax(kg))
            if kg[i] > 0:
                ax.annotate(f"{kg[i]:.0f}", (t[i], kg[i]), textcoords="offset points",
                            xytext=(4, 4), fontsize=10, color=INK)
        ax.set_title(model, loc="left")
        ax.set_xlabel("sim time (s)")
    axes[0].set_ylabel("bucket contents (kg)")
    for ax in axes:
        ax.legend(loc="upper right")
    fig.text(0.01, -0.03, "T0 payload ledger + particles inside the bucket profile (privileged "
             "GroundTruth). Uncalibrated materials; single run each.", color=INK2, fontsize=10)
    fig.tight_layout()
    save(fig, "granular_bucket.png")


def _font(size: int):
    for f in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",):
        if Path(f).exists():
            return ImageFont.truetype(f, size)
    return ImageFont.load_default()


def fig_frames(model: str = "cad_wl", phases=("approach", "crowd", "curl", "reverse"),
               cam: int = 1) -> None:
    """Rows = variants, columns = phases. cam 0 = side, 1 = closeup (left/right half of frame_*)."""
    variants = [v for v, m in ORDER if m == model and v != "t0_cpu"]
    tw, th, lab = 384, 216, 150
    head = 30
    sheet = Image.new("RGB", (lab + tw * len(phases), head + th * len(variants)), "white")
    d = ImageDraw.Draw(sheet)
    f = _font(17)
    for j, ph in enumerate(phases):
        d.text((lab + j * tw + 8, 6), ph, fill=INK, font=f)
    for i, v in enumerate(variants):
        d.text((8, head + i * th + th // 2 - 10), LABEL[v], fill=INK, font=f)
        for j, ph in enumerate(phases):
            p = run_dir(v, model) / f"frame_{ph}.png"
            if not p.exists():
                continue
            im = Image.open(p).convert("RGB")
            w = im.width // 2
            im = im.crop((cam * w, 0, (cam + 1) * w, im.height)).resize((tw, th), Image.LANCZOS)
            sheet.paste(im, (lab + j * tw, head + i * th))
    p = OUT / f"granular_frames_{model}_{'side' if cam == 0 else 'closeup'}.jpg"
    OUT.mkdir(parents=True, exist_ok=True)
    q = 85
    while True:
        sheet.save(p, quality=q, optimize=True)
        if p.stat().st_size <= MAX_BYTES or q <= 40:
            break
        q -= 5
    _report(p)


# §8.2 coarse particles: run_dig.py --device gpu --granular-scene small_pile --granular-config
# configs/granular/coarse_<psize>.yaml --cameras side,closeup --seconds 15 --out <COARSE_RUNS>/p<psize>
COARSE_RUNS = ROOT / "outputs" / "docs_shots"
COARSE_PSIZES = ("0.2", "0.3")
COARSE_TIMES = (2.0, 4.0, 6.0, 8.0, 10.0, 12.0)  # sim seconds, one tile each (3 x 2)


def fig_coarse_sheet(psize: str, model: str = "cad_wl", cam: str = "closeup",
                     times=COARSE_TIMES, tile=(480, 270), quality: int = 75) -> None:
    """3 x 2 sheet of dig_<cam>.mp4 frames. Frame i is labelled with log.csv row i's time
    (one frame per 20 Hz control step; with deferred rendering the last step has no frame)."""
    import imageio.v2 as iio

    run = COARSE_RUNS / f"granular_coarse_p{psize}" / f"{model}_soil"
    frames = list(iio.mimread(run / f"dig_{cam}.mp4", memtest=False))
    ts = np.array([float(r["t"]) for r in csv.DictReader((run / "log.csv").open())])
    assert len(ts) - 1 <= len(frames) <= len(ts), (len(frames), len(ts))
    tw, th = tile
    sheet = Image.new("RGB", (3 * tw, 2 * th), "white")
    d = ImageDraw.Draw(sheet)
    f = _font(16)
    for k, t in enumerate(times):
        i = int(np.argmin(np.abs(ts[:len(frames)] - t)))
        im = Image.fromarray(frames[i]).convert("RGB").resize((tw, th), Image.LANCZOS)
        x, y = (k % 3) * tw, (k // 3) * th
        sheet.paste(im, (x, y))
        d.rectangle((x, y, x + 66, y + 22), fill="white")
        d.text((x + 5, y + 2), f"t={ts[i]:.1f}", fill=INK, font=f)
    p = OUT / f"coarse_{model}_{cam}_p{psize}.jpg"
    OUT.mkdir(parents=True, exist_ok=True)
    sheet.save(p, quality=quality, optimize=True)
    _report(p)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("names", nargs="*", default=["rtf", "bucket", "frames"])
    a = ap.parse_args()
    for n in a.names:
        if n == "csv":
            collect()
        elif n == "rtf":
            fig_rtf()
        elif n == "bucket":
            fig_bucket()
        elif n == "frames":
            fig_frames("cad_wl", cam=1)
        elif n == "coarse_sheet":
            for ps in COARSE_PSIZES:
                fig_coarse_sheet(ps)
        else:
            raise SystemExit(f"unknown figure {n}")


if __name__ == "__main__":
    main()
