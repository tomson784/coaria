"""Telemetry video of a run_fleet.py output: one camera with a HUD, a table of the current values
and four strip charts (joint angles, bucket forces of the T0 terrain model, payloads, real time).

  PYTHONPATH=src .venv/bin/python scripts/run_fleet.py --models cad --motion kinematic \\
      --cameras overview,excavator,loader,follow_b --res 1280x720 --stream-video --telemetry \\
      --out outputs/videos/cad_models --tag fleet_telemetry
  PYTHONPATH=src .venv/bin/python scripts/make_fleet_telemetry_video.py \\
      outputs/videos/cad_models/fleet_telemetry --view excavator      # loader | truck_b | overview

Reads <run_dir>/fleet_<camera>.mp4, telemetry.csv, telemetry_meta.json (and report.json if
present); writes <run_dir>/telemetry_<view>.mp4 (1920x1080, 20 fps = real time of the SIM clock)
and telemetry_<view>_preview.jpg. Frame i of the camera video is row i of telemetry.csv (one
frame and one row per control step). Composition is offline: it does not change the real-time
factors shown (they were measured during the run). Labels are English (no CJK font installed).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import imageio.v2 as imageio
import matplotlib.pyplot as plt
import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 1920, 1080
MAIN = (1280, 720)
CHART = (640, 270)
FPS_DEFAULT = 20
BG = (22, 24, 29)
INK = (230, 230, 230)
INK2 = (160, 164, 172)
# one fixed colour per signal in all videos
C = ["#257de0", "#f47230", "#00b894", "#f2a600", "#ee7fac", "#008a17", "#6a4ce2", "#ec4647"]
COL = {
    "exc_swing_deg": C[0], "exc_boom_deg": C[1], "exc_arm_deg": C[2], "exc_bucket_deg": C[3],
    "wl_artic_deg": C[0], "wl_lift_deg": C[1], "wl_tilt_deg": C[3],
    "F_cut": C[1], "F_passive": C[4], "F_weight": C[2], "F_peak": "#e6e6e6",
    "exc": C[0], "wl": C[1], "truck_a": C[7], "truck_b": C[6],
    "rtf_1s": "#e6e6e6", "rtf_phys": C[2], "physics": C[0], "vis": C[3], "render": C[4],
    "v_cmd": "#e6e6e6", "v": C[6], "payload_link": C[3], "pitch": C[0], "roll": C[1],
    "susp": C[2], "axle0": C[0], "axle1": C[1], "axle2": C[2], "overflow": C[4],
}
VIEW_CAMERA = {"overview": "overview", "excavator": "excavator", "loader": "loader",
               "truck_b": "follow_b"}
PHASE_KIND = {"dig / fill": ("penetrate", "dig", "curl", "crowd"), "dump": ("dump",),
              "parked / idle": ("parked", "park", "done", "gone", "start")}
PHASE_COL = {"dig / fill": C[1], "dump": C[2], "parked / idle": "#888888", "move": C[0]}
VIEW_PHASE = {"excavator": "exc_phase", "loader": "wl_phase", "truck_b": "truck_b_phase",
              "overview": None}


def font(size: int, mono: bool = False, bold: bool = False):
    name = "DejaVuSansMono" if mono else "DejaVuSans"
    name += "-Bold" if bold else ""
    for d in ("/usr/share/fonts/truetype/dejavu", str(Path(matplotlib.get_data_path()) / "fonts/ttf")):
        p = Path(d) / f"{name}.ttf"
        if p.exists():
            return ImageFont.truetype(str(p), size)
    return ImageFont.load_default(size)


def load(run: Path) -> tuple[dict, dict, dict]:
    with open(run / "telemetry.csv") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise SystemExit(f"{run}/telemetry.csv has no rows")
    d: dict = {}
    for k in rows[0]:
        vals = [r[k] for r in rows]
        try:
            d[k] = np.array([float(v) for v in vals])
        except ValueError:
            d[k] = np.array(vals, dtype=object)
    meta = json.loads((run / "telemetry_meta.json").read_text()) \
        if (run / "telemetry_meta.json").exists() else {}
    rep = json.loads((run / "report.json").read_text()) if (run / "report.json").exists() else {}
    return d, meta, rep


def trailing_rtf(dt_s: np.ndarray, period: float, n: int) -> np.ndarray:
    """period * k / sum of the last k (<= n) step times."""
    c = np.concatenate([[0.0], np.cumsum(np.nan_to_num(dt_s))])
    i = np.arange(1, len(dt_s) + 1)
    k = np.minimum(i, n)
    s = c[i] - c[i - k]
    return np.where(s > 0, k * period / np.where(s > 0, s, 1), np.nan)


def phase_kind(ph: str) -> str:
    return next((k for k, v in PHASE_KIND.items() if ph in v), "move")


# ---------------------------------------------------------------------------- charts
class Chart:
    """One strip chart: matplotlib background (lines over the whole run or a window), PIL
    overlay per frame (cursor, dimmed future, current-value dots)."""

    TOP = 64  # px for the title / legend band drawn with PIL

    def __init__(self, title: str, series: list[tuple[str, np.ndarray, str]], t: np.ndarray,
                 ylabel: str = "", hlines=(), phases=None, stack: bool = False,
                 note: str = "", ylim=None, yscale=None) -> None:
        """series: (name, values, colour[, matplotlib line kwargs]); yscale: None (linear) or
        (name, kwargs), e.g. ("symlog", {"linthresh": 1}) for series of very different size."""
        self.title, self.series, self.t = title, series, t
        self.yscale = yscale
        self.hlines, self.phases, self.stack, self.note = hlines, phases, stack, note
        self.ylim = ylim
        self.ylabel = ylabel
        self._cache: tuple | None = None

    def _render(self, xlim: tuple[float, float]):
        w, h = CHART
        fig = plt.figure(figsize=(w / 100, (h - self.TOP) / 100), dpi=100, facecolor="#16181d")
        ax = fig.add_axes((0.13, 0.17, 0.84, 0.78), facecolor="#1d2027")
        t = self.t
        if self.phases is not None:
            start = 0
            for i in range(1, len(t) + 1):
                if i == len(t) or self.phases[i] != self.phases[start]:
                    ax.axvspan(t[start], t[min(i, len(t) - 1)],
                               color=PHASE_COL[phase_kind(self.phases[start])], alpha=0.18, lw=0)
                    start = i
        if self.stack:
            ax.stackplot(t, *[s[1] for s in self.series], colors=[s[2] for s in self.series],
                         alpha=0.9, lw=0)
        else:
            for s in self.series:
                kw = {"lw": 3 if s[2] != "#e6e6e6" else 2.2, **(s[3] if len(s) > 3 else {})}
                ax.plot(t, s[1], color=s[2], **kw)
        for y, lab in self.hlines:
            ax.axhline(y, color="#e6e6e6", ls="--", lw=1.5, zorder=5)
            ax.text(xlim[0], y, f" {lab}", color="#e6e6e6", fontsize=14.4, va="bottom", zorder=5)
        ax.margins(y=0.12)
        if self.yscale is not None:
            ax.set_yscale(self.yscale[0], **self.yscale[1])
        ax.set_xlim(*xlim)
        if self.ylim is not None:
            ax.set_ylim(*self.ylim)
        ax.tick_params(colors="#cfcfcf", labelsize=14.4, length=4)  # 20 px at 100 dpi
        if self.yscale is None:
            ax.locator_params(axis="y", nbins=4)
        ax.locator_params(axis="x", nbins=5)
        for sp in ax.spines.values():
            sp.set_color("#555a64")
        ax.grid(color="#3a3e47", lw=0.8)
        fig.canvas.draw()
        img = Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy())
        tr = ax.transData
        bbox = ax.get_window_extent()
        fig_h = fig.bbox.height
        plt.close(fig)

        def to_px(x, y):
            px, py = tr.transform((x, y))
            return float(px), float(fig_h - py)
        box = (bbox.x0, fig_h - bbox.y1, bbox.x1, fig_h - bbox.y0)
        return img, to_px, box

    def background(self, xlim):
        if self._cache is None or self._cache[0] != xlim:
            self._cache = (xlim, *self._render(xlim))
        return self._cache[1:]

    def draw(self, i: int, xlim) -> Image.Image:
        img, to_px, box = self.background(xlim)
        w, h = CHART
        out = Image.new("RGB", (w, h), BG)
        plot = img.copy()
        cx, _ = to_px(self.t[i], 0.0)
        # dim the future (35 % visible)
        if cx < box[2]:
            ov = Image.new("RGBA", plot.size, (0, 0, 0, 0))
            od = ImageDraw.Draw(ov)
            od.rectangle((max(cx, box[0]), box[1], box[2], box[3]), fill=(29, 32, 39, 166))
            plot = Image.alpha_composite(plot.convert("RGBA"), ov).convert("RGB")
        d = ImageDraw.Draw(plot)
        d.line((cx, box[1], cx, box[3]), fill=(255, 255, 255), width=2)
        acc = 0.0
        for _, y, c, *_ in self.series:
            v = float(y[i])
            if not math.isfinite(v):
                continue
            acc = acc + v if self.stack else v
            px, py = to_px(self.t[i], acc)
            if box[1] - 2 <= py <= box[3] + 2:
                d.ellipse((px - 7, py - 7, px + 7, py + 7), fill=c, outline=(255, 255, 255), width=2)
        out.paste(plot, (0, self.TOP))
        # title and legend (PIL, 22-24 px)
        dd = ImageDraw.Draw(out)
        ft, fl = font(24, bold=True), font(20)
        dd.text((10, 4), self.title, font=ft, fill=INK)
        x, y = 10, 36
        for name, _, c, *_ in self.series:
            tw = dd.textlength(name, font=fl)
            if x + 22 + tw > w - 6:
                break
            dd.rectangle((x, y + 6, x + 14, y + 20), fill=c)
            dd.text((x + 20, y), name, font=fl, fill=INK)
            x += 20 + tw + 18
        if self.note and x + dd.textlength(self.note, font=fl) < w - 6:
            dd.text((w - 8 - dd.textlength(self.note, font=fl), y), self.note, font=fl, fill=INK2)
        return out


def nz(a) -> np.ndarray:
    return np.asarray(a, float)


def col(d: dict, k: str) -> np.ndarray:
    """Column k, or NaN when an older telemetry.csv does not have it."""
    return d[k] if k in d else np.full(len(d["t"]), np.nan)


DASHED = {"lw": 1.8, "ls": "--"}


def charts_for(view: str, d: dict, meta: dict, period: float) -> list[Chart]:
    t = d["t"]
    ph_col = VIEW_PHASE[view]
    ph = d[ph_col] if ph_col and ph_col in d else None
    rtf1 = d.get("rtf_1s", trailing_rtf(d["wall_step_s"], period, round(1 / period)))
    rtf_phys = trailing_rtf(d["dt_physics_s"], period, round(1 / period))
    struck = meta.get("truck_struck_m3")
    rho = float(meta.get("density_kg_m3", float("nan")))
    cap = [(struck, f"struck {struck:.2f} m3")] if struck else []

    def force(m):
        return [("cut", d[f"{m}_F_cut_kN"], COL["F_cut"]),
                ("passive", d[f"{m}_F_passive_kN"], COL["F_passive"]),
                ("weight", d[f"{m}_F_weight_kN"], COL["F_weight"]),
                ("|F| peak", d[f"{m}_F_peak_kN"], COL["F_peak"])]
    realtime = Chart("Real-time factor (1 s window)",
                     [("total", rtf1, COL["rtf_1s"]), ("physics only", rtf_phys, COL["rtf_phys"])],
                     t, hlines=[(1.0, "RTF 1")], phases=ph)
    if view == "excavator":
        return [
            Chart("Excavator joints [deg] (URDF)", [(r, d[f"exc_{r}_deg"], COL[f"exc_{r}_deg"])
                                                     for r in ("swing", "boom", "arm", "bucket")],
                  t, phases=ph),
            Chart("Bucket force [kN] T0 model", force("exc"), t, phases=ph),
            # no struck-capacity line here: it would squash 0.1-0.5 m3 to the bottom
            Chart("Volume [m3]", [("bucket", d["exc_payload_m3"], COL["exc"]),
                                  ("truck A", d["truck_a_load_m3"], COL["truck_a"])],
                  t, phases=ph, note=f"struck {struck:.2f} m3" if struck else ""),
            realtime]
    if view == "loader":
        return [
            Chart("Loader joints [deg] (URDF)", [("artic.", d["wl_artic_deg"], COL["wl_artic_deg"]),
                                                  ("lift", d["wl_lift_deg"], COL["wl_lift_deg"]),
                                                  ("tilt", d["wl_tilt_deg"], COL["wl_tilt_deg"])],
                  t, phases=ph),
            Chart("Loader speed [m/s]", [("speed", d["wl_speed_mps"], COL["wl"])], t, phases=ph),
            Chart("Bucket force [kN] T0 model", force("wl"), t, phases=ph),
            Chart("Volume [m3]", [("bucket", d["wl_payload_m3"], COL["wl"]),
                                  ("truck B", d["truck_b_load_m3"], COL["truck_b"])],
                  t, hlines=cap, phases=ph)]
    if view == "truck_b":
        k = "truck_b"
        return [
            Chart("Truck B speed [m/s]", [("command", d[f"{k}_v_cmd_mps"], COL["v_cmd"]),
                                          ("actual", d[f"{k}_v_mps"], COL["v"])], t, phases=ph),
            Chart("Truck B payload [t]", [("load", d[f"{k}_payload_t"], COL["truck_b"]),
                                          ("link mass", d[f"{k}_payload_link_kg"] / 1e3,
                                           COL["payload_link"], DASHED),
                                          ("over rim", col(d, f"{k}_rim_overflow_m3") * rho / 1e3,
                                           COL["overflow"])], t, phases=ph),
            Chart("Tyre Fz per axle [kN] Genesis", [(f"axle {a}", d[f"{k}_tyre_Fz_axle{a}_kN"],
                                                     COL[f"axle{a}"]) for a in range(3)],
                  t, phases=ph),
            Chart("Pitch/roll [deg], susp. [cm]",
                  [("pitch", d[f"{k}_pitch_deg"], COL["pitch"]),
                   ("roll", d[f"{k}_roll_deg"], COL["roll"]),
                   ("susp. comp.", d[f"{k}_susp_comp_mm"] / 10, COL["susp"])], t, phases=ph)]
    # overview
    ms = 1e3
    return [
        # symlog: the excavator's ~10 kN next to the loader's ~500 kN, 0.1 m3 next to 10 m3
        Chart("Bucket |F| peak [kN] T0 model, log", [("excavator", d["exc_F_peak_kN"], COL["exc"]),
                                                     ("loader", d["wl_F_peak_kN"], COL["wl"])],
              t, yscale=("symlog", {"linthresh": 1.0})),
        Chart("Volume [m3], log", [("exc bucket", d["exc_payload_m3"], COL["exc"]),
                                   ("wl bucket", d["wl_payload_m3"], COL["wl"]),
                                   ("truck A", d["truck_a_load_m3"], COL["truck_a"]),
                                   ("truck B", d["truck_b_load_m3"], COL["truck_b"]),
                                   ("over rim", col(d, "truck_rim_overflow_m3"), COL["overflow"],
                                    DASHED)],
              t, yscale=("symlog", {"linthresh": 0.1})),
        Chart("Truck speed [m/s]", [("truck A", d["truck_a_v_mps"], COL["truck_a"]),
                                    ("truck B", d["truck_b_v_mps"], COL["truck_b"])], t),
        Chart("Step time [ms]", [("physics", d["dt_physics_s"] * ms, COL["physics"]),
                                 ("vis", d["dt_vis_s"] * ms, COL["vis"]),
                                 ("render", d["dt_render_s"] * ms, COL["render"])],
              t, stack=True, hlines=[(period * ms, "real time")],
              ylim=(0, float(np.nanpercentile((d["dt_physics_s"] + d["dt_vis_s"]
                                               + d["dt_render_s"]) * ms, 99)) * 1.15 + 1))]


# ---------------------------------------------------------------------------- text panels
def fmt(v, spec=".1f") -> str:
    v = float(v)
    return "  n/a" if not math.isfinite(v) else format(v, spec)


def table_lines(view: str, d: dict, i: int, meta: dict) -> list[str]:
    def g(k):
        return d[k][i]
    step = (f"step {fmt(g('wall_step_s') * 1e3, '.0f')} ms = physics {fmt(g('dt_physics_s') * 1e3, '.0f')}"
            f" + vis {fmt(g('dt_vis_s') * 1e3, '.0f')} + render {fmt(g('dt_render_s') * 1e3, '.0f')}"
            f"   (budget {1e3 * meta.get('control_period_s', 0.05):.0f})")
    struck = meta.get("truck_struck_m3", float("nan"))

    def force(m):
        return (f"bucket |F| {fmt(g(f'{m}_F_total_kN'), '.0f')} kN (cut {fmt(g(f'{m}_F_cut_kN'), '.0f')}"
                f" / pass {fmt(g(f'{m}_F_passive_kN'), '.0f')} / wt {fmt(g(f'{m}_F_weight_kN'), '.0f')})"
                f"  peak {fmt(g(f'{m}_F_peak_kN'), '.0f')}")
    if view == "excavator":
        return [f"EXCAVATOR  phase {g('exc_phase')}  cycle {int(g('exc_cycle'))}",
                (f"swing {fmt(g('exc_swing_deg'))}°  boom {fmt(g('exc_boom_deg'))}°  "
                f"arm {fmt(g('exc_arm_deg'))}°  bucket {fmt(g('exc_bucket_deg'))}°"),
                force("exc"),
                (f"bucket {fmt(g('exc_payload_m3'), '.2f')} m³   truck A {fmt(g('truck_a_load_m3'), '.2f')}"
                f" / {struck:.2f} m³ struck"),
                step]
    if view == "loader":
        return [f"WHEEL LOADER  phase {g('wl_phase')}  pass {int(g('wl_pass'))}",
                (f"artic {fmt(g('wl_artic_deg'))}°  lift {fmt(g('wl_lift_deg'))}°  "
                f"tilt {fmt(g('wl_tilt_deg'))}°  speed {fmt(g('wl_speed_mps'), '.2f')} m/s"),
                force("wl"),
                (f"bucket {fmt(g('wl_payload_m3'), '.2f')} m³   truck B {fmt(g('truck_b_load_m3'), '.2f')}"
                f" / {struck:.2f} m³ struck"),
                step]
    if view == "truck_b":
        k = "truck_b"
        ax = " / ".join(fmt(g(f"{k}_tyre_Fz_axle{a}_kN"), ".0f") for a in range(3))
        return [f"TRUCK B  phase {g(f'{k}_phase')}",
                (f"speed cmd {fmt(g(f'{k}_v_cmd_mps'), '.2f')}  actual {fmt(g(f'{k}_v_mps'), '.2f')} m/s"
                f"  drive {fmt(g(f'{k}_drive_torque_kNm'), '.1f')} kN·m"),
                (f"load {fmt(g(f'{k}_load_m3'), '.2f')} m³ = {fmt(g(f'{k}_payload_t'), '.2f')} t"
                f"  (link {fmt(g(f'{k}_payload_link_kg'), '.0f')} kg)"
                f"  over rim {fmt(col(d, f'{k}_rim_overflow_m3')[i], '.2f')} m³"),
                f"tyre Fz {ax} kN (sum {fmt(g(f'{k}_tyre_Fz_sum_kN'), '.0f')})",
                (f"pitch {fmt(g(f'{k}_pitch_deg'), '.2f')}°  roll {fmt(g(f'{k}_roll_deg'), '.2f')}°"
                f"  susp. {fmt(g(f'{k}_susp_comp_mm'), '.0f')} mm"),
                step]
    return [(f"EXC {g('exc_phase')} c{int(g('exc_cycle'))}  |F| {fmt(g('exc_F_total_kN'), '.0f')} kN"
            f"  bucket {fmt(g('exc_payload_m3'), '.2f')} m³"),
            (f"WL  {g('wl_phase')} p{int(g('wl_pass'))}  |F| {fmt(g('wl_F_total_kN'), '.0f')} kN"
            f"  bucket {fmt(g('wl_payload_m3'), '.2f')} m³  {fmt(g('wl_speed_mps'), '.2f')} m/s"),
            (f"truck A {g('truck_a_phase')} {fmt(g('truck_a_load_m3'), '.2f')} m³"
            f"   truck B {g('truck_b_phase')} {fmt(g('truck_b_load_m3'), '.2f')} m³"),
            (f"side spill {fmt(g('truck_side_spill_m3'), '.2f')} m³   over bed rim (to terrain) "
             f"{fmt(col(d, 'truck_rim_overflow_m3')[i], '.2f')} m³"),
            step]


def footer_lines(meta: dict, rep: dict, cam_res, src_res) -> list[str]:
    cams = meta.get("cameras") or rep.get("cameras") or []
    res = meta.get("camera_res") or rep.get("camera_res") or list(src_res)
    q = meta.get("quality") or rep.get("quality", "?")
    date = str(meta.get("date", "?"))[:10]
    host = "WSL2" if "microsoft" in str(meta.get("host", "")).lower() else str(meta.get("host", "?"))
    up = "" if tuple(src_res) == tuple(cam_res) else \
        f" Camera {src_res[0]}x{src_res[1]} upscaled (Lanczos)."
    motion = rep.get("motion") or rep.get("dynamics")  # old reports: dynamics, "physical"
    machines = (
        "Excavator, wheel loader: simulated bodies (dynamic). Bucket force: COARIA T0 terrain "
        "model, provisional coefficients, before the limits with which it acts on the machine"
        if motion in ("dynamic", "physical") else
        "Excavator, wheel loader: kinematic (poses set). Bucket force: COARIA T0 terrain model, "
        "provisional coefficients, NOT applied to the machine; computed for the commanded motion, "
        "which it never slows"
        if motion == "kinematic" else
        "Excavator, wheel loader: motion model not recorded. Bucket force: COARIA T0 terrain "
        "model, provisional coefficients; it acts on the machine in the dynamic model only")
    return [
        machines + " (not a breakout force); cut/passive/weight are vector magnitudes, "
        "not summing to |F|. Trucks: Genesis 1.5 rigid bodies (CPU). Joint angles: URDF. "
        "Over-rim stone: moved to the T0 terrain." + up,
        (f"RTF = sim time / sum of wall_step_s, incl. in-loop rendering of {len(cams)} cameras "
        f"{res[0]}x{res[1]} {q}, excl. video encoding. Single run, {date}, {host}. Demo motion, "
        "not site data."),
    ]


def wrap(draw: ImageDraw.ImageDraw, paragraphs: list[str], f, width: float) -> list[str]:
    out = []
    for p in paragraphs:
        line = ""
        for word in p.split(" "):
            cand = f"{line} {word}".strip()
            if line and draw.textlength(cand, font=f) > width:
                out.append(line)
                line = word
            else:
                line = cand
        out.append(line)
    return out


def hud(img: Image.Image, lines: list[str]) -> None:
    d = ImageDraw.Draw(img, "RGBA")
    f = font(34, bold=True)
    hs = [d.textbbox((0, 0), s, font=f) for s in lines]
    wmax = max(b[2] - b[0] for b in hs)
    d.rectangle((10, 10, 10 + wmax + 28, 10 + 44 * len(lines) + 14), fill=(0, 0, 0, 150))
    for k, s in enumerate(lines):
        d.text((24, 18 + 44 * k), s, font=f, fill=(255, 255, 255, 255))


def compose(run: Path, view: str, window: float | None = None, out: Path | None = None,
            preview_t: float | None = None, max_frames: int | None = None) -> Path:
    d, meta, rep = load(run)
    period = float(meta.get("control_period_s", 1.0 / FPS_DEFAULT))
    fps = round(1 / period)
    cam = VIEW_CAMERA[view]
    src = run / f"fleet_{cam}.mp4"
    if not src.exists():
        raise SystemExit(f"{src} not found (run run_fleet.py with --cameras ...,{cam})")
    reader = imageio.get_reader(src)
    n_rows = len(d["t"])
    try:
        n_frames = reader.count_frames()
    except Exception:  # noqa: BLE001 - some readers cannot count
        n_frames = n_rows
    if abs(n_frames - n_rows) > 1:
        raise SystemExit(f"frame / row mismatch: {n_frames} frames in {src.name}, {n_rows} rows "
                         "in telemetry.csv (expected one frame per control step)")
    n = min(n_frames, n_rows) if max_frames is None else min(n_frames, n_rows, max_frames)
    charts = charts_for(view, d, meta, period)
    t = d["t"]
    full = (float(t[0]) - period, float(t[-1]))
    out = out or run / f"telemetry_{view}.mp4"
    ff, fstep = font(20), 23  # footer font and line pitch
    big_warm = d["wall_step_s"][0] > 3 * np.nanmedian(d["wall_step_s"])
    i_prev = n // 2 if preview_t is None else int(np.searchsorted(t, preview_t))
    phases = [c for c in ("exc_phase", "wl_phase") if c in d]
    with imageio.get_writer(out, fps=fps, codec="libx264", quality=None, macro_block_size=8,
                            pixelformat="yuv420p", ffmpeg_params=["-crf", "18"]) as wr:
        for i, frame in enumerate(reader):
            if i >= n:
                break
            canvas = Image.new("RGB", (W, H), BG)
            fr = Image.fromarray(np.asarray(frame)[..., :3])
            src_res = fr.size
            if fr.size != MAIN:
                fr = fr.resize(MAIN, Image.LANCZOS)
            lines = [f"t = {t[i]:6.2f} s",
                     f"RTF {fmt(d['rtf_cum'][i], '.2f')} (cum) / {fmt(d['rtf_1s'][i], '.2f')} (1 s)"]
            if view == "overview":
                lines.append("exc " + str(d["exc_phase"][i]) + "  wl " + str(d["wl_phase"][i]))
            elif VIEW_PHASE[view]:
                lines.append(f"{view.replace('_', ' ')}: {d[VIEW_PHASE[view]][i]}")
            elif phases:
                lines.append(str(d[phases[0]][i]))
            if i == 0 and big_warm:
                lines.append("1st step incl. warm-up")
            hud(fr, lines)
            canvas.paste(fr, (0, 0))
            dr = ImageDraw.Draw(canvas)
            foot = wrap(dr, footer_lines(meta, rep, MAIN, src_res), ff, MAIN[0] - 40)
            tab = table_lines(view, d, i, meta)
            key = 30 if VIEW_PHASE[view] else 0  # phase band key above the footer
            dy = min(38, (H - len(foot) * fstep - 14 - key - MAIN[1] - 8) // len(tab))
            ft = font(min(30, dy - 5), mono=True)  # table font fits the line pitch
            if key:
                x, y = 20, H - len(foot) * fstep - 8 - key
                dr.text((x, y), f"chart bands = {view.replace('_', ' ')} phase:", font=ff, fill=INK2)
                x += dr.textlength(f"chart bands = {view.replace('_', ' ')} phase:", font=ff) + 14
                for name, c in PHASE_COL.items():
                    dr.rectangle((x, y + 5, x + 16, y + 21), fill=c)
                    dr.text((x + 22, y), name, font=ff, fill=INK2)
                    x += 22 + dr.textlength(name, font=ff) + 20
            for k, s in enumerate(tab):
                dr.text((20, MAIN[1] + 8 + dy * k), s, font=ft, fill=INK)
            for k, s in enumerate(foot):
                dr.text((20, H - len(foot) * fstep - 6 + fstep * k), s, font=ff, fill=INK2)
            xlim = full if window is None else (max(float(t[0]) - period, float(t[i]) - window),
                                                max(float(t[i]), float(t[0]) - period + window))
            for k, c in enumerate(charts):
                canvas.paste(c.draw(i, xlim), (MAIN[0], k * CHART[1]))
            arr = np.asarray(canvas)
            wr.append_data(arr)
            if i == min(i_prev, n - 1):
                canvas.resize((W // 2, H // 2), Image.LANCZOS).save(
                    out.with_name(out.stem + "_preview.jpg"), quality=85)
    reader.close()
    return out


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("run_dir", type=Path)
    ap.add_argument("--view", default="overview", choices=sorted(VIEW_CAMERA))
    ap.add_argument("--window", default="full", help="'full' (whole run) or seconds, e.g. 30")
    ap.add_argument("--out", type=Path, default=None)
    ap.add_argument("--preview-t", type=float, default=None, help="time of the preview image")
    ap.add_argument("--max-frames", type=int, default=None, help="only the first N frames (test)")
    a = ap.parse_args(argv)
    win = None if a.window == "full" else float(a.window)
    p = compose(a.run_dir, a.view, win, a.out, a.preview_t, a.max_frames)
    print(p)


if __name__ == "__main__":
    sys.exit(main())
