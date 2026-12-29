"""Automatic checks of a demo run: spills from the truck bed, grains or particles getting through
the tool, the volume ledger. Used by scripts/demos.py after every recording and by `demos.py check`.

The numbers come from the run's report.json (each runner writes its own fields; a field a runner
does not write is not checked). Each finding is ("NG" | "注意", text):
- NG: something is wrong in the run (ledger errors, non-finite particles, grains that fell
  through the ground or a tool, the bucket inside the truck bed, a work link's collision
  geometry more than `machine_contact_m` inside a truck part by the clash monitor, a physics
  contact on a physical excavator's work-link colliders, docs/contacts.md);
- 注意: worth a look in the video (a large share of the load over the bed rim, material beside
  the truck or outside the terrain, grains still moving after 12 s, load standing above the rim,
  a demo-policy phase that ended by its timeout, any clash-monitor contact).
Thresholds are in configs/demos/manifest.toml [checks]. They flag runs for a look; they are not
calibrated against anything. A bucket load drawn through the bucket shell has no number: the
contact sheet (`contact_sheet`) is for looking at it.
"""
from __future__ import annotations

import sys
from pathlib import Path

if str(Path(__file__).resolve().parent) not in sys.path:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
from demo_manifest import report_value

DEFAULTS = {
    "volume_rel_error": 1e-9,        # NG above
    "rim_overflow_share": 0.15,      # 注意: share of (bed load + over the rim) that went over
    "side_spill_m3": 0.2,            # 注意: material dropped beside the truck
    "outside_m3": 1e-6,              # 注意: material that left the terrain grid
    "border_above_rim_m": 0.15,      # 注意: load at the bed wall standing above its rim
    "machine_contact_m": 0.05,       # NG above (注意 above 0): work-link geometry inside a truck part
}


def _num(x) -> float | None:
    return float(x) if isinstance(x, (int, float)) and not isinstance(x, bool) else None


def check_report(r: dict, limits: dict | None = None) -> list[tuple[str, str]]:
    """Findings for one report.json (empty: nothing flagged)."""
    lim = {**DEFAULTS, **(limits or {})}
    out: list[tuple[str, str]] = []
    # ledger
    v = _num(r.get("volume_rel_error"))
    if v is not None and abs(v) > lim["volume_rel_error"]:
        out.append(("NG", f"体積の相対誤差 {v:.1e}"))
    le = r.get("ledger_errors")
    if isinstance(le, list) and le:
        out.append(("NG", f"台帳の誤差 {len(le)} 件"))
    led = r.get("ledger")
    if isinstance(led, dict) and (led.get("errors") or 0) > 0:
        out.append(("NG", f"台帳の誤差 {led['errors']} 件"))
    pm = r.get("particle_mode") if isinstance(r.get("particle_mode"), dict) else {}
    if (pm.get("ledger_errors") or 0) > 0:
        out.append(("NG", f"粒子の台帳の誤差 {pm['ledger_errors']} 件"))
    if (pm.get("nonfinite_max") or 0) > 0:
        out.append(("NG", f"粒子の位置が NaN・無限大（最大 {pm['nonfinite_max']} 個）"))
    patch = pm.get("patch") if isinstance(pm.get("patch"), dict) else {}
    lost = _num(patch.get("to_outside_m3"))  # of the whole episode
    lost = [_num(ev[3].get("outside_m3")) or 0.0 for ev in pm.get("events") or []
            if isinstance(ev, list) and len(ev) >= 4 and isinstance(ev[3], dict)
            ] if lost is None else [lost]
    for v in lost:
        if v > lim["outside_m3"]:
            out.append(("注意", f"粒子が領域の外へ {v:.3f} m³"))
    # rigid grains (genesis_wl: grain_stats, formerly rock_stats; site / fleet: grain_pool.stats)
    stats = report_value(r, "grain_stats", "rock_stats")
    if not isinstance(stats, dict) and isinstance(r.get("grain_pool"), dict):
        stats = r["grain_pool"].get("stats")
    if isinstance(stats, dict):
        if (stats.get("lost_fell") or 0) > 0:
            out.append(("NG", f"地面・道具をすり抜けて落ちた粒 {stats['lost_fell']} 個"))
        if (stats.get("lost_age") or 0) > 0:
            out.append(("注意", f"12 s を過ぎても止まらない粒 {stats['lost_age']} 個"))
    o = _num(r.get("outside_m3"))
    if o is not None and o > lim["outside_m3"]:
        out.append(("注意", f"地形の外へ出た量 {o:.3f} m³"))
    # truck bed (run_truck_loading, run_site: one truck; run_fleet: truck_a / truck_b)
    beds = []
    if _num(r.get("truck_load_m3")) is not None:
        beds.append(("荷台", r.get("truck_load_m3"), r.get("rim_overflow_m3")))
    elif _num(r.get("max_vessel_m3")) is not None:
        beds.append(("荷台", r.get("max_vessel_m3"), r.get("rim_overflow_m3")))
    for k in ("truck_a", "truck_b"):
        t = r.get(k)
        if isinstance(t, dict) and _num(t.get("load_m3")) is not None:
            beds.append((k, t.get("load_m3"), t.get("rim_overflow_m3")))
    for name, load, over in beds:
        load, over = _num(load) or 0.0, _num(over) or 0.0
        if over > 0 and over / max(load + over, 1e-9) > lim["rim_overflow_share"]:
            share = over / (load + over)
            out.append(("注意", f"{name}: 壁を越えてこぼれた量 {over:.2f} m³（積んだ量の {share:.0%}）"))
    side = _num(r.get("side_spill_m3"))
    if side is None:
        side = _num(r.get("truck_side_spill_m3"))
    if side is not None and side > lim["side_spill_m3"]:
        out.append(("注意", f"荷台の横へこぼれた量 {side:.2f} m³"))
    b = _num(r.get("bed_max_border_height_above_rim_m"))
    if b is not None and b > lim["border_above_rim_m"]:
        out.append(("注意", f"荷台の壁際の積荷が壁より {b:.2f} m 高い"))
    c = _num(r.get("min_bucket_clearance_over_bed_m"))
    if c is not None and c < 0:
        out.append(("NG", f"バケットが荷台の中に入った（すき間 {c:.2f} m）"))
    # clash monitor (run_fleet / run_truck_loading `machine_contacts`): penetration depth of a
    # machine's work links into a truck part (OBB separating-axis depth)
    mc = r.get("machine_contacts")
    if isinstance(mc, dict):
        for pair, p in (mc.get("pairs") or {}).items():
            # max_depth_m: collision-geometry samples inside a truck part box (the monitor's
            # second stage); an overlap of the conservative link boxes alone is not reported
            d = _num(p.get("max_depth_m")) if isinstance(p, dict) else None
            if d is None or d <= 0 or not (p.get("contact_ticks") or 0):
                continue
            w = p.get("worst") or {}
            where = f"（{w.get('link')} → {w.get('part')}、{w.get('t')} s）" if w else ""
            lv = "NG" if d > lim["machine_contact_m"] else "注意"
            msg = (f"{pair}: 作業機の衝突形状が荷台・車体の箱に入った 深さ {d:.3f} m、"
                   f"{p['contact_ticks']} tick{where}")
            out.append((lv, msg))
        # bodies (body / truck, machine / machine, truck / truck): 注意 only (no measured limit)
        bo = mc.get("bodies")
        if isinstance(bo, dict):
            for kind, label in (("pairs", "車体が荷台・車体の箱に入った"),
                                ("trucks", "トラックどうしの箱が重なった")):
                for pair, p in (bo.get(kind) or {}).items():
                    d = _num(p.get("max_depth_m")) if isinstance(p, dict) else None
                    if d is None or d <= 0 or not (p.get("contact_ticks") or 0):
                        continue
                    w = p.get("worst") or {}
                    parts = w.get("parts") or [w.get("link"), w.get("part")]
                    where = f"（{parts[0]} → {parts[1]}、{w.get('t')} s）" if w else ""
                    msg = f"{pair}: {label} 深さ {d:.3f} m、{p['contact_ticks']} tick{where}"
                    out.append(("注意", msg))
            for pair, p in (bo.get("machines") or {}).items():
                if not isinstance(p, dict) or not (p.get("near_ticks") or 0):
                    continue
                w = p.get("worst") or {}
                lk = w.get("links") or ["?", "?"]
                g = _num(p.get("min_gap_m")) or 0.0
                msg = (f"{pair}: 機械どうしの衝突形状が {bo.get('near_m', 0.08)} m より"
                       f"近づいた（接触の疑い）最小 {g:.3f} m、{p['near_ticks']} tick"
                       f"（{lk[0]} ↔ {lk[1]}、{w.get('t')} s）")
                out.append(("注意", msg))
        # physical: the physics engine reported contact forces on the excavator's work-link
        # colliders (they meet only trucks / other machines): the machine hit something
        ph = mc.get("physics")
        if isinstance(ph, dict) and (ph.get("ticks") or 0) > 0:
            msg = (f"作業機が物理的にトラック・他の機械に接触した {ph['ticks']} tick、"
                   f"最大 {_num(ph.get('max_N')) or 0:.0f} N"
                   f"（{ph.get('worst_link')}、{ph.get('worst_s')} s）")
            out.append(("NG", msg))
    # demo-policy phases that ended by their timeout (run_fleet: per machine)
    pt = r.get("phase_timeouts")
    lists = pt.items() if isinstance(pt, dict) else [("", pt)]
    for who, lst in lists:
        if isinstance(lst, list) and lst:
            names = "、".join(str(e[1] if isinstance(e[0], (int, float)) else e[0])
                             for e in lst if isinstance(e, (list, tuple)) and len(e) == 2)
            out.append(("注意", f"{who + ': ' if who else ''}フェーズのタイムアウト {len(lst)} 件"
                        + (f"（{names}）" if names else "")))
    return out


def summary(findings: list[tuple[str, str]]) -> str:
    """'' / '⚠ 注意 2' / '❗ NG 1' for a table cell."""
    ng = sum(1 for lv, _ in findings if lv == "NG")
    warn = len(findings) - ng
    if ng:
        return f"❗ NG {ng}" + (f"・注意 {warn}" if warn else "")
    return f"⚠ 注意 {warn}" if warn else ""


def contact_sheet(run: Path, out: Path, n: int = 6, width: int = 320) -> Path | None:
    """One image per run: `n` frames spread over each video of the run, a row per video, so a
    look can catch the load drawn through the bucket or grains falling through. Cached by mtime."""
    import imageio.v3 as iio
    import numpy as np
    from PIL import Image

    mp4s = sorted(p for p in run.glob("*.mp4") if "grid" not in p.stem)
    if not mp4s:
        return None
    if out.exists() and out.stat().st_mtime >= max(p.stat().st_mtime for p in mp4s):
        return out
    rows = []
    for mp4 in mp4s:
        try:
            frames = [np.asarray(f) for f in iio.imiter(mp4)]
        except Exception:  # noqa: BLE001, S112 - a broken clip only loses its row
            continue
        if not frames:
            continue
        idx = np.linspace(0, len(frames) - 1, n).round().astype(int)
        ims = [Image.fromarray(frames[i]) for i in idx]
        ims = [im.resize((width, round(im.height * width / im.width))) for im in ims]
        row = Image.new("RGB", (width * n, ims[0].height))
        for k, im in enumerate(ims):
            row.paste(im.convert("RGB"), (k * width, 0))
        rows.append(row)
    if not rows:
        return None
    sheet = Image.new("RGB", (max(r.width for r in rows), sum(r.height for r in rows)))
    y = 0
    for r in rows:
        sheet.paste(r, (0, y))
        y += r.height
    out.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(out, quality=80)
    return out
