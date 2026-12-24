"""Tables of the rock-pool benchmark (scripts/bench_rock_pool.sh).

  .venv/bin/python scripts/bench_rock_summary.py outputs/bench_rock

Writes <out>/rock_pool_runs.csv (one row per run), rock_pool_summary.csv (mean / std over
repetitions) and rock_pool_steps.csv (part B: control-step physics time binned by the number of
active rocks and by the rigid contact count). Prints markdown tables. The output columns keep
the names of the recorded tables (rocks, rocks_s); the reports may use either spelling.
"""
import csv
import json
import re
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from demo_manifest import report_value  # old report / log names

# run_dig.py folders <machine>_<material>_<tag>; the machine name has underscores (cad_wl), so
# it is the shortest prefix followed by a material (materials: coaria.terrain.heightfield)
RUN_NAME = re.compile(r"(?P<model>.+?)_(?P<mat>coarse_rock|soil|crushed_stone)_(?P<tag>.+)")

out = Path(sys.argv[1])
runs = []
for d in sorted(p for p in out.iterdir() if p.is_dir()):
    rep = d / "report.json"
    m = RUN_NAME.fullmatch(d.name)
    if not m:
        continue
    tag = m["tag"]
    rnum = re.search(r"_r(\d+)$", tag)
    cond = re.sub(r"_r\d+$", "", tag)
    row = {"run": d.name, "model": m["model"], "material": m["mat"], "cond": cond,
           "rep": int(rnum[1]) if rnum else 1}
    if not rep.exists():
        row["status"] = "no report (failed or timed out)"
        runs.append(row)
        continue
    r = json.loads(rep.read_text())
    rs = r.get("render_stats") or {}
    sw = r["step_wall_ms"]
    sim = r["sim_s"]
    row.update({
        "status": "ok", "device": r.get("device", "cpu"), "rocks": report_value(r, "grain_pool_size", "rock_pool"),
        "cameras": len(r["cameras"]), "render": r.get("render", "sync"),
        "realtime": r["realtime_throttle"], "sim_s": round(sim, 2),
        "build_s": round(r["build_s"], 1), "first_step_s": round(r.get("first_step_s", np.nan), 2),
        "rtf": round(r["rtf"], 3), "rtf_excl_first": round(r.get("rtf_excl_first_step", np.nan), 3),
        "p50_ms": round(sw["p50"], 1), "p99_ms": round(sw["p99"], 1), "max_ms": round(sw["max"], 1),
        "overrun_pct": round(100 * r["overrun_fraction"], 1),
        "max_behind_s": round(r["max_behind_wall_s"], 2),
        "frames_per_sim_s": round(rs["delivered"] / sim, 1) if rs.get("delivered") is not None
        else (float(r.get("camera_hz", 20)) if r["cameras"] else 0.0),
        "skipped": rs.get("skipped", 0),
        "spawned": (report_value(r, "grain_stats", "rock_stats") or {}).get("spawned", 0),
        "max_load_kg": round(r["max_load_kg"], 1), "volume_rel_error": r["volume_rel_error"],
        "physics_s": r["timing_s"]["physics"], "rocks_s": report_value(r["timing_s"], "grains", "rocks"),
        "terrain_s": r["timing_s"]["terrain"], "render_s": r["timing_s"]["render"]})
    runs.append(row)

keys = sorted({k for r in runs for k in r}, key=lambda k: list(runs[0]).index(k)
              if k in runs[0] else 99)
with open(out / "rock_pool_runs.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=keys)
    w.writeheader()
    w.writerows(runs)

# mean / std over repetitions
num = ["rtf", "rtf_excl_first", "p50_ms", "p99_ms", "max_ms", "overrun_pct", "max_behind_s",
       "frames_per_sim_s", "skipped", "spawned", "max_load_kg", "volume_rel_error", "build_s",
       "first_step_s"]
groups = defaultdict(list)
for r in runs:
    if r.get("status") == "ok":
        groups[(r["model"], r["material"], r["cond"])].append(r)
summary = []
for (model, mat, cond), rs in sorted(groups.items()):
    s = {"model": model, "material": mat, "cond": cond, "n": len(rs),
         "rocks": rs[0]["rocks"], "device": rs[0]["device"]}
    for k in num:
        v = np.array([float(x[k]) for x in rs])
        s[k] = float(np.mean(v))
        s[k + "_std"] = float(np.std(v, ddof=1)) if len(v) > 1 else 0.0
    summary.append(s)
if summary:
    with open(out / "rock_pool_summary.csv", "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(summary[0]))
        w.writeheader()
        w.writerows(summary)

# part B: per control step physics time vs active rocks / contacts
steps = []
for r in runs:
    if r.get("status") != "ok" or not r["cond"].startswith("B_"):
        continue
    with open(out / r["run"] / "log.csv") as f:
        for x in csv.DictReader(f):
            steps.append((r["rocks"], int(x["active_rocks"]), int(x.get("contacts", -1)),
                          1e3 * float(x["physics_s"]), 1e3 * float(report_value(x, "grains_s", "rocks_s")),
                          1e3 * float(x["wall_step_s"])))
bins = []
if steps:
    a = np.array(steps, float)
    a = a[1:] if len(a) > 1 else a
    for lo, hi in ((0, 1), (1, 20), (20, 40), (40, 60), (60, 80), (80, 120), (120, 160),
                   (160, 200), (200, 241)):
        sel = (a[:, 1] >= lo) & (a[:, 1] < hi)
        if sel.sum() >= 5:
            bins.append({"by": "active_rocks", "lo": lo, "hi": hi - 1, "n_steps": int(sel.sum()),
                         "contacts_mean": round(float(a[sel, 2].mean()), 1),
                         "physics_ms_mean": round(float(a[sel, 3].mean()), 2),
                         "physics_ms_p99": round(float(np.percentile(a[sel, 3], 99)), 2),
                         "rocks_ms_mean": round(float(a[sel, 4].mean()), 2),
                         "wall_ms_mean": round(float(a[sel, 5].mean()), 2)})
    for lo in range(0, int(a[:, 2].max()) + 100, 100):
        sel = (a[:, 2] >= lo) & (a[:, 2] < lo + 100)
        if sel.sum() >= 5:
            bins.append({"by": "contacts", "lo": lo, "hi": lo + 99, "n_steps": int(sel.sum()),
                         "contacts_mean": round(float(a[sel, 2].mean()), 1),
                         "physics_ms_mean": round(float(a[sel, 3].mean()), 2),
                         "physics_ms_p99": round(float(np.percentile(a[sel, 3], 99)), 2),
                         "rocks_ms_mean": round(float(a[sel, 4].mean()), 2),
                         "wall_ms_mean": round(float(a[sel, 5].mean()), 2)})
    if bins:
        with open(out / "rock_pool_steps.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(bins[0]))
            w.writeheader()
            w.writerows(bins)
        # linear fit of physics time per control step against active rocks and contacts
        A = np.column_stack([np.ones(len(a)), a[:, 1], a[:, 2]])
        coef, *_ = np.linalg.lstsq(A, a[:, 3], rcond=None)
        pred = A @ coef
        r2 = 1 - ((a[:, 3] - pred) ** 2).sum() / ((a[:, 3] - a[:, 3].mean()) ** 2).sum()
        print(f"physics_ms per control step ~ {coef[0]:.2f} + {coef[1]:.4f}*active_rocks + "
              f"{coef[2]:.4f}*contacts  (R^2 {r2:.3f}, {len(a)} steps)")


def table(rows, cols):
    print("| " + " | ".join(cols) + " |")
    print("|" + "---|" * len(cols))
    for r in rows:
        print("| " + " | ".join(str(round(r[c], 3)) if isinstance(r[c], float) else str(r[c])
                                for c in cols) + " |")


print()
table([s for s in summary], ["model", "material", "cond", "n", "rocks", "rtf", "rtf_std", "p50_ms",
                             "p99_ms", "p99_ms_std", "max_ms", "overrun_pct", "max_behind_s",
                             "frames_per_sim_s", "spawned", "max_load_kg", "volume_rel_error"])
if bins:
    print()
    table(bins, list(bins[0]))
bad = [r for r in runs if r.get("status") != "ok"]
for r in bad:
    print("NOT MEASURED:", r["run"], r["status"])
