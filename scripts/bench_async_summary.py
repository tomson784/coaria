"""Summarise scripts/bench_async_render.sh into async_render.csv and a markdown table.

frames_per_sim_s = camera frames delivered per simulated second (async; sync = camera_hz).
"""
import csv
import json
import sys
from pathlib import Path

root = Path(sys.argv[1] if len(sys.argv) > 1 else "outputs/bench_async")
rows = []
for rep in sorted(root.glob("*/report.json")):
    r = json.loads(rep.read_text())
    sw, rs = r["step_wall_ms"], r.get("render_stats") or {}
    steps = r["sim_s"] / r.get("control_period_s", 0.05)
    tm = r.get("timing_s", {})
    fps = (rs["delivered"] / r["sim_s"]) if rs else r.get("camera_hz", 20)
    rows.append({
        "run": rep.parent.name.removeprefix("cad_wl_"),
        "cameras": len(r["cameras"]),
        "render": r.get("render", "sync"), "camera_hz": r.get("camera_hz", 20),
        "realtime": r["realtime_throttle"], "rtf": round(r["rtf"], 2),
        "p50_ms": round(sw["p50"], 1), "p99_ms": round(sw["p99"], 1), "max_ms": round(sw["max"], 1),
        "overrun_pct": round(100 * r["overrun_fraction"], 1),
        "max_behind_s": round(r["max_behind_wall_s"], 2),
        "main_render_ms": round(1e3 * tm.get("render", 0.0) / steps, 1),
        "frames_per_sim_s": round(fps, 1), "skipped": rs.get("skipped", 0),
        "worker_ms_mean": rs.get("worker_ms_mean"), "worker_ms_p99": rs.get("worker_ms_p99"),
        "latency_ms_mean": rs.get("latency_ms_mean"), "latency_ms_p99": rs.get("latency_ms_p99"),
        "max_load_kg": round(r["max_load_kg"], 1)})
if not rows:
    sys.exit("no reports")
with open(root / "async_render.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
keys = list(rows[0])
print("| " + " | ".join(keys) + " |")
print("|" + "---|" * len(keys))
for row in rows:
    print("| " + " | ".join(str(row[k]) for k in keys) + " |")
