"""Summarise outputs/bench/*/report.json into summary.csv and a markdown table (stdout)."""
import csv
import json
import sys
from pathlib import Path

root = Path(sys.argv[1] if len(sys.argv) > 1 else "outputs/bench")
rows = []
for rep in sorted(root.glob("*/report.json")):
    r = json.loads(rep.read_text())
    sw = r.get("step_wall_ms", {})
    rows.append({
        "run": rep.parent.name,
        "cameras": len(r.get("cameras", [])),
        "res": "x".join(map(str, r.get("camera_res", []))) if r.get("cameras") else "-",
        "shadow": r.get("shadow", True),
        "realtime_throttle": r.get("realtime_throttle", False),
        "sim_s": round(r["sim_s"], 2), "wall_s": round(r["wall_s"], 2),
        "rtf": round(r["rtf"], 3),
        "step_p50_ms": round(sw.get("p50", float("nan")), 1),
        "step_p99_ms": round(sw.get("p99", float("nan")), 1),
        "step_max_ms": round(sw.get("max", float("nan")), 1),
        "overrun_pct": round(100 * r.get("overrun_fraction", float("nan")), 1),
        "max_behind_wall_s": round(r.get("max_behind_wall_s", float("nan")), 2),
        "build_s": round(r.get("build_s", float("nan")), 1),
    })
if not rows:
    sys.exit("no reports")
with open(root / "summary.csv", "w", newline="") as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
keys = list(rows[0])
print("| " + " | ".join(keys) + " |")
print("|" + "---|" * len(keys))
for r in rows:
    print("| " + " | ".join(str(r[k]) for k in keys) + " |")
