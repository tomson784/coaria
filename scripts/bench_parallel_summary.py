"""Summarise scripts/bench_render_parallel.sh: part A (rendering rate) and part B (N parallel jobs).

Writes render_rate.csv and parallel.csv into the output directory and prints markdown tables.
Throughput = sum of simulated seconds of the batch / batch wall time (includes the ~10 s scene
builds, which also run in parallel); steady = sum of per-job RTF (control loop only).
"""
import csv
import json
import re
import sys
from collections import defaultdict
from pathlib import Path

root = Path(sys.argv[1] if len(sys.argv) > 1 else "outputs/bench_vla")


def load(rep: Path) -> dict:
    r = json.loads(rep.read_text())
    steps = r["sim_s"] / r.get("control_period_s", 0.05)
    tm = r.get("timing_s", {})
    return {"r": r, "ms": {k: 1e3 * v / steps for k, v in tm.items()}}


def table(rows: list[dict]) -> None:
    keys = list(rows[0])
    print("| " + " | ".join(keys) + " |")
    print("|" + "---|" * len(keys))
    for row in rows:
        print("| " + " | ".join(str(row[k]) for k in keys) + " |")


def write(name: str, rows: list[dict]) -> None:
    with open(root / name, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


a_rows = []
for rep in sorted(root.glob("*_A_*/report.json")):
    m = re.match(r"(.+?)(?:_soil)?_A_cam(\d)_(\d+)hz$", rep.parent.name)
    if not m:
        continue
    d = load(rep)
    r, sw = d["r"], d["r"]["step_wall_ms"]
    a_rows.append({"machine": m.group(1), "cameras": int(m.group(2)), "camera_hz": int(m.group(3)),
                   "rtf": round(r["rtf"], 2), "step_mean_ms": round(sw["mean"], 1),
                   "p50_ms": round(sw["p50"], 1), "p99_ms": round(sw["p99"], 1),
                   "overrun_pct": round(100 * r["overrun_fraction"], 1),
                   "vis_ms": round(d["ms"].get("vis", 0.0), 1),
                   "render_ms": round(d["ms"].get("render", 0.0), 1)})
if a_rows:
    write("render_rate.csv", a_rows)
    print("## A: rendering rate (per control step averages)\n")
    table(a_rows)

batches = {}
if (root / "batches.csv").exists():
    with open(root / "batches.csv") as f:
        for b in csv.DictReader(f):
            batches[(b["machine"], b["label"], int(b["n"]))] = b
jobs = defaultdict(list)
for rep in sorted(root.glob("*_B_*/report.json")):
    m = re.match(r"(.+?)(?:_soil)?_B_(.+)_n(\d+)_p\d+$", rep.parent.name)
    if m:
        jobs[(m.group(1), m.group(2), int(m.group(3)))].append(load(rep)["r"])
b_rows = []
for key in sorted(jobs, key=lambda k: (k[0], k[1], k[2])):
    rs = jobs[key]
    b = batches.get(key, {})
    wall = float(b.get("batch_wall_s", "nan"))
    sim = sum(r["sim_s"] for r in rs)
    b_rows.append({"machine": key[0], "config": key[1], "n": key[2], "done": len(rs),
                   "rtf_per_job_min": round(min(r["rtf"] for r in rs), 2),
                   "rtf_per_job_mean": round(sum(r["rtf"] for r in rs) / len(rs), 2),
                   "steady_total_rtf": round(sum(r["rtf"] for r in rs), 2),
                   "build_s_mean": round(sum(r["build_s"] for r in rs) / len(rs), 1),
                   "batch_wall_s": round(wall, 1),
                   "throughput_sim_s_per_wall_s": round(sim / wall, 2),
                   "p99_ms_max": round(max(r["step_wall_ms"]["p99"] for r in rs), 1),
                   "peak_used_mem_GB": round(float(b.get("peak_used_mem_MB", "nan")) / 1024, 1)})
if b_rows:
    write("parallel.csv", b_rows)
    print("\n## B: N identical jobs in parallel\n")
    table(b_rows)
