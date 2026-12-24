"""Collect the machine I/O E2E runs (coaria.adapters.ros2.machine_io_eval) into docs.

    python scripts/plot_machine_io.py --runs runs/machine_io_e2e_mock runs/machine_io_e2e \
        [--bench docs/bench] [--images docs/images] [--prefix machine_io_e2e_cad_wl]

Reads `<run dir>/*_summary.json` and `*_ts.csv` and writes
- `<bench>/<prefix>_summary.csv`: one row per run (key measurements),
- `<bench>/<prefix>_turn.csv`: truth and sample-localizer paths of the turn scenario
  (every 4th command period),
- `<bench>/<prefix>_expiry.csv`: truth speed and command state of the expiry scenario,
- `<images>/machine_io_e2e_turn.png`, `<images>/machine_io_e2e_expiry.png`.

Only runs of the public models (allowlist PUBLIC) are written to the repository; every other
model (local_* models, unknown or old names) is skipped here (keep those runs in
runs/ or configs/local). Needs matplotlib (host .venv).
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

PUBLIC = {"cad_wl"}  # allowlist: anything else (local, old names) is skipped
PREFIX = "machine_io_e2e_cad_wl"  # the CSV names (docs/machine_io.md §13)
BLUE, ORANGE, AQUA, YELLOW = "#257de0", "#f47230", "#00b894", "#f2a600"
INK, INK2 = "#191919", "#666666"
PROFILE_COLORS = {"ecu": BLUE, "joint_rate": ORANGE, "cab_lever": AQUA, "canonical": YELLOW}
SUMMARY_KEYS = ["backend", "model", "profile", "kind", "suite", "scenario", "end", "sim_s",
                "wall_s", "rtf", "overruns", "step_ms_mean", "step_ms_max", "raw_accepted",
                "raw_rejected", "raw_expired", "sensor_acquired", "sensor_dropped",
                "sensor_queue_overflow", "cmd_latency_ms_p50", "cmd_latency_ms_p95",
                "cmd_latency_ms_max", "loc_err_m_mean", "loc_err_m_p95", "loc_err_m_max",
                "loc_yaw_err_deg_max", "cross_track_m_max", "cross_track_m_rms", "goal_err_m",
                "implement_phase", "expiry_ttl_ms", "expiry_fallback_applied",
                "expiry_speed_at_expiry", "expiry_stop_time_s", "expiry_stop_distance_m"]
SCENARIOS = ["straight", "turn", "implement", "expiry"]


def _style(ax, title: str) -> None:
    ax.set_title(title, fontsize=10, color=INK, loc="left")
    ax.grid(True, color="#e5e5e5", linewidth=0.6)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)


def load_runs(dirs: list[Path]) -> list[tuple[dict, Path]]:
    out = []
    for d in dirs:
        for p in sorted(d.glob("*_summary.json")):
            s = json.loads(p.read_text())
            if s.get("model") not in PUBLIC:
                print(f"skip {p.name}: model {s.get('model')!r} is not a public model "
                      "(not written to docs)")
                continue
            out.append((s, p.with_name(p.name.replace("_summary.json", "_ts.csv"))))
    order = {k: i for i, k in enumerate(SCENARIOS)}
    out.sort(key=lambda r: (r[0]["backend"], r[0]["kind"], order.get(r[0]["scenario"], 9)))
    return out


def _ts(path: Path) -> list[dict]:
    with open(path) as f:
        return list(csv.DictReader(f))


def _f(v: str) -> float | None:
    return float(v) if v not in ("", None) else None


def write_summary(runs, bench: Path, prefix: str = PREFIX) -> Path:
    p = bench / f"{prefix}_summary.csv"
    with open(p, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(SUMMARY_KEYS)
        for s, _ in runs:
            w.writerow(["" if s.get(k) is None else s.get(k) for k in SUMMARY_KEYS])
    return p


def write_series(runs, bench: Path, prefix: str = PREFIX) -> tuple[Path, Path]:
    turn, exp = bench / f"{prefix}_turn.csv", bench / f"{prefix}_expiry.csv"
    with open(turn, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["backend", "kind", "t", "gt_x", "gt_y", "est_x", "est_y", "cross_track"])
        for s, ts in runs:
            if s["scenario"] != "turn" or not ts.is_file():
                continue
            for i, r in enumerate(_ts(ts)):
                if i % 4 == 0:
                    w.writerow([s["backend"], s["kind"], r["t"], r["gt_x"], r["gt_y"],
                                r["est_x"], r["est_y"], r["cross_track"]])
    with open(exp, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["backend", "kind", "t_from_cut", "gt_v", "state"])
        for s, ts in runs:
            if s["scenario"] != "expiry" or not ts.is_file():
                continue
            cut = float(s.get("expiry_cut_sim_s") or 0.0)
            for r in _ts(ts):
                t = float(r["t"]) - cut
                if -1.0 <= t <= 3.0:
                    w.writerow([s["backend"], s["kind"], round(t, 3), r["gt_v"], r["state"]])
    return turn, exp


def plot_turn(turn_csv: Path, images: Path) -> Path:
    rows = _ts(turn_csv)
    backends = sorted({r["backend"] for r in rows})
    fig, axes = plt.subplots(1, max(1, len(backends)), figsize=(5.5 * max(1, len(backends)), 5),
                             squeeze=False)
    for ax, be in zip(axes[0], backends, strict=False):
        ax.plot([0, 20, 20], [0, 0, 20], "--", color=INK2, linewidth=1.2,
                label="path (waypoints)")
        for kind, col in PROFILE_COLORS.items():
            rr = [r for r in rows if r["backend"] == be and r["kind"] == kind]
            if not rr:
                continue
            ax.plot([float(r["gt_x"]) for r in rr], [float(r["gt_y"]) for r in rr], color=col,
                    linewidth=2, label=f"{kind}: truth (eval)")
            est = [(_f(r["est_x"]), _f(r["est_y"])) for r in rr if r["est_x"]]
            if est:
                ax.plot(*zip(*est, strict=True), ":", color=col, linewidth=1.2,
                        label=f"{kind}: sample localizer")
        ax.set_aspect("equal", adjustable="datalim")
        _style(ax, f"turn (L path), backend {be}")
        ax.set_xlabel("x [m] (start frame)", fontsize=8, color=INK2)
        ax.legend(fontsize=7, frameon=False)
    axes[0][0].set_ylabel("y [m]", fontsize=8, color=INK2)
    fig.tight_layout()
    p = images / "machine_io_e2e_turn.png"
    fig.savefig(p, dpi=130)
    plt.close(fig)
    return p


def plot_expiry(exp_csv: Path, images: Path) -> Path:
    rows = _ts(exp_csv)
    backends = sorted({r["backend"] for r in rows})
    fig, axes = plt.subplots(1, max(1, len(backends)), figsize=(5.5 * max(1, len(backends)), 3.6),
                             squeeze=False)
    for ax, be in zip(axes[0], backends, strict=False):
        for kind, col in PROFILE_COLORS.items():
            rr = [r for r in rows if r["backend"] == be and r["kind"] == kind]
            if not rr:
                continue
            ax.plot([float(r["t_from_cut"]) for r in rr], [float(r["gt_v"]) for r in rr],
                    color=col, linewidth=2, label=kind)
            exp = [float(r["t_from_cut"]) for r in rr if r["state"] == "EXPIRED"]
            if exp:
                ax.axvline(exp[0], color=col, linewidth=0.8, linestyle=":")
        ax.axvline(0.0, color=INK2, linewidth=1.0, linestyle="--")
        _style(ax, f"expiry: controller stopped at t=0, backend {be}")
        ax.set_xlabel("simulation time from the cut [s] (dotted: RAW expired)", fontsize=8,
                      color=INK2)
        ax.legend(fontsize=7, frameon=False)
    axes[0][0].set_ylabel("truth speed [m/s]", fontsize=8, color=INK2)
    fig.tight_layout()
    p = images / "machine_io_e2e_expiry.png"
    fig.savefig(p, dpi=130)
    plt.close(fig)
    return p


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--runs", nargs="+", type=Path, required=True)
    ap.add_argument("--bench", type=Path, default=Path("docs/bench"))
    ap.add_argument("--images", type=Path, default=Path("docs/images"))
    ap.add_argument("--prefix", default=PREFIX, help="name prefix of the CSV files")
    a = ap.parse_args(argv)
    runs = load_runs(a.runs)
    if not runs:
        print("no public runs found")
        return 1
    a.bench.mkdir(parents=True, exist_ok=True)
    a.images.mkdir(parents=True, exist_ok=True)
    out = [write_summary(runs, a.bench, a.prefix)]
    turn, exp = write_series(runs, a.bench, a.prefix)
    out += [turn, exp, plot_turn(turn, a.images), plot_expiry(exp, a.images)]
    for p in out:
        print(p)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
