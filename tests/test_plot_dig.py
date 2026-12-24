"""scripts/plot_dig.py reads run_dig logs whose text columns hold words such as "none"."""
from __future__ import annotations

import csv
import json
import subprocess
import sys
from pathlib import Path

import pytest

np = pytest.importorskip("numpy")

pytest.importorskip("matplotlib")
ROOT = Path(__file__).resolve().parents[1]


def _write_run(out: Path, n: int = 60) -> None:
    cols = ["t", "phase", "x", "y", "yaw", "v", "v_cmd", "v_target", "steer", "steer_cmd",
            "steer_target", "boom", "boom_rate_cmd", "boom_target", "bucket", "bucket_rate_cmd",
            "bucket_target", "edge_x", "edge_z", "payload_kg", "rocks_in_bucket_kg",
            "capacity_m3", "total_m3", "terrain_force_N", "cut_m3", "active_rocks", "contacts",
            "wheel_support_max_m", "wall_step_s", "physics_s", "terrain_s", "support_s",
            "rocks_s", "vis_s", "render_s", "granular_s", "patch_state", "particles_active",
            "particles_in_bucket_kg", "particle_m3", "ledger_rel_err"]
    phases = ["prepare", "approach", "crowd", "curl", "reverse", "dump"]
    with open(out / "log.csv", "w", newline="") as f:
        w = csv.DictWriter(f, cols)
        w.writeheader()
        for i in range(n):
            row = {c: 0.001 * (i + 1) for c in cols}
            row.update(t=0.05 * (i + 1), phase=phases[i * len(phases) // n],
                       patch_state="none", wall_step_s=0.01)
            w.writerow(row)
    (out / "report.json").write_text(json.dumps({
        "model": "test", "material": "soil", "cameras": [], "camera_res": [640, 360],
        "rtf": 5.0, "control_period_s": 0.05, "overrun_fraction": 0.0,
        "max_load_kg": 1.0}))


def test_columns_keeps_text_columns():
    sys.path.insert(0, str(ROOT / "scripts"))
    try:
        import plot_dig
    finally:
        sys.path.pop(0)
    d = plot_dig.columns([{"t": "0.05", "phase": "dig", "patch_state": "none"},
                          {"t": "0.10", "phase": "dig", "patch_state": "active"}])
    assert np.allclose(d["t"], [0.05, 0.10])
    assert d["patch_state"] == ["none", "active"]
    assert d["phase"] == ["dig", "dig"]
    assert plot_dig.columns([]) == {}


def test_plot_dig_runs_on_log_with_patch_state_none(tmp_path):
    _write_run(tmp_path)
    res = subprocess.run([sys.executable, str(ROOT / "scripts/plot_dig.py"), str(tmp_path)],
                         check=False, capture_output=True, text=True, timeout=120)
    assert res.returncode == 0, res.stderr
    assert (tmp_path / "plot_motion.png").exists()
    assert (tmp_path / "plot_realtime.png").exists()
