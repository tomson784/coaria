"""scripts/bench_rock_summary.py: the run folders of run_dig.py (<machine>_<material>_<tag>,
the machine name with underscores) are recognised. CPU only, no simulation."""
import csv
import subprocess
import sys
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "bench_rock_summary.py"


def test_run_folders_of_cad_wl_are_parsed(tmp_path):
    pytest.importorskip("numpy")
    names = ("cad_wl_coarse_rock_A_cad_wl_coarse_rock_cam0_r1",  # bench_rock_pool.sh part A
             "cad_wl_soil_A_cad_wl_soil_sync_r2",
             "cad_wl_coarse_rock_B_rocks30_r1",                   # part B
             "cad_wl_crushed_stone_C_gpu_rocks30")                # part C (no repetition)
    for n in (*names, "not_a_run"):
        (tmp_path / n).mkdir()
    res = subprocess.run([sys.executable, str(SCRIPT), str(tmp_path)], capture_output=True,
                         text=True, check=False)
    assert res.returncode == 0, res.stderr
    with open(tmp_path / "rock_pool_runs.csv") as f:
        rows = {r["run"]: r for r in csv.DictReader(f)}
    assert set(rows) == set(names)  # "not_a_run" names no material
    got = {n: (r["model"], r["material"], r["cond"], r["rep"]) for n, r in rows.items()}
    assert got == {names[0]: ("cad_wl", "coarse_rock", "A_cad_wl_coarse_rock_cam0", "1"),
                   names[1]: ("cad_wl", "soil", "A_cad_wl_soil_sync", "2"),
                   names[2]: ("cad_wl", "coarse_rock", "B_rocks30", "1"),
                   names[3]: ("cad_wl", "crushed_stone", "C_gpu_rocks30", "1")}
    assert all(r["status"].startswith("no report") for r in rows.values())
    assert res.stdout.count("NOT MEASURED:") == len(names)
