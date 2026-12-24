"""scripts/demos.py record: the runs go under --root, like the ones status reads."""
import json
import subprocess
import sys
import types
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import demos


def test_record_dirs_follow_the_root(tmp_path: Path):
    assert demos.record_dirs(tmp_path, "outputs/videos/demos") == (
        tmp_path / "demos", tmp_path / "previous_demos")
    with pytest.raises(SystemExit):
        demos.record_dirs(tmp_path, "elsewhere/demos")


def test_record_writes_under_an_other_root(tmp_path: Path, monkeypatch):
    cell = types.SimpleNamespace(id="cell_a", argv=("scripts/run_dig.py",), scene="dig")
    row = types.SimpleNamespace(cell=cell, state="missing", reasons=["no run"], wall_s=None)
    (tmp_path / "demos" / "cell_a").mkdir(parents=True)  # an earlier run: moved aside
    calls = []

    def fake_run(cmd, **kw):
        calls.append(cmd)
        if "--out" in cmd:
            run = Path(cmd[cmd.index("--out") + 1]) / "run1"
            run.mkdir(parents=True)
            (run / "report.json").write_text(json.dumps({}))
        return subprocess.CompletedProcess(cmd, 0)

    monkeypatch.setattr(demos, "_status", lambda root, only=None: [row])
    monkeypatch.setattr(demos.demo_manifest, "load", lambda: {"root": "outputs/videos/demos"})
    monkeypatch.setattr(demos.demo_manifest, "run_matches", lambda *a: True)
    monkeypatch.setattr(demos.demo_checks, "check_report", lambda *a: [])
    monkeypatch.setattr(demos.demo_checks, "contact_sheet", lambda *a: None)
    monkeypatch.setattr(demos.subprocess, "run", fake_run)
    args = types.SimpleNamespace(root=str(tmp_path), ids=None, force=False,
                                 states=["missing", "stale"], wrapper="", dry_run=False,
                                 no_gallery=False)
    assert demos.cmd_record(args) == 0
    out = tmp_path / "demos" / "cell_a"
    assert calls[0][-2:] == ["--out", str(out)]
    assert json.loads((out / "demo_cell.json").read_text())["run"] == "run1"
    assert [p.name.startswith("cell_a_") for p in (tmp_path / "previous_demos").iterdir()] == [True]
    assert calls[1][-2:] == ["--root", str(tmp_path)]  # the gallery of the same root
