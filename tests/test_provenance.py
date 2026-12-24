import datetime as dt
from pathlib import Path

from coaria.provenance import run_provenance


def test_provenance_records_time_and_commit_of_this_checkout():
    p = run_provenance()
    assert set(p) == {"recorded_at", "git_commit", "git_branch", "git_dirty", "argv"}
    t = dt.datetime.fromisoformat(p["recorded_at"])
    assert t.tzinfo is not None
    assert abs((dt.datetime.now().astimezone() - t).total_seconds()) < 60
    if p["git_commit"] is not None:  # a git checkout (not an sdist)
        assert len(p["git_commit"]) == 7
        assert isinstance(p["git_dirty"], bool)


def test_provenance_outside_a_repository_has_no_git_fields(tmp_path: Path):
    p = run_provenance(tmp_path)
    assert p["git_commit"] is None and p["git_branch"] is None and p["git_dirty"] is None
    assert p["recorded_at"]
