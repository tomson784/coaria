"""Tracked files do not name this repository's own commits.

The repository history may be replaced (for example by a single commit when the code is
published), so a document, a config, a script or a CSV must say a date, a branch or a label
instead of a commit id. Upstream identifiers are allowed: a pinned third-party commit, docker
image ids (`sha256:...`), content hashes (`ros2src:...`) and floats written like `3.1e-16`.
"""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SUFFIXES = {".md", ".toml", ".csv", ".yaml", ".yml", ".sh", ".py", ".txt", ".json"}
SELF = "tests/test_no_commit_ids.py"
# Third-party commits (pinned upstream sources) and test dummies; never this repo's history.
ALLOW = {
    "ac034080",  # LuisaRender / Genesis submodule commit (docs/architecture)
    "ac034080af1f537f4243bfa4914dd27adbca3589",
    "abc1234",   # dummy id in unit tests
}
# A git short id is 7 hex digits (git's default); the long form is 40. Anything else with a
# hex look (8-char content hashes, 12-char image ids, floats) is not a commit id.
TOKEN = re.compile(r"(?<![0-9A-Za-z_.:/=-])([0-9a-f]{7}|[0-9a-f]{40})(?![0-9A-Za-z_.-])")
CONTEXT_ALLOW = re.compile(r"(sha256:|ros2src:|sha1:)\s*$")
# An id inside a file name written in the text, joined by "_" (e.g. "rtf_matrix_<id>.csv").
IN_NAME = re.compile(r"(?<=[A-Za-z0-9]_)([0-9a-f]{7})(?=\.[A-Za-z]{2,4}\b|_[A-Za-z0-9])")


def _tracked():
    if shutil.which("git") is None or not (ROOT / ".git").exists():
        pytest.skip("not a git checkout")
    out = subprocess.run(["git", "-C", str(ROOT), "ls-files", "-z"], capture_output=True,
                         check=True).stdout.decode()
    return [p for p in out.split("\0") if p and Path(p).suffix in SUFFIXES and p != SELF]


def find_ids(text: str) -> list[str]:
    hits = []
    for m in TOKEN.finditer(text):
        tok = m.group(1)
        if tok in ALLOW or tok.isdigit() or not re.search(r"[a-f]", tok):
            continue
        if CONTEXT_ALLOW.search(text[max(0, m.start() - 8):m.start()]):
            continue
        hits.append(tok)
    for m in IN_NAME.finditer(text):
        tok = m.group(1)
        if tok not in ALLOW and not tok.isdigit() and re.search(r"[a-f]", tok):
            hits.append(tok)
    return hits


def test_detector():
    assert find_ids("measured at 1ebe726 on main") == ["1ebe726"]
    assert find_ids("commit 4f3c955d1a2b3c4d5e6f708192a3b4c5d6e7f809") != []
    assert find_ids("image sha256:2903a64acae2 and ros2src:2e9b9502 and abc1234") == []
    assert find_ids("value 3.1e-16, 1234567, 2026-12-17, deadline") == []
    assert find_ids("see docs/bench/rtf_matrix_648616e.csv") == ["648616e"]
    assert find_ids("rtf_optional_ca71950_run") == ["ca71950"]
    assert find_ids("cad_backhoe_pool_fast_ego.mp4, rtf_matrix_2026-12-09.csv") == []


def test_no_repo_commit_ids_in_tracked_files():
    bad = []
    for p in _tracked():
        try:
            text = (ROOT / p).read_text(encoding="utf-8")
        except (OSError, UnicodeDecodeError):
            continue
        for i, line in enumerate(text.split("\n"), 1):
            for tok in find_ids(line):
                bad.append(f"{p}:{i}: {tok}")
    assert not bad, "commit ids in tracked files (use a date, branch or label):\n" + "\n".join(bad[:40])


def test_no_commit_ids_in_tracked_file_names():
    bad = [p for p in _tracked() if TOKEN.search(Path(p).stem.replace("_", " "))]
    assert not bad, bad
