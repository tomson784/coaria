"""Comments, docstrings and documents describe the current state, not how it came about.

What a change replaced, who asked for it and the number of a task mean nothing to a reader who
only has this checkout. Write the reason in the present tense instead ("without X, Y happens").
The date of a measurement stays: it says how old the number is.
"""
import re
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[1]
SUFFIXES = {".md", ".toml", ".yaml", ".yml", ".sh", ".py", ".txt"}
# Not checked: this file, the change log, raw measurement records, and the tools that date the
# recordings (the dates are their data).
SKIP = {"tests/test_current_state_text.py", "CHANGELOG.md", "CHANGELOG.ja.md",
        "scripts/video_milestones.py", "scripts/make_video_gallery.py"}
SKIP_DIRS = ("docs/bench/",)

DATE = r"20\d\d-\d\d-\d\d"
HISTORY = re.compile("|".join((
    rf"\b(?:since|before|until)\s+{DATE}",                 # "the default since <date>"
    rf"\b(?:removed|added|renamed|decided)\s+(?:on\s+)?{DATE}",
    r"\b(?:user|owner)(?:'s)?\s+(?:decision|report|request|requirement)\b",
    rf"\bdecision\s+(?:of\s+)?{DATE}",
    r"\breview\s+(?:fix(?:es)?|finding)\b",
    r"\b(?:before|after)\s+(?:the|this)\s+fix(?:es)?\b",
    r"\bsince\s+removed\b",
    r"\(S\d{1,2}, docs/",                                  # a task number next to a reference
    rf"{DATE}\s*(?:以降|から|まで)",
    r"(?:オーナー|ユーザー)の(?:決定|判断|要望|報告)",
)), re.IGNORECASE)


def find_history(text: str) -> list[str]:
    """The phrases found, also across a line break inside a comment block."""
    joined = re.sub(r"\n[ \t]*#?[ \t]*", " ", text)
    return [m.group(0) for m in HISTORY.finditer(joined)]


def _tracked() -> list[str]:
    if shutil.which("git") is None or not (ROOT / ".git").exists():
        pytest.skip("not a git checkout")
    out = subprocess.run(["git", "-C", str(ROOT), "ls-files", "-z"], capture_output=True,
                         check=True).stdout.decode()
    return [p for p in out.split("\0") if p and Path(p).suffix in SUFFIXES and p not in SKIP
            and not p.startswith(SKIP_DIRS)]


def test_detector():
    for text in ("the default since 2026-12-09", "# removed on\n    # 2026-12-19", "owner decision",
                 "the user's decision", "Review fix: x", "(before the fix: 0.8 m/s)",
                 "(S8, docs/machine_io.md)", "2026-12-09 以降の実行", "オーナーの決定"):
        assert find_history(text), text
    for text in ("measured 2026-12-11", "one run of 2026-12-16: 0.18 m",
                 "rtf_matrix_2026-12-09.csv", "sensors (S3): 27 %", "before the command", "the user package"):
        assert not find_history(text), text


def test_tracked_text_describes_the_current_state():
    bad = {}
    for p in _tracked():
        f = ROOT / p
        if f.is_file() and (hits := find_history(f.read_text(encoding="utf-8"))):
            bad[p] = hits
    assert not bad, f"write the current state and its reason instead: {bad}"
