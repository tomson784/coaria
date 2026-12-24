"""Where and when a run was made: the git commit of the code and the local time.

Used by the demo scripts to stamp report.json, so a video or a measurement can be traced back
to the implementation that produced it (outputs/videos/GALLERY.md shows it). Standard library
only; it never raises: without git, or outside a repository (or with any history, also a
single commit), the git fields are None or whatever git reports. The commit is for display; the
video stage logic (scripts/video_milestones.py) uses the recorded time only.
"""
from __future__ import annotations

import datetime as dt
import subprocess
import sys
from pathlib import Path

_REPO = Path(__file__).resolve().parents[2]


def _git(*args: str, repo: Path) -> str | None:
    try:
        out = subprocess.run(["git", "-C", str(repo), *args], capture_output=True, text=True,
                             timeout=5, check=True)
    except (OSError, subprocess.SubprocessError):
        return None
    return out.stdout.strip()


def run_provenance(repo: Path | None = None) -> dict:
    """{"recorded_at", "git_commit", "git_branch", "git_dirty", "argv"} for a report.json.

    recorded_at is the local time with its UTC offset, when this is called (the scripts call it
    at the end of a run). git_dirty is True when tracked files differ from the commit, so the
    commit alone does not describe the code; untracked files are not counted.
    """
    repo = repo or _REPO
    status = _git("status", "--porcelain", "--untracked-files=no", repo=repo)
    return {
        "recorded_at": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "git_commit": _git("rev-parse", "--short=7", "HEAD", repo=repo),
        "git_branch": _git("rev-parse", "--abbrev-ref", "HEAD", repo=repo),
        "git_dirty": None if status is None else bool(status),
        "argv": list(sys.argv[1:]),
    }
