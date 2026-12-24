"""Which implementation a captured run (a folder with report.json) was made with.

Used by scripts/make_video_gallery.py to show, for every video,
when it was recorded and how far the implementation had got at that time.

- Runs made since 2026-12-09 carry report.json["provenance"] (coaria.provenance): the time
  (and, when git was available, the commit, for display only) are recorded.
- Older runs have no record. Their time is the report.json modification time (the end of the
  run).

MILESTONES lists the changes that are visible in the videos, oldest first, each with the local
time it reached main. A run "has" a milestone when it was recorded at or after that time; git
history is not consulted, so this works with any history (also a single commit). That is wrong
for runs made on a branch before it was merged; OVERRIDES names the ones known to be such.
"""
from __future__ import annotations

import datetime as dt
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import demo_manifest

REPO = Path(__file__).resolve().parents[1]

# (id, time it reached main (local, "YYYY-MM-DD HH:MM"), short label in Japanese), from configs/demos/manifest.toml where each
# milestone also names the cells it affects. Only changes that show in the videos or in their
# numbers.
MILESTONES = [(m["id"], m["date"], m["label"]) for m in demo_manifest.milestones()]

# Runs made on a branch before it was merged into main. A rule matches a path fragment, or a
# time window (local time) of the report.json, and names the branch and the time it reached
# main ("merged", a milestone date). The run's stage is then counted from the milestones before
# that time, plus "part of the branch" (what exactly was in the branch at that moment is not
# recorded).
OVERRIDES = [
    {"match": "_rimfix", "branch": "fix/vessel-rim", "merged": "2026-12-08 07:59"},
    {"match": "previous_2026-12-09/cad_models/fleet_telemetry",
     "branch": "feature/fleet-telemetry-video", "merged": "2026-12-08 07:59"},
    {"window": ("2026-12-04 14:13", "2026-12-06 20:34"), "branch": "feature/physical-trucks",
     "merged": "2026-12-06 20:34"},
    {"window": ("2026-12-07 00:30", "2026-12-07 01:14"), "branch": "feature/cab-paint-suspension",
     "merged": "2026-12-07 01:14"},
    {"window": ("2026-12-07 11:20", "2026-12-07 11:40"), "branch": "fix/site-raytrace-pose",
     "merged": "2026-12-07 11:40"},
]


def _parse(s: str) -> dt.datetime:
    return dt.datetime.strptime(s, "%Y-%m-%d %H:%M")


def has(prov: dict, date: str) -> bool:
    """True when the run was recorded at or after `date` (a milestone's time)."""
    return prov.get("stage_time", prov["time"]) >= _parse(date)


def provenance(run: Path) -> dict:
    """{"time": datetime, "commit": str|None (display only), "source": "記録"|"推定"|"ブランチ",
    "branch": str|None, "dirty": bool|None, "note": str}"""
    rep = run / "report.json"
    r = {}
    try:
        r = json.loads(rep.read_text())
    except (OSError, ValueError):
        pass
    p = r.get("provenance") if isinstance(r, dict) else None
    if isinstance(p, dict) and p.get("recorded_at"):
        t = dt.datetime.fromisoformat(p["recorded_at"]).replace(tzinfo=None)
        return {"time": t, "commit": p.get("git_commit"), "source": "記録",
                "branch": p.get("git_branch"), "dirty": p.get("git_dirty"), "note": ""}
    t = dt.datetime.fromtimestamp((rep if rep.exists() else run).stat().st_mtime)
    for ov in OVERRIDES:
        hit = ov.get("match") and ov["match"] in run.as_posix()
        if "window" in ov:
            a, b = (dt.datetime.fromisoformat(x) for x in ov["window"])
            hit = a <= t < b
        if hit:
            return {"time": t, "commit": None, "source": "ブランチ", "branch": ov["branch"],
                    "dirty": None, "merged": ov["merged"], "note": "",
                    "stage_time": _parse(ov["merged"]) - dt.timedelta(minutes=1)}
    return {"time": t, "commit": None, "source": "推定", "branch": "main", "dirty": None,
            "note": ""}


def stage(prov: dict) -> tuple[str | None, list[tuple[str, str, str]]]:
    """(latest milestone id the run's code contains, milestones it does NOT contain)."""
    have = [m for m in MILESTONES if has(prov, m[1])]
    missing = [m for m in MILESTONES if m not in have]
    return (have[-1][0] if have else None), missing


def _later(missing: list[tuple[str, str, str]]) -> str:
    if not missing:
        return "✅ 主な修正はすべて反映"
    if len(missing) <= 3:
        return "⚠️ 未反映: " + "、".join(f"{m[0]} {m[2]}" for m in missing)
    return (f"⚠️ 未反映 {len(missing)} 件（{missing[0][0]}〜{missing[-1][0]}、"
            f"最新は {missing[-1][0]} {missing[-1][2]}）")


def describe(run: Path) -> str:
    """One Markdown line: when, which code, which stage, what came later."""
    p = provenance(run)
    when = p["time"].strftime("%Y-%m-%d %H:%M")
    if p["source"] == "記録" and not p["commit"]:
        return f"撮影 {when} ・ コード: 不明"
    sid, missing = stage(p)
    label = {m[0]: m[2] for m in MILESTONES}.get(sid, "")
    if p["source"] == "ブランチ":
        # the branch's own change is the milestone its merge commit brings in, if any
        brought = [m for m in missing if m[1] == p["merged"]][:1]
        rest = [m for m in missing if m not in brought]
        head = (f"撮影 {when} ・ コード: ブランチ `{p['branch']}`（あとで {p['merged']} に main へ"
                f"マージ。撮影時刻からの推定）・ 段階 **{sid}**（{label}）まで")
        if brought:
            head += f"＋ {brought[0][0]} の途中"
        return head + " ・ " + _later(rest)
    src = {"記録": "記録", "推定": "撮影時刻の main からの推定"}[p["source"]]
    br = (f"、`{p['branch']}`" if p["source"] == "記録"
          and p["branch"] not in (None, "main", "HEAD") else "")
    dirty = "、未コミットの変更あり" if p.get("dirty") else ""
    code = f"コード `{p['commit']}`（{src}{br}{dirty}）" if p["commit"] else f"コード: {src}"
    head = f"撮影 {when} ・ {code}"
    if sid:
        head += f" ・ 段階 **{sid}**（{label}）まで"
    return head + " ・ " + _later(missing)


def short(run: Path) -> str:
    """Compact cell for tables: '12-09 16:30・S15'."""
    p = provenance(run)
    when = p["time"].strftime("%m-%d %H:%M")
    sid, _ = stage(p)
    if p["source"] == "ブランチ":
        return f"{when}・{sid}＋ブランチ（推定）"
    return f"{when}・{sid or '?'}" + ("（推定）" if p["source"] == "推定" else "")


def milestone_table() -> list[str]:
    out = ["| 段階 | main に入った日時 | 入った変更 |", "|---|---|---|"]
    for sid, when, label in MILESTONES:
        out.append(f"| {sid} | {when} | {label} |")
    return out
