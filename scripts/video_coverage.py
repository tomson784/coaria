"""Which demo videos exist for every machine and every method: the coverage tables of GALLERY.md.

Two tables, rows = machines, columns = methods:
- the same soil methods seen from the forward-facing robot ego camera (the view a VLA would get);
- soil methods: T0 heightfield only, rigid grain pool, MPM over a local patch
  (`region`), MPM for what the tool cuts (`cut`, hybrid), MPM with large particles
  (psize 0.1 m since 2026-12-09; the earlier 0.2 m runs are not counted);
- rendering: the render settings fast / balanced / camera (rasterizer) and camera with the ray
  tracer (cell names fast / balanced / photo / raytrace), and the forward-facing robot
  ego camera;
- motion model: dynamic / kinematic. The three tables above count only the runs
  with the scene's default motion model (report["motion"], older runs report["dynamics"],
  missing = the default); this one counts every run by its motion model.

Each cell is one of: done (the newest run, its date and implementation stage from
scripts/video_milestones.py; marked old when later changes are missing), not done yet, or not
offered for that machine (with the reason). Runs are found from their report.json under the
gallery root, so a video recorded anywhere else does not count.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import demo_manifest
import video_milestones

from coaria.core.naming import legacy_preset_name

MACHINES = demo_manifest.machines()
SOIL = demo_manifest.methods()
# cell name of the render settings (old single-word preset) -> column label
RENDER = [("fast", "fast"), ("balanced", "balanced"), ("photo", "camera"),
          ("raytrace", "raytracer + camera"), ("ego", "ego カメラ（正面）")]
MOTION = [("motion_" + k, label) for k, label in demo_manifest.motions()]


def unsupported(machine: str, method: str) -> str | None:
    """Why `method` is not offered for `machine`, or None when it is (configs/demos/manifest.toml).
    `method` "motion_<name>": the motion model <name>."""
    if method.startswith("motion_"):
        return demo_manifest.motion_unsupported(machine, method.removeprefix("motion_"))
    return demo_manifest.unsupported(machine, method)


def _cameras(r: dict) -> list[str]:
    c = r.get("cameras") or []
    return [c] if isinstance(c, str) else list(c)


def classify(r: dict) -> tuple[str | None, str, str, bool]:
    """(machine key, soil method, quality, has an ego camera) of one report.json."""
    if demo_manifest.scene_of_report(r) == "fleet":  # report["scene"], else the "models" key
        m = r.get("models")
        cad = m == "cad" or (isinstance(m, dict) and str(m.get("loader", "")).startswith("cad"))
        machine = "fleet_cad" if cad else "fleet_legacy"  # legacy: earlier runs only
    else:
        machine = r.get("machine") or r.get("model")
    pm = r.get("particle_mode") if isinstance(r.get("particle_mode"), dict) else None
    kind = r.get("granular") if isinstance(r.get("granular"), str) else None
    psize = 0.0
    scheme = r.get("granular_scheme")
    if pm:
        kind = pm.get("kind") or kind or "mpm"
        # fleet runs ("fleet_cad"; "fleet_legacy": runs of the machine set removed on
        # 2026-12-17) default to the cut scheme
        scheme = pm.get("scheme") or scheme or (
            "cut" if str(machine).startswith("fleet_") else "region")
        psize = float(pm.get("psize") or (pm.get("patch") or {}).get("psize") or 0.0)
    elif isinstance(r.get("particle_patch"), dict):
        psize = float(r["particle_patch"].get("psize") or 0.0)
    if kind in ("mpm", "pbd"):
        if kind == "pbd":
            method = "pbd"
        elif psize >= 0.2 - 1e-9:
            method = "mpm_coarse_0.2"  # the earlier large size, not a demo method any more
        elif psize >= 0.1 - 1e-9:
            method = "mpm_coarse"  # 0.1 m, the demo size since 2026-12-09
        else:
            method = "mpm_cut" if scheme == "cut" else "mpm_region"
    elif (r.get("dynamic_layer") == "rigid_pool"
          or (demo_manifest.report_value(r, "grain_pool_size", "rock_pool") or 0) > 0):
        method = "pool"
    else:
        method = "t0"
    ego = any(c == "ego" or c.startswith("ego") for c in _cameras(r))
    # cell name of the render settings: the old single-word preset (old reports
    # wrote photo / raytrace, newer ones renderer + quality camera)
    return machine, method, legacy_preset_name(r.get("renderer"), r.get("quality")), ego


def collect(root: Path) -> dict[tuple[str, str], list[Path]]:
    """(machine, method or quality or "ego") -> run folders, from every report.json."""
    cells: dict[tuple[str, str], list[Path]] = {}
    for rep in root.rglob("report.json"):
        if ".thumbs" in rep.parts or not any(rep.parent.glob("*.mp4")):
            continue
        try:
            r = json.loads(rep.read_text())
        except (OSError, ValueError):
            continue
        machine, method, quality, ego = classify(r)
        if machine not in dict(MACHINES) or method not in dict(SOIL):
            continue  # not a demo machine / method any more (CAD models only, no PBD)
        mo = demo_manifest.report_motion(r)
        keys: tuple[str, ...] = ("motion_" + mo,)
        if mo == demo_manifest.scene_motion(demo_manifest.scene_of_report(r)):
            keys += (method, quality) + (("ego", "ego_" + method) if ego else ())
        for key in keys:
            cells.setdefault((machine, key), []).append(rep.parent)
    return cells


def _anchor(root: Path, run: Path) -> str:
    """Markdown heading anchor of the run's section in GALLERY.md (`### \\`a/b\\``)."""
    return "#" + "".join(ch for ch in run.relative_to(root).as_posix().lower()
                         if ch.isalnum() or ch in "-_")


_NOTES: list[str] = []


def _note(why: str) -> str:
    """Footnote mark for a reason (numbered in order of first use)."""
    if why not in _NOTES:
        _NOTES.append(why)
    return f"— 非対応 [{_NOTES.index(why) + 1}]"


def _missing(prov: dict, machine: str, key: str) -> list[tuple[str, str, str]]:
    """Milestones the run lacks that affect this table cell (configs/demos/manifest.toml)."""
    _, missing = video_milestones.stage(prov)
    soil = dict(SOIL)
    method = key.removeprefix("ego_")
    q = key if key in ("fast", "balanced", "photo", "raytrace") else "fast"
    scene = demo_manifest.scene_of(machine)
    probe = demo_manifest.Cell("", scene, machine, method if method in soil else "pool", q,
                               key.startswith("ego"), ())
    ms = {m["id"]: m for m in demo_manifest.milestones()}
    return [m for m in missing if demo_manifest.affects(ms[m[0]], probe)]


def _cell(root: Path, runs: list[Path] | None, why: str | None, machine: str = "",
          key: str = "") -> str:
    if why:
        return _note(why)
    if not runs:
        return "❌ 未実施"
    provs = [(video_milestones.provenance(r), r) for r in runs]
    p, run = max(provs, key=lambda x: x[0]["time"])
    sid, _ = video_milestones.stage(p)
    missing = _missing(p, machine, key)
    mark = "✅" if not missing else "🟡"
    old = "" if not missing else f"、古い（未反映 {len(missing)} 件）"
    n = f"、{len(runs)} 本" if len(runs) > 1 else ""
    return (f"{mark} [{p['time']:%m-%d}・{sid or '?'}{old}{n}]({_anchor(root, run)})")


def _table(root: Path, cells, cols, prefix: str = "") -> list[str]:
    out = ["| 建機 | " + " | ".join(t for _, t in cols) + " |",
           "|---|" + "---|" * len(cols)]
    for mk, mt in MACHINES:
        row = [_cell(root, cells.get((mk, prefix + ck)), unsupported(mk, ck), mk, prefix + ck)
               for ck, _ in cols]
        out.append(f"| {mt} | " + " | ".join(row) + " |")
    return out


def counts(root: Path) -> dict[str, int]:
    cells = collect(root)
    n = {"done": 0, "old": 0, "todo": 0, "na": 0}
    for cols, pre in ((SOIL, ""), (RENDER, ""), (SOIL, "ego_"), (MOTION, "")):
        for mk, _ in MACHINES:
            for ck, _ in cols:
                if unsupported(mk, ck):
                    n["na"] += 1
                elif not cells.get((mk, pre + ck)):
                    n["todo"] += 1
                else:
                    p = max((video_milestones.provenance(r) for r in cells[(mk, pre + ck)]),
                            key=lambda x: x["time"])
                    n["old" if _missing(p, mk, pre + ck) else "done"] += 1
    return n


def markdown(root: Path) -> list[str]:
    _NOTES.clear()
    cells = collect(root)
    n = counts(root)
    return [
        "## 実施状況（手法 × 建機）", "",
        ("どの建機で、どの手法の動画を撮ったか。✅ 実施済み（今の段階まで反映）、🟡 実施済みだが"
         "古い（あとから入った変更がある）、❌ 未実施（対応しているが動画がない）、— 非対応。"
         "古いかどうかは、そのセルに影響する段階（configs/demos/manifest.toml の affects）だけで判定する。"
         "日付・段階はそのセルでいちばん新しい実行のもので、リンクはこのページのその実行へ。"
         "report.json の条件から自動で分類する（`scripts/video_coverage.py`）。"),
        "",
        (f"集計: ✅ {n['done']} ・ 🟡 {n['old']} ・ ❌ {n['todo']} ・ — {n['na']}"
         "（4 つの表の合計）"),
        "", "### 土砂の手法", "", *_table(root, cells, SOIL), "",
        "### 描画の品質とカメラ", "", *_table(root, cells, RENDER), "",
        "### ego カメラ（ego、VLA の入力を想定）× 土砂の手法", "",
        ("車体に固定したego カメラ（取付位置・向き・画角は機種ごと、`coaria.robots.camera_mounts`）"
         "で撮った動画が、土砂の手法ごとにあるか。VLA の入力に使う視点で、各手法の見え方を確かめる"
         "ためのもの。"), "",
        *_table(root, cells, SOIL, "ego_"), "",
        "### 機械の運動モデル", "",
        ("動力学的（Genesis の剛体、地形の反力を機械に返す）と運動学的（指令から姿勢を直接決める、"
         "反力は返さない）。場面ごとの既定は、掘削・ダンプ積込みが動力学的、現場機械・複数台が"
         "運動学的。どの手法・品質でも、その型の実行があれば実施済み（report.json の `motion`、"
         "以前の実行は `dynamics`、どちらもない実行は場面の既定）。上の 3 つの表は既定の型の実行"
         "だけを数える。"), "",
        *_table(root, cells, MOTION), "",
        "非対応の理由:", "", *[f"{i + 1}. {w}" for i, w in enumerate(_NOTES)], "",
        ("- 描画の表は土砂の手法を問わず数える。ego カメラは、カメラに `ego`（ロボットの ego カメラ、"
         "車体に固定）を含む実行。"),
        ("- 同じ条件の撮り直しの前の実行（`previous_*`）も数えるが、表示するのは新しい方。"),
        "",
    ]


if __name__ == "__main__":
    root = Path(sys.argv[1] if len(sys.argv) > 1 else "outputs/videos")
    print("\n".join(markdown(root)))
