"""Record the demo videos of configs/demos/manifest.toml, only those that are missing or old.

    python scripts/demos.py status                 # every cell: ok / old (why) / missing
    python scripts/demos.py table --write outputs/videos/DEMO_CELLS.md   # parameters of every cell
    python scripts/demos.py check --sheets         # spills, grains through tools, ledger
    python scripts/demos.py record --dry-run       # what `record` would run, with a time estimate
    python scripts/demos.py record                 # record missing and old cells, then the gallery
    python scripts/demos.py record --ids cad_wl_pool_fast_ego --force
    python scripts/demos.py record --wrapper /path/to/gpu_lock.sh   # prefix every command

Cells run one at a time (one GPU). Each cell is written to <root>/<cell id>/ (root from the
manifest, default outputs/videos/demos); an earlier recording of that cell made by this tool is
moved to outputs/videos/previous_demos/<cell id>_<time>/ first. After a run the new report.json
is classified again and must match its cell (a wrong argument shows as an error, not as a
silently mislabeled video). The gallery (GALLERY.md with the coverage tables, and DEMOS.md with
the list of cells) is regenerated at the end. Demos are showcase only: nothing here tunes a
motion or a parameter.
"""
from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import shlex
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import demo_checks
import demo_manifest
import video_coverage
import video_milestones

REPO = demo_manifest.REPO
DEFAULT_ROOT = "outputs/videos"
EST_S = {"dig": 60, "truck_loading": 180, "site": 120, "fleet": 420}  # no earlier run to go by


def _status(root: Path, only=None):
    return demo_manifest.status(root, video_coverage.classify, video_milestones.provenance,
                                video_milestones.has, only)


def findings(s) -> list[tuple[str, str]]:
    """Automatic checks of the cell's newest run (scripts/demo_checks.py)."""
    if not s.report:
        return []
    return demo_checks.check_report(s.report, demo_manifest.load().get("checks"))


def _estimate(s) -> float:
    base = s.wall_s or EST_S[s.cell.scene]
    return base + 30.0  # scene build and writing the videos


def cmd_status(args) -> int:
    root = REPO / args.root
    rows = _status(root)
    mark = {"ok": "✅", "stale": "🟡", "missing": "❌"}
    for s in rows:
        when = f"{s.when:%m-%d %H:%M} {s.commit or '?'}" if s.when else "-"
        rel = s.run.relative_to(root).as_posix() if s.run else ""
        print(f"{mark[s.state]} {s.cell.id:34s} {when:20s} {', '.join(s.reasons) if s.state != 'ok' else ''}"
              f"{'  ' + rel if args.verbose and rel else ''}")
    n = {k: sum(s.state == k for s in rows) for k in mark}
    print(f"\n{len(rows)} cells: ✅ {n['ok']}  🟡 {n['stale']}  ❌ {n['missing']}")
    return 0


SCENE_JA = {"dig": "掘削（run_dig）", "truck_loading": "ダンプ積込み（run_truck_loading）",
            "site": "1 台の建機（run_site）", "fleet": "複数台（run_fleet）"}
MARK = {"ok": "✅ 撮影済み", "stale": "🟡 古い", "missing": "❌ 未撮影"}


def _opt(argv, name, default="既定"):
    return argv[argv.index(name) + 1] if name in argv else default


def table_markdown(root: Path) -> list[str]:
    """Every cell of the manifest, one row per video, with its parameters and state."""
    m = demo_manifest.load()
    rows = _status(root)
    meth = dict(demo_manifest.methods())
    head = "| # | id | 場面 | 建機 | 運動モデル | 土砂の手法 | 品質 | カメラ | 長さ | 手法の引数 | 状態 | 撮影 | 検査 |"
    out = [head, "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    dyn = dict(demo_manifest.motions())
    for i, s in enumerate(rows, 1):
        c = s.cell
        seconds = _opt(list(c.argv), "--seconds", "既定")
        margs = " ".join(demo_manifest._method_args(m, c.machine, c.method, c.scene) or []) or "—"
        margs = margs.replace("{granular_scene}", str(m["machines"][c.machine].get(
            "granular_scene", "")))
        why = "" if s.state != "stale" else "（" + "、".join(s.reasons) + "）"
        when = f"{s.when:%m-%d %H:%M}・{s.commit}" if s.when else "—"
        d = c.motion or demo_manifest.scene_motion(c.scene)
        out.append(f"| {i} | `{c.id}` | {SCENE_JA[c.scene]} | {c.machine} | "
                   f"{dyn[d].split('（')[0]}{'（既定）' if d == demo_manifest.DEFAULT_MOTION else ''} | {meth[c.method]} | "
                   f"{QUALITY_HEADER.get(c.quality, c.quality)} | {_opt(list(c.argv), '--cameras')} | {seconds} s | `{margs}` | "
                   f"{MARK[s.state]}{why} | {when} | "
                   + "<br>".join(f"{lv}: {t}" for lv, t in findings(s)) + " |")
    n = {k: sum(s.state == k for s in rows) for k in MARK}
    out += ["", f"{len(rows)} 本: ✅ {n['ok']} ・ 🟡 {n['stale']} ・ ❌ {n['missing']}"]
    return out


# cell names of the render settings (old single-word presets in the cell IDs:
# photo = --quality camera, raytrace = --renderer raytracer --quality camera)
QUALITIES = ("fast", "balanced", "photo", "raytrace")
QUALITY_HEADER = {"photo": "camera", "raytrace": "raytracer + camera"}


def matrix_markdown(root: Path) -> list[str]:
    """Machine x soil method rows, one column per quality: the state of each cell recorded with
    the forward-facing robot ego camera, linked to the run in GALLERY.md."""
    rows = [s for s in _status(root) if s.cell.ego and s.cell.scene != "truck_loading"
            and not s.cell.material and not s.cell.variant and not s.cell.motion]
    by = {(s.cell.machine, s.cell.method, s.cell.quality): s for s in rows}
    meth = dict(demo_manifest.methods())
    out = ["| 建機 | 土砂の手法 | " + " | ".join(QUALITY_HEADER.get(q, q) for q in QUALITIES)
           + " |",
           "|---|---|" + "---|" * len(QUALITIES)]
    for mk, mlabel in demo_manifest.machines():
        for mt, tlabel in meth.items():
            if demo_manifest.unsupported(mk, mt):
                continue
            cells = []
            for q in QUALITIES:
                s = by.get((mk, mt, q))
                cells.append("—" if s is None else _mark(root, s))
            out.append(f"| {mlabel} | {tlabel} | " + " | ".join(cells) + " |")
    n = {k: sum(s.state == k for s in rows) for k in ("ok", "stale", "missing")}
    out += ["", f"{len(rows)} 本: ✅ {n['ok']} ・ 🟡 {n['stale']} ・ ❌ {n['missing']}"]
    return out


def _mark(root: Path, s) -> str:
    if s.run is None:
        return "❌"
    a = video_coverage._anchor(root, s.run)
    flag = demo_checks.summary(findings(s))
    flag = (" ❗" if flag.startswith("❗") else " ⚠") if flag else ""
    return f"[{'✅' if s.state == 'ok' else '🟡'} {s.when:%m-%d}{flag}]({a})"


def material_markdown(root: Path) -> list[str]:
    """Machine x soil method rows, one column per material, at fast quality with the front
    camera. A scene's own material is its plain cell (no material suffix)."""
    m = demo_manifest.load()
    mats = list(m["materials"])
    rows = [s for s in _status(root) if s.cell.ego and s.cell.quality == "fast"
            and s.cell.scene != "truck_loading" and not s.cell.variant and not s.cell.motion]
    by = {}
    for s in rows:
        own = m["scripts"][s.cell.scene].get("material")
        key = s.cell.material or next((k for k in mats if m["materials"][k]["material"] == own
                                       and not m["materials"][k].get("dry")), "")
        by[(s.cell.machine, s.cell.method, key)] = s
    meth = dict(demo_manifest.methods())
    notes: list[str] = []
    out = ["| 建機 | 土砂の手法 | " + " | ".join(m["materials"][k]["label"] for k in mats) + " |",
           "|---|---|" + "---|" * len(mats)]
    for mk, mlabel in demo_manifest.machines():
        for mt, tlabel in meth.items():
            if demo_manifest.unsupported(mk, mt):
                continue
            cells = []
            for k in mats:
                s = by.get((mk, mt, k))
                if s is not None:
                    cells.append(_mark(root, s))
                    continue
                why = demo_manifest.material_unsupported(mk, mt, k) or "撮影の対象外"
                if why not in notes:
                    notes.append(why)
                cells.append(f"— [{notes.index(why) + 1}]")
            out.append(f"| {mlabel} | {tlabel} | " + " | ".join(cells) + " |")
    used = [s for s in by.values()]
    n = {k: sum(s.state == k for s in used) for k in ("ok", "stale", "missing")}
    out += ["", f"{len(used)} 本: ✅ {n['ok']} ・ 🟡 {n['stale']} ・ ❌ {n['missing']}", "",
            "撮らない理由:", "", *[f"{i + 1}. {w}" for i, w in enumerate(notes)]]
    return out


def variants_markdown(root: Path) -> list[str]:
    """Machine rows, one column per variant (field, camera randomization, telemetry)."""
    m = demo_manifest.load()
    vs = [k for k, v in m.get("variants", {}).items() if not v.get("table")]
    by = {(s.cell.machine, s.cell.variant): s for s in _status(root)
          if s.cell.variant in vs and s.cell.scene != "truck_loading"}
    out = ["| 建機 | " + " | ".join(m["variants"][v]["label"] for v in vs) + " |",
           "|---|" + "---|" * len(vs)]
    for mk, mlabel in demo_manifest.machines():
        out.append(f"| {mlabel} | " + " | ".join(
            _mark(root, by[(mk, v)]) if (mk, v) in by else "—" for v in vs) + " |")
    return out


def _num(r: dict | None, key: str, fmt: str) -> str:
    v = (r or {}).get(key)
    return format(v, fmt) if isinstance(v, (int, float)) else "—"


def cell_markdown(root: Path) -> list[str]:
    """T0 heightfield cell (`--cell`): scene x machine x motion model rows, one column per cell size
    (the variants with table = "cell"), T0 only at fast quality with the ego camera. Each
    entry: the recording and its RTF."""
    m = demo_manifest.load()
    vs = [k for k, v in m.get("variants", {}).items() if v.get("table") == "cell"]
    st = [s for s in _status(root) if s.cell.variant in vs]
    dyn = lambda c: c.motion or demo_manifest.scene_motion(c.scene, m)
    by = {(s.cell.scene, s.cell.machine, dyn(s.cell), s.cell.variant): s for s in st}
    dlab = {k: lb.split("（")[0] for k, lb in demo_manifest.motions(m)}
    out = ["| 場面 | 建機 | 運動モデル | " + " | ".join(m["variants"][v]["label"] for v in vs) + " |",
           "|---|---|---|" + "---|" * len(vs)]
    rows = dict.fromkeys((s.cell.scene, s.cell.machine) for s in st)
    labels = dict(demo_manifest.machines(m))
    for scene, mk in rows:
        default = demo_manifest.DEFAULT_MOTION
        for d in sorted({dyn(s.cell) for s in st if (s.cell.scene, s.cell.machine) == (scene, mk)},
                        key=lambda d: d != default):
            cells = []
            for v in vs:
                s = by.get((scene, mk, d, v))
                if s is None:
                    cells.append("—")
                elif s.run is None:
                    cells.append(_mark(root, s))
                else:
                    cells.append(f"{_mark(root, s)}<br>RTF {_num(s.report, 'rtf', '.2f')}")
            label = labels.get(mk, mk) if scene != "truck_loading" else f"{mk} → cad_truck"
            out.append(f"| {SCENE_JA[scene]} | {label} | {dlab.get(d, d)}"
                       f"{'（既定）' if d == default else ''} | " + " | ".join(cells) + " |")
    return out


def truck_loading_markdown(root: Path) -> list[str]:
    """Loading a dump truck: method rows, material columns."""
    m = demo_manifest.load()
    rows = [s for s in _status(root) if s.cell.scene == "truck_loading" and not s.cell.motion
            and not s.cell.variant]
    own = m["scripts"]["truck_loading"].get("material")
    mats = list(m["materials"])
    meth = dict(demo_manifest.methods())
    out = ["| 建機 | 土砂の手法 | " + " | ".join(m["materials"][k]["label"] for k in mats) + " |",
           "|---|---|" + "---|" * len(mats)]
    for mk in sorted({s.cell.machine for s in rows}):
        for mt in [t for t in meth if any(s.cell.method == t for s in rows)]:
            cells = []
            for k in mats:
                hit = [s for s in rows if s.cell.machine == mk and s.cell.method == mt
                       and (s.cell.material == k or (not s.cell.material
                                                     and m["materials"][k]["material"] == own
                                                     and not m["materials"][k].get("dry")))]
                cells.append(_mark(root, hit[0]) if hit else "—")
            out.append(f"| {mk} | {meth[mt]} | " + " | ".join(cells) + " |")
    return out


def motion_markdown(root: Path) -> list[str]:
    """Motion model: scene x machine x method rows (T0, the machine's default
    method and the particle methods it offers), one column per motion model, at fast
    quality with the ego camera. The scene's plain cells (its `motion` in the manifest)
    are the same videos as in the tables above."""
    m = demo_manifest.load()
    dyns = demo_manifest.motions(m)
    st = [s for s in _status(root) if s.cell.ego and s.cell.quality == "fast"
          and not s.cell.material and not s.cell.variant]
    by = {(s.cell.scene, s.cell.machine, s.cell.method,
           s.cell.motion or demo_manifest.scene_motion(s.cell.scene)): s for s in st}
    meth = dict(demo_manifest.methods())
    notes: list[str] = []
    out = ["| 場面 | 建機 | 土砂の手法 | " + " | ".join(lb for _, lb in dyns) + " |",
           "|---|---|---|" + "---|" * len(dyns)]
    scenes = [(demo_manifest.scene_of(mk, m), mk, lb) for mk, lb in demo_manifest.machines(m)]
    scenes += [("truck_loading", mk, mk) for mk in sorted(
        {s.cell.machine for s in st if s.cell.scene == "truck_loading"})]
    for scene, mk, mlabel in scenes:
        default = demo_manifest._default_method(mk, scene, m)
        mpm = [k for k in m["methods"] if k.startswith("mpm_")
               and demo_manifest.unsupported(mk, k, m, scene) is None]
        for mt in dict.fromkeys(("t0", default, *mpm)):
            cells = []
            for d, _ in dyns:
                s = by.get((scene, mk, mt, d))
                if s is not None:
                    cells.append(_mark(root, s))
                    continue
                why = demo_manifest.motion_unsupported(mk, d, m, scene, mt) or "撮影の対象外"
                if why not in notes:
                    notes.append(why)
                cells.append(f"— [{notes.index(why) + 1}]")
            out.append(f"| {SCENE_JA[scene]} | {mlabel} | {meth[mt]} | "
                       + " | ".join(cells) + " |")
    out += ["", "撮らない理由:", "", *[f"{i + 1}. {w}" for i, w in enumerate(notes)]]
    return out


dynamics_markdown = motion_markdown  # old name


def findings_markdown(root: Path) -> list[str]:
    """The cells whose newest run the automatic checks flagged."""
    out = []
    for s in _status(root):
        f = findings(s)
        if f:
            a = video_coverage._anchor(root, s.run)
            out.append(f"- [`{s.cell.id}`]({a}): " + "、".join(f"**{lv}** {t}" for lv, t in f))
    return out or ["- 印の付いた動画はない。"]


def cmd_check(args) -> int:
    root = REPO / args.root
    sheets = REPO / args.root / ".checks"
    n_ng = 0
    for s in _status(root):
        if s.run is None:
            continue
        f = findings(s)
        n_ng += any(lv == "NG" for lv, _ in f)
        if f or args.all:
            print(f"{s.cell.id}: " + ("; ".join(f"{lv} {t}" for lv, t in f) or "ok"))
        if args.sheets:
            p = demo_checks.contact_sheet(s.run, sheets / f"{s.cell.id}.jpg")
            if p and (f or args.all):
                print(f"    {p}")
    return 1 if n_ng else 0


def cmd_table(args) -> int:
    lines = table_markdown(REPO / args.root)
    if args.write:
        Path(args.write).write_text("\n".join(["# デモ動画の一覧（configs/demos/manifest.toml）", "",
                                               *lines, ""]))
    print("\n".join(lines))
    return 0


def _select(args, root: Path):
    rows = _status(root)
    if args.ids:
        want = set(args.ids)
        unknown = want - {s.cell.id for s in rows}
        if unknown:
            sys.exit(f"unknown cell ids: {', '.join(sorted(unknown))}")
        rows = [s for s in rows if s.cell.id in want]
    if not args.force:
        rows = [s for s in rows if s.state in args.states]
    return rows


def _env() -> dict:
    env = dict(os.environ)
    env.pop("PYTHONPATH", None)  # a sourced ROS shell puts its packages first
    env["PYTHONPATH"] = str(REPO / "src")
    return env


def record_dirs(root: Path, manifest_root: str) -> tuple[Path, Path]:
    """Where `record` writes under the gallery root, and where it moves the previous runs.

    The manifest's `root` is given for the default gallery root (outputs/videos/demos); the same
    sub-folder is used under another --root, so status, record and the gallery see one tree.
    """
    rel = Path(manifest_root)
    try:
        rel = rel.relative_to(DEFAULT_ROOT)
    except ValueError:
        sys.exit(f"manifest root {manifest_root!r} is not under {DEFAULT_ROOT}")
    return root / rel, root / f"previous_{rel.name}"


def cmd_record(args) -> int:
    root = REPO / args.root
    m = demo_manifest.load()
    out_root, prev_root = record_dirs(root, m.get("root", f"{DEFAULT_ROOT}/demos"))
    rows = _select(args, root)
    total = sum(_estimate(s) for s in rows)
    print(f"{len(rows)} cells to record, about {total / 60:.0f} min")
    wrapper = shlex.split(args.wrapper) if args.wrapper else []
    failed = []
    for i, s in enumerate(rows, 1):
        c = s.cell
        no = demo_manifest.quality_unsupported(c.machine, c.method, c.quality, m)
        if no:
            print(f"[{i}/{len(rows)}] {c.id} skipped: {no}", flush=True)
            continue
        out = out_root / c.id
        cmd = [*wrapper, sys.executable, *c.argv, "--out", str(out)]
        why = ", ".join(s.reasons) if s.state != "ok" else "--force"
        print(f"[{i}/{len(rows)}] {c.id} ({why}): {shlex.join(cmd)}", flush=True)
        if args.dry_run:
            continue
        if out.exists():
            stamp = dt.datetime.now().strftime("%Y%m%d-%H%M%S")
            old = prev_root / f"{c.id}_{stamp}"
            old.parent.mkdir(parents=True, exist_ok=True)
            out.rename(old)
        out.mkdir(parents=True)
        t0 = time.monotonic()
        with open(out / "record.log", "w") as log:
            rc = subprocess.run(cmd, cwd=REPO, env=_env(), stdout=log,
                                stderr=subprocess.STDOUT, check=False).returncode
        reps = list(out.rglob("report.json"))
        err = None
        if rc != 0:
            err = f"exit {rc} (see {out / 'record.log'})"
        elif len(reps) != 1:
            err = f"{len(reps)} report.json under {out}"
        else:
            r = json.loads(reps[0].read_text())
            if not demo_manifest.run_matches(c, r, video_coverage.classify):
                err = f"the run does not match its cell: {video_coverage.classify(r)}"
            else:
                (out / "demo_cell.json").write_text(json.dumps(
                    {"id": c.id, "argv": list(c.argv), "run": reps[0].parent.name},
                    ensure_ascii=False, indent=1))
        dt_s = time.monotonic() - t0
        print(f"    {'FAILED: ' + err if err else 'ok'} ({dt_s:.0f} s)", flush=True)
        if not err:
            f = demo_checks.check_report(r, m.get("checks"))
            for lv, t in f:
                print(f"    check {lv}: {t}", flush=True)
            demo_checks.contact_sheet(reps[0].parent, root / ".checks" / f"{c.id}.jpg")
        if err:
            failed.append((c.id, err))
    if not args.dry_run and rows and not args.no_gallery:
        subprocess.run([sys.executable, "scripts/make_video_gallery.py", "--root", str(root)],
                       cwd=REPO, env=_env(), check=False)
    if failed:
        print("\nfailed:\n" + "\n".join(f"  {i}: {e}" for i, e in failed))
        return 1
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--root", default=DEFAULT_ROOT,
                    help="gallery root: existing runs, and where `record` writes (<root>/demos)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    st = sub.add_parser("status", help="state of every cell")
    st.add_argument("-v", "--verbose", action="store_true", help="also the run folder")
    ck = sub.add_parser("check", help="automatic checks of every recorded cell (spills, "
                        "grains through tools, ledger); exit 1 on NG")
    ck.add_argument("--sheets", action="store_true",
                    help="also write a contact sheet per run to <root>/.checks/<id>.jpg")
    ck.add_argument("--all", action="store_true", help="list cells without findings too")
    tb = sub.add_parser("table", help="Markdown table of every cell with its parameters")
    tb.add_argument("--write", default="", help="also write it to this file")
    rec = sub.add_parser("record", help="record missing and old cells")
    rec.add_argument("--ids", nargs="*", help="only these cells")
    rec.add_argument("--states", nargs="*", default=["missing", "stale"],
                     choices=["missing", "stale", "ok"])
    rec.add_argument("--force", action="store_true", help="record the --ids cells whatever their state")
    rec.add_argument("--dry-run", action="store_true")
    rec.add_argument("--wrapper", default="", help="command prefix, e.g. a GPU lock script")
    rec.add_argument("--no-gallery", action="store_true", help="do not regenerate GALLERY.md")
    args = ap.parse_args()
    return {"status": cmd_status, "record": cmd_record, "table": cmd_table,
            "check": cmd_check}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
