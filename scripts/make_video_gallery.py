"""Gallery page of the captured simulation videos: outputs/videos/GALLERY.md.

  .venv/bin/python scripts/make_video_gallery.py [--root outputs/videos] [--width 360] [--columns 2]

One section per top folder (current/, then the others such as cad_models/, then
legacy/<stage>/): a short summary from its
report.json (scenario, quality, RTF, loads) and every mp4 as an embedded <video> player with a
poster image and a link, in a table of `--columns` players per row. Benchmark runs (many short clips) are folded into <details>.
Open the page in a Markdown preview that plays local HTML5 video (e.g. the VS Code preview).
Re-run after adding videos; poster images are cached in <root>/.thumbs/.
"""
import argparse
import json
import sys
from pathlib import Path

import imageio.v3 as iio
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
import demo_manifest
import demos
import video_coverage
import video_milestones

ap = argparse.ArgumentParser()
ap.add_argument("--root", default="outputs/videos")
ap.add_argument("--width", type=int, default=360, help="player width in the page, px")
ap.add_argument("--columns", type=int, default=2, help="videos per row")
ap.add_argument("--animate", default="current", choices=["current", "all", "none"],
                help="animated GIF previews for these videos (others: a still poster)")
ap.add_argument("--video", action="store_true",
                help="embed <video> players instead of previews (viewers that play H.264 mp4)")
ap.add_argument("--all", action="store_true",
                help="also the runs of models and methods no longer used for demos (only the CAD "
                     "models of configs/demos/manifest.toml, without PBD, by default)")
args = ap.parse_args()
root = Path(args.root)
thumbs = root / ".thumbs"
thumbs.mkdir(parents=True, exist_ok=True)

STAGE_NOTES = {}
readme = root / "README.md"
if readme.exists():  # descriptions from the index table: | `dir` | text | ... |
    for line in readme.read_text().splitlines():
        if line.startswith("| `"):
            cells = [c.strip() for c in line.strip("|").split("|")]
            STAGE_NOTES[cells[0].strip("`")] = cells[1]


def poster(mp4: Path) -> Path | None:
    out = thumbs / (str(mp4.relative_to(root)).replace("/", "__") + ".jpg")
    if out.exists() and out.stat().st_mtime >= mp4.stat().st_mtime:
        return out
    try:
        frame = None
        for k, f in enumerate(iio.imiter(mp4)):
            frame = f
            if k >= 20:  # about 1 s in: past the first, often empty, frame
                break
        if frame is None:
            return None
        im = Image.fromarray(np.asarray(frame))
        im.thumbnail((640, 640))
        im.convert("RGB").save(out, quality=80)
        return out
    except Exception:  # noqa: BLE001 - a broken clip only loses its poster
        return None


def gif_preview(mp4: Path, width: int = 320, fps: float = 2.0, max_frames: int = 40,
                speed: float = 4.0) -> Path | None:
    """Small animated GIF of the whole clip: a frame every 1/fps s of video (fewer for long
    clips, at most `max_frames`), played `speed` times faster. Cached in .thumbs/."""
    out = thumbs / (str(mp4.relative_to(root)).replace("/", "__") + ".gif")
    if out.exists() and out.stat().st_mtime >= mp4.stat().st_mtime:
        return out
    try:
        meta = iio.immeta(mp4)
        src_fps = float(meta.get("fps", 20.0))
        n_src = float(meta.get("duration", 0.0)) * src_fps
        # at most `max_frames`, spread over the whole clip
        step = max(1, round(src_fps / fps), int(np.ceil(n_src / max_frames)))
        frames = []
        for k, f in enumerate(iio.imiter(mp4)):
            if k % step:
                continue
            im = Image.fromarray(np.asarray(f))
            frames.append(im.resize((width, round(im.height * width / im.width)), Image.BILINEAR))
            if len(frames) >= max_frames:
                break
        if not frames:
            return None
        pal = frames[len(frames) // 2].quantize(colors=96, method=Image.Quantize.MEDIANCUT)
        q = [f.quantize(palette=pal, dither=Image.Dither.NONE) for f in frames]
        q[0].save(out, save_all=True, append_images=q[1:], loop=0, optimize=True,
                  duration=round(1000 * step / src_fps / speed))
        return out
    except Exception:  # noqa: BLE001 - a broken clip falls back to the still poster
        return None


def summary(run: Path) -> str:
    rep = run / "report.json"
    if not rep.exists():
        return ""
    try:
        r = json.loads(rep.read_text())
    except (OSError, ValueError):
        return ""
    parts = []
    r = {**r, "motion": demo_manifest.report_value(r, "motion", "dynamics")}  # old key `dynamics`
    if isinstance(r["motion"], str):
        r["motion"] = demo_manifest.LEGACY_MOTION.get(r["motion"], r["motion"])
    # the machine under one label in every scene: "machine", or "model" in old reports
    # (run_dig / run_truck_loading write both with the same value: shown once)
    machine = next((r[k] for k in ("machine", "model") if r.get(k) not in (None, "")), None)
    if machine is not None:
        parts.append(f"機械 `{machine}`")
    for k, label in (("motion", "運動モデル"), ("material", "材料"), ("quality", "品質"),
                     ("render", "描画")):
        if r.get(k) not in (None, ""):
            parts.append(f"{label} `{r[k]}`")
    if r.get("cameras"):
        parts.append("カメラ " + ", ".join(f"`{c}`" for c in r["cameras"]))
    if isinstance(r.get("rtf"), (int, float)):
        parts.append(f"RTF {r['rtf']:.2f}")
    for k, label in (("max_payload_kg", "最大積載"), ("max_load_kg", "最大積載"),
                     ("truck_load_kg", "荷台")):
        if isinstance(r.get(k), (int, float)):
            parts.append(f"{label} {r[k] / 1000:.2f} t")
    for k in ("truck_a", "truck_b"):
        if isinstance(r.get(k), dict) and "load_kg" in r[k]:
            parts.append(f"{k} {r[k]['load_kg'] / 1000:.2f} t")
    return " / ".join(parts)


def rel(p: Path) -> str:
    return p.relative_to(root).as_posix()


def run_block(run: Path, mp4s: list[Path], level: int) -> list[str]:
    name = rel(run)
    out = [f"{'#' * level} `{name}`", "", video_milestones.describe(run), ""]
    note = STAGE_NOTES.get(name)
    if note:
        out += [note, ""]
    s = summary(run)
    if s:
        out += [s, ""]
    # grid first, then the single views
    mp4s = sorted(mp4s, key=lambda p: (0 if "grid" in p.stem else 1, p.name))
    cells = []
    animate = args.animate == "all" or (args.animate == "current"
                                        and not name.startswith("legacy"))
    for m in mp4s:
        size = m.stat().st_size / 1e6
        head = f'<b>{m.stem}</b> ({size:.1f} MB) <a href="{rel(m)}">▶ 再生</a><br>'
        if args.video:
            pst = poster(m)
            pattr = f' poster="{rel(pst)}"' if pst else ""
            body = (f'<video src="{rel(m)}"{pattr} width="{args.width}" controls muted '
                    'preload="none"></video>')
        else:
            img = (gif_preview(m) if animate else None) or poster(m)
            body = (f'<a href="{rel(m)}"><img src="{rel(img)}" width="{args.width}"></a>'
                    if img else "(プレビューなし)")
        cells.append(f"<td>{head}{body}</td>")
    out.append("<table>")
    for i in range(0, len(cells), args.columns):
        out.append("<tr>" + "".join(cells[i:i + args.columns]) + "</tr>")
    out += ["</table>", ""]
    return out


DEMO_MACHINES = {m for m, _ in demo_manifest.machines()}
DEMO_METHODS = {m for m, _ in demo_manifest.methods()}


def shown(run: Path) -> bool:
    """A run of a demo machine (CAD models) and a demo soil method (no PBD), unless --all."""
    if args.all:
        return True
    try:
        r = json.loads((run / "report.json").read_text())
    except (OSError, ValueError):
        return False
    machine, method, _, _ = video_coverage.classify(r)
    return machine in DEMO_MACHINES and method in DEMO_METHODS


runs: dict[Path, list[Path]] = {}
hidden = 0
for m in sorted(root.rglob("*.mp4")):
    if ".thumbs" in m.parts:
        continue
    if m.parent not in runs and not shown(m.parent):
        hidden += 1
        continue
    runs.setdefault(m.parent, []).append(m)

lines = ["# 動画ギャラリー", "",
         ("シミュレーションからキャプチャした動画の一覧。`scripts/make_video_gallery.py` で作り直す"
         "（動画を足したら再実行）。"),
         ("Markdown プレビューで開く。プレビューは全体を早送りしたアニメーションで、画像か「▶ 再生」"
          "で動画そのものを開く。"), "",
         ("- 表示するのは assets/models の CAD モデル（cad_wl、cad_backhoe、cad_backhoe20、cad_dozer、"
          "cad_truck、複数台の `--models cad`）の動画だけ。PBD（液体）は表示しない（"
          "configs/demos/manifest.toml）。"
          + (f"以前のモデルなどの {hidden} 本は、`--all` で作り直すと表示する。" if hidden else "")),
         "- 撮る動画の一覧と条件: [DEMOS.md](DEMOS.md)（`scripts/demos.py table`）。", ""]
(root / "DEMOS.md").write_text("\n".join(["# デモ動画の一覧（configs/demos/manifest.toml）", "",
                                          *demos.table_markdown(root), ""]))
lines += ["## 実装の段階", "",
          ("各動画の見出しの下に、撮影の日時、そのときのコード（コミット）、どの段階まで入っていたか、"
           "あとから入った（その動画には反映されていない）変更を書いている。"),
          ("コミットは、2026-12-09 以降の実行は report.json に記録したもの（「記録」）、それより前は"
           "撮影時刻（report.json の書き込み時刻）の main から推定したもの（「推定」）。ブランチで"
           "撮った実行は、推定では分からないので個別に書いている（`scripts/video_milestones.py`）。"),
          "", *video_milestones.milestone_table(), ""]
lines += ["## 建機 × 土砂の手法 × 描画の品質（ego カメラ付き）", "",
          ("CAD モデルの全組み合わせ。どの動画もego カメラ（ego、VLA の入力を想定）と場面のカメラで"
           "撮る（configs/demos/manifest.toml、`scripts/demos.py`）。✅ 撮影済み、🟡 古い、"
           "❌ 未撮影。日付はその動画の撮影日で、リンクはこのページのその実行へ。"), "",
          *demos.matrix_markdown(root), ""]
lines += ["## 建機 × 土砂の手法 × 材料（fast、ego カメラ付き）", "",
          ("材料ごとの見え方。土砂（粘着あり・なし）、砕石、粗い岩。粘着は剛体粒プールの粒だけの"
           "設定で、T0・MPM にはない。場面の既定の材料（掘削は土砂、現場・複数台・積込みは砕石）"
           "の列は上の表の fast と同じ動画。"), "",
          *demos.material_markdown(root), ""]
lines += ["## そのほかの条件（既定の手法、fast、ego カメラ付き）", "",
          ("背景のフィールド（採石場 `pit` が既定、河川跡 `river`）、カメラ画像の後処理の"
           "ばらつき（VLA のデータの多様性）、複数台の計測値の重ね描き。"), "",
          *demos.variants_markdown(root), "",
          "## ダンプへの積込み（fast、ego カメラ付き）", "",
          ("cad_wl が cad_truck の荷台に 2 杯積む（`run_truck_loading.py`）。場面の既定の材料は"
           "砕石。"), "",
          *demos.truck_loading_markdown(root), "",
          "## 機械の運動モデル：動力学的と運動学的（fast、ego カメラ付き）", "",
          ("どの機械にも動力学的（`--motion dynamic`、Genesis の剛体、地形の反力を機械に返す）と"
           "運動学的（`--motion kinematic`、同じ指令から姿勢を直接決める、反力は計算するが返さない）"
           "の型を用意する。場面の既定（掘削・ダンプ積込みは動力学的、現場機械・複数台は運動学的）"
           "でない方は fast・ego カメラ付きで、T0・既定の手法・MPM の手法を撮る。既定の列は上の表と"
           "同じ動画。"), "",
          *demos.motion_markdown(root), "",
          "## T0 の格子の大きさ：0.1・0.2・0.3 m × 動力学的・運動学的（T0 だけ、fast、ego カメラ付き）", "",
          ("同じ場面を T0 の高さ場の格子 0.1・0.2・0.3 m で撮った比較（`--cell`、"
           "`--grains 0`）。動力学的と運動学的の両方。格子が粗いほど掘る・崩す・描く格子が減って速く"
           "なるが、掘り跡と地形の見た目は粗くなる。場面の既定は 0.1 m（複数台は 0.2 m）。"
           "RTF はその実行の値（各 1 回、カメラ込み）。（既定）はその場面の既定の運動モデル。"), "",
          *demos.cell_markdown(root), ""]
lines += ["## 自動検査（こぼれ・すり抜け・台帳）", "",
          ("各セルのいちばん新しい実行の report.json を `scripts/demo_checks.py` で調べた結果。"
           "表の ❗ は NG（台帳の誤差、粒子の NaN、地面や道具をすり抜けて落ちた粒、荷台に入った"
           "バケット）、⚠ は注意（荷台の壁を越えたこぼれが多い、荷台の横へのこぼれ、地形の外へ"
           "出た量、止まらない粒、壁より高い積荷）。目安の値は configs/demos/manifest.toml の "
           "[checks]。バケットの裏に積荷が描かれる貫通は数値に出ないので、`demos.py check "
           "--sheets` のフレームの一覧（`.checks/`）で目で見る。"), "",
          *demos.findings_markdown(root), ""]
lines += video_coverage.markdown(root)
lines += ["", "## 目次", ""]
groups: dict[str, list[Path]] = {}
for run in runs:
    parts = run.relative_to(root).parts
    key = "/".join(parts[:2]) if parts[0] == "legacy" else parts[0]
    groups.setdefault(key, []).append(run)
order = sorted(groups, key=lambda g: (0 if g == "current" else 2 if g.startswith("legacy")
                                       else 1, g))
for g in order:
    n = sum(len(runs[r]) for r in groups[g])
    anchor = g.replace("/", "").lower()  # Markdown heading anchor
    lines.append(f"- [{g}](#{anchor})（{len(groups[g])}件、動画{n}本）")
lines.append("")
for g in order:
    lines += [f"## {g}", ""]
    note = STAGE_NOTES.get(g)
    if note:
        lines += [note, ""]
    bench = [r for r in groups[g] if any(p.startswith("bench") for p in r.relative_to(root).parts)]
    for run in sorted(set(groups[g]) - set(bench)):
        lines += run_block(run, runs[run], 3)
    if bench:
        lines += [f"<details><summary>ベンチマークの動画（{len(bench)}件。クリックで開く）</summary>",
                  ""]
        for run in sorted(bench):
            lines += run_block(run, runs[run], 4)
        lines += ["</details>", ""]
(root / "GALLERY.md").write_text("\n".join(lines))
print(f"{root / 'GALLERY.md'}: {len(runs)} runs, {sum(len(v) for v in runs.values())} videos")
