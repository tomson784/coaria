"""One YouTube video of the demo gallery: the entries of configs/demos/gallery.toml cut and joined.

    python scripts/make_youtube_reel.py --dry-run             # plan, chapters; nothing rendered
    python scripts/make_youtube_reel.py                       # outputs/youtube/reel.mp4 + texts
    python scripts/make_youtube_reel.py --ids cad_wl_pool_fast_ego cad_dozer_pool_fast_ego \
        --res 1280x720 --out /tmp/reel/reel.mp4
    python scripts/make_youtube_reel.py --update-toml         # [start] of youtube.toml from
                                                              # outputs/youtube/reel.json

Each entry (gallery order; --ids selects) is cut from the newest run of its cell under the
recordings (the same run as the coverage tables: scripts/demo_manifest.py status) and from the
video the gallery uses (gallery.toml [camera] / camera). The window is reel_start_s /
reel_duration_s of the entry (defaults: the GIF's start_s, [reel].duration_s), moved back when
the video is shorter. A corner of every clip carries the title, the conditions (soil method,
quality, motion model, cameras) and the RTF of that run with the measuring environment, plus a
constant note that the video plays in simulation time (RTF is the computing speed, not the
playback speed). The box sits in the --corner, or where the entry's reel_box says (a corner,
or "above": in a band above the scaled-down video). An opening card and one card per section
come before the clips. No audio.

Writes next to --out: chapters.txt (YouTube chapters: first 0:00, each >= 10 s),
description.md (for the description box, checked against YouTube's 5000 characters) and
reel.json (per entry: start in the reel, cell, run folder, RTF, code commit of the run). An
entry without a run, or without the video, is skipped with a WARNING and listed at the end.

The RTF shown is the one in each run's report.json: publish a reel only from the runs recorded
for the release (the RTF changes with the code). Nothing is uploaded; upload the video by hand,
set url in configs/demos/youtube.toml, then --update-toml and scripts/make_gallery.py.

Fonts: Japanese text needs a CJK font. --font, else $COARIA_REEL_FONT, else the first of
FONT_CANDIDATES that exists (Noto CJK on Linux, the Windows fonts under /mnt/c on WSL). Fonts
are read where they are; never copy them into the repository. Needs PyAV and Pillow.
"""
from __future__ import annotations

import argparse
import json
import os
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import demo_manifest
import demos
import make_gallery as mg

REPO = demo_manifest.REPO
OUT = REPO / "outputs" / "youtube" / "reel.mp4"
DESCRIPTION_MAX = 5000          # characters of a YouTube description
CHAPTER_MIN_S = 10.0            # YouTube: each chapter at least 10 s, at least 3 chapters
NOTE = "シミュレーション時刻で等倍再生（RTF は計算の速さで、再生速度ではない）"
DEFAULT_ENVIRONMENT = "i7-14700F・RTX 4060 Ti（WSL2）"
FONT_CANDIDATES = (
    "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/noto-cjk/NotoSansCJK-Regular.ttc",
    "/usr/share/fonts/truetype/noto/NotoSansCJK-Regular.ttc",
    "/mnt/c/Windows/Fonts/BIZ-UDGothicR.ttc",
    "/mnt/c/Windows/Fonts/meiryo.ttc",
    "/mnt/c/Windows/Fonts/YuGothM.ttc",
    "/mnt/c/Windows/Fonts/msgothic.ttc",
)
BOLD_OF = {"BIZ-UDGothicR.ttc": "BIZ-UDGothicB.ttc", "meiryo.ttc": "meiryob.ttc",
           "YuGothM.ttc": "YuGothB.ttc", "NotoSansCJK-Regular.ttc": "NotoSansCJK-Bold.ttc"}
CORNERS = ("tl", "tr", "bl", "br")
# recordings never put in the reel: removed legacy machines and local/private models (their
# runs may still lie under outputs/). Checked on the run path and the report's text.
FORBIDDEN = re.compile(r"(?<![A-Za-z0-9])(local_|legacy_)", re.IGNORECASE)
NO_LINE_START = set("、。，．,.)）」』】〕〉》！？!?ーァィゥェォッャュョヮヵヶぁぃぅぇぉっゃゅょゎ・：:；;％%")


# ---------------------------------------------------------------- plan


@dataclass
class Item:
    entry: mg.Entry
    section: str
    run: Path
    video: Path
    report: dict
    state: str                      # demo_manifest Status.state: ok / stale
    reasons: list[str]
    commit: str | None
    recorded: str                   # recording date (YYYY-MM-DD) or ""
    video_s: float                  # length of the source video
    src_start: float                # clip window in the source
    length: float
    freeze_s: float = 0.0           # last frame held to keep the chapter >= 10 s
    card: str | None = None         # section card before the clip (first entry of a section)
    card_sub: str = ""              # the section's intro on the card (no markdown)
    note: str = ""                  # e.g. the camera fallback
    chapter_s: float = 0.0          # chapter start in the reel (the link target)
    clip_s: float = 0.0             # clip start in the reel
    lines: list[str] = field(default_factory=list)


def forbidden_run(run: Path, r: dict) -> str | None:
    """Why the run must not be used (a legacy or private model), else None."""
    hit = FORBIDDEN.search(run.as_posix()) or FORBIDDEN.search(
        json.dumps(r, ensure_ascii=False, default=str))
    return f"legacy/private model ({hit.group(1)!r}) in the run" if hit else None


def rtf_of(r: dict) -> float | None:
    v = r.get("rtf")
    return float(v) if isinstance(v, (int, float)) else None


def scene_short(scene: str) -> str:
    return mg._short(demos.SCENE_JA[scene])


def title_line(e: mg.Entry) -> str:
    """題目: the scene and the entry's title (the gallery's), without repeating the scene."""
    s = scene_short(e.cell.scene)
    return e.title if e.title.startswith(s) else f"{s}: {e.title}"


def cameras_text(r: dict) -> str:
    cams = r.get("cameras") if isinstance(r.get("cameras"), list) else []
    res = r.get("camera_res")
    txt = f"カメラ {len(cams)} 台" if cams else "カメラ —"
    if isinstance(res, (list, tuple)) and len(res) == 2:
        txt += f" {int(res[0])}×{int(res[1])}"
    if isinstance(r.get("camera_hz"), (int, float)):
        txt += f" {r['camera_hz']:g} Hz"
    return txt


def condition_line(e: mg.Entry, r: dict, m: dict) -> str:
    """条件: soil method, quality, motion model (default marked), cameras of the run."""
    c = e.cell
    dlabel = mg.motion_text(c, m) + (
        "（既定）" if (c.motion or demo_manifest.scene_motion(c.scene, m))
        == demo_manifest.DEFAULT_MOTION else "")
    return (f"土砂: {mg._short(m['methods'][c.method]['label'])} ／ "
            f"画質: {mg.quality_label(c.quality)} ／ "
            f"{dlabel} ／ {cameras_text(r)}")


def rtf_line(r: dict, environment: str, recorded: str) -> str:
    rtf = rtf_of(r)
    dev = r.get("device")
    parts = [f"計測: {environment or DEFAULT_ENVIRONMENT}"]
    if isinstance(dev, str) and dev:
        parts.append(f"Genesis は {dev.upper()}")
    if recorded:
        parts.append(f"{recorded} 撮影")
    return (f"RTF {rtf:.2f}" if rtf is not None else "RTF —") + "　" + "、".join(parts)


def overlay_lines(e: mg.Entry, r: dict, m: dict, environment: str = "",
                  recorded: str = "") -> list[str]:
    """The four corner lines: title, conditions, RTF with environment, the constant note."""
    return [title_line(e), condition_line(e, r, m), rtf_line(r, environment, recorded), NOTE]


def probe_seconds(video: Path) -> float:
    import av

    with av.open(str(video)) as c:
        s = c.streams.video[0]
        if s.frames and s.average_rate:
            return float(s.frames / s.average_rate)
        if s.duration and s.time_base:
            return float(s.duration * s.time_base)
        return float(c.duration or 0) / 1e6


def window(start: float, dur: float, video_s: float) -> tuple[float, float, float]:
    """(source start, length, frozen tail): the window moved back to fit the video; a video
    shorter than CHAPTER_MIN_S holds its last frame for the rest."""
    length = min(dur, video_s)
    start = min(start, max(0.0, video_s - length))
    return start, length, max(0.0, CHAPTER_MIN_S - length)


def plan(sections: list[mg.Section], root: Path, ids: list[str] | None, reel: dict,
         probe=probe_seconds, status_fn=None) -> tuple[list[Item], list[tuple[str, str]]]:
    """The clips in reel order and the skipped entries [(cell id, why)]."""
    m = demo_manifest.load()
    wanted = [(s, e) for s in sections for e in s.entries if not ids or e.cell.id in ids]
    status_fn = status_fn or demos._status
    st = {s.cell.id: s for s in status_fn(root, [e.cell for _, e in wanted])}
    items, skipped = [], []
    last_section = None
    for s, e in wanted:
        cid = e.cell.id
        sx = st.get(cid)
        if sx is None or sx.run is None:
            skipped.append((cid, f"no run under {root}"))
            print(f"WARNING {cid}: no run under {root}; skipped", file=sys.stderr)
            continue
        why = forbidden_run(sx.run, sx.report or {})
        if why:
            skipped.append((cid, why))
            print(f"WARNING {cid}: {why}: {sx.run}; skipped", file=sys.stderr)
            continue
        video, note = mg.find_camera_video(sx.run, e.camera), ""
        if video is None and e.camera.startswith("telemetry_"):
            base = e.camera.removeprefix("telemetry_")
            video = mg.find_camera_video(sx.run, base)
            note = (f"{e.camera}.mp4 がないので {base} の映像（重ね描きなし）。"
                    f"scripts/make_fleet_telemetry_video.py {sx.run} --view {base}")
            print(f"WARNING {cid}: {note}", file=sys.stderr)
        if video is None:
            skipped.append((cid, f"no *_{e.camera}.mp4 in {sx.run}"))
            print(f"WARNING {cid}: no *_{e.camera}.mp4 in {sx.run}; skipped", file=sys.stderr)
            continue
        video_s = probe(video)
        src_start, length, freeze = window(e.reel["start_s"], e.reel["duration_s"], video_s)
        recorded = f"{sx.when:%Y-%m-%d}" if sx.when else ""
        r = sx.report or {}
        it = Item(e, s.title, sx.run, video, r, sx.state, list(sx.reasons), sx.commit, recorded,
                  video_s, src_start, length, freeze,
                  card=s.title if s.title != last_section else None,
                  card_sub=s.intro.replace("`", ""), note=note)
        it.lines = overlay_lines(e, r, m, reel.get("environment", ""), recorded)
        last_section = s.title
        items.append(it)
    timeline(items, reel)
    return items, skipped


def timeline(items: list[Item], reel: dict) -> float:
    """Set chapter_s / clip_s: the opening card, then per section a card and its clips. The
    first chapter starts at 0 (it holds the opening card), a section's first chapter at its
    card. Returns the total length."""
    t = float(reel["open_s"]) if items else 0.0
    for k, it in enumerate(items):
        it.chapter_s = 0.0 if k == 0 else t
        if it.card:
            t += float(reel["card_s"])
        it.clip_s = t
        t += it.length + it.freeze_s
    return t


def total_s(items: list[Item]) -> float:
    return (items[-1].clip_s + items[-1].length + items[-1].freeze_s) if items else 0.0


# ---------------------------------------------------------------- texts


def fmt_time(t: float, hours: bool = False) -> str:
    """YouTube chapter time: m:ss, or h:mm:ss when the video is an hour or longer."""
    s = int(t)
    h, rest = divmod(s, 3600)
    mm, ss = divmod(rest, 60)
    return f"{h}:{mm:02d}:{ss:02d}" if hours else f"{mm + 60 * h}:{ss:02d}"


def chapter_title(it: Item) -> str:
    rtf = rtf_of(it.report)
    return f"{title_line(it.entry)}（RTF {rtf:.2f}）" if rtf is not None else title_line(it.entry)


def chapters(items: list[Item]) -> list[str]:
    hours = total_s(items) >= 3600
    return [f"{fmt_time(it.chapter_s, hours)} {chapter_title(it)}" for it in items]


def chapter_problems(starts: list[float], total: float) -> list[str]:
    """Why these chapter starts would not be YouTube chapters (empty = fine): the first at 0,
    at least 3, increasing, each >= 10 s (whole seconds as written)."""
    out = []
    if len(starts) < 3:
        out.append(f"{len(starts)} chapters (YouTube needs at least 3)")
    if starts and int(starts[0]) != 0:
        out.append("the first chapter does not start at 0:00")
    ends = list(starts[1:]) + [total]
    for k, (a, b) in enumerate(zip(starts, ends)):
        if int(b) - int(a) < CHAPTER_MIN_S:
            out.append(f"chapter {k + 1} at {fmt_time(a)} is {int(b) - int(a)} s (< 10 s)")
    return out


def description(items: list[Item], skipped: list[tuple[str, str]], reel: dict,
                m: dict | None = None) -> str:
    m = m or demo_manifest.load()
    dates = sorted({it.recorded for it in items if it.recorded})
    vers = sorted({str((it.report.get("versions") or {}).get("genesis-world"))
                   for it in items if (it.report.get("versions") or {}).get("genesis-world")})
    repo = str(reel.get("repository") or "").rstrip("/")
    methods = sorted({it.entry.cell.method for it in items}, key=list(m["methods"]).index)
    quals = sorted({it.entry.cell.quality for it in items}, key=list(m["qualities"]).index)
    out = [
        (f"COARIA（建設機械の自動化のための研究用の土台。高速な建機シミュレーターを含む）の"
         f"デモから、代表 {len(items)} 本をつないだ動画です。"),
        "",
        ("- 動画はシミュレーション時刻で等倍再生しています。RTF は計算の速さ（シミュレーション"
         "時間 ÷ 実時間）で、動画の再生速度ではありません。"),
        "- 建機のモデルは、デモのために作った架空の機械です。パラメータはおおよその値です。",
        "- デモは物理の挙動と描画を確かめる紹介用で、デモの上位の制御は参照実装ではありません。",
        ("- 各場面の隅に、題目・条件・その撮影の RTF を載せています。Genesis を CPU で動かした"
         "撮影と GPU で動かした撮影があり、記録のある場面はその隅に書いています。"),
        "",
        "チャプター",
        *chapters(items),
        "",
        "条件の見方",
        "- 土砂: " + " ／ ".join(mg._short(m["methods"][k]["label"]) for k in methods),
        "- 画質: " + " ／ ".join(map(mg.quality_label, quals))
        + "（描画の設定 --renderer / --quality）",
        "- 運動モデル: " + " ／ ".join(m["motion"][k]["label"] for k in m["motion"]),
        "- カメラ: 撮影したカメラの台数と解像度（動画はそのうち 1 台）",
        "",
        "計測環境",
        f"- {reel.get('environment') or DEFAULT_ENVIRONMENT}"
        + (f"、genesis-world {', '.join(vers)}" if vers else ""),
        "- 撮影: " + (f"{dates[0]}〜{dates[-1]}" if len(dates) > 1 else (dates[0] if dates else "—")),
    ]
    if repo:  # the commit ids of the runs stay in reel.json only (not published)
        out += ["",
                "リンク",
                f"- リポジトリ: {repo}",
                f"- 動画集（GIF と条件）: {repo}/blob/main/docs/gallery.ja.md",
                f"- 全条件の一覧: {repo}/blob/main/docs/demo_videos.ja.md"]
    return "\n".join(out) + "\n"


def reel_json(items: list[Item], skipped: list[tuple[str, str]], args: dict) -> dict:
    return {
        "total_s": round(total_s(items), 3),
        "args": args,
        "entries": [{
            "id": it.entry.cell.id, "title": title_line(it.entry), "section": it.section,
            "chapter_s": round(it.chapter_s, 3), "clip_s": round(it.clip_s, 3),
            "start_s": int(it.chapter_s),
            "source": {"video": it.video.as_posix(), "start_s": round(it.src_start, 3),
                       "length_s": round(it.length, 3), "freeze_s": round(it.freeze_s, 3),
                       "video_s": round(it.video_s, 3)},
            "run": it.run.as_posix(), "rtf": rtf_of(it.report), "commit": it.commit,
            "recorded": it.recorded, "state": it.state, "reasons": it.reasons,
            "overlay": it.lines, "note": it.note,
        } for it in items],
        "skipped": [{"id": c, "why": w} for c, w in skipped],
    }


# ---------------------------------------------------------------- rendering


def find_font(explicit: str | None = None) -> str | None:
    for p in (explicit, os.environ.get("COARIA_REEL_FONT"), *FONT_CANDIDATES):
        if p and Path(p).is_file():
            return p
    return None


def _font(path: str | None, size: int, bold: bool = False):
    from PIL import ImageFont

    if path is None:
        return ImageFont.load_default(size)
    if bold:
        b = Path(path).with_name(BOLD_OF.get(Path(path).name, Path(path).name))
        if b.is_file():
            path = str(b)
    return ImageFont.truetype(path, size)


def _wrap(draw, text: str, font, width: int) -> list[str]:
    """Split `text` into lines no wider than `width` px: between Japanese characters (no
    spaces) but not inside an ASCII word such as cad_backhoe20 (unless the word alone is too
    wide), and no closing mark or small kana at a line start (kinsoku)."""
    tokens = []
    for tok in re.findall(r"[A-Za-z0-9_.+\-/=]+|.", text):
        if draw.textlength(tok, font=font) > width:
            tokens += list(tok)                   # a word wider than the line: split it
        else:
            tokens.append(tok)
    lines, cur = [], []
    for tok in tokens:
        if cur and draw.textlength("".join(cur) + tok, font=font) > width:
            if tok[0] in NO_LINE_START:
                # carry the previous token down (and the marks before it, e.g. "）。"); when
                # nothing can be carried, the mark hangs past the width (burasage)
                k = len(cur) - 1
                while k >= 1 and cur[k][0] in NO_LINE_START:
                    k -= 1
                if k >= 1:
                    lines.append("".join(cur[:k]).rstrip())
                    cur = cur[k:] + [tok]
                else:
                    cur.append(tok)
            else:
                lines.append("".join(cur).rstrip())
                cur = [] if tok == " " else [tok]
        else:
            cur.append(tok)
    return lines + (["".join(cur)] if cur else [])


def _wrap_balanced(draw, text: str, font, width: int) -> list[str]:
    """_wrap with the lines made about equally long (no one-word last line on a card)."""
    lines = _wrap(draw, text, font, width)
    if len(lines) < 2:
        return lines
    lo = int(draw.textlength(text, font=font) / len(lines))
    for w in range(lo, width + 1, 8):
        out = _wrap(draw, text, font, w)
        if len(out) <= len(lines):
            return out
    return lines


def overlay_box(lines: list[str], res: tuple[int, int], font: str | None,
                maxw: int | None = None):
    """An RGBA image of the corner box: title (bold, larger), conditions, RTF, note; wrapped
    at maxw px (default 62 % of the width)."""
    from PIL import Image, ImageDraw

    W, H = res
    k = H / 1080
    sizes = [round(34 * k), round(24 * k), round(24 * k), round(22 * k)]
    colors = [(255, 255, 255, 255), (225, 235, 245, 255), (255, 214, 120, 255),
              (200, 200, 200, 255)]
    fonts = [_font(font, sizes[0], bold=True)] + [_font(font, s) for s in sizes[1:]]
    pad, gap, maxw = round(16 * k), round(6 * k), maxw or int(W * 0.62)
    probe = ImageDraw.Draw(Image.new("RGBA", (1, 1)))
    rows = []
    for text, f, col in zip(lines, fonts, colors):
        for ln in _wrap(probe, text, f, maxw - 2 * pad):
            box = probe.textbbox((0, 0), ln, font=f)
            rows.append((ln, f, col, box[2], f.size))
    w = max(r[3] for r in rows) + 2 * pad
    h = sum(round(r[4] * 1.25) for r in rows) + gap * (len(rows) - 1) + 2 * pad
    img = Image.new("RGBA", (int(w), int(h)), (0, 0, 0, 150))
    d = ImageDraw.Draw(img)
    y = pad
    for ln, f, col, _, size in rows:
        d.text((pad, y), ln, font=f, fill=col)
        y += round(size * 1.25) + gap
    return img


def card_image(title: str, sub: list[str], res: tuple[int, int], font: str | None):
    """A title card: dark background, a large centred title and wrapped lines under it."""
    from PIL import Image, ImageDraw

    W, H = res
    k = H / 1080
    img = Image.new("RGB", res, (18, 22, 28))
    d = ImageDraw.Draw(img)
    ft, fs = _font(font, round(56 * k), bold=True), _font(font, round(28 * k))
    rows = [(ln, ft, (255, 255, 255)) for ln in _wrap_balanced(d, title, ft, int(W * 0.85))]
    for s in sub:
        rows += [(ln, fs, (205, 215, 225)) for ln in _wrap_balanced(d, s, fs, int(W * 0.8))]
    hs = [round(f.size * 1.5) for _, f, _ in rows]
    y = (H - sum(hs)) // 2
    for (ln, f, col), h in zip(rows, hs):
        d.text(((W - d.textlength(ln, font=f)) / 2, y), ln, font=f, fill=col)
        y += h
    return img


def margin(res: tuple[int, int]) -> int:
    return round(24 * res[1] / 1080)


def corner_xy(corner: str, box_wh: tuple[int, int], res: tuple[int, int]) -> tuple[int, int]:
    W, H = res
    m = margin(res)
    x = m if corner[1] == "l" else W - box_wh[0] - m
    y = m if corner[0] == "t" else H - box_wh[1] - m
    return x, y


def fit(src_wh: tuple[int, int], res: tuple[int, int]) -> tuple[int, int, int, int]:
    """(w, h, x, y) of the source scaled into res keeping its aspect (letter/pillarbox); even
    sizes for yuv420p."""
    W, H = res
    s = min(W / src_wh[0], H / src_wh[1])
    w, h = max(2, int(src_wh[0] * s) // 2 * 2), max(2, int(src_wh[1] * s) // 2 * 2)
    return w, h, (W - w) // 2, (H - h) // 2


def layout(placement: str, src_wh: tuple[int, int], box_wh: tuple[int, int],
           res: tuple[int, int]) -> tuple[tuple[int, int, int, int], tuple[int, int]]:
    """((w, h, x, y) of the source, (x, y) of the box). A corner (tl/tr/bl/br) puts the box
    over the fitted source; "above" fits the source below a band that holds the box, so the
    box covers nothing of it (the box aligned with the source's left edge)."""
    if placement != "above":
        return fit(src_wh, res), corner_xy(placement, box_wh, res)
    W, H = res
    m = margin(res)
    band = box_wh[1] + 2 * m
    w, h, x, y = fit(src_wh, (W, H - band))
    bx = x if x + box_wh[0] <= W - m else m
    return (w, h, x, band + y), (max(m, bx), m)


def frames_between(a: float, b: float, fps: float) -> int:
    """Frames of the segment [a, b) of the reel: counted on the reel's frame grid, so the
    rendered boundaries stay within one frame of the timeline (no drift over the entries)."""
    return round(b * fps) - round(a * fps)


def clip_frames(it: Item, res: tuple[int, int], fps: float, box, corner: str,
                n: int | None = None):
    """PIL frames of a clip at `fps`: the source resampled by time (each output frame shows
    the newest source frame at or before its time), letterboxed, the box pasted, the last
    frame held for freeze_s. `corner`: tl/tr/bl/br or "above" (see layout)."""
    import av
    from PIL import Image

    if n is None:
        n = round((it.length + it.freeze_s) * fps)
    n_clip = min(n, round(it.length * fps))
    with av.open(str(it.video)) as c:
        s = c.streams.video[0]
        s.thread_type = "AUTO"
        rate = float(s.average_rate or 20)
        (w, h, x, y), (bx, by) = layout(corner, (s.width, s.height), box.size, res)
        canvas = Image.new("RGB", res, (0, 0, 0))
        cur = None
        frames = c.decode(s)
        pending = None
        k_src = 0
        for k in range(n):
            t = it.src_start + min(k, max(0, n_clip - 1)) / fps
            while True:
                if pending is None:
                    pending = next(frames, None)
                    if pending is None:
                        break
                ft = pending.time if pending.time is not None else k_src / rate
                if ft <= t + 1e-6 or cur is None:
                    cur, pending = pending, None
                    k_src += 1
                    if ft > t + 1e-6:
                        break
                else:
                    break
            if cur is None:
                raise ValueError(f"{it.video}: no frames")
            im = canvas.copy()
            im.paste(cur.to_image(width=w, height=h), (x, y))
            im.paste(box, (bx, by), box)
            yield im


def box_place(it: Item, corner: str) -> str:
    """The entry's reel_box (gallery.toml), else the --corner of the run."""
    return (it.entry.reel or {}).get("box") or corner


def open_encoder(out: Path, res: tuple[int, int], fps: float, encoder: str = "libx264",
                 crf: int = 18):
    """An H.264 writer at `out`: (container, put, close). put(frame) encodes one frame (a PIL
    image or an RGB uint8 array of res); close() flushes, closes and returns the number of
    frames written."""
    from fractions import Fraction

    import av

    out.parent.mkdir(parents=True, exist_ok=True)
    rate = Fraction(fps).limit_denominator(1001)
    c = av.open(str(out), "w")
    st = c.add_stream(encoder, rate=rate)
    st.width, st.height, st.pix_fmt = res[0], res[1], "yuv420p"
    if encoder == "libx264":
        st.options = {"crf": str(crf), "preset": "medium"}
    elif encoder == "h264_nvenc":
        st.options = {"preset": "p5", "rc": "vbr", "cq": str(crf + 1), "b": "0"}
    st.codec_context.time_base = 1 / rate
    n = 0

    def put(im):
        nonlocal n
        f = (av.VideoFrame.from_ndarray(im, format="rgb24") if hasattr(im, "shape")
             else av.VideoFrame.from_image(im))
        f.pts = n
        f.time_base = 1 / rate
        for p in st.encode(f):
            c.mux(p)
        n += 1

    def close() -> int:
        for p in st.encode(None):
            c.mux(p)
        c.close()
        return n

    return c, put, close


def render(items: list[Item], out: Path, res: tuple[int, int], fps: float, encoder: str,
           font: str | None, corner: str = "tl", reel: dict | None = None,
           crf: int = 18) -> int:
    """Encode the reel; returns the number of frames."""
    reel = reel or mg.REEL_DEFAULTS
    c, put, close = open_encoder(out, res, fps, encoder, crf)
    try:
        def card(im, a, b):
            for _ in range(frames_between(a, b, fps)):
                put(im)

        env = reel.get("environment") or DEFAULT_ENVIRONMENT
        if items:
            card(card_image("COARIA デモ集", [
                f"建機シミュレーションの代表 {len(items)} 本（紹介用、架空の機械モデル）",
                "動画はシミュレーション時刻で等倍再生。隅の RTF は計算の速さで、再生速度ではない",
                f"計測: {env}"], res, font), 0.0, float(reel["open_s"]))
        for it in items:
            if it.card:
                card(card_image(it.card, [it.card_sub] if it.card_sub else [], res, font),
                     it.clip_s - float(reel["card_s"]), it.clip_s)
            place = box_place(it, corner)
            box = overlay_box(it.lines, res, font,
                              res[0] - 2 * margin(res) if place == "above" else None)
            end = it.clip_s + it.length + it.freeze_s
            for im in clip_frames(it, res, fps, box, place,
                                  frames_between(it.clip_s, end, fps)):
                put(im)
            print(f"  {fmt_time(it.clip_s)} {it.entry.cell.id}: {it.length:.1f} s"
                  + (f" + {it.freeze_s:.1f} s held" if it.freeze_s else ""), flush=True)
    except BaseException:
        c.close()
        raise
    return close()


# ---------------------------------------------------------------- youtube.toml


def update_toml(reel_path: Path, sections: list[mg.Section], path: Path = mg.YOUTUBE) -> str:
    """Write [start] of youtube.toml from reel.json (url and title kept); returns the text."""
    ids = {e.cell.id for s in sections for e in s.entries}
    y = mg.load_youtube(ids, path) if path.exists() else {"url": "", "title": "", "start": {}}
    data = json.loads(reel_path.read_text(encoding="utf-8"))
    start = {e["id"]: int(e["start_s"]) for e in data["entries"] if e["id"] in ids}
    if y["url"] and y["start"] and y["start"] != start:
        print("WARNING: url is set and the start times changed; make sure the uploaded video "
              f"is the render of {reel_path}", file=sys.stderr)
    text = mg.dump_youtube({**y, "start": start}, sections)
    path.write_text(text, encoding="utf-8")
    return text


# ---------------------------------------------------------------- main


def _res(s: str) -> tuple[int, int]:
    w, h = (int(v) for v in s.lower().split("x"))
    if w % 2 or h % 2 or w < 320 or h < 180:
        raise argparse.ArgumentTypeError("WxH, even, at least 320x180")
    return w, h


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--ids", nargs="+", help="only these gallery entries (gallery order kept)")
    ap.add_argument("--root", default=None,
                    help="recordings (default: root of configs/demos/manifest.toml)")
    ap.add_argument("--out", default=str(OUT), help="the mp4; texts are written next to it")
    ap.add_argument("--res", type=_res, default=(1920, 1080), help="WxH (default 1920x1080)")
    ap.add_argument("--fps", type=float, default=20.0, help="output fps (default 20 = cameras)")
    ap.add_argument("--encoder", default="libx264", choices=("libx264", "h264_nvenc"))
    ap.add_argument("--crf", type=int, default=18, help="quality (libx264 crf, nvenc cq-1)")
    ap.add_argument("--font", default=None, help="a CJK font file (.ttf/.ttc/.otf)")
    ap.add_argument("--corner", default="tl", choices=CORNERS, help="corner of the box")
    ap.add_argument("--dry-run", action="store_true", help="print the plan and the chapters")
    ap.add_argument("--texts-only", action="store_true",
                    help="write chapters.txt, description.md and reel.json, do not encode")
    ap.add_argument("--repository", default=None,
                    help="repository URL for the links (default [reel].repository)")
    ap.add_argument("--update-toml", action="store_true",
                    help="write [start] of configs/demos/youtube.toml from reel.json and exit")
    args = ap.parse_args(argv)
    out = Path(args.out).resolve()
    try:
        sections = mg.load_gallery()
        reel = mg.load_reel()
        if args.repository is not None:
            reel = {**reel, "repository": args.repository}
        all_ids = [e.cell.id for s in sections for e in s.entries]
        unknown = set(args.ids or ()) - set(all_ids)
        if unknown:
            raise mg.ConfigError(f"--ids: not entries of gallery.toml: {sorted(unknown)}")
        if args.update_toml:
            rj = out.with_name("reel.json")
            if not rj.exists():
                raise mg.ConfigError(f"{rj} does not exist; render the reel first")
            update_toml(rj, sections)
            print(f"wrote {mg.YOUTUBE.relative_to(REPO)}; now run scripts/make_gallery.py")
            return 0
    except mg.ConfigError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    root = Path(args.root) if args.root else REPO / demo_manifest.load().get(
        "root", "outputs/videos/demos")
    root = root if root.is_absolute() else REPO / root
    items, skipped = plan(sections, root, args.ids, reel)
    total = total_s(items)
    chap = chapters(items)
    desc = description(items, skipped, reel)
    problems = chapter_problems([it.chapter_s for it in items], total)
    print(f"{len(items)} clips, {fmt_time(total, total >= 3600)} ({total:.1f} s) at "
          f"{args.res[0]}x{args.res[1]} {args.fps:g} fps, {args.encoder}")
    for it in items:
        flag = "" if it.state == "ok" else f"  [古い: {', '.join(it.reasons)}]"
        print(f"  {fmt_time(it.chapter_s)} {it.entry.cell.id}: {it.video.relative_to(root)} "
              f"{it.src_start:.1f}+{it.length:.1f} s of {it.video_s:.1f} s, RTF "
              f"{rtf_of(it.report) or float('nan'):.2f}, {it.commit or '?'}{flag}"
              + (f", box {it.entry.reel['box']}" if (it.entry.reel or {}).get("box") else ""))
    print("\nchapters:\n" + "\n".join(chap))
    for p in problems:
        print(f"WARNING chapters: {p}", file=sys.stderr)
    if len(desc) > DESCRIPTION_MAX:
        print(f"WARNING description.md is {len(desc)} characters (> {DESCRIPTION_MAX})",
              file=sys.stderr)
    else:
        print(f"description: {len(desc)} characters (<= {DESCRIPTION_MAX})")
    if skipped:
        print(f"\nskipped {len(skipped)} of {len(items) + len(skipped)}:", file=sys.stderr)
        for cid, why in skipped:
            print(f"  {cid}: {why}", file=sys.stderr)
    if not str(reel.get("repository") or "").strip():
        print("WARNING [reel].repository is empty: description.md has no links", file=sys.stderr)
    if args.dry_run or not items:
        return 0 if items or args.dry_run else 1
    n = None
    if not args.texts_only:
        font = find_font(args.font)
        if font is None:
            print("error: no CJK font found; give --font (e.g. /mnt/c/Windows/Fonts/meiryo.ttc)",
                  file=sys.stderr)
            return 1
        print(f"font: {font}")
        n = render(items, out, args.res, args.fps, args.encoder, font, args.corner, reel, args.crf)
    out.with_name("chapters.txt").write_text("\n".join(chap) + "\n", encoding="utf-8")
    out.with_name("description.md").write_text(desc, encoding="utf-8")
    meta = {k: (list(v) if isinstance(v, tuple) else v) for k, v in vars(args).items()}
    meta["root"] = root.as_posix()
    out.with_name("reel.json").write_text(
        json.dumps(reel_json(items, skipped, meta), ensure_ascii=False, indent=1),
        encoding="utf-8")
    if n is None:
        print(f"wrote {out.with_name('description.md')}, chapters.txt, reel.json (video kept)")
    else:
        print(f"wrote {out} ({n} frames, {out.stat().st_size / 1e6:.1f} MB), chapters.txt, "
              "description.md, reel.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
