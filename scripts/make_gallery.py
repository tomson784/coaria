"""The demo gallery pages docs/gallery.md (English) and docs/gallery.ja.md (Japanese):
representative demos with a GIF and a YouTube link.

    python scripts/make_gallery.py            # write both pages
    python scripts/make_gallery.py --check    # fail when a page is out of date or a config
                                              # is wrong (unknown id, unknown key, missing
                                              # English text)
    python scripts/make_gallery.py --gifs     # cut docs/media/gallery/<id>.gif from the
                                              # recordings, then write the pages
    python scripts/make_gallery.py --gifs --ids cad_wl_pool_fast_ego --force

Inputs: configs/demos/gallery.toml (which cells, in which sections, GIF parameters, and the
Japanese and English text: title / title_en, intro / intro_en, caption / caption_en),
configs/demos/youtube.toml (the URL of the one YouTube video that holds every entry, made by
scripts/make_youtube_reel.py, and each entry's start time in it) and configs/demos/manifest.toml
(what each cell is: scene, machine, motion model, soil method, quality; its labels are Japanese, the
English ones are LABEL_EN below). The pages are deterministic: the same inputs and the same GIF
files give the same bytes. An entry without its GIF shows 「GIF 準備中」 / "GIF in
preparation", one without a URL or without its start time in the video 「動画 準備中」 /
"Video in preparation".

GIFs are cut from outputs/videos/demos/<id>/ (scripts/demos.py record) with
scripts/make_gif.py (imageio + PyAV + Pillow; no ffmpeg CLI). A cell without a recording is
skipped with a message. A GIF over the size limit is cut again with fewer frames, a smaller
width (not below 360 px) and fewer colours; one still over it is kept with a WARNING. Standard library only unless --gifs.
"""
from __future__ import annotations

import argparse
import html
import sys
import tomllib
import urllib.parse
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import demo_manifest
import demos
import update_doc_toc

REPO = demo_manifest.REPO
GALLERY = REPO / "configs" / "demos" / "gallery.toml"
YOUTUBE = REPO / "configs" / "demos" / "youtube.toml"
PAGES = {"en": REPO / "docs" / "gallery.md", "ja": REPO / "docs" / "gallery.ja.md"}
LANGS = ("en", "ja")
GIF_DIR = REPO / "docs" / "media" / "gallery"

GIF_KEYS = {"start_s", "duration_s", "fps", "width", "colors", "speed", "max_mb"}
REEL_KEYS = {"duration_s", "card_s", "open_s", "environment", "repository"}
REEL_DEFAULTS = {"duration_s": 18.0, "card_s": 2.0, "open_s": 4.0, "environment": "",
                 "repository": ""}
ENTRY_KEYS = ({"id", "caption", "caption_en", "title", "title_en", "camera", "reel_start_s",
               "reel_duration_s", "reel_box"}
              | (GIF_KEYS - {"max_mb"}))
# where the reel draws the text box of an entry: a corner over the video, or "above" (a band
# above the video, which is scaled down to make room; for a video with its own text in every
# corner, e.g. telemetry_overview.mp4). Default: --corner of make_youtube_reel.py.
REEL_BOXES = ("tl", "tr", "bl", "br", "above")
YOUTUBE_KEYS = {"url", "title", "title_en", "start"}
SECTION_KEYS = {"title", "title_en", "intro", "intro_en", "entry"}
# Japanese key -> its English counterpart; the English one is required when the Japanese one
# is given (a section title is always required), and not allowed without it.
EN_KEYS = {"title": "title_en", "intro": "intro_en", "caption": "caption_en"}
YOUTUBE_PREFIXES = ("https://www.youtube.com/", "https://youtube.com/", "https://youtu.be/")
WIDTH_RANGE = (360, 480)     # px: the configured width and the floor of the size fallback
# Extra fleet views made after recording by scripts/make_fleet_telemetry_video.py
# (<run_dir>/telemetry_<view>.mp4, --view = the keys of its VIEW_CAMERA). They are not part of
# `demos.py record`; --gifs reports the command when such a video is missing.
TELEMETRY_VIEWS = ("overview", "excavator", "loader", "truck_b")


HEADER = {"ja": """\
# デモ動画集

[English](gallery.md) | 日本語

<!-- このページ（と英語版の gallery.md）は scripts/make_gallery.py が作る。手で直さない（configs/demos/gallery.toml・youtube.toml・youtube_series.toml を直して作り直す） -->

COARIA のデモから、場面と建機ごとに代表を選んだ動画集。各項目に短い GIF、条件の説明、YouTube の動画へのリンクを載せる。YouTube は代表をつないだ 1 本の動画で、各項目のリンクはその項目の開始時刻に飛ぶ。
デモは紹介用で、物理の挙動と描画を確かめるためのもの。デモの上位の制御は参照実装ではない（作業手順や動きは組み込みのもので、ここでは調整しない）。

- 建機のモデルはすべて、シミュレーションのデモのために作った**架空の機械**で、パラメータはおおよその値（[README.ja.md の「建機のモデルについて」](../README.ja.md#建機のモデルについて)、[dynamics_scope.ja.md](dynamics_scope.ja.md)）。
- 動力学的な型と運動学的な型の違いは [dynamics_scope.ja.md](dynamics_scope.ja.md)、土砂の手法は [terrain_materials.ja.md](terrain_materials.ja.md) と [granular_entities.ja.md](granular_entities.ja.md)。
- 項目は撮影計画（[demo_videos.ja.md](demo_videos.ja.md)、`configs/demos/manifest.toml`）のセルから選ぶ。全セルの一覧と撮影の状況は `scripts/demos.py` が作る `outputs/videos/GALLERY.md`・`DEMOS.md`（ローカル、git の管理外）にある。

## このページの作り方

- 載せる項目と順序、GIF の切り出し方、日本語と英語の説明文: `configs/demos/gallery.toml`
- YouTube の動画: `scripts/make_youtube_reel.py` が代表をつないだ 1 本を作る（[demo_videos.ja.md の「YouTube の動画」](demo_videos.ja.md#youtube-の動画)）。URL と各項目の開始時刻は `configs/demos/youtube.toml`（URL が空か、開始時刻のない項目は「動画 準備中」）
- シリーズの動画: タスクごとに全条件を並べた動画の URL は `configs/demos/youtube_series.toml` の各 `[[video]]` の `url`（空なら「動画 準備中」）。ページ末尾に並ぶ
- GIF: `docs/media/gallery/<セルの id>.gif`。`outputs/videos/demos/<セルの id>/` の撮影から切り出す。ない項目は「GIF 準備中」

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py          # このページと英語版を作り直す
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py --gifs   # GIF を切り出してから作り直す
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py --check  # 古くないか、設定に誤りがないか
```

いまの項目は {n} 本（GIF {n_gif} 本、YouTube のリンク {n_url} 本）。
""", "en": """\
# Demo gallery

English | [日本語](gallery.ja.md)

<!-- This page (and the Japanese gallery.ja.md) is generated by scripts/make_gallery.py. Do not edit it by hand (edit configs/demos/gallery.toml / youtube.toml / youtube_series.toml and regenerate). -->

Representative COARIA demos, chosen per scene and machine. Each entry has a short GIF, a description of its conditions and a link to the YouTube video. The YouTube video is one video that joins the representatives; each entry's link jumps to that entry's start time.
The demos are an introduction: they check the physics behavior and the rendering. The demo policies are not reference implementations (the work sequences and motions are built in and are not tuned here).

- All machine models are **fictional machines** made for simulation demos; their parameters are approximate values ([Machine models in README.md](../README.md#machine-models), [dynamics_scope.md](dynamics_scope.md)).
- For the difference between the dynamic and the kinematic variant see [dynamics_scope.md](dynamics_scope.md); for the soil methods see [terrain_materials.md](terrain_materials.md) and [granular_entities.md](granular_entities.md).
- The entries are chosen from the cells of the recording plan ([demo_videos.md](demo_videos.md), `configs/demos/manifest.toml`). The list of all cells and their recording state is in `outputs/videos/GALLERY.md` / `DEMOS.md`, made by `scripts/demos.py` (local, not tracked by git).

## How this page is made

- The entries, their order, how the GIFs are cut, and the Japanese and English text: `configs/demos/gallery.toml`
- The YouTube video: `scripts/make_youtube_reel.py` joins the representatives into one video ([demo_videos.md, "YouTube video"](demo_videos.md#youtube-video)). The URL and each entry's start time are in `configs/demos/youtube.toml` (with an empty URL, or for an entry without a start time: "Video in preparation")
- The series videos: the URL of each all-conditions-per-task video is the `url` of its `[[video]]` in `configs/demos/youtube_series.toml` (empty: "Video in preparation"). They are listed at the end of this page
- GIFs: `docs/media/gallery/<cell id>.gif`, cut from the recording in `outputs/videos/demos/<cell id>/`. An entry without one shows "GIF in preparation"

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py          # regenerate this page and the Japanese one
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py --gifs   # cut the GIFs, then regenerate
env -u PYTHONPATH PYTHONPATH=src python scripts/make_gallery.py --check  # check that the pages are up to date and the config is valid
```

There are {n} entries ({n_gif} GIFs, {n_url} YouTube links).
"""}

# The fixed words of an entry on each page.
WORDS = {
    "ja": {"table": "| GIF | 内容 |", "no_gif": "GIF 準備中", "no_video": "動画 準備中",
           "watch": "YouTube で見る", "from": "（{t}〜）",
           "where": "{scene}、{machine}", "sep": "、", "default": "（既定）",
           "motion": "運動モデル: ", "method": "土砂: ", "material": "材料: ", "quality": "品質: ",
           "variant": "条件: ", "title_sep": "・"},
    "en": {"table": "| GIF | Description |", "no_gif": "GIF in preparation",
           "no_video": "Video in preparation", "watch": "Watch on YouTube", "from": " (from {t})",
           "where": "{scene}, {machine}",
           "sep": "; ", "default": " (default)", "motion": "Motion model: ", "method": "soil: ",
           "material": "material: ", "quality": "quality: ", "variant": "condition: ",
           "title_sep": ", "},
}

# English labels of the manifest tables the pages use (the manifest's own labels are Japanese).
# A gallery entry whose cell needs a label missing here is a ConfigError.
LABEL_EN = {
    "scenes": {"dig": "Dig (run_dig)", "truck_loading": "Truck loading (run_truck_loading)",
               "site": "Single machine (run_site)", "fleet": "Fleet (run_fleet)"},
    "machines": {"cad_wl": "Wheel loader cad_wl", "cad_backhoe": "Excavator cad_backhoe",
                 "cad_backhoe20": "Excavator 20 t cad_backhoe20",
                 "cad_dozer": "Bulldozer cad_dozer", "cad_truck": "Dump truck cad_truck",
                 "fleet_cad": "Fleet (cad_backhoe + cad_wl + two cad_truck)"},
    "methods": {"t0": "T0 only (height field, `--grains 0`)",
                "pool": "rigid grain pool (default)",
                "mpm_region": "MPM local patch (region)",
                "mpm_cut": "MPM on the cut volume only (cut)",
                "mpm_coarse": "MPM large particles (0.1 m)"},
    "materials": {"soil": "soil (cohesive)",
                  "soil_dry": "soil (dry, no cohesion, `--grain-cohesion 0`)",
                  "crushed_stone": "crushed stone", "coarse_rock": "coarse rock"},
    "variants": {"river": "river-bed field (`--field river`)",
                 "randcam": "camera image post-processing variation (`--randomize-camera`)",
                 "telemetry": "overlay of bucket forces, joint angles and real-time "
                              "performance (`--telemetry`)",
                 "cell01": "T0 grid 0.1 m (`--cell 0.1`)",
                 "cell02": "T0 grid 0.2 m (`--cell 0.2`)",
                 "cell03": "T0 grid 0.3 m (`--cell 0.3`)"},
    "motion": {"dynamic": "dynamic (Genesis rigid bodies, returns reaction forces)",
               "kinematic": "kinematic (pose set directly from the commands, no reaction "
                            "forces)"},
}


class ConfigError(ValueError):
    pass


@dataclass(frozen=True)
class Entry:
    cell: demo_manifest.Cell
    caption: str
    title: str
    camera: str
    gif: dict                       # start_s, duration_s, fps, width, colors, speed, max_mb
    reel: dict = None               # start_s, duration_s, box (or None) of the YouTube reel clip
    caption_en: str = ""            # the English page's caption and title (title_en: given or
    title_en: str = ""              # auto_title(..., "en")); the reel uses caption and title


def load_reel(path: Path = GALLERY) -> dict:
    """The [reel] table of gallery.toml (defaults of scripts/make_youtube_reel.py) with its
    defaults filled in."""
    r = dict(_load(path).get("reel", {}))
    if set(r) - REEL_KEYS:
        raise ConfigError(f"{path.name}: unknown [reel] key(s) {sorted(set(r) - REEL_KEYS)}")
    return {**REEL_DEFAULTS, **r}


@dataclass(frozen=True)
class Section:
    title: str
    intro: str
    entries: tuple[Entry, ...]
    title_en: str = ""
    intro_en: str = ""


def _load(path: Path) -> dict:
    with open(path, "rb") as f:
        return tomllib.load(f)


def load_gallery(path: Path = GALLERY, manifest: Path = demo_manifest.MANIFEST
                 ) -> list[Section]:
    """The sections of gallery.toml with their cells; ConfigError for an unknown cell id, an
    unknown key, a duplicate or a GIF parameter out of range."""
    g = _load(path)
    cells = {c.id: c for c in demo_manifest.cells(manifest)}
    m = demo_manifest.load(manifest)
    unknown = set(g) - {"gif", "camera", "section", "reel"}
    if unknown:
        raise ConfigError(f"{path.name}: unknown table(s) {sorted(unknown)}")
    gif = dict(g.get("gif", {}))
    if set(gif) - GIF_KEYS:
        raise ConfigError(f"{path.name}: unknown [gif] key(s) {sorted(set(gif) - GIF_KEYS)}")
    reel = load_reel(path)
    cams = g.get("camera", {})
    if set(cams) - set(m["scripts"]):
        raise ConfigError(f"{path.name}: [camera]: unknown scene(s) {sorted(set(cams) - set(m['scripts']))}")
    seen: set[str] = set()
    out = []
    for s in g.get("section", []):
        if set(s) - SECTION_KEYS or not isinstance(s.get("title"), str):
            raise ConfigError(f"{path.name}: a [[section]] needs a title and only has "
                              f"{sorted(SECTION_KEYS)}: {sorted(s)}")
        _check_en(s, f"{path.name}: [[section]] {s['title']!r}")
        entries = []
        for e in s.get("entry", []):
            cid = e.get("id")
            if cid not in cells:
                raise ConfigError(f"{path.name}: {cid!r} is not a cell of {manifest.name}")
            if cid in seen:
                raise ConfigError(f"{path.name}: {cid} is listed twice")
            seen.add(cid)
            if set(e) - ENTRY_KEYS:
                raise ConfigError(f"{path.name}: {cid}: unknown key(s) {sorted(set(e) - ENTRY_KEYS)}")
            _check_en(e, f"{path.name}: {cid}")
            c = cells[cid]
            p = {**gif, **{k: v for k, v in e.items() if k in GIF_KEYS}}
            if not WIDTH_RANGE[0] <= int(p.get("width", 400)) <= WIDTH_RANGE[1]:
                raise ConfigError(f"{path.name}: {cid}: width out of {WIDTH_RANGE}")
            camera = e.get("camera") or cams.get(c.scene, "")
            if camera not in scene_cameras(c.scene, m):
                raise ConfigError(f"{path.name}: {cid}: camera {camera!r} is not one of "
                                  f"{sorted(scene_cameras(c.scene, m))}")
            title = e.get("title") or auto_title(c, m)
            rp = {"start_s": float(e.get("reel_start_s", p.get("start_s", 0.0))),
                  "duration_s": float(e.get("reel_duration_s", reel["duration_s"]))}
            if rp["start_s"] < 0 or rp["duration_s"] < 10:
                raise ConfigError(f"{path.name}: {cid}: reel_start_s must be >= 0 and "
                                  "reel_duration_s >= 10 (a YouTube chapter is >= 10 s)")
            rp["box"] = e.get("reel_box")
            if rp["box"] is not None and rp["box"] not in REEL_BOXES:
                raise ConfigError(f"{path.name}: {cid}: reel_box {rp['box']!r} is not one of "
                                  f"{list(REEL_BOXES)}")
            try:
                entry = Entry(c, e.get("caption", ""), title, camera, p, rp,
                              e.get("caption_en", ""), e.get("title_en") or auto_title(c, m, "en"))
                describe(entry, m, "en")
            except KeyError as err:
                raise ConfigError(f"{path.name}: {cid}: no English label for {err} (LABEL_EN in "
                                  "scripts/make_gallery.py)") from None
            entries.append(entry)
        out.append(Section(s["title"], s.get("intro", ""), tuple(entries), s["title_en"],
                           s.get("intro_en", "")))
    return out


def _check_en(t: dict, where: str) -> None:
    """Every Japanese text of a section or entry has its English counterpart and the other way
    round (the section title is always there); both are strings."""
    for ja, en in EN_KEYS.items():
        if (ja in t) != (en in t):
            raise ConfigError(f"{where}: {ja} and {en} go together (the English page needs "
                              f"{en}; {en} without {ja} has nothing to translate)")
        if ja in t and not (isinstance(t[ja], str) and isinstance(t[en], str)):
            raise ConfigError(f"{where}: {ja} and {en} must be strings")


def scene_cameras(scene: str, m: dict) -> set[str]:
    """The videos a cell of `scene` records ([scripts.<scene>] cameras and ego_cameras), plus
    the telemetry_<view> videos that make_fleet_telemetry_video.py adds to a fleet run."""
    sc = m["scripts"][scene]
    cams = {c.strip() for k in ("cameras", "ego_cameras") for c in sc.get(k, "").split(",")
            if c.strip()}
    if scene == "fleet":
        cams |= {f"telemetry_{v}" for v in TELEMETRY_VIEWS}
    return cams


def load_youtube(ids: set[str], path: Path = YOUTUBE) -> dict:
    """youtube.toml as {"url", "title", "title_en": str, "start": {cell id: s}}: the one video of the
    reel and each entry's start time in it. ConfigError for an unknown key, a start of a cell
    that is not a gallery entry, a URL that is not a YouTube one or a bad value."""
    y = _load(path)
    if set(y) - YOUTUBE_KEYS:
        raise ConfigError(f"{path.name}: only {sorted(YOUTUBE_KEYS)} are allowed, not "
                          f"{sorted(set(y) - YOUTUBE_KEYS)}")
    if not all(isinstance(y.get(k, ""), str) for k in ("url", "title", "title_en")):
        raise ConfigError(f"{path.name}: url, title and title_en must be strings")
    url = y.get("url", "")
    check_video_url(url, path.name)
    start = y.get("start", {})
    if not isinstance(start, dict):
        raise ConfigError(f"{path.name}: [start] must be a table of cell id = seconds")
    for cid, t in start.items():
        if cid not in ids:
            raise ConfigError(f"{path.name}: [start] {cid} is not an entry of gallery.toml")
        if isinstance(t, bool) or not isinstance(t, int) or t < 0:
            raise ConfigError(f"{path.name}: [start] {cid}: whole seconds >= 0, not {t!r}")
    return {"url": url, "title": y.get("title", ""), "title_en": y.get("title_en", ""),
            "start": dict(start)}


def is_video_url(url: str) -> bool:
    """A link to one video: youtube.com/watch?v=ID or youtu.be/ID (a ?t= link needs one)."""
    if not url.startswith(YOUTUBE_PREFIXES):
        return False
    parts = urllib.parse.urlsplit(url)
    if parts.netloc == "youtu.be":
        return len(parts.path.strip("/")) > 0 and "/" not in parts.path.strip("/")
    v = urllib.parse.parse_qs(parts.query).get("v", [""])[0]
    return parts.path == "/watch" and bool(v)


def check_video_url(url, where: str) -> str:
    """`url` when it is "" or a link to one YouTube video, else ConfigError (`where` names
    the file or video in the message). Shared with scripts/make_youtube_series.py."""
    if not isinstance(url, str):
        raise ConfigError(f"{where}: url must be a string")
    if url and not is_video_url(url):
        raise ConfigError(f"{where}: not a YouTube video URL (https://www.youtube.com/watch?v=ID "
                          f"or https://youtu.be/ID): {url}")
    return url


SERIES_WORDS = {
    "ja": {"title": "シリーズ: タスクごとに全条件を並べた動画",
           "intro": "タスクごとに 1 本、そのタスクの全セルをタイルで並べて比べる動画（`scripts/make_youtube_series.py`、"
                    "設定は `configs/demos/youtube_series.toml`）。上の各項目のリンクの先の動画（代表をつないだ 1 本）とは別の動画。",
           "watch": "YouTube で見る", "none": "動画 準備中"},
    "en": {"title": "Series: all conditions per task",
           "intro": "One video per task, showing every cell of that task side by side in tiles "
                    "(`scripts/make_youtube_series.py`, configured in "
                    "`configs/demos/youtube_series.toml`). They are separate from the video the "
                    "entries above link to (the reel: one video holding every gallery entry).",
           "watch": "Watch on YouTube", "none": "Video in preparation"},
}


def load_series(path: Path | None = None, m: dict | None = None) -> list[dict]:
    """The videos of youtube_series.toml in config order as {"title", "title_ja" (with {n} = the
    number of manifest cells the video covers), "url"}. ConfigError for a bad config."""
    import make_youtube_series as ys  # imports this module: not at the top
    m = m or demo_manifest.load()
    try:
        cfg = ys.load_config(path or ys.CONFIG)
        by_video, _ = ys.assign(cfg, list(demo_manifest.cells()), m)
    except ys.ConfigError as e:
        raise ConfigError(str(e)) from e
    return [{"title": v["title"].format(n=len(by_video[v["key"]])),
             "title_ja": v["title_ja"].format(n=len(by_video[v["key"]])),
             "url": v.get("url", "")} for v in cfg["video"]]


def video_link(url: str, t: int) -> str:
    """`url` that starts playing at `t` s: the t parameter set (replaced if present) on a
    youtube.com/watch or youtu.be URL (…?v=ID&t=12s, youtu.be/ID?t=12s)."""
    parts = urllib.parse.urlsplit(url)
    q = [(k, v) for k, v in urllib.parse.parse_qsl(parts.query, keep_blank_values=True)
         if k != "t"]
    q.append(("t", f"{int(t)}s"))
    return urllib.parse.urlunsplit(parts._replace(query=urllib.parse.urlencode(q)))


YOUTUBE_HEADER = """\
# The YouTube video of the demo gallery (docs/gallery.md, docs/gallery.ja.md): ONE video that
# holds every entry.
#
#   url = ""      the video, https://www.youtube.com/watch?v=... or https://youtu.be/...
#                 "" = not uploaded yet; every entry shows "Video in preparation" (「動画 準備中」)
#   title = ""    optional: the link text of the Japanese page (default 「YouTube で見る」)
#   title_en = "" optional: the link text of the English page (default "Watch on YouTube")
#   [start]       <cell id> = the entry's start in the video (whole seconds; its chapter)
#
# The video and [start] come from scripts/make_youtube_reel.py: render the reel, upload it by
# hand, set url, then `make_youtube_reel.py --update-toml` writes [start] from
# outputs/youtube/reel.json (the same render that was uploaded). Only these keys are allowed,
# and only ids of gallery.toml under [start] (an unknown id is an error in
# `scripts/make_gallery.py --check`). Then run scripts/make_gallery.py to update the page.
"""


def dump_youtube(y: dict, sections: list[Section]) -> str:
    """youtube.toml text for `y` ({"url", "title", "start"}), [start] in gallery order."""
    esc = lambda v: v.replace("\\", "\\\\").replace('"', '\\"')
    out = [YOUTUBE_HEADER, f'url = "{esc(y.get("url", ""))}"']
    for k in ("title", "title_en"):
        if y.get(k):
            out.append(f'{k} = "{esc(y[k])}"')
    out += ["", "[start]"]
    start = y.get("start", {})
    for s in sections:
        rows = [f"{e.cell.id} = {int(start[e.cell.id])}" for e in s.entries
                if e.cell.id in start]
        if rows:
            out += [f"# {s.title}"] + rows
    return "\n".join(out) + "\n"


def _short(label: str) -> str:
    """A manifest label without its parenthesised note ("剛体粒プール（既定）" ->
    "剛体粒プール", "rigid grain pool (default)" -> "rigid grain pool"); the whole
    label when nothing is left before the bracket."""
    head = label.split("（")[0].split(" (")[0].strip()
    return head or label


def label(m: dict, table: str, key: str, lang: str = "ja") -> str:
    """The label of `key` in the manifest table `table` (scenes: demos.SCENE_JA); English from
    LABEL_EN (KeyError when missing)."""
    if lang == "en":
        return LABEL_EN[table][key]
    return demos.SCENE_JA[key] if table == "scenes" else m[table][key]["label"]


# Cell names of the render settings (the old single-word presets, kept in the cell IDs) -> the
# label in the --renderer / --quality spelling (same on both pages)
QUALITY_LABEL = {"photo": "camera", "raytrace": "raytracer + camera"}


def quality_label(cell_quality: str) -> str:
    return QUALITY_LABEL.get(cell_quality, cell_quality)


def auto_title(c: demo_manifest.Cell, m: dict, lang: str = "ja") -> str:
    """Machine and soil method, plus what differs from the scene's plain cell (motion model,
    material, condition, quality)."""
    parts = [label(m, "machines", c.machine, lang), _short(label(m, "methods", c.method, lang))]
    for table, key in (("motion", c.motion), ("materials", c.material),
                       ("variants", c.variant)):
        if key:
            parts.append(_short(label(m, table, key, lang)))
    if c.quality != "fast":
        parts.append(quality_label(c.quality))
    return WORDS[lang]["title_sep"].join(parts)


def _material(c: demo_manifest.Cell, m: dict, lang: str = "ja") -> str:
    """The cell's material label; the grain bonds (cohesion) only exist in the rigid grain pool, so
    other methods show the label without its note."""
    mats = m["materials"]
    if c.material:
        text = label(m, "materials", c.material, lang)
    else:
        own = m["scripts"][c.scene].get("material", "")
        key = next((k for k, v in mats.items() if v["material"] == own and not v.get("dry")), None)
        text = label(m, "materials", key, lang) if key else own
    return text if c.method == "pool" else _short(text)


def motion_text(c: demo_manifest.Cell, m: dict, lang: str = "ja") -> str:
    """The cell's motion model, short label; a scene's own motion_label / motion_label_en of
    [scripts.<scene>] first (fleet: --motion moves the excavator and the wheel loader only, the
    dump trucks are always dynamic)."""
    key = c.motion or demo_manifest.scene_motion(c.scene, m)
    own = m["scripts"][c.scene].get("motion_label_en" if lang == "en" else "motion_label", {})
    return own.get(key) or _short(label(m, "motion", key, lang))


def describe(e: Entry, m: dict, lang: str = "ja") -> list[str]:
    """The description lines of an entry: scene and machine; motion model, soil method, material,
    quality and the condition (variant), if any."""
    c, w = e.cell, WORDS[lang]
    motion = c.motion or demo_manifest.scene_motion(c.scene, m)
    mark = w["default"] if motion == demo_manifest.DEFAULT_MOTION else ""
    cond = [f"{w['motion']}{motion_text(c, m, lang)}{mark}",
            f"{w['method']}{label(m, 'methods', c.method, lang)}",
            f"{w['material']}{_material(c, m, lang)}", f"{w['quality']}{quality_label(c.quality)}"]
    if c.variant:
        cond.append(f"{w['variant']}{label(m, 'variants', c.variant, lang)}")
    return [w["where"].format(scene=label(m, "scenes", c.scene, lang),
                              machine=label(m, "machines", c.machine, lang)),
            w["sep"].join(cond)]


def gif_path(cid: str, gif_dir: Path = GIF_DIR) -> Path:
    return gif_dir / f"{cid}.gif"


def render(sections: list[Section], youtube: dict, gif_dir: Path = GIF_DIR,
           page: Path | None = None, m: dict | None = None, lang: str = "ja",
           series: list[dict] | None = None) -> str:
    """The page in `lang` ("ja": docs/gallery.ja.md, "en": docs/gallery.md); `page` is where
    it is written (for the relative GIF paths; default PAGES[lang]). `series` (load_series())
    adds the section that lists the series videos; None: no such section."""
    m = m or demo_manifest.load()
    page = page or PAGES[lang]
    w = WORDS[lang]
    en = lang == "en"
    url, start = youtube.get("url", ""), youtube.get("start", {})
    n = sum(len(s.entries) for s in sections)
    n_gif = sum(gif_path(e.cell.id, gif_dir).exists() for s in sections for e in s.entries)
    n_url = sum(bool(url) and e.cell.id in start for s in sections for e in s.entries)
    out = HEADER[lang].format(n=n, n_gif=n_gif, n_url=n_url).split("\n")
    for s in sections:
        out += [f"## {s.title_en if en else s.title}", ""]
        intro = s.intro_en if en else s.intro
        if intro:
            out += [intro, ""]
        out += [w["table"], "|---|---|"]
        for e in s.entries:
            cid = e.cell.id
            g = gif_path(cid, gif_dir)
            if g.exists():
                src = g.relative_to(page.parent).as_posix() if g.is_relative_to(
                    page.parent) else g.as_posix()
                alt = html.escape(e.title_en if en else e.title, quote=True)
                img = f'<img src="{src}" width="{int(e.gif.get("width", 400))}" alt="{alt}">'
            else:
                img = w["no_gif"]
            if url and cid in start:
                t = int(start[cid])
                text = youtube.get("title_en" if en else "title") or w["watch"]
                video = (f"▶ [{text}{w['from'].format(t=f'{t // 60}:{t % 60:02d}')}]"
                         f"({video_link(url, t)})")
            else:
                video = w["no_video"]
            body = [f"**{e.title_en if en else e.title}**"]
            caption = e.caption_en if en else e.caption
            if caption:
                body.append(caption)
            body += describe(e, m, lang)
            body.append(video)
            out.append(f"| {img} | " + "<br>".join(x.replace("|", "\\|") for x in body) + " |")
        out.append("")
    if series is not None:
        sw = SERIES_WORDS[lang]
        out += [f"## {sw['title']}", "", sw["intro"], ""]
        for v in series:
            link = f"[{sw['watch']}]({v['url']})" if v.get("url") else sw["none"]
            out.append(f"- {v['title'] if en else v['title_ja']}: {link}")
        out.append("")
    # the table of contents is generated like in every other document (scripts/update_doc_toc.py)
    return update_doc_toc.process("\n".join(out), lang)


# ---------------------------------------------------------------- GIFs


def find_video(cid: str, camera: str, root: Path) -> Path | None:
    """The cell's mp4 of `camera` under root/<id>/, else None: a file named <camera>.mp4 first,
    then the shortest name ending in _<camera>.mp4 (so "overview" is fleet_overview.mp4, not
    telemetry_overview.mp4)."""
    return find_camera_video(root / cid, camera)


def find_camera_video(d: Path, camera: str) -> Path | None:
    """The mp4 of `camera` under the folder `d` (the rule of find_video), else None."""
    if not d.is_dir():
        return None
    hits = sorted((p.stem != camera, len(p.stem), p.as_posix(), p) for p in d.rglob("*.mp4")
                  if p.stem == camera or p.stem.endswith("_" + camera))
    return hits[0][3] if hits else None


def build_gif(src: Path, dst: Path, p: dict, tries: int = 5) -> tuple[bool, str]:
    """Cut `dst` from `src` with the parameters `p`; lower fps, width and colours until the GIF
    is at most p["max_mb"]; the width does not go below WIDTH_RANGE[0]. Returns (within the
    limit, message)."""
    from make_gif import make_gif

    fps = float(p.get("fps", 6.0))
    width = int(p.get("width", 400))
    colors = int(p.get("colors", 96))
    limit = float(p.get("max_mb", 1.5)) * 1e6
    start = float(p.get("start_s", 0.0))
    dur = p.get("duration_s")
    end = start + float(dur) if dur else None
    for k in range(tries):
        n, ms = make_gif(src, dst, start, end, fps, width, float(p.get("speed", 1.0)), colors)
        size = dst.stat().st_size
        msg = f"{n} frames, {ms} ms/frame, {width} px, {colors} colours, {size / 1e6:.2f} MB"
        if size <= limit:
            return True, msg
        if k + 1 < tries:
            fps = max(2.0, fps * 0.75)
            width = max(min(width, WIDTH_RANGE[0]), int(width * 0.9) // 2 * 2)
            colors = max(32, int(colors * 0.75))
    return False, msg + f" (over {limit / 1e6:.2f} MB)"


def build_gifs(sections: list[Section], root: Path, gif_dir: Path = GIF_DIR,
               ids: list[str] | None = None, force: bool = False) -> int:
    """Cut the GIF of every entry (or `ids`) that has a recording; returns how many are over
    the size limit."""
    over = 0
    for s in sections:
        for e in s.entries:
            cid = e.cell.id
            if ids and cid not in ids:
                continue
            dst = gif_path(cid, gif_dir)
            if dst.exists() and not force:
                print(f"  {cid}: GIF exists (use --force to cut it again)")
                continue
            src = find_video(cid, e.camera, root)
            if src is None:
                print(f"  {cid}: no recording ({root / cid}/*_{e.camera}.mp4); skipped")
                if e.camera.startswith("telemetry_"):
                    print(f"    make it first: scripts/make_fleet_telemetry_video.py <run dir "
                          f"under {root / cid}> --view {e.camera.removeprefix('telemetry_')}")
                continue
            try:
                ok, msg = build_gif(src, dst, e.gif)
            except ValueError as err:
                print(f"  {cid}: {err}; skipped")
                continue
            over += not ok
            print(f"  {cid}: {'' if ok else 'WARNING '}{msg}")
    return over


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true",
                    help="do not write; fail when docs/gallery.md or docs/gallery.ja.md differs "
                         "from the generated page")
    ap.add_argument("--gifs", action="store_true", help="cut the GIFs from the recordings first")
    ap.add_argument("--root", default=None,
                    help="recordings (default: root of configs/demos/manifest.toml)")
    ap.add_argument("--ids", nargs="+", help="only these entries (with --gifs)")
    ap.add_argument("--force", action="store_true", help="cut GIFs that exist again (with --gifs)")
    args = ap.parse_args(argv)
    try:
        sections = load_gallery()
        youtube = load_youtube({e.cell.id for s in sections for e in s.entries})
        series = load_series()
        unknown = set(args.ids or ()) - {e.cell.id for s in sections for e in s.entries}
        if unknown:
            raise ConfigError(f"--ids: not entries of gallery.toml: {sorted(unknown)}")
    except ConfigError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    if args.gifs:
        root = REPO / (args.root or demo_manifest.load().get("root", "outputs/videos/demos"))
        if build_gifs(sections, root, ids=args.ids, force=args.force):
            print("some GIFs are over the size limit (see WARNING above)", file=sys.stderr)
    stale = 0
    for lang in LANGS:
        page = PAGES[lang]
        text = render(sections, youtube, lang=lang, series=series)
        if args.check:
            if not page.exists() or page.read_text(encoding="utf-8") != text:
                print(f"error: {page.relative_to(REPO)} is out of date; run "
                      "scripts/make_gallery.py", file=sys.stderr)
                stale += 1
            else:
                print(f"{page.relative_to(REPO)} is up to date")
            continue
        page.write_text(text, encoding="utf-8")
        print(f"wrote {page.relative_to(REPO)}")
    return 1 if stale else 0


if __name__ == "__main__":
    sys.exit(main())
