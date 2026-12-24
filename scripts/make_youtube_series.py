"""A YouTube series of ALL demo cells: one video per task, cells side by side in tiles.

    python scripts/make_youtube_series.py --dry-run                 # plan, chapters, minutes
    python scripts/make_youtube_series.py --check                   # config and coverage only
    python scripts/make_youtube_series.py --videos dig fleet \
        --root /path/to/outputs/videos/demos --out-dir /path/to/outputs/youtube/series

Every cell of configs/demos/manifest.toml belongs to exactly one [[video]] of
configs/demos/youtube_series.toml (by scene and machine; checked). Inside a video the cells are
grouped into comparisons (group_cells): per machine one chapter per soil method (the plain
cell, the other motion model, the materials, the field / camera / telemetry variants), one for the
T0 grid sizes, and the render qualities. Each comparison is one YouTube chapter: a short title
card, then its cells side by side (grid_layout: 2x1 up to 3x3), all playing in sync from the
newest run of each cell (the same run as the coverage tables). A tile shorter than the longest
holds its last frame, darkened to half and tagged "ended, last frame". A header band names the
machine, the task and the conditions shared by all tiles; each tile's label names what differs
and the RTF of its run. The video plays the simulation time at the video's speed (shown on
screen; RTF is the computing speed, not the playback speed). On-screen text is English.

Writes <out-dir>/<key>/video.mp4, chapters.txt (first 0:00, each >= 10 s, >= 3 chapters) and
description.md (English, then Japanese, the same facts in both; checked against YouTube's
5000 limit counted as UTF-8 bytes; the Links block only when [series].repository is set), and
<out-dir>/series.json (per video: chapter starts, cells, run folders, code commits; the videos
of earlier calls are kept). Nothing is uploaded. Recording folders that are not manifest cells
(earlier machines) are never looked at; runs of removed or private models are refused. Demos
are showcase only: built-in motions, nothing tuned.

Needs PyAV, Pillow and numpy to render; a font from make_youtube_reel.find_font (--font).
"""
from __future__ import annotations

import argparse
import json
import re
import subprocess
import sys
import tomllib
from dataclasses import dataclass, field
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import demo_manifest
import demos
import make_gallery as mg
import make_youtube_reel as yr

REPO = demo_manifest.REPO
CONFIG = REPO / "configs" / "demos" / "youtube_series.toml"
OUT_DIR = REPO / "outputs" / "youtube" / "series"
AXES = ("method", "quality", "material", "variant", "motion")
KINDS = ("method", "grid", "quality")
SERIES_DEFAULTS = {"res": [1920, 1080], "fps": 20, "open_s": 6.0, "card_s": 3.0,
                   "target_min": [5, 15], "speeds": [1, 1.5, 2, 3, 4], "max_tiles": 9,
                   "environment": "", "repository": "", "chapter_order": list(KINDS)}
VIDEO_KEYS = {"key", "title", "title_ja", "scene", "machines", "speed", "cameras",
              "quality_axis", "split_grid_by_motion", "camera_of", "group", "url"}
# removed machines and private models: never in a video (config, cell, run path, report)
FORBIDDEN = re.compile(r"(?<![A-Za-z0-9])(local_|legacy_|wl20|wl25)(?![0-9])|configs/local|"
                       r"assets/(?!models/|README)[A-Za-z0-9_.-]+/", re.IGNORECASE)
GRID_VARIANTS = ("cell01", "cell02", "cell03")
DARKEN = 0.5                    # an ended tile: half as bright
ENDED = "ended, last frame"

# Short English names of the tiles and headers (the manifest's labels are Japanese).
TILE_EN = {
    "method": {"t0": "T0 (height field)", "pool": "rigid grain pool",
               "mpm_region": "MPM local patch", "mpm_cut": "MPM cut volume",
               "mpm_coarse": "MPM 0.1 m particles"},
    "motion": {"dynamic": "dynamic", "kinematic": "kinematic"},
    "material": {"soil": "soil", "soil_dry": "dry soil (no cohesion)",
                 "crushed_stone": "crushed stone", "coarse_rock": "coarse rock"},
    "variant": {"river": "river-bed field", "randcam": "randomized camera sensor",
                "telemetry": "telemetry overlay", "cell01": "T0 grid 0.1 m",
                "cell02": "T0 grid 0.2 m", "cell03": "T0 grid 0.3 m"},
    # cell keys keep the recorded names; labels use --renderer / --quality
    "quality": {"fast": "rasterizer, fast", "balanced": "rasterizer, balanced",
                "photo": "rasterizer, camera", "raytrace": "raytracer, camera"},
}
# chapter titles (ASCII, YouTube chapters); "T0 (height field)" so the zero is not read as O
METHOD_TITLE = {"t0": "T0 (height field)", "pool": "Rigid grain pool",
                "mpm_region": "MPM local patch (region)",
                "mpm_cut": "MPM on the cut volume (cut)",
                "mpm_coarse": "MPM large particles (0.1 m)"}
METHOD_TITLE_OF = {("cad_dozer", "mpm_cut"): "MPM in front of the blade (cut)"}
MACHINE_TITLE = {"cad_backhoe20": "cad_backhoe20 (20 t)"}
VARIANT_WORD = {"river": "field", "randcam": "camera", "telemetry": "telemetry"}
# the task as the headers write it: by scene, and in the "site" scene by machine (every machine
# is named by what it does, none is "site work")
TASK_EN = {"dig": "digging", "truck_loading": "loading a dump truck",
           "site": "work", "fleet": "four machines working together"}
TASK_OF = {("site", "cad_backhoe"): "digging and dumping",
           ("site", "cad_backhoe20"): "digging and dumping",
           ("site", "cad_dozer"): "pushing a windrow",
           ("site", "cad_truck"): "loading, hauling and dumping"}
CAMERA_EN = {"side": "side", "ego": "ego (robot front)", "truck_side": "truck side",
             "overview": "overview", "telemetry_overview": "overview with telemetry",
             "bed": "truck bed", "chase": "chase"}
CAMERA_JA = {"side": "横", "ego": "ego（ロボット前方）", "truck_side": "ダンプの横",
             "overview": "俯瞰", "telemetry_overview": "テレメトリ付きの俯瞰",
             "bed": "荷台", "chase": "追従"}
NUMBER_EN = {2: "two", 3: "three", 4: "four", 5: "five", 6: "six", 7: "seven", 8: "eight",
             9: "nine"}


class ConfigError(ValueError):
    pass


# ---------------------------------------------------------------- config


def load_config(path: Path = CONFIG) -> dict:
    with open(path, "rb") as f:
        cfg = tomllib.load(f)
    series = {**SERIES_DEFAULTS, **cfg.get("series", {})}
    videos = []
    for v in cfg.get("video", []):
        unknown = set(v) - VIDEO_KEYS
        if unknown:
            raise ConfigError(f"[[video]] {v.get('key')}: unknown keys {sorted(unknown)}")
        videos.append({"quality_axis": "auto", "split_grid_by_motion": False,
                       "camera_of": {}, "group": [], **v})
    return {"series": series, "video": videos}


def _scene_cameras(scene: str, m: dict) -> set[str]:
    sc = m["scripts"][scene]
    return set(sc["cameras"].split(",")) | set(sc["ego_cameras"].split(","))


def _forbidden(text: str) -> str | None:
    hit = FORBIDDEN.search(text)
    return hit.group(0) if hit else None


def validate(cfg: dict, cells: list[demo_manifest.Cell], m: dict) -> None:
    """ConfigError unless every cell is in exactly one video and the videos are sound."""
    series, videos = cfg["series"], cfg["video"]
    if not videos:
        raise ConfigError("no [[video]]")
    keys = [v.get("key") for v in videos]
    if len(set(keys)) != len(keys) or not all(keys):
        raise ConfigError(f"video keys must be given and unique: {keys}")
    if not 1 <= int(series["max_tiles"]) <= 9:
        raise ConfigError("[series].max_tiles must be 1..9 (3x3 at most)")
    for v in videos:
        try:
            mg.check_video_url(v.get("url", ""), f"video {v['key']}")
        except mg.ConfigError as e:
            raise ConfigError(str(e)) from e
    by_id = {c.id: c for c in cells}
    owner: dict[str, str] = {}
    for v in videos:
        k = v["key"]
        for name in [v["scene"], *v["machines"], *v.get("camera_of", {}),
                     *[i for g in v.get("group", []) for i in g.get("ids", [])]]:
            bad = _forbidden(str(name))
            if bad:
                raise ConfigError(f"video {k}: removed or private model name {bad!r} ({name})")
        if v["scene"] not in m["scripts"]:
            raise ConfigError(f"video {k}: unknown scene {v['scene']!r}")
        for mc in v["machines"]:
            if mc not in m["machines"]:
                raise ConfigError(f"video {k}: unknown machine {mc!r}")
        if float(v["speed"]) not in [float(s) for s in series["speeds"]]:
            raise ConfigError(f"video {k}: speed {v['speed']} is not one of {series['speeds']}")
        if v["quality_axis"] not in ("auto", "quality", "method"):
            raise ConfigError(f"video {k}: quality_axis must be auto, quality or method")
        cams = _scene_cameras(v["scene"], m)
        if not v.get("cameras"):
            raise ConfigError(f"video {k}: no cameras")
        for cam in v["cameras"]:
            if cam not in cams:
                raise ConfigError(f"video {k}: camera {cam!r} is not a camera of the "
                                  f"{v['scene']} scene ({sorted(cams)})")
        mine = {c.id for c in cells if c.scene == v["scene"] and c.machine in v["machines"]}
        for cid, cam in v.get("camera_of", {}).items():
            if cid not in by_id:
                raise ConfigError(f"video {k}: camera_of: unknown cell {cid!r}")
            if cid not in mine:
                raise ConfigError(f"video {k}: camera_of: {cid} is not a cell of this video")
            if cam.removeprefix("telemetry_") not in cams:
                raise ConfigError(f"video {k}: camera_of {cid}: unknown camera {cam!r}")
        seen: set[str] = set()
        for g in v.get("group", []):
            if not g.get("title") or not g.get("ids"):
                raise ConfigError(f"video {k}: [[video.group]] needs title and ids")
            if len(g["ids"]) > int(series["max_tiles"]):
                raise ConfigError(f"video {k}: group {g['title']!r} has more than "
                                  f"{series['max_tiles']} cells")
            for cid in g["ids"]:
                if cid not in by_id:
                    raise ConfigError(f"video {k}: group {g['title']!r}: unknown cell {cid!r}")
                if cid not in mine:
                    raise ConfigError(f"video {k}: group {g['title']!r}: {cid} is not a cell "
                                      f"of this video ({v['scene']}, {v['machines']})")
                if cid in seen:
                    raise ConfigError(f"video {k}: {cid} is in two groups")
                seen.add(cid)
        for cid in sorted(mine):
            if cid in owner:
                raise ConfigError(f"cell {cid} is in two videos: {owner[cid]} and {k}")
            owner[cid] = k
    missing = [c.id for c in cells if c.id not in owner]
    if missing:
        raise ConfigError(f"{len(missing)} cells are in no video: {missing[:8]}"
                          + (" ..." if len(missing) > 8 else ""))


def is_pbd(c: demo_manifest.Cell) -> bool:
    return "pbd" in c.method.lower() or any("pbd" in a.lower() for a in c.argv)


def assign(cfg: dict, cells: list[demo_manifest.Cell], m: dict
           ) -> tuple[dict[str, list[demo_manifest.Cell]], list[tuple[str, str]]]:
    """The cells of every video (manifest order) and the cells left out [(id, why)]: PBD
    (liquid) cells are not shown, removed or private models never. Raises ConfigError."""
    skipped, kept = [], []
    for c in cells:
        if is_pbd(c):
            skipped.append((c.id, "PBD cells are not shown"))
        elif _forbidden(c.id) or _forbidden(" ".join(c.argv)):
            skipped.append((c.id, "removed or private model"))
        else:
            kept.append(c)
    validate(cfg, kept, m)
    return ({v["key"]: [c for c in kept if c.scene == v["scene"] and c.machine in v["machines"]]
             for v in cfg["video"]}, skipped)


# ---------------------------------------------------------------- grouping


@dataclass
class Group:
    title: str
    kind: str                       # method / grid / quality / custom / other
    cells: list[demo_manifest.Cell]
    machine: str
    shared: dict[str, str] = field(default_factory=dict)   # axis -> value, same on every tile
    axes: list[str] = field(default_factory=list)           # axes that differ


def cell_values(c: demo_manifest.Cell, m: dict) -> dict[str, str]:
    """The effective value of every axis: the scene's material and motion model when the cell has
    none; variant "" = none."""
    return {"method": c.method, "quality": c.quality,
            "material": c.material or m["scripts"][c.scene].get("material", ""),
            "variant": c.variant,
            "motion": c.motion or demo_manifest.scene_motion(c.scene, m)}


def split_axes(cells: list[demo_manifest.Cell], m: dict) -> tuple[dict[str, str], list[str]]:
    vals = [cell_values(c, m) for c in cells]
    shared, axes = {}, []
    for a in AXES:
        if len({v[a] for v in vals}) == 1:
            shared[a] = vals[0][a]
        else:
            axes.append(a)
    return shared, axes


def is_plain(c: demo_manifest.Cell) -> bool:
    return not (c.motion or c.material or c.variant)


def _words(parts: list[str]) -> str:
    if len(parts) <= 1:
        return "".join(parts)
    if len(parts) == 2:
        return f"{parts[0]} and {parts[1]}"
    return ", ".join(parts)


def _method_title(machine: str, method: str) -> str:
    return METHOD_TITLE_OF.get((machine, method), METHOD_TITLE.get(method, method))


def group_cells(cells: list[demo_manifest.Cell], video: dict, m: dict,
                max_tiles: int = 9, order: list[str] | tuple[str, ...] = KINDS) -> list[Group]:
    """The comparisons of a video, in chapter order: the [[video.group]] ones first, then per
    machine (config order) the kinds of `order`; groups over max_tiles are split, leftovers go
    to "Other conditions"."""
    meth, mats = list(m["methods"]), list(m["materials"])
    vars_, quals, dyns = list(m["variants"]), list(m["qualities"]), list(m.get("motion", {}))
    by_id = {c.id: c for c in cells}
    groups: list[Group] = []
    taken: set[str] = set()
    for g in video.get("group", []):
        cs = [by_id[i] for i in g["ids"] if i in by_id]
        groups.append(Group(g["title"], "custom", cs, cs[0].machine if cs else ""))
        taken |= {c.id for c in cs}
    multi = len(video["machines"]) > 1
    scene_mo = demo_manifest.scene_motion(video["scene"], m)

    def order_key(c):
        if is_plain(c):
            return (0, 0)
        if c.motion:
            return (1, dyns.index(c.motion))
        if c.material:
            return (2, mats.index(c.material))
        return (3, vars_.index(c.variant))

    for mc in video["machines"]:
        cs = [c for c in cells if c.machine == mc and c.id not in taken]
        grid = [c for c in cs if c.variant in GRID_VARIANTS and c.method == "t0"
                and c.quality == "fast" and not c.material]
        fast = [c for c in cs if c.quality == "fast" and c not in grid]
        rest = [c for c in cs if c.quality != "fast" and is_plain(c)]
        ms = [x for x in meth if any(c.method == x for c in cs)]
        pre = f"{MACHINE_TITLE.get(mc, mc)} - " if multi else ""
        kinds: dict[str, list[Group]] = {k: [] for k in KINDS}
        for x in ms:
            g = sorted([c for c in fast if c.method == x], key=order_key)
            what = []
            if any(c.motion for c in g):
                what.append("motion model")
            nmat = len({c.material for c in g if c.material})
            if nmat:
                what.append("materials" if nmat > 1 else "material")
            what += [VARIANT_WORD.get(v, v) for v in vars_
                     if any(c.variant == v for c in g)]
            title = _method_title(mc, x) + (f": {_words(what)}" if what else "")
            kinds["method"].append(Group(pre + title, "method", g, mc))
        grid.sort(key=lambda c: (bool(c.motion), vars_.index(c.variant)))
        gt = "T0 (height field) grid " + " / ".join(
            TILE_EN["variant"][v].split()[-2] for v in GRID_VARIANTS
            if any(c.variant == v for c in grid)) + " m"
        other_mo = sorted({c.motion for c in grid if c.motion}, key=dyns.index)
        if video.get("split_grid_by_motion"):
            kinds["grid"].append(Group(f"{pre}{gt}, {motion_text(scene_mo, scene_mo)}", "grid",
                                       [c for c in grid if not c.motion], mc))
            for d in other_mo:
                kinds["grid"].append(Group(f"{pre}{gt}, {motion_text(d, scene_mo)}", "grid",
                                           [c for c in grid if c.motion == d], mc))
        else:
            vs = motion_text(scene_mo, scene_mo) + "".join(f" vs {d}" for d in other_mo)
            kinds["grid"].append(Group(f"{pre}{gt}, {vs}", "grid", grid, mc))
        axis = video.get("quality_axis", "auto")
        if axis == "auto":
            axis = "method" if len(ms) <= 2 else "quality"
        if axis == "quality":
            for q in quals:
                g = sorted([c for c in rest if c.quality == q], key=lambda c: meth.index(c.method))
                n = len({c.method for c in g})
                kinds["quality"].append(Group(
                    f"{pre}Rendering {TILE_EN['quality'][q]}: {NUMBER_EN.get(n, str(n))} soil methods"
                    if n > 1 else f"{pre}Rendering {TILE_EN['quality'][q]}", "quality", g, mc))
        else:
            for x in ms:
                g = sorted([c for c in rest if c.method == x], key=lambda c: quals.index(c.quality))
                qs = " / ".join(dict.fromkeys(TILE_EN["quality"][c.quality] for c in g))
                kinds["quality"].append(Group(f"{pre}{_method_title(mc, x)}: {qs}", "quality",
                                              g, mc))
        for k in order:
            groups += kinds[k]
        used = {c.id for k in KINDS for g in kinds[k] for c in g.cells}
        left = [c for c in cs if c.id not in used]
        if left:
            groups.append(Group(f"{pre}Other conditions", "other", left, mc))
    out = []
    for g in groups:
        if not g.cells:
            continue
        chunks = [g.cells[i:i + max_tiles] for i in range(0, len(g.cells), max_tiles)]
        for k, ch in enumerate(chunks):
            t = g.title + (f" ({k + 1}/{len(chunks)})" if len(chunks) > 1 else "")
            out.append(Group(t, g.kind, ch, g.machine))
    for g in out:
        g.shared, g.axes = split_axes(g.cells, m)
    return out


def motion_text(value: str, default: str) -> str:
    """The motion model as the headers and chapter titles write it, e.g. "motion model:
    dynamic (default)"."""
    return f"motion model: {value}" + (" (default)" if value == default else "")


def grid_size(variant: str, m: dict) -> float | None:
    """The T0 grid cell size (m) of a grid variant, None for other variants."""
    if variant not in GRID_VARIANTS:
        return None
    return m["variants"].get(variant, {}).get("match", {}).get("cell")


def tile_label(c: demo_manifest.Cell, axes: list[str], m: dict) -> str:
    """The tile's value of every axis that varies in its chapter, written out in full, the
    scene's default values included (so every tile names its material and its motion model when
    those vary); no variant writes nothing. "(default)" after a T0 grid size equal to the
    scene's default."""
    v = cell_values(c, m)
    parts = []
    for a in AXES:
        if a not in axes or not v[a]:
            continue
        text = TILE_EN[a].get(v[a], v[a])
        if a == "variant":
            size, dflt = grid_size(v[a], m), demo_manifest.scene_cell(c.scene, m)
            if size is not None and dflt is not None and abs(size - dflt) < 1e-9:
                text += " (default)"
        parts.append(text)
    return ", ".join(parts)


def shared_text(g: Group, m: dict) -> str:
    """Header line 2: the conditions every tile shares, then the motion model, the same way in
    every chapter kind: "motion model: dynamic (default)" when all tiles share it, "motion
    model: per tile (default kinematic)" when the tiles differ in it."""
    scene = g.cells[0].scene
    s = g.shared
    out = []
    if "method" in s:
        out.append(TILE_EN["method"].get(s["method"], s["method"]))
    if "quality" in s:
        out.append(f"rendering {TILE_EN['quality'].get(s['quality'], s['quality'])}")
    if s.get("material"):
        out.append(TILE_EN["material"].get(s["material"], s["material"]))
    if s.get("variant"):
        out.append(TILE_EN["variant"].get(s["variant"], s["variant"]))
    dflt = demo_manifest.scene_motion(scene, m)
    if "motion" in s:
        out.append(motion_text(s["motion"], dflt))
    else:
        out.append(f"motion model: per tile (default {dflt})")
    return " - ".join(out)


def header_title(g: Group, m: dict) -> str:
    c = g.cells[0]
    name = mg.LABEL_EN["machines"].get(c.machine, c.machine)
    task = TASK_OF.get((c.scene, c.machine), TASK_EN.get(c.scene, c.scene))
    if c.scene == "truck_loading":
        task += f" ({m['machines'][c.machine].get('truck', 'truck')})"
    return f"{name} - {task}"


# ---------------------------------------------------------------- layout and timeline


def grid_shape(n: int) -> tuple[int, int]:
    """(columns, rows) for n tiles."""
    if n < 1 or n > 9:
        raise ValueError(f"{n} tiles: 1..9 only")
    if n == 1:
        return 1, 1
    if n == 2:
        return 2, 1
    if n <= 4:
        return 2, 2
    if n <= 6:
        return 3, 2
    return 3, 3


def grid_layout(n: int, res: tuple[int, int], header_h: int, gap: int
                ) -> list[tuple[int, int, int, int]]:
    """(x, y, w, h) of n tiles (16:9, even sizes) centred below the header, row by row."""
    c, r = grid_shape(n)
    W, H = res
    avail_h = H - header_h - (r + 1) * gap
    w = int(min((W - (c + 1) * gap) / c, avail_h / r * 16 / 9)) // 2 * 2
    h = round(w * 9 / 16 / 2) * 2
    while h * r > avail_h:
        w -= 2
        h = round(w * 9 / 16 / 2) * 2
    gw, gh = c * w + (c - 1) * gap, r * h + (r - 1) * gap
    x0, y0 = (W - gw) // 2, header_h + (H - header_h - gh) // 2
    return [(x0 + (k % c) * (w + gap), y0 + (k // c) * (h + gap), w, h) for k in range(n)]


def header_h(res: tuple[int, int]) -> int:
    return round(96 * res[1] / 1080) // 2 * 2


def gap_px(res: tuple[int, int]) -> int:
    return max(2, round(12 * res[1] / 1080))


@dataclass
class Tile:
    cell: demo_manifest.Cell
    label: str
    run: Path | None
    videos: dict[str, Path]          # camera -> mp4
    video_s: dict[str, float]        # camera -> length (s)
    rtf: float | None = None
    commit: str | None = None
    recorded: str = ""
    state: str = "ok"
    reasons: list[str] = field(default_factory=list)
    report: dict = field(default_factory=dict)
    rect: tuple[int, int, int, int] = (0, 0, 0, 0)
    held_s: float = 0.0
    note: str = ""


@dataclass
class Chapter:
    group: Group
    tiles: list[Tile]
    start_s: float = 0.0             # chapter link (0 for the first: the opening card)
    card_at: float = 0.0             # the title card
    grid_at: float = 0.0             # the tiles
    pass_s: float = 0.0              # one camera pass
    grid_s: float = 0.0              # all passes


@dataclass
class VideoPlan:
    key: str
    title: str
    title_ja: str
    speed: float
    cameras: list[str]
    chapters: list[Chapter]
    skipped: list[tuple[str, str]]
    total_s: float = 0.0
    n_cells: int = 0


def timeline(chapters: list[Chapter], cameras: list[str], speed: float, open_s: float,
             card_s: float) -> float:
    """Set the chapter times and the held time of every tile; returns the total length."""
    t = float(open_s) if chapters else 0.0
    for k, ch in enumerate(chapters):
        ch.start_s = 0.0 if k == 0 else t
        ch.card_at = t
        t += card_s
        ch.grid_at = t
        ch.pass_s = max(max(tl.video_s.get(cam, 0.0) for tl in ch.tiles)
                        for cam in cameras) / speed
        ch.grid_s = len(cameras) * ch.pass_s
        for tl in ch.tiles:
            tl.held_s = sum(ch.pass_s - tl.video_s.get(cam, 0.0) / speed for cam in cameras)
        t += ch.grid_s
    return t


def camera_of(video: dict, cid: str, cam: str) -> str:
    """The camera of a cell in a pass: [video.camera_of] replaces the first camera."""
    own = video.get("camera_of", {}).get(cid)
    return own if own and cam == video["cameras"][0] else cam


def plan_video(video: dict, cells: list[demo_manifest.Cell], series: dict, root: Path, m: dict,
               status_fn=None, probe=yr.probe_seconds,
               skipped: list[tuple[str, str]] | None = None) -> VideoPlan:
    """The chapters of one video from the newest run of each cell under `root`. A cell without
    a usable run (none, a run outside the cell's folder, a removed/private model, no video) is
    skipped with a WARNING."""
    status_fn = status_fn or demos._status
    st = {s.cell.id: s for s in status_fn(root, cells)}
    skipped = list(skipped or [])
    res = tuple(series["res"])
    tiles_of: dict[str, Tile] = {}
    for c in cells:
        s = st.get(c.id)
        why = None
        if s is None or s.run is None:
            why = f"no run under {root}"
        else:
            try:
                first = s.run.resolve().relative_to(root.resolve()).parts[0]
            except (ValueError, IndexError):
                first = None
            if first != c.id:
                why = f"run {s.run} is not in the cell's folder"
            else:
                hit = _forbidden(s.run.as_posix()) or _forbidden(
                    json.dumps(s.report or {}, ensure_ascii=False, default=str))
                if hit:
                    why = f"removed or private model ({hit!r}) in the run"
        if why is None:
            vids, lens, notes = {}, {}, []
            for cam in video["cameras"]:
                want = camera_of(video, c.id, cam)
                p = mg.find_camera_video(s.run, want)
                if p is None and want != cam:
                    notes.append(f"no {want}.mp4: {cam} instead")
                    print(f"WARNING {c.id}: no *_{want}.mp4 in {s.run}; using {cam}",
                          file=sys.stderr)
                    p = mg.find_camera_video(s.run, cam)
                if p is None:
                    why = f"no *_{want}.mp4 in {s.run}"
                    break
                vids[cam], lens[cam] = p, float(probe(p))
        if why:
            skipped.append((c.id, why))
            print(f"WARNING {c.id}: {why}; skipped", file=sys.stderr)
            continue
        r = s.report or {}
        tiles_of[c.id] = Tile(c, "", s.run, vids, lens, yr.rtf_of(r), s.commit,
                              f"{s.when:%Y-%m-%d}" if s.when else "", s.state,
                              list(s.reasons), r, note="; ".join(notes))
    groups = group_cells(cells, video, m, int(series["max_tiles"]),
                         series.get("chapter_order", KINDS))
    chapters = []
    for g in groups:
        tl = [tiles_of[c.id] for c in g.cells if c.id in tiles_of]
        if not tl:
            continue
        if len(tl) != len(g.cells):     # the shared / differing axes of what is shown
            g.cells = [t.cell for t in tl]
            g.shared, g.axes = split_axes(g.cells, m)
        rects = grid_layout(len(tl), res, header_h(res), gap_px(res))
        for t, rect in zip(tl, rects):
            t.label, t.rect = tile_label(t.cell, g.axes, m), rect
        chapters.append(Chapter(g, tl))
    speed = float(video["speed"])
    total = timeline(chapters, video["cameras"], speed, float(series["open_s"]),
                     float(series["card_s"]))
    n = len(cells)
    return VideoPlan(video["key"], video["title"].format(n=n), video["title_ja"].format(n=n),
                     speed, list(video["cameras"]), chapters, skipped, total,
                     sum(len(ch.tiles) for ch in chapters))


# ---------------------------------------------------------------- texts


def speed_text(speed: float) -> str:
    return f"{speed:g}x speed"


def chapter_lines(vp: VideoPlan) -> list[str]:
    hours = vp.total_s >= 3600
    return [f"{yr.fmt_time(ch.start_s, hours)} {ch.group.title}" for ch in vp.chapters]


def _dates_commits(vp: VideoPlan) -> tuple[list[str], list[str], list[str]]:
    tiles = [t for ch in vp.chapters for t in ch.tiles]
    dates = sorted({t.recorded for t in tiles if t.recorded})
    commits = sorted({t.commit for t in tiles if t.commit})
    vers = sorted({str((t.report.get("versions") or {}).get("genesis-world"))
                   for t in tiles if (t.report.get("versions") or {}).get("genesis-world")})
    return dates, commits, vers


def _span(dates: list[str]) -> str:
    return f"{dates[0]} to {dates[-1]}" if len(dates) > 1 else (dates[0] if dates else "-")


def description(vp: VideoPlan, series: dict) -> str:
    """description.md: English, then Japanese (the chapter list only once, in English)."""
    env = series.get("environment") or "the recording machine"
    dates, _commits, vers = _dates_commits(vp)  # commit ids: series.json only
    cams = ", then ".join(CAMERA_EN.get(c, c) for c in vp.cameras)
    ja_cams = " → ".join(CAMERA_JA.get(c, c) for c in vp.cameras)
    repo = str(series.get("repository") or "").rstrip("/")
    sp = f"{vp.speed:g}"
    ver = f", genesis-world {', '.join(vers)}" if vers else ""
    ja_dates = f"{dates[0]}〜{dates[-1]}" if len(dates) > 1 else (dates[0] if dates else "—")
    ja_speed = "等倍" if vp.speed == 1 else f"{sp} 倍速"
    out = [
        vp.title,
        "",
        (f"COARIA is a research platform for construction machine automation with a fast "
         f"machine simulator. This video shows all {vp.n_cells} demo recordings of this task "
         f"side by side, in {len(vp.chapters)} comparisons."),
        ("- The machine models are fictional machines made for the demos; their parameters are "
        "approximate values."),
        ("- The demos are showcase only: they check the physics behaviour and the rendering. "
        "The demo policies are not reference implementations, and nothing is tuned per condition."),
        (f"- Playback: {sp}x speed of simulation time (shown on screen). The RTF on each tile is "
        "the computing speed of that recording (simulation time / wall time), not the playback "
        "speed."),
        f"- RTF measured on {env}{ver}; recorded {_span(dates)}.",
        ("- How to read: the header names the machine, the task and the conditions all tiles "
        "share; each tile's label names its own value of every condition that differs between "
        "the tiles (material, field, motion model and so on), defaults included. A tile that has ended holds its last frame, darkened."),
        f"- Camera: {cams}" + (" (each comparison is played once per camera)"
                               if len(vp.cameras) > 1 else "") + ".",
        "",
        "Chapters",
        *chapter_lines(vp),
        *([
            "",
            "Links",
            f"- Repository: {repo}",
            f"- Demo gallery: {repo}/blob/main/docs/gallery.md",
            f"- All conditions: {repo}/blob/main/docs/demo_videos.md",
        ] if repo else []),
        "",
        "---",
        "",
        vp.title_ja,
        "",
        (f"COARIA（建設機械の自動化のための研究用の土台。高速な建機シミュレーターを含む）の"
         f"デモ {vp.n_cells} 本を、{len(vp.chapters)} の比較に分けて並べた動画です。"),
        "- 建機のモデルは、デモのために作った架空の機械です。パラメータはおおよその値です。",
        ("- デモは物理の挙動と描画を確かめる紹介用で、デモの上位の制御は参照実装ではありません。条件ごとの"
        "調整はしていません。"),
        (f"- 動画はシミュレーション時刻の{ja_speed}で再生しています（画面に表示）。各タイルの RTF は"
         "その撮影の"
         "計算の速さ（シミュレーション時間 ÷ 実時間）で、再生速度ではありません。"),
        f"- RTF の計測: {env}{ver}。撮影 {ja_dates}。",
        ("- 見方: 上の帯に機械・作業・全タイル共通の条件、各タイルの左上に違う条件"
        "（材料・地形・運動モデルなど、タイルの間で違う条件はどのタイルにも値を書き、既定の値も省きません）。終わったタイルは最後の画面を暗くして止めています。"),
        f"- カメラ: {ja_cams}" + ("（各比較をカメラごとに 1 回ずつ再生）"
                                 if len(vp.cameras) > 1 else "") + "。",
        "- チャプターは上の一覧（Chapters）を見てください。画面の文字は英語です。",
        *([
            "",
            "リンク",
            f"- リポジトリ: {repo}",
            f"- デモのギャラリー: {repo}/blob/main/docs/gallery.ja.md",
            f"- 全条件の一覧: {repo}/blob/main/docs/demo_videos.ja.md",
        ] if repo else []),
    ]
    return "\n".join(out) + "\n"


def description_bytes(desc: str) -> int:
    """The length YouTube's 5000 limit is checked against: UTF-8 bytes (a Japanese character
    takes 3)."""
    return len(desc.encode("utf-8"))


def series_json(plans: list[VideoPlan], args: dict, commit: str | None) -> dict:
    return {
        "series_commit": commit,
        "args": args,
        "videos": [{
            "key": vp.key, "title": vp.title, "title_ja": vp.title_ja, "speed": vp.speed,
            "series_commit": commit,
            "cameras": vp.cameras, "total_s": round(vp.total_s, 3), "cells": vp.n_cells,
            "chapters": [{
                "title": ch.group.title, "kind": ch.group.kind,
                "start_s": round(ch.start_s, 3), "card_s": round(ch.grid_at - ch.card_at, 3),
                "grid_at": round(ch.grid_at, 3), "grid_s": round(ch.grid_s, 3),
                "shared": ch.group.shared, "axes": ch.group.axes,
                "cells": [{
                    "id": t.cell.id, "run": t.run.as_posix() if t.run else None,
                    "video": {k: p.as_posix() for k, p in t.videos.items()},
                    "video_s": {k: round(v, 3) for k, v in t.video_s.items()},
                    "rtf": t.rtf, "commit": t.commit, "recorded": t.recorded,
                    "state": t.state, "reasons": t.reasons, "label": t.label,
                    "tile": list(t.rect), "held_s": round(t.held_s, 3), "note": t.note,
                } for t in ch.tiles],
            } for ch in vp.chapters],
            "skipped": [{"id": c, "why": w} for c, w in vp.skipped],
        } for vp in plans],
    }


def git_head() -> str | None:
    try:
        return subprocess.run(["git", "-C", str(REPO), "rev-parse", "--short", "HEAD"],
                              capture_output=True, text=True, check=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return None


# ---------------------------------------------------------------- rendering


def _text_patch(lines: list[tuple[str, int, tuple[int, int, int], bool]], font: str | None,
                maxw: int, pad: int, bg: int = 160):
    """(rgb*alpha float32, 1-alpha float32) of a translucent box holding the lines
    [(text, size, colour, bold)], wrapped at maxw px."""
    import numpy as np
    from PIL import Image, ImageDraw

    probe = ImageDraw.Draw(Image.new("RGBA", (1, 1)))
    rows = []
    for text, size, col, bold in lines:
        f = yr._font(font, size, bold)
        for ln in yr._wrap(probe, text, f, max(8, maxw - 2 * pad)):
            rows.append((ln, f, col, probe.textbbox((0, 0), ln, font=f)[2], size))
    w = min(maxw, max(r[3] for r in rows) + 2 * pad)
    h = sum(round(r[4] * 1.25) for r in rows) + 2 * pad
    img = Image.new("RGBA", (int(w), int(h)), (0, 0, 0, bg))
    d = ImageDraw.Draw(img)
    y = pad
    for ln, f, col, _, size in rows:
        d.text((pad, y), ln, font=f, fill=(*col, 255))
        y += round(size * 1.25)
    a = np.asarray(img, dtype=np.float32) / 255.0
    alpha = a[..., 3:4]
    return a[..., :3] * 255.0 * alpha, 1.0 - alpha


def _blend(canvas, x: int, y: int, patch) -> None:
    import numpy as np

    pre, inv = patch
    H, W = canvas.shape[:2]
    h, w = min(pre.shape[0], H - y), min(pre.shape[1], W - x)
    if h <= 0 or w <= 0:
        return
    reg = canvas[y:y + h, x:x + w].astype(np.float32)
    canvas[y:y + h, x:x + w] = (reg * inv[:h, :w] + pre[:h, :w]).clip(0, 255).astype(np.uint8)


def static_canvas(ch: Chapter, vp: VideoPlan, cam: str, res: tuple[int, int],
                  font: str | None, m: dict):
    """The chapter's background as an RGB array: header band, dark empty slots."""
    import numpy as np
    from PIL import Image, ImageDraw

    W, H = res
    k = H / 1080
    hh = header_h(res)
    img = Image.new("RGB", res, (14, 17, 22))
    d = ImageDraw.Draw(img)
    d.rectangle((0, 0, W, hh), fill=(28, 34, 44))
    pad = round(20 * k)
    f1, f2 = yr._font(font, round(32 * k), True), yr._font(font, round(22 * k))
    fs, fn = yr._font(font, round(30 * k), True), yr._font(font, round(16 * k))
    cams = f"camera: {CAMERA_EN.get(cam, cam)}"
    if len(vp.cameras) > 1:
        cams += f" ({vp.cameras.index(cam) + 1}/{len(vp.cameras)})"
    sp, note = speed_text(vp.speed), "simulation time; RTF = computing speed, not playback speed"
    right_w = max(d.textlength(sp, font=fs), d.textlength(note, font=fn))
    left_w = int(W - 3 * pad - right_w)
    line1 = f"{header_title(ch.group, m)}  |  {cams}"
    while d.textlength(line1, font=f1) > left_w and f1.size > 10:
        f1 = yr._font(font, f1.size - 2, True)
    line2 = shared_text(ch.group, m)
    while d.textlength(line2, font=f2) > left_w and f2.size > 10:
        f2 = yr._font(font, f2.size - 2)
    d.text((pad, round(14 * k)), line1, font=f1, fill=(255, 255, 255))
    d.text((pad, round(56 * k)), line2, font=f2, fill=(205, 215, 225))
    d.text((W - pad - d.textlength(sp, font=fs), round(12 * k)), sp, font=fs,
           fill=(255, 214, 120))
    d.text((W - pad - d.textlength(note, font=fn), round(56 * k)), note, font=fn,
           fill=(190, 190, 190))
    n = len(ch.tiles)
    rects = grid_layout(n, res, hh, gap_px(res))
    c, r = grid_shape(n)
    if c * r > n:       # empty slots of the grid: dark panels
        w, h = rects[0][2], rects[0][3]
        x0, y0 = rects[0][0], rects[0][1]
        g = gap_px(res)
        for j in range(n, c * r):
            x, y = x0 + (j % c) * (w + g), y0 + (j // c) * (h + g)
            d.rectangle((x, y, x + w - 1, y + h - 1), fill=(24, 28, 34))
    return np.asarray(img, dtype=np.uint8).copy()


def tile_patches(t: Tile, res: tuple[int, int], font: str | None):
    """(label while playing, label once ended)."""
    k = res[1] / 1080
    size, small = max(9, round(22 * k)), max(8, round(18 * k))
    maxw, pad = int(t.rect[2] * 0.9), max(3, round(8 * k))
    rtf = f"RTF {t.rtf:.2f}" if t.rtf is not None else "RTF -"
    base = [(t.label, size, (255, 255, 255), True), (rtf, small, (255, 214, 120), False)]
    return (_text_patch(base, font, maxw, pad),
            _text_patch(base + [(ENDED, small, (255, 150, 150), False)], font, maxw, pad))


class TileReader:
    """The newest frame at or before a time, scaled into the tile (aspect kept)."""

    def __init__(self, path: Path, w: int, h: int, video_s: float):
        import av

        self.c = av.open(str(path))
        s = self.c.streams.video[0]
        s.thread_type = "AUTO"
        self.rate = float(s.average_rate or 20)
        self.frames = self.c.decode(s)
        self.fw, self.fh, self.ox, self.oy = yr.fit((s.width, s.height), (w, h))
        self.w, self.h, self.video_s = w, h, video_s
        self.cur = self.pending = None
        self.k = 0
        self.arr = self.dark = None

    def at(self, t: float):
        import numpy as np

        changed = False
        while True:
            if self.pending is None:
                self.pending = next(self.frames, None)
                if self.pending is None:
                    break
            ft = self.pending.time if self.pending.time is not None else self.k / self.rate
            if ft <= t + 1e-6 or self.cur is None:
                self.cur, self.pending = self.pending, None
                self.k += 1
                changed = True
                if ft > t + 1e-6:
                    break
            else:
                break
        if self.cur is None:
            raise ValueError("no frames")
        if changed or self.arr is None:
            img = self.cur.to_ndarray(format="rgb24", width=self.fw, height=self.fh)
            if (self.fw, self.fh) != (self.w, self.h):
                full = np.zeros((self.h, self.w, 3), np.uint8)
                full[self.oy:self.oy + self.fh, self.ox:self.ox + self.fw] = img
                img = full
            self.arr, self.dark = img, None
        ended = t >= self.video_s - 0.5 / self.rate and self.pending is None
        if ended:
            if self.dark is None:
                self.dark = (self.arr.astype(np.float32) * DARKEN).astype(np.uint8)
            return self.dark, True
        return self.arr, False

    def close(self):
        self.c.close()


def render_video(vp: VideoPlan, out: Path, series: dict, res: tuple[int, int], fps: float,
                 encoder: str, crf: int, font: str | None, m: dict) -> int:
    """Encode one video; returns the number of frames."""
    import numpy as np

    c, put, close = yr.open_encoder(out, res, fps, encoder, crf)
    env = series.get("environment") or ""
    try:
        def hold(img, a, b):
            arr = np.asarray(img, dtype=np.uint8)
            for _ in range(yr.frames_between(a, b, fps)):
                put(arr)

        if vp.chapters:
            hold(yr.card_image(vp.title, [
                (f"{vp.n_cells} demo recordings side by side in {len(vp.chapters)} comparisons "
                "(showcase; fictional machine models; nothing tuned)"),
                f"Playback: {speed_text(vp.speed)} of simulation time. RTF on each tile = "
                "computing speed, not playback speed" + (f" (measured on {env})" if env else "")],
                res, font), 0.0, vp.chapters[0].card_at)
        for ch in vp.chapters:
            labels = " | ".join(t.label for t in ch.tiles)
            cams = (", then ".join(CAMERA_EN.get(x, x) for x in vp.cameras) + " camera"
                    if len(vp.cameras) > 1 else "")
            hold(yr.card_image(ch.group.title, [f"{shared_text(ch.group, m)}",
                                                f"Tiles: {labels}"] + ([cams] if cams else []),
                               res, font), ch.card_at, ch.grid_at)
            patches = [tile_patches(t, res, font) for t in ch.tiles]
            for p, cam in enumerate(vp.cameras):
                canvas = static_canvas(ch, vp, cam, res, font, m)
                a = ch.grid_at + p * ch.pass_s
                b = a + ch.pass_s
                readers = [TileReader(t.videos[cam], t.rect[2], t.rect[3], t.video_s[cam])
                           for t in ch.tiles]
                try:
                    k0, k1 = round(a * fps), round(b * fps)
                    for kk in range(k0, k1):
                        ts = (kk / fps - a) * vp.speed
                        for t, rd, pt in zip(ch.tiles, readers, patches):
                            x, y, w, h = t.rect
                            arr, ended = rd.at(ts)
                            canvas[y:y + h, x:x + w] = arr
                            _blend(canvas, x + 4, y + 4, pt[1] if ended else pt[0])
                        put(canvas)
                finally:
                    for rd in readers:
                        rd.close()
            print(f"  {yr.fmt_time(ch.start_s)} {ch.group.title}: {len(ch.tiles)} tiles, "
                  f"{ch.grid_s:.1f} s", flush=True)
    except BaseException:
        c.close()
        raise
    return close()


# ---------------------------------------------------------------- main


def resolve_root(root: Path, cells: list[demo_manifest.Cell]) -> Path:
    """The folder that holds the cell folders: `root`, or its manifest subfolder (e.g.
    outputs/videos -> outputs/videos/demos) when the cells lie there."""
    ids = {c.id for c in cells}
    if root.is_dir() and any((root / i).is_dir() for i in ids):
        return root
    sub = root / Path(demo_manifest.load().get("root", "outputs/videos/demos")).name
    if sub.is_dir() and any((sub / i).is_dir() for i in ids):
        print(f"note: the cell folders are under {sub}; using it as --root", file=sys.stderr)
        return sub
    return root


def print_plan(vp: VideoPlan, root: Path, series: dict, desc: str) -> list[str]:
    """Print the plan of one video; returns its warnings."""
    warns = []
    lo, hi = series["target_min"]
    print(f"\n=== {vp.key}: {vp.title}")
    print(f"    {vp.title_ja}")
    print(f"    {vp.n_cells} cells, {len(vp.chapters)} chapters, {speed_text(vp.speed)}, cameras "
          f"{', '.join(vp.cameras)}: {yr.fmt_time(vp.total_s)} ({vp.total_s / 60:.1f} min)")
    for ch in vp.chapters:
        print(f"  {yr.fmt_time(ch.start_s)} {ch.group.title}  [{ch.group.kind}, "
              f"{len(ch.tiles)} tiles, {ch.grid_s:.1f} s]")
        print(f"        shared: {shared_text(ch.group, demo_manifest.load())}")
        for t in ch.tiles:
            lens = "/".join(f"{t.video_s[c]:.1f}" for c in vp.cameras)
            flag = "" if t.state == "ok" else f"  [stale: {', '.join(t.reasons)}]"
            rtf = f"{t.rtf:.2f}" if t.rtf is not None else "-"
            print(f"        {t.cell.id:44s} {t.label:34s} {lens:>11s} s"
                  f" held {t.held_s:5.1f} s  RTF {rtf:>5s}  {t.commit or '?'}"
                  f"  {t.run.relative_to(root).as_posix() if t.run else ''}{flag}"
                  + (f"  ({t.note})" if t.note else ""))
    probs = yr.chapter_problems([ch.start_s for ch in vp.chapters], vp.total_s)
    warns += [f"{vp.key}: chapters: {p}" for p in probs]
    if not lo <= vp.total_s / 60 <= hi:
        warns.append(f"{vp.key}: {vp.total_s / 60:.1f} min is outside {lo}-{hi} min")
    nb = description_bytes(desc)
    if nb > yr.DESCRIPTION_MAX:
        warns.append(f"{vp.key}: description.md is {nb} bytes in UTF-8 "
                     f"(> {yr.DESCRIPTION_MAX})")
    else:
        print(f"    description: {nb} bytes in UTF-8 (<= {yr.DESCRIPTION_MAX})")
    if "<" in desc or ">" in desc:
        warns.append(f"{vp.key}: description.md has '<' or '>' (YouTube refuses them)")
    for cid, why in vp.skipped:
        warns.append(f"{vp.key}: skipped {cid}: {why}")
    return warns


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--config", default=str(CONFIG))
    ap.add_argument("--videos", nargs="+", help="only these video keys (config order kept)")
    ap.add_argument("--root", default=None, help="recordings: the cell folders, or a folder "
                    "holding them under demos/ (default: root of configs/demos/manifest.toml)")
    ap.add_argument("--out-dir", "--out", dest="out_dir", default=str(OUT_DIR),
                    help="output folder (default outputs/youtube/series)")
    ap.add_argument("--res", type=yr._res, default=None, help="WxH (default [series].res)")
    ap.add_argument("--fps", type=float, default=None, help="output fps (default [series].fps)")
    ap.add_argument("--encoder", default="libx264", choices=("libx264", "h264_nvenc"))
    ap.add_argument("--crf", type=int, default=18)
    ap.add_argument("--font", default=None, help="a font file (.ttf/.ttc/.otf)")
    ap.add_argument("--texts-only", action="store_true",
                    help="write chapters.txt, description.md and series.json, do not encode")
    ap.add_argument("--repository", default=None,
                    help="repository URL for the links (default [series].repository)")
    ap.add_argument("--dry-run", action="store_true",
                    help="print the plan, chapters, minutes; nothing rendered or written")
    ap.add_argument("--check", action="store_true",
                    help="check the config and that every cell is in one video; no recordings")
    args = ap.parse_args(argv)
    m = demo_manifest.load()
    try:
        cfg = load_config(Path(args.config))
        by_video, skipped = assign(cfg, list(demo_manifest.cells()), m)
        keys = [v["key"] for v in cfg["video"]]
        unknown = set(args.videos or ()) - set(keys)
        if unknown:
            raise ConfigError(f"--videos: unknown {sorted(unknown)} (videos: {keys})")
    except ConfigError as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    series = cfg["series"]
    if args.check:
        for v in cfg["video"]:
            gs = group_cells(by_video[v["key"]], v, m, int(series["max_tiles"]),
                             series.get("chapter_order", KINDS))
            print(f"{v['key']}: {len(by_video[v['key']])} cells, {len(gs)} groups")
        n = sum(len(x) for x in by_video.values())
        print(f"ok: {n} cells in {len(by_video)} videos" + (
            f"; {len(skipped)} left out: {skipped}" if skipped else ""))
        return 0
    res = args.res or tuple(series["res"])
    fps = args.fps or float(series["fps"])
    series = {**series, "res": list(res)}
    if args.repository is not None:
        series = {**series, "repository": args.repository}
    root = Path(args.root) if args.root else REPO / m.get("root", "outputs/videos/demos")
    root = root if root.is_absolute() else REPO / root
    root = resolve_root(root, [c for cs in by_video.values() for c in cs])
    out_dir = Path(args.out_dir)
    out_dir = out_dir if out_dir.is_absolute() else REPO / out_dir
    plans, warns, descs = [], [], {}
    for v in cfg["video"]:
        if args.videos and v["key"] not in args.videos:
            continue
        mine = {c.id for c in by_video[v["key"]]}
        vp = plan_video(v, by_video[v["key"]], series, root, m,
                        skipped=[s for s in skipped if s[0] in mine])
        descs[vp.key] = description(vp, series)
        warns += print_plan(vp, root, series, descs[vp.key])
        plans.append(vp)
    tot = sum(vp.total_s for vp in plans)
    print(f"\n{len(plans)} videos, {sum(vp.n_cells for vp in plans)} cells, "
          f"{sum(len(vp.chapters) for vp in plans)} chapters, {tot / 60:.1f} min in all at "
          f"{res[0]}x{res[1]} {fps:g} fps ({round(tot * fps)} frames), {args.encoder}")
    if skipped:
        print(f"left out of every video: {skipped}")
    if plans and not str(series.get("repository") or "").strip():
        warns.append("[series].repository is empty: the descriptions have no Links block")
    for w in warns:
        print(f"WARNING {w}", file=sys.stderr)
    if args.dry_run:
        return 0
    font = None
    if not args.texts_only:
        font = yr.find_font(args.font)
        if font is None:
            print("error: no font found; give --font", file=sys.stderr)
            return 1
        print(f"font: {font}")
    meta = {k: (list(v) if isinstance(v, tuple) else v) for k, v in vars(args).items()}
    meta.update(root=root.as_posix(), res=list(res), fps=fps)
    sj = out_dir / "series.json"
    old = json.loads(sj.read_text(encoding="utf-8")) if sj.exists() else {"videos": []}
    for vp in plans:
        d = out_dir / vp.key
        n = None
        if not args.texts_only:
            print(f"\n{vp.key}: rendering {d / 'video.mp4'}")
            n = render_video(vp, d / "video.mp4", series, res, fps, args.encoder, args.crf,
                             font, m)
        d.mkdir(parents=True, exist_ok=True)
        (d / "chapters.txt").write_text("\n".join(chapter_lines(vp)) + "\n", encoding="utf-8")
        (d / "description.md").write_text(descs[vp.key], encoding="utf-8")
        new = series_json([vp], meta, git_head())
        kept = [x for x in old.get("videos", []) if x["key"] != vp.key]
        order = {v["key"]: i for i, v in enumerate(cfg["video"])}
        old = {**new, "videos": sorted(kept + new["videos"], key=lambda x: order.get(x["key"], 99))}
        sj.write_text(json.dumps(old, ensure_ascii=False, indent=1), encoding="utf-8")
        print(f"wrote {d / 'video.mp4'} ({n} frames), chapters.txt, description.md, series.json"
              if n is not None else f"wrote {d}/chapters.txt, description.md, series.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
