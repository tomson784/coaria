"""Render-quality comparison images for the docs (cad_wl, the soil dig of scripts/run_dig.py).

  env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/docs_figures/render_compare.py [quality] [raytrace]
      [--compose-only] [--runs-dir DIR]

Figures:

  quality   docs/images/render_quality_presets.jpg (manual.md 5.4).
            Three runs  run_dig.py --machine cad_wl --cameras side,chase --seconds 12 --no-plots
            --quality {fast,balanced,camera} --tag q_<name>; the frame_crowd.png of each run
            (1280x360, side | chase) stacked top to bottom fast / balanced / camera -> 1280x1080.
  raytrace  docs/images/raytrace_compare.jpg (manual.md 5.5). GPU + OptiX: set
            COARIA_OPTIX_DIR on WSL2 (manual.md 5.5). Five runs  run_dig.py --machine cad_wl
            --cameras side --seconds 10 --no-plots with --quality camera (tag rt_photo) and
            --renderer raytracer --quality camera --quality-set spp=16 / spp=64 / spp=256 /
            spp=64,denoise=0
            (tags rt_spp16, rt_spp64, rt_spp256, rt_spp64nd); the frame_crowd.png of each run
            (640x360) tiled 2 columns x 3 rows in that order, last tile empty -> 1280x1080.

No name: both figures. Each tile gets a black label box at the top left with the formal names
(`rasterizer / fast|balanced|camera`, `raytracer / camera spp16|64|256`, `... no denoise`).
Every run has the run_dig.py defaults otherwise: soil, --motion dynamic, physics on the CPU
(--device cpu), the rigid grain pool on (60 grains for soil).

The runs go one at a time through subprocess (Genesis, GPU) into --runs-dir (default
outputs/docs_shots/render_compare/, git-ignored), as <runs-dir>/cad_wl_soil_<tag>/. With
--compose-only nothing is run and the images are composed from the frames already in --runs-dir
(for instance the --out of runs made by hand with the commands above).

Each run is one simulation (one run per tile, not an average). Only the public model cad_wl.
"""
from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time
from pathlib import Path

from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
IMAGES = ROOT / "docs" / "images"
DEFAULT_RUNS = ROOT / "outputs" / "docs_shots" / "render_compare"
JPEG_QUALITY = 88

QUALITY_RUNS = [  # (tag, label, extra args)
    ("q_fast", "rasterizer / fast", ["--quality", "fast"]),
    ("q_balanced", "rasterizer / balanced", ["--quality", "balanced"]),
    ("q_photo", "rasterizer / camera", ["--quality", "camera"]),
]
QUALITY_COMMON = ["--cameras", "side,chase", "--seconds", "12"]

RT = ["--renderer", "raytracer", "--quality", "camera"]
RAYTRACE_RUNS = [  # the tags (q_photo, rt_photo, rt_*) only name the run directories
    ("rt_photo", "rasterizer / camera", ["--quality", "camera"]),
    ("rt_spp16", "raytracer / camera spp16", [*RT, "--quality-set", "spp=16"]),
    ("rt_spp64", "raytracer / camera spp64", [*RT, "--quality-set", "spp=64"]),
    ("rt_spp256", "raytracer / camera spp256", [*RT, "--quality-set", "spp=256"]),
    ("rt_spp64nd", "raytracer / camera spp64 no denoise",
     [*RT, "--quality-set", "spp=64,denoise=0"]),
]
RAYTRACE_COMMON = ["--cameras", "side", "--seconds", "10"]


def _font(size: int):
    for p in ("/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
              "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf"):
        if Path(p).exists():
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def _label(img: Image.Image, text: str, x: int, y: int) -> None:
    d = ImageDraw.Draw(img)
    f = _font(13)
    w = max(118, int(d.textlength(text, font=f)) + 14)
    d.rectangle([x, y, x + w, y + 20], fill=(0, 0, 0))
    d.text((x + 6, y + 3), text, fill=(255, 255, 255), font=f)


def _frame(runs: Path, tag: str) -> Image.Image:
    p = runs / f"cad_wl_soil_{tag}" / "frame_crowd.png"
    if not p.exists():
        sys.exit(f"missing {p} (run without --compose-only, or point --runs-dir at the runs)")
    return Image.open(p).convert("RGB")


def _run(runs: Path, tag: str, extra: list[str], common: list[str]) -> None:
    cmd = [sys.executable, str(ROOT / "scripts" / "run_dig.py"), "--machine", "cad_wl",
           *common, "--no-plots", *extra, "--tag", tag, "--out", str(runs)]
    env = dict(os.environ)
    env["PYTHONPATH"] = str(ROOT / "src")
    print("+", " ".join(cmd), flush=True)
    t0 = time.monotonic()
    subprocess.run(cmd, check=True, cwd=ROOT, env=env)
    print(f"  {tag}: {time.monotonic() - t0:.0f} s wall", flush=True)


def compose_quality(runs: Path) -> Path:
    tiles = [(_frame(runs, tag), label) for tag, label, _ in QUALITY_RUNS]
    w, h = tiles[0][0].size
    out = Image.new("RGB", (w, h * len(tiles)), (20, 20, 20))
    for i, (im, label) in enumerate(tiles):
        out.paste(im.resize((w, h)), (0, i * h))
        _label(out, label, 4, i * h + 4)
    dst = IMAGES / "render_quality_presets.jpg"
    out.save(dst, quality=JPEG_QUALITY, optimize=True)
    return dst


def compose_raytrace(runs: Path) -> Path:
    tiles = [(_frame(runs, tag), label) for tag, label, _ in RAYTRACE_RUNS]
    w, h = tiles[0][0].size
    cols, rows = 2, 3
    out = Image.new("RGB", (w * cols, h * rows), (20, 20, 20))
    for i, (im, label) in enumerate(tiles):
        x, y = (i % cols) * w, (i // cols) * h
        out.paste(im.resize((w, h)), (x, y))
        _label(out, label, x + 4, y + 4)
    dst = IMAGES / "raytrace_compare.jpg"
    out.save(dst, quality=JPEG_QUALITY, optimize=True)
    return dst


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("names", nargs="*", metavar="{quality,raytrace}")
    ap.add_argument("--compose-only", action="store_true", help="do not run Genesis")
    ap.add_argument("--runs-dir", type=Path, default=DEFAULT_RUNS)
    a = ap.parse_args()
    names = a.names or ["quality", "raytrace"]
    bad = [n for n in names if n not in ("quality", "raytrace")]
    if bad:
        ap.error(f"unknown figure {bad}; choose from quality, raytrace")
    for name in names:
        specs, common, compose = {
            "quality": (QUALITY_RUNS, QUALITY_COMMON, compose_quality),
            "raytrace": (RAYTRACE_RUNS, RAYTRACE_COMMON, compose_raytrace),
        }[name]
        if not a.compose_only:
            a.runs_dir.mkdir(parents=True, exist_ok=True)
            for tag, _, extra in specs:
                _run(a.runs_dir, tag, extra, common)
        dst = compose(a.runs_dir)
        print(f"{name}: wrote {dst.relative_to(ROOT)} ({dst.stat().st_size // 1024} KB)")


if __name__ == "__main__":
    main()
