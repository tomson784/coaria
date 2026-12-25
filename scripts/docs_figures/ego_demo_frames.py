"""Docs figures from the forward-facing robot ego camera ("ego") demo videos (no Genesis run, CPU only).

The videos come from the demo commands below (outputs/videos/ego/<run>/, not in git); this script
only picks frames and tiles them:

  run_dig.py --machine cad_wl --material soil --plant cad --render async \
      --cameras ego,chase,side,cab --no-plots --out <O>/dig_cad_wl_soil
  run_truck_loading.py --machine cad_wl --truck cad_truck --plant cad --render async \
      --cameras ego,truck_side,chase,bed --out <O>/truck_loading_cad_wl
  run_site.py --machine cad_backhoe --cameras ego,side,cab,overview --out <O>/site_cad_backhoe
  run_site.py --machine cad_dozer --cameras ego,side,chase,overview --out <O>/site_cad_dozer
  run_site.py --machine cad_truck --cameras ego,side,chase,overview --out <O>/site_cad_truck
  run_fleet.py --models cad --cameras overview,ego_excavator,ego_loader,ego_truck_b \
      --out <O>/fleet_cad

  .venv/bin/python scripts/docs_figures/ego_demo_frames.py [--videos <O>]

-> docs/images/algorithms/ego_demo_views.jpg (ego of each machine in its demo),
   docs/images/algorithms/ego_fleet_grid.jpg (fleet grid: overview + three ego cameras).
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

import imageio.v3 as iio
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
from genesis_shots import IMAGES, ROOT, label, save_jpeg, tile

FPS = 20.0
# (video relative to --videos, time [s], label)
VIEWS = (
    ("dig_cad_wl_soil/cad_wl_soil/dig_ego.mp4", 8.7, "cad_wl  dig (lift)"),
    ("truck_loading_cad_wl/cad_wl_crushed_stone/load_ego.mp4", 27.5, "cad_wl  dump into truck"),
    ("site_cad_backhoe/cad_backhoe/site_ego.mp4", 19.9, "cad_backhoe  dig"),
    ("site_cad_dozer/cad_dozer/site_ego.mp4", 5.5, "cad_dozer  push"),
    ("site_cad_truck/cad_truck/site_ego.mp4", 0.0, "cad_truck  to conveyor"),
    ("fleet_cad/fleet_ego_excavator.mp4", 87.1, "fleet  backhoe  load truck A"),
)
FLEET_GRID = ("fleet_cad/fleet_grid.mp4", 17.4)


def frame_at(path: Path, t: float) -> Image.Image:
    return Image.fromarray(iio.imread(path, index=round(t * FPS)))


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--videos", default=str(ROOT / "outputs" / "videos" / "ego"))
    v = Path(ap.parse_args().videos)
    ims = [label(frame_at(v / p, t), f"ego  {txt}  t={t:.1f}s", 24) for p, t, txt in VIEWS]
    save_jpeg(tile(ims, 3), IMAGES / "algorithms" / "ego_demo_views.jpg")
    p, t = FLEET_GRID
    g = frame_at(v / p, t)
    w, h = g.width // 2, g.height // 2
    names = ("overview", "ego_excavator", "ego_loader", "ego_truck_b")
    quads = [label(g.crop(((i % 2) * w, (i // 2) * h, (i % 2 + 1) * w, (i // 2 + 1) * h)),
                   f"{n}  t={t:.1f}s", 24) for i, n in enumerate(names)]
    save_jpeg(tile(quads, 2), IMAGES / "algorithms" / "ego_fleet_grid.jpg")


if __name__ == "__main__":
    main()
