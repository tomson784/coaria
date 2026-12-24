"""Ray tracer cost breakdown: time per frame against spp, denoising and a mirrored
display mesh updated every frame, in one static scene (no physics stepping).

  COARIA_OPTIX_DIR=... PYTHONPATH=src .venv/bin/python scripts/bench_raytrace.py \
      [--res 640x360] [--frames 20] [--faces 32768] [--csv docs/bench/raytrace_breakdown.csv]

Scene: ground plane, a box, and a terrain-like mirrored mesh (`--faces` triangles, vertex
colours, gently waving). One camera per (spp, denoise) pair, rendered in turn. Per pair two
modes: `static` (mesh unchanged) and `update` (RayTraceMirror.set every frame, as a moving
terrain / load would). Reported: median and p90 of `cam.render` wall time, ms, plus the
`RayTraceMirror.set` time in update mode. The first render of each camera is a warm-up.
"""
import argparse
import csv
import statistics
import time
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--res", default="640x360")
ap.add_argument("--frames", type=int, default=20)
ap.add_argument("--faces", type=int, default=32768, help="mirrored mesh triangles (even)")
ap.add_argument("--spp", default="1,16,64,256")
ap.add_argument("--csv", default="")
args = ap.parse_args()

import genesis as gs
import trimesh

from coaria.backends.raytrace_mirror import RayTraceMirror
from coaria.backends.render_setup import camera_kwargs, scene_kwargs
from coaria.rendering import render_quality

w, h = (int(x) for x in args.res.split("x"))
spps = [int(s) for s in args.spp.split(",")]
gs.init(backend=gs.cpu, logging_level="warning")
q0 = render_quality("camera", renderer="raytracer")
sc = gs.Scene(show_viewer=False, **scene_kwargs(q0))
sc.add_entity(gs.morphs.Plane())
sc.add_entity(gs.morphs.Box(pos=(0, 0, 0.75), size=(1.5, 1.5, 1.5)),
              surface=gs.surfaces.Rough(color=(0.9, 0.6, 0.1)))
cams = {}
for spp in spps:
    for dn in (True, False):
        q = render_quality("camera", renderer="raytracer", spp=spp, denoise=dn)
        cams[(spp, dn)] = sc.add_camera(res=(w, h), pos=(14, -14, 9), lookat=(0, 0, 0.5), fov=45,
                                        **camera_kwargs(q))
t0 = time.perf_counter()
sc.build()
build_s = time.perf_counter() - t0

n = max(1, int(np.sqrt(args.faces / 2)))  # n x n quads, 2 triangles each
xs = np.linspace(-12, 12, n + 1)
gx, gy = np.meshgrid(xs, xs)
faces = []
for i in range(n):
    for j in range(n):
        a = i * (n + 1) + j
        faces += [[a, a + 1, a + n + 2], [a, a + n + 2, a + n + 1]]
faces = np.array(faces)
rng = np.random.default_rng(0)
base = np.array([150, 125, 95]) + rng.integers(-25, 26, (len(gx.ravel()), 3))
colors = np.column_stack([np.clip(base, 0, 255), np.full(len(base), 255)]).astype(np.uint8)


def terrain(t: float):
    z = 0.4 * np.sin(0.5 * gx + t) * np.cos(0.4 * gy) + 0.02
    m = trimesh.Trimesh(np.column_stack([gx.ravel(), gy.ravel(), z.ravel()]), faces, process=False)
    m.visual.vertex_colors = colors
    return m


mirror = RayTraceMirror(sc)
mirror.set("terrain", terrain(0.0))
rows = []
for (spp, dn), cam in cams.items():
    t1 = time.perf_counter()
    cam.render(force_render=True)  # warm-up (first frame of this camera)
    warm_ms = 1e3 * (time.perf_counter() - t1)
    for mode in ("static", "update"):
        ren, upd = [], []
        for k in range(args.frames):
            if mode == "update":
                t1 = time.perf_counter()
                mirror.set("terrain", terrain(0.1 * (k + 1)))
                upd.append(1e3 * (time.perf_counter() - t1))
            t1 = time.perf_counter()
            cam.render(force_render=True)
            ren.append(1e3 * (time.perf_counter() - t1))
        rows.append({
            "res": args.res, "faces": len(faces), "spp": spp, "denoise": int(dn), "mode": mode,
            "render_ms_median": round(statistics.median(ren), 1),
            "render_ms_p90": round(float(np.percentile(ren, 90)), 1),
            "mirror_set_ms_median": round(statistics.median(upd), 1) if upd else 0.0,
            "warmup_ms": round(warm_ms), "frames": args.frames,
        })
        print(rows[-1], flush=True)
print(f"build_s {build_s:.1f}")
if args.csv:
    Path(args.csv).parent.mkdir(parents=True, exist_ok=True)
    with open(args.csv, "w", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(rows[0]))
        wr.writeheader()
        wr.writerows(rows)
