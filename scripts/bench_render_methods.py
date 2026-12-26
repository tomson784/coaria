"""Real-time capability of each rendering method in one common scene (one method per process).

  # rasterizer presets and the LuisaRender ray tracer (project venv)
  PYTHONPATH=src .venv/bin/python scripts/bench_render_methods.py --method raster --quality fast
  COARIA_OPTIX_DIR=... PYTHONPATH=src .venv/bin/python scripts/bench_render_methods.py --method luisa --spp 64
  # Nyx (separate venv: gs-nyx-plugin needs numpy<2.4, the project pins 2.5.5)
  PYTHONPATH=src .venv-nyx/bin/python scripts/bench_render_methods.py --method nyx --nyx-mode fast --spp 16

Scene (the same for every method): ground plane, a static terrain-like mesh (rigid, fixed,
`--faces` triangles, one soil colour), the wheel loader cad_wl (free base, boom and bucket
moved every frame), 12 falling boxes ("rocks"). Sun from the `balanced` preset direction.
Loop: `--frames` camera frames at `--camera-hz` with physics at 100 Hz in between; per frame the
times of the physics steps, the render of all cameras (image as a CPU array, i.e. including the
GPU->CPU copy) and, for the rasterizer / LuisaRender presets, the COARIA sensor model.
`rtf_est` = frame period / (physics + render + post) per frame (no ROS, no video writing).
Not covered: COARIA's dynamic display meshes (T0 terrain, loads) - Nyx has no path for them
; the static mesh stands in for their geometry.
Writes one JSON line (and appends it to `--csv`) plus the last frame of camera 0 as PNG.
"""
import argparse
import csv
import json
import statistics
import time
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--method", required=True, choices=["raster", "luisa", "nyx"])
ap.add_argument("--quality", default="fast", help="raster: fast|balanced|camera")
ap.add_argument("--nyx-mode", default="fast", choices=["forward", "fast", "ref"])
ap.add_argument("--spp", type=int, default=16, help="luisa / nyx samples per pixel")
ap.add_argument("--denoise", type=int, default=1)
ap.add_argument("--res", default="640x360")
ap.add_argument("--cameras", type=int, default=1, help="1..4")
ap.add_argument("--frames", type=int, default=60)
ap.add_argument("--warmup", type=int, default=5)
ap.add_argument("--camera-hz", type=float, default=20.0)
ap.add_argument("--faces", type=int, default=32768)
ap.add_argument("--out", default="outputs/experiments/render_methods")
ap.add_argument("--csv", default="")
ap.add_argument("--tag", default="")
args = ap.parse_args()

import genesis as gs
import trimesh

from coaria.robots.nyx_urdf import srgb_to_linear, write_nyx_urdf
from coaria.robots.wheel_loader import MODELS

out = Path(args.out)
out.mkdir(parents=True, exist_ok=True)
w, h = (int(x) for x in args.res.split("x"))
PHYS_DT = 0.01
substeps = max(1, round(1.0 / args.camera_hz / PHYS_DT))

# --- static terrain-like mesh (written once, loaded as a fixed rigid mesh) ------------------
n = max(1, int(np.sqrt(args.faces / 2)))
xs = np.linspace(-12, 12, n + 1)
gx, gy = np.meshgrid(xs, xs)
gz = 0.6 * np.sin(0.45 * gx) * np.cos(0.35 * gy) + 0.6
tri = []
for i in range(n):
    for j in range(n):
        a = i * (n + 1) + j
        tri += [[a, a + 1, a + n + 2], [a, a + n + 2, a + n + 1]]
terrain_obj = out / f"terrain_{2 * n * n}.obj"
if not terrain_obj.exists():
    trimesh.Trimesh(np.column_stack([gx.ravel() + 22.0, gy.ravel(), gz.ravel()]), np.array(tri),
                    process=False).export(terrain_obj)

# --- scene per method ------------------------------------------------------------------------
gs.init(backend=gs.cpu, logging_level="warning")
SUN_DIR = None
cam_poses = [((-9, -9, 5), (0, 0, 1.2)), ((12, -10, 6), (14, 0, 0.5)),
             ((0, 12, 4), (0, 0, 1.0)), ((30, 14, 9), (20, 0, 0.5))][:max(1, min(4, args.cameras))]
pipe = None
if args.method in ("raster", "luisa"):
    from coaria.backends.render_setup import (
        CameraPipeline,
        camera_kwargs,
        render_res,
        scene_kwargs,
        vis_options,
    )
    from coaria.rendering import render_quality
    q = (render_quality(args.quality) if args.method == "raster"
         else render_quality("camera", renderer="raytracer", spp=args.spp,
                             denoise=bool(args.denoise)))
    SUN_DIR = q.sun.direction() if q.sun is not None else None
    sc = gs.Scene(show_viewer=False, sim_options=gs.options.SimOptions(dt=PHYS_DT),
                  vis_options=vis_options(q), **scene_kwargs(q))
    rw, rh = render_res(q, (w, h))
    pipe = CameraPipeline(q, [f"c{k}" for k in range(len(cam_poses))])
else:
    import gs_nyx.nyx_py_renderer as npr
    import gs_nyx.nyx_py_sdk as nps
    from gs_nyx_plugin.nyx_camera_options import NyxCameraOptions

    from coaria.rendering import render_quality
    q = render_quality("balanced")
    SUN_DIR = q.sun.direction()
    sc = gs.Scene(show_viewer=False, sim_options=gs.options.SimOptions(dt=PHYS_DT))
    rw, rh = w, h

def srgb(*c):
    """Surface colour: Nyx takes linear values, the other renderers the sRGB values."""
    return tuple(srgb_to_linear(x) for x in c) if args.method == "nyx" else c


sc.add_entity(gs.morphs.Plane())
sc.add_entity(gs.morphs.Mesh(file=str(terrain_obj), fixed=True, collision=False),
              surface=gs.surfaces.Rough(color=srgb(0.55, 0.45, 0.33)))
spec = MODELS["cad_wl"]
urdf = spec.urdf_path(out / "urdf")
if args.method == "nyx":
    urdf = write_nyx_urdf(urdf, linear_colors=True)  # one visual per link, linear colours
robot = sc.add_entity(gs.morphs.URDF(file=str(urdf),
                                     pos=(0, 0, spec.spawn_height),
                                     merge_fixed_links=False))  # Nyx needs unmerged links
rng = np.random.default_rng(0)
for k in range(12):
    sc.add_entity(gs.morphs.Box(pos=(4 + rng.uniform(-2, 2), rng.uniform(-3, 3), 1.5 + 0.4 * k),
                                size=tuple(rng.uniform(0.3, 0.8, 3))),
                  surface=gs.surfaces.Rough(color=srgb(0.45, 0.43, 0.40)))

cams = []
for k, (pos, look) in enumerate(cam_poses):
    if args.method == "nyx":
        sky = nps.EnvironmentMapAsset()
        sky.tint = nps.float3(*(c * 1.0 for c in q.sky_rgb))
        mode = {"forward": npr.ERenderMode.Forward, "fast": npr.ERenderMode.FastPathTracer,
                "ref": npr.ERenderMode.RefPathTracer}[args.nyx_mode]
        cams.append(sc.add_sensor(NyxCameraOptions(
            res=(rw, rh), pos=pos, lookat=look, fov=50.0, spp=args.spp,
            denoise=bool(args.denoise), render_mode=mode, far=1000.0,
            lights=[{"type": "directional", "dir": tuple(float(x) for x in SUN_DIR),
                     "color": tuple(q.sun.color), "intensity": 10.0}],
            env_maps=(sky,))))
    else:
        cams.append(sc.add_camera(res=(rw, rh), pos=pos, lookat=look, fov=50,
                                  **camera_kwargs(q)))
t0 = time.perf_counter()
sc.build()
build_s = time.perf_counter() - t0
boom = robot.get_joint(spec.boom_joint).dofs_idx_local[0]
bucket = robot.get_joint(spec.bucket_joint).dofs_idx_local[0]


def render_all():
    """Images of every camera as CPU uint8 arrays; returns (render_ms, post_ms, image of cam 0).
    Rasterizer / LuisaRender: CameraPipeline.render (render + depth if the sensor model needs
    it + sensor model); its post time is split off."""
    t1 = time.perf_counter()
    post0 = pipe.post_ms if pipe is not None else 0.0
    imgs = []
    for i, c in enumerate(cams):
        if args.method == "nyx":
            rgb = c.read().rgb  # renders on read when stale
            # no batch dimension when the scene is built without n_envs
            imgs.append((rgb[0] if rgb.ndim == 4 else rgb).cpu().numpy())
        else:
            imgs.append(pipe.render(f"c{i}", c, force_render=True))
    total = 1e3 * (time.perf_counter() - t1)
    post_ms = (pipe.post_ms - post0) if pipe is not None else 0.0
    return total - post_ms, post_ms, imgs[0]


phys, ren, post = [], [], []
img = None
for k in range(args.warmup + args.frames):
    t1 = time.perf_counter()
    s = k * substeps * PHYS_DT
    robot.set_dofs_position(np.array([0.3 * np.sin(0.8 * s), 0.4 * np.sin(1.1 * s)]),
                            [boom, bucket])
    for _ in range(substeps):
        sc.step()
    p_ms = 1e3 * (time.perf_counter() - t1)
    r_ms, q_ms, img = render_all()
    if k >= args.warmup:
        phys.append(p_ms)
        ren.append(r_ms)
        post.append(q_ms)
label = (f"raster_{args.quality}" if args.method == "raster" else
         f"luisa_spp{args.spp}" if args.method == "luisa" else f"nyx_{args.nyx_mode}_spp{args.spp}")
if not args.denoise and args.method != "raster":
    label += "_nodenoise"
label += args.tag
from PIL import Image

Image.fromarray(np.ascontiguousarray(img[..., :3]).astype(np.uint8)).save(
    out / f"{label}_{args.res}_c{len(cams)}.png")
period_ms = 1e3 / args.camera_hz
per_frame = [a + b + c for a, b, c in zip(phys, ren, post, strict=True)]
row = {
    "method": label, "res": args.res, "render_res": f"{rw}x{rh}", "cameras": len(cams),
    "frames": args.frames, "build_s": round(build_s, 1),
    "physics_ms": round(statistics.median(phys), 1),
    "render_ms_median": round(statistics.median(ren), 1),
    "render_ms_p90": round(float(np.percentile(ren, 90)), 1),
    "post_ms": round(statistics.median(post), 1),
    "frame_ms_median": round(statistics.median(per_frame), 1),
    "rtf_est": round(period_ms / statistics.median(per_frame), 2),
    "max_camera_hz_render_only": round(1e3 / statistics.median(ren), 1),
}
print(json.dumps(row), flush=True)
if args.csv:
    p = Path(args.csv)
    new = not p.exists()
    p.parent.mkdir(parents=True, exist_ok=True)
    with open(p, "a", newline="") as f:
        wr = csv.DictWriter(f, fieldnames=list(row))
        if new:
            wr.writeheader()
        wr.writerow(row)
