"""EXPERIMENTAL: cost of changing terrain / load meshes in Nyx (coaria.backends.nyx_mirror).

  PYTHONPATH=src ../venv-nyx/bin/python scripts/bench_nyx_mirror.py --faces 32768

Scene: ground plane, the wheel loader cad_wl (fixed), a terrain grid that is dug a little deeper
every frame and a load heap whose number of faces changes every frame. Both are COARIA-style
trimesh objects with vertex colours, passed through `NyxMirror.set`. Two phases, medians per
camera frame: `still` (no mesh changes), `update` (both change; `set_ms` is the CPU conversion,
`render_ms` includes the upload and the image as a CPU array). Physics is not timed.
Writes one JSON line and PNGs, with the rasterizer's view of the same final meshes to compare.
"""
import argparse
import json
import statistics
import time
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--faces", type=int, default=32768)
ap.add_argument("--spp", type=int, default=16)
ap.add_argument("--res", default="640x480")
ap.add_argument("--frames", type=int, default=60)
ap.add_argument("--out", default="outputs/experiments/nyx_mirror")
args = ap.parse_args()

import genesis as gs
import gs_nyx.nyx_py_renderer as npr
import gs_nyx.nyx_py_sdk as nps
import trimesh
from gs_nyx_plugin.nyx_camera_options import NyxCameraOptions
from PIL import Image

from coaria.backends.nyx_mirror import NyxMirror
from coaria.rendering import render_quality
from coaria.robots.nyx_urdf import write_nyx_urdf
from coaria.robots.wheel_loader import MODELS

out = Path(args.out)
out.mkdir(parents=True, exist_ok=True)
w, h = (int(x) for x in args.res.split("x"))

n = int(np.sqrt(args.faces / 2))
gx, gy = np.meshgrid(np.linspace(3, 15, n + 1), np.linspace(-6, 6, n + 1))
i, j = np.meshgrid(np.arange(n), np.arange(n), indexing="ij")
a = (i * (n + 1) + j).ravel()
quad = np.stack([a, a + 1, a + n + 2, a, a + n + 2, a + n + 1], 1).reshape(-1, 3)
z0 = 0.5 + 1.2 * np.exp(-((gx - 9) ** 2 + gy ** 2) / 12)


def terrain(depth: float):
    """Soil heap with a pit of `depth` (m); dug cells are darker."""
    pit = depth * np.exp(-((gx - 7) ** 2 + gy ** 2) / 1.5)
    k = np.clip(pit / 0.5, 0, 1).ravel()[:, None]
    col = (1 - k) * np.array([180, 145, 100]) + k * np.array([95, 65, 40])
    return trimesh.Trimesh(np.column_stack([gx.ravel(), gy.ravel(), (z0 - pit).ravel()]), quad,
                           vertex_colors=col.astype(np.uint8), process=False)


def load(k: int):
    """Red cone with 24 to 63 sides: the number of faces changes from frame to frame."""
    m = trimesh.creation.cone(radius=0.9, height=0.8, sections=24 + k % 40)
    m.visual.vertex_colors = np.tile([200, 40, 30, 255], (len(m.vertices), 1)).astype(np.uint8)
    return m


LOAD_T = np.eye(4)
LOAD_T[:3, 3] = (1.0, -5.0, 0.0)

gs.init(backend=gs.cpu, logging_level="warning")
q = render_quality("balanced")
sc = gs.Scene(show_viewer=False, rigid_options=gs.options.RigidOptions(enable_collision=False))
sc.add_entity(gs.morphs.Plane())
spec = MODELS["cad_wl"]
sc.add_entity(gs.morphs.URDF(
    file=str(write_nyx_urdf(spec.urdf_path(out / "urdf"), linear_colors=True)),
    pos=(0, 0, spec.spawn_height), merge_fixed_links=False, fixed=True, collision=False))
view = {"pos": (-4, -13, 8), "lookat": (4.5, 0, 0.5), "fov": 45.0}
sky = nps.EnvironmentMapAsset()
sky.tint = nps.float3(*q.sky_rgb)
cam = sc.add_sensor(NyxCameraOptions(
    res=(w, h), spp=args.spp, denoise=True, render_mode=npr.ERenderMode.FastPathTracer,
    far=1000.0, env_maps=(sky,),
    lights=[{"type": "directional", "dir": tuple(float(x) for x in q.sun.direction()),
             "color": tuple(q.sun.color), "intensity": 10.0}], **view))
ref = sc.add_camera(res=(w, h), debug=True, **view)  # debug: draws the debug meshes
first = terrain(0.0)
mirror = NyxMirror({"terrain": len(first.faces), "load": 256}, out)
with mirror.building():
    sc.build()


def frame():
    sc.step()
    t = time.perf_counter()
    rgb = cam.read().rgb
    img = (rgb[0] if rgb.ndim == 4 else rgb).cpu().numpy()
    return 1e3 * (time.perf_counter() - t), img


def save(name, img):
    Image.fromarray(np.ascontiguousarray(img[..., :3]).astype(np.uint8)).save(
        out / f"{name}_{args.faces}.png")


def red(img) -> int:
    """Pixels of the red load heap."""
    c = img[..., :3].astype(int)
    return int(((c[..., 0] > 90) & (c[..., 0] > 2 * c[..., 1]) & (c[..., 0] > 2 * c[..., 2])).sum())


_, empty = frame()
mirror.set("terrain", first)
mirror.set("load", load(0), LOAD_T)
_, start = frame()
for _ in range(5):
    frame()
still = [frame()[0] for _ in range(args.frames)]
sets, ren = [], []
for k in range(args.frames):
    mesh, heap = terrain(1.4 * (k + 1) / args.frames), load(k)
    t0 = time.perf_counter()
    mirror.set("terrain", mesh)
    mirror.set("load", heap, LOAD_T)
    sets.append(1e3 * (time.perf_counter() - t0))
    ms, end = frame()
    ren.append(ms)
mirror.set("load", None)
_, hidden = frame()
for name, img in (("empty", empty), ("start", start), ("end", end), ("hidden", hidden)):
    save(name, img)
sc.draw_debug_mesh(mesh)
sc.draw_debug_mesh(heap, T=LOAD_T)
save("end_raster", ref.render(force_render=True)[0])
print(json.dumps({
    "load_pixels": {"empty": red(empty), "start": red(start), "end": red(end),
                    "hidden": red(hidden)},
    "faces": len(first.faces), "res": args.res, "spp": args.spp, "frames": args.frames,
    "still_render_ms": round(statistics.median(still), 1),
    "update_set_ms": round(statistics.median(sets), 1),
    "update_render_ms": round(statistics.median(ren), 1),
    "update_render_ms_p90": round(float(np.percentile(ren, 90)), 1)}), flush=True)
