"""Ray tracer (Genesis RayTracer = LuisaRender): mirrored display meshes keep their
colours, placement, updates and hiding. Skipped unless LuisaRender and OptiX are available
(on WSL2: COARIA_OPTIX_DIR, docs/manual.md 5.5). Runs in a subprocess: a LuisaRender failure
can take the process down, and Genesis is initialised once per process."""
import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

pytest.importorskip("numpy")

from coaria.backends.render_setup import raytracer_available

SCRIPT = r"""
import json, numpy as np, trimesh, genesis as gs
from coaria.rendering import render_quality
from coaria.backends.render_setup import scene_kwargs, camera_kwargs
from coaria.backends.raytrace_mirror import RayTraceMirror
gs.init(backend=gs.cpu, logging_level="warning")
q = render_quality("camera", renderer="raytracer", spp=16)
sc = gs.Scene(show_viewer=False, **scene_kwargs(q))
sc.add_entity(gs.morphs.Plane())
cam = sc.add_camera(res=(96, 96), pos=(0, 0, 12), lookat=(0, 0, 0), up=(0, 1, 0), fov=40,
                    **camera_kwargs(q))
sc.build()
m = RayTraceMirror(sc)
def grid(cols):
    V, F, C = [], [], []
    for k, (ox, oy) in enumerate([(-2, -2), (0, -2), (-2, 0), (0, 0)]):
        b = len(V)
        V += [[ox, oy, .02], [ox + 2, oy, .02], [ox + 2, oy + 2, .02], [ox, oy + 2, .02]]
        F += [[b, b + 1, b + 2], [b, b + 2, b + 3]]
        C += [cols[k] + [255]] * 4
    mesh = trimesh.Trimesh(np.array(V, float), np.array(F), process=False)
    mesh.visual.vertex_colors = np.array(C, np.uint8)
    return mesh
def shot():
    img = np.asarray(cam.render(force_render=True)[0])
    h, w = img.shape[:2]  # row 0 = +y, col 0 = -x
    return [img[int(h * r), int(w * c)].tolist()
            for r, c in ((.68, .32), (.68, .68), (.32, .32), (.32, .68))]
R, G, B, Y = [230, 30, 30], [30, 200, 30], [30, 30, 230], [230, 230, 30]
out = {}
m.set("grid", grid([R, G, B, Y])); out["a"] = shot()
m.set("grid", grid([Y, B, G, R])); out["b"] = shot()
m.set("grid", None); out["c"] = shot()
print("RESULT " + json.dumps(out))
"""


def _dominant(rgb):
    r, g, b = rgb
    if r > 150 and g > 150 and b < 100:
        return "Y"
    return "RGB"[max(range(3), key=lambda i: rgb[i])] if max(rgb) > 150 else "-"


@pytest.mark.skipif(not raytracer_available(), reason="LuisaRender / OptiX not available")
def test_mirrored_meshes_render_in_place_update_and_hide():
    root = Path(__file__).resolve().parents[1]
    env = dict(os.environ, PYTHONPATH=str(root / "src"))
    # the first run in an environment compiles the OptiX shaders (minutes); later runs use the cache
    p = subprocess.run([sys.executable, "-c", SCRIPT], env=env, capture_output=True, text=True,
                       timeout=1200, check=False)
    line = [ln for ln in p.stdout.splitlines() if ln.startswith("RESULT ")]
    assert p.returncode == 0 and line, p.stderr[-2000:]
    out = json.loads(line[0][len("RESULT "):])
    assert [_dominant(c) for c in out["a"]] == ["R", "G", "B", "Y"]
    assert [_dominant(c) for c in out["b"]] == ["Y", "B", "G", "R"]
    assert all(_dominant(c) == "-" for c in out["c"])  # hidden: the dark ground plane
