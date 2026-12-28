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
from coaria.robots.cad_models import CAD_MODELS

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


SCENE = r"""
import json, sys, numpy as np
from coaria.backends.genesis_site import Pile
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
s = MachineScene(MachineSceneConfig(
    machines=(MachineEntry("digger", "cad_backhoe", (0.0, 0.0, 0.0), "kinematic"),
              MachineEntry("truck", "cad_truck", (0.0, 9.0, 0.0), "kinematic")),
    piles=(Pile((7.0, 0.0), 2.0, 1.2),), grain_pool=0, scenery=False, out_dir=sys.argv[1],
    cameras=("digger", "bed", "pile"), camera_res=(96, 64), renderer="raytracer",
    camera_fixed={"digger": ((0.1, 0.0, 9.0), (0.0, 0.0, 0.0)),
                  "bed": ((0.5, 9.1, 9.0), (0.4, 9.0, 1.0)),
                  "pile": ((7.1, 0.0, 9.0), (7.0, 0.0, 0.0))}, render_overrides="spp=16"))
s.connect()
first, out = dict(s.frames), {}
def changed(name):  # the share of the picture of each camera that differs from the first one
    s.step(5)
    out[name] = {c: float((np.abs(s.frames[c].astype(int) - first[c]).max(2) > 40).mean())
                 for c in first}
changed("nothing")
digger = s.machines["digger"]
digger.unit.yaw += 1.5
changed("turned")
digger.unit.yaw -= 1.5
s.machines["truck"].bed.load.add(np.array([2.3, 0.0]), 1.5)
changed("loaded")
s.terrain.deposit(7.0, 0.0, 3.0)
changed("piled")
s.reset()
changed("reset")
print("RESULT " + json.dumps(out))
"""


PARTICLES = r"""
import json, sys, numpy as np
from coaria.backends.genesis_granular import GranularOptions
from coaria.backends.genesis_site import Pile
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig
from coaria.backends.scene_particles import ParticleConfig, ParticleTool
from coaria.terrain.granular import GranularPatchSpec
s = MachineScene(MachineSceneConfig(
    machines=(MachineEntry("digger", "cad_backhoe", (0.0, 0.0, 0.0), "kinematic"),
              MachineEntry("truck", "cad_truck", (0.0, 9.0, 0.0), "kinematic")),
    piles=(Pile((5.0, 0.0), 1.2, 0.8),), grain_pool=0, scenery=False, out_dir=sys.argv[1],
    device="gpu", particles=ParticleConfig(
        {"digger": ParticleTool("cut")},
        GranularPatchSpec("mpm", (3.0, -2.0, 7.0, 2.0), 0.0, 3.0, 0.1, 2000),
        GranularOptions(kind="mpm", margin=0.0, grid_density=5.0, vis="particle")),
    cameras=("pile",), camera_res=(96, 64), renderer="raytracer", render_overrides="spp=16",
    camera_fixed={"pile": ((5.1, 0.0, 8.0), (5.0, 0.0, 0.0))}))
s.connect()
first, out = s.frames["pile"].astype(int), []
block = np.stack(np.meshgrid(*[np.arange(8) * 0.1] * 3), -1).reshape(-1, 3) + (6.1, 1.1, 1.0)
def look():
    s.step(5)
    diff = np.abs(s.frames["pile"].astype(int) - first).max(2) > 40
    out.append([s._particles.patch.n_active, float(diff.mean())])
look()
for _ in range(2):  # from no particles to some and back, twice
    s._particles.patch.spawn(s.terrain, block)
    look()
    s.reset()
    look()
print("RESULT " + json.dumps({"seen": out, "vis": s._particles.summary()["patch"]["vis"]}))
"""


def _dominant(rgb):
    r, g, b = rgb
    if r > 150 and g > 150 and b < 100:
        return "Y"
    return "RGB"[max(range(3), key=lambda i: rgb[i])] if max(rgb) > 150 else "-"


def _run(script, *args):
    root = Path(__file__).resolve().parents[1]
    env = dict(os.environ, PYTHONPATH=str(root / "src"))
    # the first run in an environment compiles the OptiX shaders (minutes); later runs use the cache
    p = subprocess.run([sys.executable, "-c", script, *args], env=env, capture_output=True,
                       text=True, timeout=1200, check=False)
    line = [ln for ln in p.stdout.splitlines() if ln.startswith("RESULT ")]
    assert p.returncode == 0 and line, p.stderr[-2000:]
    return json.loads(line[0][len("RESULT "):])


@pytest.mark.skipif(not raytracer_available(), reason="LuisaRender / OptiX not available")
def test_mirrored_meshes_render_in_place_update_and_hide():
    out = _run(SCRIPT)
    assert [_dominant(c) for c in out["a"]] == ["R", "G", "B", "Y"]
    assert [_dominant(c) for c in out["b"]] == ["Y", "B", "G", "R"]
    assert all(_dominant(c) == "-" for c in out["c"])  # hidden: the dark ground plane


@pytest.mark.skipif(not raytracer_available(), reason="LuisaRender / OptiX not available")
def test_a_scene_of_several_machines_follows_what_changes(tmp_path):
    pytest.importorskip("trimesh")
    if not all(CAD_MODELS[m].available() for m in ("cad_backhoe", "cad_truck")):
        pytest.skip("assets/models not present")
    out = _run(SCENE, str(tmp_path))
    print(out)
    shown = {k: {c for c, share in v.items() if share > 0.01} for k, v in out.items()}
    assert shown == {"nothing": set(), "turned": {"digger"}, "loaded": {"bed"},
                     "piled": {"bed", "pile"}, "reset": set()}


@pytest.mark.skipif(not raytracer_available(), reason="LuisaRender / OptiX not available")
def test_particles_come_and_go_in_a_scene_of_several_machines(tmp_path):
    pytest.importorskip("trimesh")
    if not all(CAD_MODELS[m].available() for m in ("cad_backhoe", "cad_truck")):
        pytest.skip("assets/models not present")
    out = _run(PARTICLES, str(tmp_path))
    print(out)
    assert out["vis"] == "levelset"
    assert [n > 0 for n, _ in out["seen"]] == [False, True, False, True, False]
    assert [share > 0.005 for _, share in out["seen"]] == [False, True, False, True, False]
