"""Probe: the Genesis 1.5.0 ray tracer drawing an MPM entity as its reconstructed surface while
the number of active particles changes.

One MPM.Sand `Nowhere` entity (the COARIA particle patch layout), a ground plane and one
ray-traced camera. Steps: render with no active particle, activate a block, deactivate all,
activate again; each step prints before and after the render, so a hang shows where it is.

  COARIA_OPTIX_DIR=... PYTHONPATH=src .venv/bin/python scripts/granular_probe/raytrace_particles_probe.py
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument("--psize", type=float, default=0.05)
ap.add_argument("--n", type=int, default=4096, help="particle budget")
ap.add_argument("--steps", default="empty,on,off,on",
                help="comma list of empty / on (a block) / off / line (21 particles in a row, as "
                     "the first cut of the fleet loader)")
ap.add_argument("--mirror", action="store_true",
                help="a RayTraceMirror mesh from the start, moved at every step (as the T0 tiles)")
ap.add_argument("--mirror-new", type=int, default=-1,
                help="step index at which a new RayTraceMirror mesh first appears")
ap.add_argument("--offset", type=float, nargs=3, default=(0.0, 0.0, 0.0),
                help="domain and particles shifted by this (m), e.g. 7.14 -24.85 0 (fleet loader)")
ap.add_argument("--cams", type=int, default=1, help="ray-traced cameras (1 or 2)")
ap.add_argument("--out", default="outputs/raytrace_mpm/probe")
a = ap.parse_args()


def say(*m):
    print(f"[{time.strftime('%H:%M:%S')}]", *m, flush=True)


import genesis as gs
import torch

from coaria.backends.genesis_granular import GranularOptions, particle_surface
from coaria.backends.render_setup import camera_kwargs, scene_kwargs
from coaria.rendering.quality import render_quality

gs.init(backend=gs.gpu, logging_level="warning")
q = render_quality("camera", renderer="raytracer")
off = np.asarray(a.offset)
lo = tuple((np.array((-1.5, -1.5, -0.4)) + off).tolist())
hi = tuple((np.array((1.5, 1.5, 1.5)) + off).tolist())
scene = gs.Scene(
    sim_options=gs.options.SimOptions(dt=0.01, substeps=5),
    mpm_options=gs.options.MPMOptions(lower_bound=lo, upper_bound=hi, grid_density=10,
                                      particle_size=a.psize, enable_CPIC=True,
                                      vis=gs.options.ParticleVisOptions(recon_backend="levelset")),
    show_viewer=False, **scene_kwargs(q))
scene.add_entity(gs.morphs.Plane())
opts = GranularOptions(kind="mpm", vis="levelset", renderer="raytracer")
ent = scene.add_entity(gs.morphs.Nowhere(n_particles=a.n),
                       material=gs.materials.MPM.Sand(rho=1700.0, sampler="regular"),
                       surface=particle_surface((0.55, 0.55, 0.53), opts))
cams = [scene.add_camera(res=(320, 180), pos=tuple((off + p).tolist()),
                         lookat=tuple((off + (0.0, 0.0, 0.3)).tolist()), fov=45, **camera_kwargs(q))
        for p in ((3.0, -3.0, 2.0), (-3.0, -2.0, 1.5))[: a.cams]]
scene.build()
say("built")

side = round(a.n ** (1 / 3))
g = (np.stack(np.meshgrid(*[np.arange(side)] * 3, indexing="ij"), -1).reshape(-1, 3)
     * a.psize * 1.01)
pos = np.zeros((a.n, 3), np.float32)
pos[: len(g)] = g - g.mean(0) + (0.0, 0.0, 0.5) + off
out = Path(a.out)
out.mkdir(parents=True, exist_ok=True)
import imageio.v3 as iio
import trimesh

from coaria.backends.raytrace_mirror import RayTraceMirror

mirror = RayTraceMirror(scene) if a.mirror or a.mirror_new >= 0 else None


def box(x):
    m = trimesh.creation.box((0.4, 0.4, 0.4))
    m.apply_translation(off + (x, 1.0, 0.2))
    m.visual.vertex_colors = (200, 120, 60, 255)
    return m


for k, step in enumerate(a.steps.split(",")):
    if a.mirror:
        mirror.set("tile", box(-1.0 + 0.05 * k))
    if k == a.mirror_new:
        mirror.set("new", box(1.0))
    flags = torch.full((a.n,), gs.INACTIVE, dtype=gs.tc_int, device=gs.device)
    if step == "on":
        ent.set_particles_pos(torch.as_tensor(pos, dtype=gs.tc_float, device=gs.device))
        flags[: len(g)] = gs.ACTIVE
    elif step == "line":
        row = np.zeros((a.n, 3), np.float32)
        row[:21, 1] = np.arange(21) * a.psize - 0.5
        row[:21, 2] = 0.3
        row[:21] += off
        ent.set_particles_pos(torch.as_tensor(row, dtype=gs.tc_float, device=gs.device))
        flags[:21] = gs.ACTIVE
    ent.set_particles_active(flags)
    scene.step()
    say(f"step {k} {step}: render")
    rgbs = [c.render(rgb=True, force_render=True)[0] for c in cams]
    rgb = rgbs[0]
    say(f"step {k} {step}: rendered, mean {float(np.asarray(rgb).mean()):.1f}")
    iio.imwrite(out / f"step{k}_{step}.png", np.asarray(rgb))
say("done")
sys.exit(0)
