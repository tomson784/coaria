"""LiDAR scan time with the machine meshes, CPU only (no Genesis).

One roof LiDAR on a CAD machine at q = 0 (lowest visual vertex 2 cm above a flat 30 m terrain
grid; the flat ground plane outside it), the machine's own links as `LinkMeshes` (the visual
meshes), plus for `truck_loading` a parked cad_truck 9 m beside a cad_wl (the truck URDF's
visual meshes). `scan_heightfield`
(objects "all" without rocks / load) timed `--repeat` times (median, p95, max, ms) per
pattern, after one warm-up scan. Also the objects alone (`intersect`). Indicative only (the
host runs other jobs; numbers are from the run that printed them).

    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/bench_lidar_mesh.py
    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/bench_lidar_mesh.py --kernel numpy
    env -u PYTHONPATH PYTHONPATH=src .venv/bin/python scripts/bench_lidar_mesh.py --decimate 0.25

`--decimate f`: also decimate every link mesh to the fraction f of its triangles
(fast-simplification, as `coaria.robots.cad_models`) and report the triangle counts and the
symmetric surface distance to the full mesh (mean / max over 20000 surface samples each way,
trimesh closest point).
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time

import numpy as np

ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
ap.add_argument("--scenes", default="cad_backhoe20,cad_truck,cad_dozer,cad_wl,truck_loading")
ap.add_argument("--patterns", default="generic16,generic32")
ap.add_argument("--repeat", type=int, default=9)
ap.add_argument("--kernel", choices=["numba", "numpy"], default=None)
ap.add_argument("--threads", type=int, default=None, help="numba threads (default min(8, cores))")
ap.add_argument("--decimate", type=float, default=None)
ap.add_argument("--json", default=None, help="write the results here too")
a = ap.parse_args()
if a.kernel:
    os.environ["COARIA_LIDAR_MESH_KERNEL"] = a.kernel
if a.threads:
    os.environ["COARIA_LIDAR_MESH_THREADS"] = str(a.threads)

from coaria.rendering import lidar_mesh as LM
from coaria.rendering.lidar_model import make_sensor_T, scan_heightfield
from coaria.rendering.lidar_objects import LidarObjects, concat, intersect, urdf_link_poses
from coaria.robots.cad_models import cad_model, urdf_text
from coaria.robots.dump_truck import pose_matrix
from coaria.robots.lidar_mounts import lidar_mount


def stand(lm: LM.LinkMeshes, q: dict) -> np.ndarray:
    """Base pose putting the lowest visual vertex 2 cm above z = 0."""
    g = lm.world(q, np.eye(4))
    z = min(float((lm.bank.v0[lm.bank.tri0[m]:lm.bank.tri0[m] + lm.bank.faces[m]]
                   @ T[:3, :3].T + T[:3, 3])[:, 2].min()) for m, T in zip(g.mesh, g.T,
                                                                          strict=True))
    B = np.eye(4)
    B[2, 3] = 0.02 - z
    return B


def display_q(model: str, text: str) -> dict:
    """q = 0 completed with the mimic and display-linkage joints (as the renderer)."""
    from coaria.robots.cad_models import LinkageSolver
    from coaria.robots.cad_models import display_q as dq
    from coaria.robots.kinematics import URDFKinematics
    m = cad_model(model)
    kin = URDFKinematics(text)
    return dq(m, kin, text, {}, LinkageSolver(m, kin) if m.linkages else None)


def setup(scene: str):
    model = "cad_wl" if scene == "truck_loading" else scene
    text = urdf_text(cad_model(model))
    q = display_q(model, text)
    t0 = time.perf_counter()
    lm = LM.LinkMeshes(text)
    build_ms = 1e3 * (time.perf_counter() - t0)
    B = stand(lm, q)
    m = lidar_mount(model, "roof")
    parent = B if m.parent == "base" else urdf_link_poses(
        lm.joints, lm.parent_joint, (m.parent,), {}, B)[m.parent]
    S = make_sensor_T(parent, m)
    mesh = LidarObjects(meshes=(lm.world(q, B),))
    info = {"links_mesh": len(lm), "triangles": lm.n_triangles,
            "mesh_build_ms": round(build_ms, 1)}
    extra = {}
    if scene == "truck_loading":
        Tt = pose_matrix(4.0, -9.0, np.pi / 2)
        tt = urdf_text(cad_model("cad_truck"))
        tm = LM.LinkMeshes(tt, prefix="truck:")
        mesh = concat(mesh, LidarObjects(meshes=(tm.world(display_q("cad_truck", tt), Tt),)))
        info["triangles"] += tm.n_triangles
        extra["truck_triangles"] = tm.n_triangles
    info.update(extra)
    return lm, B, S, mesh, info


def timeit(fn, n):
    fn()
    ts = []
    for _ in range(n):
        t0 = time.perf_counter()
        fn()
        ts.append(1e3 * (time.perf_counter() - t0))
    ts = np.asarray(ts)
    return {"median": round(float(np.median(ts)), 2), "p95": round(float(np.percentile(ts, 95)), 2),
            "max": round(float(ts.max()), 2)}


def decimation(lm: LM.LinkMeshes, frac: float) -> dict:
    import fast_simplification
    import trimesh
    out = {"before": lm.n_triangles, "after": 0, "mean_m": [], "max_m": 0.0}
    for m, name in enumerate(lm.links):
        t0 = int(lm.bank.tri0[m])
        F = lm.bank.faces[m]
        # bank triangles are Morton-sorted and stored as v0, e1, e2
        v0 = lm.bank.v0[t0:t0 + F]
        tri = np.stack([v0, v0 + lm.bank.e1[t0:t0 + F], v0 + lm.bank.e2[t0:t0 + F]], axis=1)
        full = trimesh.Trimesh(tri.reshape(-1, 3), np.arange(3 * F).reshape(-1, 3))
        full.merge_vertices()
        if F < 200:
            out["after"] += F
            continue
        v, f = fast_simplification.simplify(full.vertices.astype(np.float32),
                                            full.faces.astype(np.int32), 1.0 - frac)
        dec = trimesh.Trimesh(v, f)
        out["after"] += len(dec.faces)
        pa = trimesh.sample.sample_surface(full, 20000, seed=0)[0]
        pb = trimesh.sample.sample_surface(dec, 20000, seed=0)[0]
        da = trimesh.proximity.closest_point(dec, pa)[1]
        db = trimesh.proximity.closest_point(full, pb)[1]
        out["mean_m"].append(float(np.mean(np.r_[da, db])))
        out["max_m"] = max(out["max_m"], float(max(da.max(), db.max())))
        out.setdefault("links", {})[name] = (F, len(dec.faces), round(float(max(da.max(),
                                                                              db.max())), 4))
    out["mean_m"] = round(float(np.mean(out["mean_m"])), 4) if out["mean_m"] else 0.0
    out["max_m"] = round(out["max_m"], 4)
    return out


h = np.zeros((150, 150))  # 30 m x 30 m at 0.2 m, around the machine


def case(S, pat, x0, y0, objects: dict) -> dict:
    from coaria.rendering.lidar_model import lidar_pattern
    row = {}
    d = lidar_pattern(pat).directions() @ S[:3, :3].T
    for geo, obj in objects.items():
        row[f"{geo}_scan_ms"] = timeit(lambda obj=obj: scan_heightfield(
            h, x0, y0, 0.2, S, pat, ground_z=0.0, objects=obj), a.repeat)
        row[f"{geo}_objects_ms"] = timeit(lambda obj=obj: intersect(
            obj, S[:3, 3], d, 100.0), a.repeat)
        c, lab = scan_heightfield(h, x0, y0, 0.2, S, pat, ground_z=0.0, objects=obj,
                                  return_labels=True)
        row[f"{geo}_points"] = len(c)
        row[f"{geo}_object_points"] = int((lab >= 0).sum())
    row["terrain_only_scan_ms"] = timeit(lambda: scan_heightfield(
        h, x0, y0, 0.2, S, pat, ground_z=0.0), a.repeat)
    return row

res = {"kernel": LM.kernel_name(), "threads": os.environ.get("COARIA_LIDAR_MESH_THREADS",
                                                              str(min(8, os.cpu_count() or 1))),
       "repeat": a.repeat, "python": sys.version.split()[0], "numpy": np.__version__,
       "cases": []}
try:
    import numba
    res["numba"] = numba.__version__
except ImportError:
    res["numba"] = None
for scene in a.scenes.split(","):
    lm, B, S, mesh, info = setup(scene)
    x0, y0 = B[0, 3] - 15.0, B[1, 3] - 15.0
    for pat in a.patterns.split(","):
        row = {"scene": scene, "pattern": pat, **info,
               **case(S, pat, x0, y0, {"mesh": mesh})}
        print(json.dumps(row), flush=True)
        res["cases"].append(row)
    if a.decimate:
        r = {"scene": scene, "decimate": a.decimate, **decimation(lm, a.decimate)}
        print(json.dumps(r), flush=True)
        res.setdefault("decimation", []).append(r)
if a.json:
    with open(a.json, "w") as f:
        json.dump(res, f, indent=1)
print(json.dumps({k: res[k] for k in ("kernel", "threads", "numba", "numpy", "python")}))
