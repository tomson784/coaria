# How 3D LiDAR point clouds look (visualization and findings)

English | [日本語](lidar_viz.ja.md)

This document summarizes the tools for checking, with videos and still images, how the roof-mounted 3D LiDAR (COARIA's ray caster) captures the machine models, dump trucks, payload and terrain, and the results. The LiDAR sees machines and trucks as the same display (visual) triangle meshes as rendering (§5).

- For how the point cloud itself is made (terrain height field, the outer plane, `lidar_objects`), see [ros2_sensors.md §17.3](ros2_sensors.md#173-when-and-where-to-fire) and §5.
- The hit labels used here and the world-frame poses used for drawing are **ground truth for rendering and tests**, and are put neither into observations nor into policy inputs. The published point cloud (`SensorFrame`, ROS 2 PointCloud2) does not change with or without labels (identical bit for bit; tested).

## Contents

<!-- toc:start -->
- [1. Usage](#1-usage)
- [2. Labels (opt-in API)](#2-labels-opt-in-api)
- [3. Results (one run each)](#3-results-one-run-each)
- [4. Findings](#4-findings)
- [5. How the meshes are hit](#5-how-the-meshes-are-hit)
  - [5.1 Shapes and computation](#51-shapes-and-computation)
  - [5.2 Triangle counts](#52-triangle-counts)
  - [5.3 Scan time and RTF (one measurement each)](#53-scan-time-and-rtf-one-measurement-each)
  - [5.4 What the tests check](#54-what-the-tests-check)
- [6. Remaining issues](#6-remaining-issues)
<!-- toc:end -->

## 1. Usage

Run with the venv active, from the repository root ([manual.md §2.2](manual.md#22-installation)).

```bash
# cad_backhoe, cad_backhoe20, cad_dozer, cad_truck (SiteJointBackend, run_site scenarios); dynamic by default
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_backhoe
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_backhoe --motion kinematic
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_backhoe20
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_dozer
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_truck
# Wheel loader truck loading (GenesisWheelLoaderBackend, cad_wl + cad_truck, dynamic by default)
PYTHONPATH=src python scripts/viz_lidar.py --scene truck_loading
# View from close up
PYTHONPATH=src python scripts/viz_lidar.py --machine cad_backhoe20 --motion dynamic \
    --camera closeup --view-dist 9 --seconds 15 --tag closeup
# Scan time on the CPU only (no Genesis)
env -u PYTHONPATH PYTHONPATH=src python scripts/bench_lidar_mesh.py
```

- LiDAR: one `roof` unit, `lidar_objects="all"` (own machine's links, truck, payload, rocks), pattern `generic32` (`--pattern generic16` for the default 16 channels), 10 Hz, lockstep (`lidar_wait=True`; no scan is dropped).
- For cad_backhoe, cad_backhoe20, cad_dozer and cad_truck, a fixed sequence of joint velocities (swing, boom, arm, bucket, blade, bed, short travel) is sent with `SiteJointBackend.send_command`. This is not a work plan (demos only check and introduce physics, rendering and sensors). Truck loading runs the existing demo policy (one pass).
- The site terrain is extended to include a `--grid` m square (default 30 m) around the machine's start point. The cad_backhoe scenario grid is only 10 m × 10 m, and many downward channels fall on the plane outside the grid (a known limitation in `tests/test_lidar_backends.py`).
- Output goes to `outputs/lidar_viz/<machine|truck_loading>_<motion>[_tag]/` (not tracked by git): `lidar.mp4` (10 fps, one frame per scan), `still_<k>.png`, `report.json` (point counts per label, `lidar_stats`, the kernel used `mesh_kernel`, settings).
- Screen: on the left, the Genesis camera (default `chase`, image rendered with `sync` at the same tick) with the points projected using the backend's pinhole intrinsics (`camera_intrinsics`) and the camera pose. On the right, a 3D perspective view aligned with the world axes (follows the machine at the site; fixed for truck loading), a 30 m square top view (the gray frame is the terrain grid), a legend, the time, the point count and the scan time.
- Colors: the own machine is in warm colors fixed per part (body and swing body red, boom orange, arm magenta, bucket white, blade and bed yellow; the same colors in every run and in both kinematic and dynamic). Other links (cylinders and so on) are in light red, light purple and similar colors. The truck is in blues (body light blue, hoist cylinder cyan, bed and tailgate blue, wheels dark blue), the payload sand-colored, rocks dark pink, the terrain inside the grid in shades of green by height (dark at the floor, bright at 2.5 m above the floor), and the plane outside the grid gray. Depth is not compared with the camera image (points are only drawn from far to near). Points visible to the LiDAR but hidden from the camera are also drawn. Backgrounds such as the quarry walls are not in the LiDAR model, so points of the gray plane can be drawn over the walls in the camera image.
- Uses Genesis. Run it one at a time with other jobs that use the GPU or GL.

## 2. Labels (opt-in API)

- `coaria.rendering.lidar_model.scan_heightfield(..., return_labels=True)` returns `(points, labels)`. Labels are int32: `LABEL_TERRAIN` (-1, terrain inside the grid), `LABEL_GROUND_PLANE` (-2, plane outside the grid), and 0 or more for the index of the object hit.
- Object names come from `LidarObjects.object_names()` (in the order boxes, spheres, height fields, meshes): `"link:<link name>"` (own machine), `"truck:<link name>"` (cad_truck; a generic truck is `"truck:body"`), `"load"` (payload in the bed, or cad_truck's own load), `"rock"`. Objects without names are `"box"` / `"sphere"` / `"field"` / `"mesh"`.
- `coaria.rendering.lidar_objects.intersect(..., return_index=True)` returns the object index in addition to distance and normal.
- Backends (`SiteJointBackend`, `GenesisWheelLoaderBackend`): after `enable_lidar_debug(maxlen)`, `drain_lidar_debug()` returns a `LidarDebug` per point cloud (name, epoch, stamp, labels, object names, and the world pose of the sensor used for that scan). It corresponds to the point clouds from `drain_lidar()` by stamp. By default (not called), it does nothing.
- Cost: on the host CPU, with the cad_backhoe meshes (14 links, 70,648 triangles) and a 30 m grid, a scan with and without labels took 4.9 / 4.7 ms with generic16 and 13.6 / 12.7 ms with generic32 (median of 7 each, one measurement).

## 3. Results (one run each)

The environment of [manual.md §2.1](manual.md#21-tested-environment) (Python 3.12.16, Genesis 1.5.0, NumPy 2.5.5, numba 0.68.1), `--quality fast`, 896×504, generic32, `lidar_objects="all"`, lockstep, camera `chase`. Site runs are 30 s (300 scans), truck loading is 70 s (700 scans; one pass ends in about 45 s). Point counts are the mean per scan (out of 32768 rays, excluding rays that do not return, such as upward ones). The mesh kernel was numba in every run, and no scan was skipped.

| Run | Points | Terrain | Plane | Own machine's links | Truck, payload | Mean scan_ms | Objects |
|---|---|---|---|---|---|---|---|
| cad_backhoe kinematic | 16231 | 9649 | 4429 | 2152 (boom 1710, arm 229, bucket 158, trim 42, cylinders 13) | — | 37.1 | 14 |
| cad_backhoe dynamic | 16333 | 9906 | 4275 | 2152 (same as above) | — | 37.3 | 14 |
| cad_backhoe20 dynamic | 15113 | 3535 | 4951 | 6627 (boom 3414, swing body 2508, boom cylinder rod 286, bucket 283, arm 132) | — | 42.2 | 15 |
| cad_dozer kinematic | 12657 | 3903 | 6232 | 2522 (body base_link_2 2496, lift cylinders 26) | — | 36.7 | 14 |
| cad_truck kinematic | 14896 | 1113 | 4320 | 9007 (body 8766, bed 241) | payload 456 | 17.2 | 14 |
| Truck loading cad_wl dynamic | 14017 | 1175 | 6742 | 5187 (rear body 4670, bucket 338, boom 119, tilt cylinder 36) | bed and tailgate 438, body 310, wheels 14, payload 152 | 37.9 | 30 |
| Truck loading cad_wl kinematic | 14392 | 1247 | 7007 | 5177 (same as above: 4670, 333, 116, 35) | bed and tailgate 435, body 339, wheels 11, payload 175, rocks 1 | 39.2 | 30 |

The object count is the number of mesh links (own machine; in truck loading also the 13 truck links) plus the payload height field.

These are longer than the CPU-only measurements (§5.3, 13.6 to 16.5 ms with generic32). We think this is because the scans run in the same process as Genesis rendering (sync) and video writing (not measured separately).

![Truck loading (cad_wl dynamic, closeup camera)](images/lidar/lidar_truck_loading_dynamic.jpg)

Truck loading (cad_wl dynamic, `--camera closeup`, t = 27.5 s). The bucket raised above the bed (white) has its points along the curved back. The boom (orange), the tilt and lift cylinders (light red, light purple), the truck body (light blue; the CAD truck has the cab in the body link) and the rim of the bed (blue), the payload in the bed (sand-colored), and the roof plate of the loader's rear body (red).

![cad_backhoe20 dynamic](images/lidar/lidar_cad_backhoe20_dynamic.jpg)

cad_backhoe20 (dynamic, `--camera closeup`, t = 7.7 s). The points lie on the boom (orange) as a slanted surface without steps, and on the bucket (white) along its curved outer surface. The boom cylinder rod (pink) and the roof railing (red) also get points.

![cad_dozer kinematic](images/lidar/lidar_cad_dozer_kinematic.jpg)

cad_dozer (kinematic, `--camera closeup`, t = 4.6 s). Many of the downward rays hit the cab roof and the roof equipment (red). A few points lie on the top ends of the lift cylinders (light purple, light red). There are no points on the blade or the berm in front.

## 4. Findings

1. **The work equipment appears as the rendered shapes**: the arm, bucket and boom of cad_backhoe and cad_backhoe20, the raised bucket and boom of cad_wl, and the truck body, bed rim and payload overlap the shapes' positions in the camera image. The points lie on the outer surface of the hollow bucket and on the slanted boom without steps. No mismatch between the rendering and LiDAR poses was seen (visual check; the pose match is also tested, §5.4).
2. **Cylinders and rods appear too**: links for display without URDF collision shapes also get points. The cad_backhoe20 boom cylinder rod gets 286 points per scan on average, the cad_wl tilt cylinder 36, the cad_dozer lift cylinders 26 (left and right), and the cad_backhoe cylinders 13.
3. **Occlusion by the own machine is large**: with the roof mount (0.15 to 0.24 m above the roof, provisional values), downward channels hit the own roof. With generic32, the points hitting the own machine are cad_truck 9007 (about 60%), cad_backhoe20 6627 (about 44%), cad_wl 5187 (about 37%, the roof plate of the rear body and roof equipment), cad_dozer 2522 (about 20%). On cad_backhoe20 the mount is on the operator side (left of the swing body, y = 0.90 m), and the adjacent boom covers the right half (boom 3414, swing body 2508). Therefore the terrain near the machine barely appears (cad_backhoe20 terrain 3535, cad_truck 1113). The blade (cad_dozer) and the lowered loader bucket are in blind spots not visible from the roof. Even with generic16 (down to -15°), 3365 points for cad_truck and 3234 for cad_backhoe20 hit the own machine (one CPU scan, pose q = 0, the bench of §5.3). A real machine with a LiDAR at the same height should be occluded the same way; removal of own-machine points (self filter) is not done.
4. **cad_backhoe (small) has little occlusion**: own-machine points are about 13% (boom 1710, arm and bucket, 42 points of roof trim). It has the most terrain points (9649).
5. **The difference between kinematic and dynamic is small**: with the same command sequence, the own-machine points of cad_backhoe are the same (2152 / 2152), and the terrain points differ by about 3% (differences in travel and tilt of the dynamic variant). Truck loading is similar (including differences in policy motion). The mesh of the dynamic cad_truck includes the suspension and wheel rotation (§5.1; only the kinematic cad_truck was recorded in §3).
6. **Rocks**: the grain pool in truck loading barely appeared in the recorded range (0 to 1 points on average). We think this is because, while inside the bucket or the bed, they are shadowed by the own machine or the bed (not checked).
7. **The truck wheels barely appear**: from the roof LiDAR only the top edge of the near wheels is visible (11 to 14 points on average).

## 5. How the meshes are hit

### 5.1 Shapes and computation

- Shapes: for the own machine, the `<visual>` elements of each URDF link merged into one mesh per link (`coaria.rendering.lidar_mesh.LinkMeshes`). Links without collision (cylinders, rods, railings, lights) are included. Poses are the same as rendering: for cad_backhoe, cad_backhoe20, cad_dozer and cad_truck, `q` plus the display linkage (`SiteUnit.linkage`: mimic and `LinkageSolver`) (for the dynamic cad_truck, the same URDF with suspension as rendering (`add_wheel_suspension`) plus the simulated wheel rotation and suspension compression (`cad_truck_wheel_q`); the wheel dofs are read from Genesis once per LiDAR tick). The wheel loader uses `KinematicLoader.q` in the kinematic variant (mimic by the URDF formula) and the Genesis dofs in the dynamic variant (continuous wheels rotate too). The parked truck in truck loading uses the same triangles as the renderer's `scene_assets.truck_mesh` (for cad_truck, the URDF visuals per link, with the hoist cylinder from the display linkage; a generic truck is one display mesh). The payload in the bed is a height field, rocks are spheres.
- When it applies: with `lidar_objects` `"all"` (own links), or `"scene"` / `"all"` in truck loading (the parked truck). With `"off"` (default) only the terrain is seen and no meshes are built.
- Computation: for each link, a static BVH (a complete binary tree with leaves of 4 triangles each in Morton order of triangle centroids) is built once at connect time. During a scan, rays are moved into each link's frame, the tree is traversed, leaf triangles are tested with Moller-Trumbore (two-sided), and the nearest hit is taken. The normal is turned toward the ray (intensity from the incidence angle and range). The triangle test has a margin of 1e-9 in barycentric coordinates, so rays that hit exactly the edge shared by two triangles do not slip through by rounding (without the margin, up to 14 of 401 rays aimed at the diagonal of a cube's top face passed through to the back face, with distances 0.24 to 2.62 m longer; 0 with the margin).
- Kernel: numba (`@njit(parallel=True)`; the default thread count is min(8, the number of CPUs this process can use (`os.sched_getaffinity`, the container cpuset also applies)), changed with `COARIA_LIDAR_MESH_THREADS`). numba is declared in `sim` of `pyproject.toml` as `numba==0.68.1` (also installed as a Genesis 1.5.0 dependency; llvmlite 0.50.0 is a numba dependency).
- Without numba: a NumPy implementation traversing the same trees does the computation. Building the backend (`LidarProducer`, `lidar_mesh.check_kernel`) shows one `RuntimeWarning`. The message says to install the `sim` extra (`numba==0.68.1`) and that the scans are slow. The NumPy implementation takes 85 to 485 ms per scan (§5.3) and does not fit 10 Hz: in realtime many scans are skipped, and in lockstep the RTF drops. `COARIA_LIDAR_MESH_KERNEL=numpy` forces NumPy (also with one warning).
- The kernel used appears in `lidar_stats()["mesh_kernel"]` and in the bridge's `bridge_status` as `lidar_mesh_kernel` (when `--lidar-objects` is not `off`).
- Building the meshes and loading numba are done at connect time (the first scan does not wait).
- Mesh decimation: not done (the same triangles as rendering). The error with decimation is in §5.2.
- Labels: `link:<link name>` (own machine), `truck:<link name>` (cad_truck; a generic truck is `truck:body`). In `viz_lidar.py`'s `report.json`, `counts_mean` is per color category (the truck links are grouped by color; for example the hoist cylinder falls in the cyan category `truck:cab`), and `object_counts_mean` is the point count per object name (link).

### 5.2 Triangle counts

Visuals of `urdf_text(cad_model(<name>))` (the public CAD in `assets/models`, after cad_models decimates them for rendering). Output of `scripts/bench_lidar_mesh.py`.

| Machine | Triangles | Links (with visual) |
|---|---|---|
| cad_backhoe20 | 90,052 | 15 |
| cad_truck | 105,376 | 13 |
| cad_dozer | 49,928 | 14 |
| cad_wl | 130,540 | 16 |
| Truck loading (cad_wl + cad_truck) | 235,916 | 16 + 13 |

With decimation (reference, not adopted): reducing each link to 25% with fast-simplification gives cad_backhoe20 90,052 → 22,500, cad_truck 105,376 → 26,334, cad_dozer 49,928 → 12,476, cad_wl 130,540 → 32,626 triangles. The surface-to-surface distance (20,000 samples each, both directions) is 0.4 to 1.3 mm on average and 1.9 to 4.6 cm at most (cad_dozer blade 4.6 cm, cad_truck bed 3.9 cm). `scripts/bench_lidar_mesh.py --decimate 0.25` (one run). The full meshes fit in the time budget, so the same triangles as rendering are used.

### 5.3 Scan time and RTF (one measurement each)

The environment of [manual.md §2.1](manual.md#21-tested-environment) (CPU with 28 threads, WSL2, Python 3.12.16, NumPy 2.5.5, numba 0.68.1), in the same time window as other jobs.

**10 Hz budget (CPU only, `scripts/bench_lidar_mesh.py --repeat 9`, one run)**: no Genesis, median / max of 9 each, ms. q = 0, flat 30 m grid, `objects` are the own machine (and the truck in truck loading). Run one at a time (no other GPU job at the same time).

| Scene | Pattern | Mesh (numba 8 threads) | Terrain only |
|---|---|---|---|
| cad_backhoe20 | generic16 | 6.0 / 6.6 | 3.1 |
| cad_backhoe20 | generic32 | 15.0 / 18.0 | 6.3 |
| cad_truck | generic16 | 5.0 / 5.5 | 2.9 |
| cad_truck | generic32 | 13.6 / 15.7 | 6.2 |
| cad_dozer | generic16 | 5.0 / 6.3 | 3.0 |
| cad_dozer | generic32 | 13.9 / 17.8 | 7.0 |
| cad_wl | generic16 | 5.0 / 5.2 | 2.8 |
| cad_wl | generic32 | 13.8 / 14.2 | 6.4 |
| Truck loading | generic16 | 6.5 / 6.6 | 2.9 |
| Truck loading | generic32 | 16.5 / 17.0 | 6.8 |

The maximum for the mesh is 18.0 ms (cad_backhoe20, generic32), within 100 ms.

**numba with 1 thread and NumPy (one run)**: the same script with `--repeat 7 --threads 1` and `--repeat 7 --kernel numpy`. Median / max of 7 each, ms. Measured with the test without the barycentric margin (§5.1); the margin only adds two comparisons to the test.

| Scene | Pattern | numba 1 thread | NumPy |
|---|---|---|---|
| cad_backhoe20 | generic16 | 11.2 / 11.6 | 167 / 171 |
| cad_backhoe20 | generic32 | 25.6 / 25.7 | 421 / 426 |
| cad_truck | generic16 | 8.7 / 9.1 | 132 / 136 |
| cad_truck | generic32 | 19.9 / 20.2 | 349 / 367 |
| cad_dozer | generic16 | 7.3 / 7.4 | 85 / 88 |
| cad_dozer | generic32 | 20.0 / 20.8 | 340 / 348 |
| cad_wl | generic16 | 8.9 / 9.0 | 122 / 126 |
| cad_wl | generic32 | 21.4 / 21.9 | 377 / 396 |
| Truck loading | generic16 | 11.3 / 11.5 | 158 / 161 |
| Truck loading | generic32 | 28.6 / 29.2 | 456 / 485 |

The NumPy implementation takes 85 to 485 ms and does not fit 10 Hz. This is why computing with NumPy when numba is missing shows a warning (§5.1).

**Terrain only** (2026-12-27, a 200 x 150 grid of 0.2 m cells, median of 30 scans, one measurement): with the numba kernel for the terrain 1.6 ms (generic16) and 3.7 ms (generic32), with `COARIA_LIDAR_TERRAIN_KERNEL=numpy` 6.6 and 20.5 ms. The clouds are the same. The other times of this section were measured with the NumPy kernel for the terrain.

**Inside the visualization runs (the runs of §3)**: same process as Genesis rendering, lockstep inline, `scan_ms` in `report.json`. Time per scan, mean / p95 / max, ms.

| Run | Mean / p95 / max |
|---|---|
| cad_backhoe kinematic | 37.1 / 47.9 / 51.8 |
| cad_backhoe dynamic | 37.3 / 48.3 / 54.9 |
| cad_backhoe20 dynamic | 42.2 / 51.5 / 60.9 |
| cad_dozer kinematic | 36.7 / 48.4 / 60.5 |
| cad_truck kinematic | 17.2 / 20.7 / 24.9 |
| Truck loading cad_wl dynamic | 37.9 / 43.1 / 51.8 |
| Truck loading cad_wl kinematic | 39.2 / 44.7 / 58.5 |

- Every run fit within one 10 Hz period of 100 ms (max 60.9 ms).
- The visualization runs render and write video in the same process, so they are slower than the CPU-only measurements (cad_backhoe20 generic32: 15.0 → 42.2 ms).
- Scan time also depends on how much the physics thread releases the GIL (in realtime, scans run on a separate thread; the numba kernel releases the GIL, but the NumPy and Python processing around it does not). Measured with a physics loop alone (one run each): with a loop that runs Python and NumPy processing without rest (about 0.4 ms per tick, generic32, truck loading), one scan stretched to 126.9 ms and 58 of 60 were skipped. With a normal loop that rests to keep 100 Hz (about 2.6 ms of processing per tick), one scan took 16.4 ms with 0 skipped, and the p95 of the tick time was 3.05 ms against 2.94 ms without LiDAR.
- One-time costs at connect (`LinkMeshes(urdf_text(cad_model(<name>)), warm_up=False)` and `bank.warm_up()` timed with `time.perf_counter`; run twice in a row with an empty `NUMBA_CACHE_DIR`, once each): building the meshes and BVH takes 32 to 82 ms (cad_dozer to cad_backhoe20). Loading the numba kernel takes 1.39 s with an empty cache (first compilation) and 0.33 s with a cache. Loading numba and LLVM increases the process memory (RSS) by 108 to 138 MB (on the kinematic site path, which does not load Genesis, this is added as is). The tree arrays are 6.9 MB for cad_dozer up to 16.1 MB for cad_truck and cad_wl (32 MB for both in truck loading). The kernel cache is written to `src/coaria/rendering/__pycache__` (gitignored; numba's default location if not writable). All of these are outside the 100 ms scan.

**RTF (`bench_ros2_genesis_rtf.py --client direct`, one run each)**: `--ticks 3000 --ticks-per-command 2 --warmup-commands 20 --lidars roof --lidar-objects all --lidar-pattern <p>`, `--motion <motion>` for machines driven by joint commands, `--grains 0` for cad_wl on flat ground, the default rocks for the case with rocks. Direct path without ROS, no cameras, run one at a time (no other GPU job at the same time). RTF = 3000 ticks × 10 ms / wall clock. In parentheses, the mean scan time (ms, `lidar_scan_ms_mean`). This path is lockstep, and the scans run in order inside the physics thread (inline; no skips in any run; kernel numba).

| Machine | generic32 | generic16 |
|---|---|---|
| cad_backhoe dynamic | 2.70 (9.2) | 3.37 (2.8) |
| cad_truck kinematic | 5.82 (12.4) | 9.33 (5.9) |
| cad_dozer kinematic | 4.01 (20.0) | 9.64 (5.6) |
| cad_wl dynamic, flat (`--grains 0`) | 2.99 (10.6) | 3.78 (4.6) |
| cad_wl dynamic, with rocks (default) | 2.55 (10.7) | 3.10 (4.6) |

- All are RTF 1 or more (2.55 to 9.64).
- cad_backhoe20 is not in this bench's signals (`bench_site_signals.py`), so it was not measured.
- The RTF in realtime (scans on a separate thread, skipped when busy) was not measured, because the bridge's realtime path needs ROS.

### 5.4 What the tests check

- Poses match rendering: for cad_backhoe20, cad_dozer and cad_truck (random joint values), the vertices of the LiDAR meshes match those of the display mesh built by a separate path (`cad_models.merged_mesh`: `URDFKinematics` and `display_q`) within 1e-6 m (`tests/test_lidar_mesh.py`; removing `SiteUnit.linkage` makes all three machines fail). For cad_wl in truck loading (kinematic and dynamic) and the dynamic cad_truck, the difference between the LiDAR mesh vertices and the same vertices placed with the position and orientation of the links of the drawn Genesis entity is within 2 mm (`tests/test_lidar_backends.py`).
- Consistency between a point cloud and the snapshot it was cast against: re-casting each point against the same snapshot gives a distance within 2 mm (consistency with itself, not a comparison with rendering).
- Own-machine points: cad_backhoe sees its own boom, arm and bucket above the ground. On cad_backhoe20 the cylinder links get points. cad_truck sees its own links and the payload in its bed. In truck loading, the raised bucket appears high in front of the loader, and the truck points appear beside it.
- Switching to NumPy without numba: exactly one warning, whose message names the `sim` extra and `numba==0.68.1`, and with NumPy the points still lie on a wall's face (`tests/test_lidar_mesh.py`).
- With `lidar_objects="off"` (default), numba is not imported.

## 6. Remaining issues

- The LiDAR mount position and pattern (the downward angles of generic32) are provisional. Reducing the rays lost to the own roof needs a higher or more forward mount, or removal of own-machine points. Not decided until the sensor position is agreed with the real-machine integrator.
- Not modeled: beam divergence (rays are lines without thickness), multiple echoes, material reflectivity (intensity uses only incidence angle and range), motion during a scan (one pose per scan, no motion skew), rain and dust.
- If a mesh has real gaps (holes, unconnected edges), rays pass through there.
- When the sensor position is inside a mesh, rays hit the inside faces (because the test is two-sided). With the current `roof` mounts this is not the case (checked only on still images).
- Occlusion is not judged with the camera depth when drawing points.
- The multi-machine demo `run_fleet.py` has no LiDAR. In `run_scene.py` and on the ROS 2 bridge for several machines, each machine can have its own LiDARs.
- Measurements are one run each, run during the same time window as other GPU jobs.
