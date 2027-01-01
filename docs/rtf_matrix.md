# RTF for each combination of conditions

English | [日本語](rtf_matrix.ja.md)

The measurement is split into 2 sweeps (runs of the conditions one after another), and all 279 runs finished normally.

- **The 221-run sweep**: the main conditions. The code version is `sweep-2026-12-17` in the CSV (columns `git_sha` and `commit`).
- **The 58 optional runs**: additional conditions (58 of 60 conditions; the remaining 2 are in §7.1). The code version is `optional-2026-12-17` in the CSV. Tables and text mark the values of this sweep as "optional".

When you compare an optional value with a row of the 221-run sweep, discount the difference a little. The time of day differs, and during the 58 optional runs a process outside the measurement used the CPU (§2.4, §8.1). The two code versions differ only in a help text and a docstring; the simulation processing is the same (§2.1).

We measured the RTF (simulation time ÷ wall-clock time) while changing the number of cameras, resolution, quality and rate, the rendering mode, the motion model (kinematic / dynamic), the rigid grain pool, the soil type, the height-field cell, MPM, the physics backend and numba. This document compares combinations of methods within the same measurement. Only the public CAD models are used (`cad_wl`, `cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck`, loading `cad_wl` → `cad_truck`, and the multi-machine `fleet --models cad`). No local models are used.

> The criteria (RTF, step-time p99, 50 ms overrun fraction) are the same as in [realtime_performance.md](realtime_performance.md) §2. **RTF ≥ 1 is only a necessary condition.** When the overrun fraction is high, video and control do not arrive at their rate.

## Contents

<!-- toc:start -->
- [1. Conclusions](#1-conclusions)
- [2. Measurement conditions and how to read them](#2-measurement-conditions-and-how-to-read-them)
  - [2.1 PC, software and method](#21-pc-software-and-method)
  - [2.2 Scenes and commands](#22-scenes-and-commands)
  - [2.3 Condition axes](#23-condition-axes)
  - [2.4 How to read](#24-how-to-read)
- [3. RTF with the default settings at the time of the sweep](#3-rtf-with-the-default-settings-at-the-time-of-the-sweep)
- [4. Comparison by combination](#4-comparison-by-combination)
  - [4.1 Rendering quality × sync mode × number of cameras and resolution](#41-rendering-quality--sync-mode--number-of-cameras-and-resolution)
  - [4.2 Rendering mode (`sync` / `async` / `async-drop` / `deferred`) and rendering rate](#42-rendering-mode-sync--async--async-drop--deferred-and-rendering-rate)
  - [4.3 Motion model × rigid grain pool](#43-motion-model--rigid-grain-pool)
  - [4.4 Pool limit and active grains](#44-pool-limit-and-active-grains)
  - [4.5 Soil type × height-field cell](#45-soil-type--height-field-cell)
  - [4.6 T0 × MPM (GPU)](#46-t0--mpm-gpu)
  - [4.7 CPU / GPU physics backend](#47-cpu--gpu-physics-backend)
  - [4.8 numba × NumPy kernels](#48-numba--numpy-kernels)
  - [4.9 Field, background, shadows and other switches](#49-field-background-shadows-and-other-switches)
- [5. Repeats (spread)](#5-repeats-spread)
- [6. Time breakdown, build time and memory (`cad_wl` and fleet with pool 60, the `run_site.py` machines with `--grains 0`, fast, 640x360, 20 Hz, first run)](#6-time-breakdown-build-time-and-memory-cad_wl-and-fleet-with-pool-60-the-run_sitepy-machines-with---grains-0-fast-640x360-20-hz-first-run)
- [7. What was not measured and what was not checked](#7-what-was-not-measured-and-what-was-not-checked)
  - [7.1 Conditions not measured](#71-conditions-not-measured)
  - [7.2 What was not checked](#72-what-was-not-checked)
- [8. Raw data and reproduction](#8-raw-data-and-reproduction)
  - [8.1 Measurement notes](#81-measurement-notes)
- [9. ROS 2 bridge](#9-ros-2-bridge)
  - [9.1 Bridge overhead in lockstep](#91-bridge-overhead-in-lockstep)
  - [9.2 realtime (paced at RTF 1)](#92-realtime-paced-at-rtf-1)
  - [9.3 Recommended settings](#93-recommended-settings)
  - [9.4 Not measured](#94-not-measured)
<!-- toc:end -->

---

## 1. Conclusions

- **With the defaults at the time of the sweep (pool 60, `--render deferred`, fleet cell size 0.2 m, kinematic motion model for the `run_site.py` machines and fleet), 1 camera at `fast` 640x360 reached RTF ≥ 1 in all 7 measured scenes** (1.34 to 3.59, overrun 0 to 1%. §3). Under the same conditions, `sync` is below 1 only for fleet (0.74). The default motion model is now dynamic in every script. `deferred` was not measured with it for the `run_site.py` machines and fleet; for `sync` see §4.3.

**RTF ≥ 1 for each camera combination** (`cad_wl` with pool 60, the `run_site.py` machines with `--grains 0`, fleet with cell 0.1. Rendering as written in the table. One run each. Overrun fraction = fraction of steps over 50 ms. §4.1)

| Scene | Combinations with RTF ≥ 1 | Combinations with RTF < 1 |
|---|---|---|
| `cad_wl` (wheel loader, Genesis rigid-body physics + rigid grain pool 60, CPU) | **No camera** (3.14, overrun 0%). `fast`: all except `sync` 2 cameras 1280x720 (`sync` 1.01–1.25, `async` 1.39–2.31). `balanced`: 1 camera `sync` (1.08 / 1.00) and all `async` except 4 cameras 1280x720 (1.01–1.95). `photo`: only `async` 1 camera 640x360 (1.34). Rendering at 10 Hz (1.48–2.65), `async-drop` (2.57–2.69, §4.2), GPU backend with no camera (1.24) and `async` (1.06) | `fast` `sync` 2 cameras 1280x720 (0.96), `balanced` `sync` with 2 or more cameras (0.49–0.93), `balanced` `async` 4 cameras 1280x720 (0.71), all other `photo` (0.20–0.90), `raytrace` (0.11–0.19), GPU backend `sync` (0.83) |
| `cad_backhoe` (kinematic, `--grains 0`, `sync`) | No camera 23.16. `fast`: all (2.00–4.89, overrun 0%). `balanced`: all except 4 cameras 1280x720 (1.42–2.96). `photo`: 1 and 2 cameras at 640x360 (1.86 / 1.06) | `balanced` 4 cameras 1280x720 (0.87), other `photo` (0.23–0.75), `raytrace` (0.17, 0.29) |
| `cad_dozer` / `cad_truck` (kinematic, `--grains 0`, `sync`) | No camera (17.98 / 64.82), `fast` 640x360 1 camera (3.67 / 6.05, overrun 0%) | None among the measured combinations |
| `fleet` (cell 0.1, pool 60, `sync`) | No camera (1.81) | All with cameras (0.68–0.79, overrun 89–99%) |

- **Rendering quality:** `cad_wl` 1 camera 640x360 `sync`: `fast` 1.25 → `balanced` 1.08 → `photo` 0.87. At 1280x720: 1.15 → 1.00 → 0.51. `raytrace` is 0.11 to 0.19 and is meant for offline use. `balanced` is ×0.49 to 0.91 of `fast`, and `photo` is ×0.18 to 0.70 (§4.1).
- **Number of cameras:** `cad_wl` `fast` 640x360 `sync`: 1 camera 1.25, 2 cameras 1.16, 4 cameras 1.19 (repeats of 4 cameras: 1.09, 1.08). For `cad_backhoe`: 4.89 → 3.94 → 2.78. The effect of the number of cameras and resolution grows with higher quality (§4.1).
- **Synchronous / asynchronous rendering for `cad_wl`:** `fast` 1 camera 640x360: `sync` 1.25 (median of repeats 1.39), `async` 2.15, `deferred` 1.72 (§3). `async` dropped no frames (`frames_skipped` 0) and had 0% overrun. One frame of the worker takes 20.9 ms. `async` was ×1.26 to 2.10 of `sync` in the same cell (§4.2).
- **`deferred` was ×1.27 to 1.81 of `sync`** (7 scenes, fast1. §4.2). Images are delayed by 1 period.
- **The overhead of the rigid grain pool is large in kinematic scenes** (§4.3). With no camera, pool 60 is 0.13 to 0.26 times no pool (`cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck`, the kinematic variant of `cad_wl`, and the kinematic variant of loading. The kinematic fleet is 0.57 to 0.59), and 0.65 to 0.79 times in dynamic scenes. `cad_truck` does not release a single grain in 20 seconds (`active_max` 0), yet it goes from 64.82 → 8.20 with pool 60. This is the fixed overhead of the parked grains and of the Genesis scene that holds them.
- **Motion model:** For the `run_site.py` machines and fleet with pool 60, the dynamic variant is 0.55 to 0.69 times the kinematic variant with no camera, and 0.67 to 0.85 times at fast1. For `cad_wl` and loading, the kinematic and dynamic variants are almost the same when there is a pool (§4.3).
- **Soil type and height-field cell** have a smaller effect. Making the cell coarser from 0.1 → 0.3 m gives +2 to +23%. For the `run_site.py` machines, soil was 16 to 21% slower than crushed_stone (§4.5).
- **MPM (GPU):** MPM for `cad_wl` is 0.78 to 0.89 times the T0 GPU run (no camera), and reached RTF ≥ 1 also at fast1. MPM for the `run_site.py` machines is below 1 at fast1 in all cases (0.79 to 0.99) (§4.6).
- **The GPU physics backend** is slower than CPU in this scene (no camera 3.14 → 1.24, ×0.40; 1 camera `sync` 1.25 → 0.83, ×0.67; 1 camera `async` 2.15 → 1.06, ×0.49. §4.7).
- **numba:** Compared with the NumPy kernels, ×1.06 to 1.30 with no camera and ×1.45 to 2.64 with `photo`. For `cad_wl` `fast` with cameras, the difference is within the spread of the repeats (§4.8).
- **Spread:** The RTF spread of the 10 repeated conditions was 0.1 to 16.4%. The largest are `cad_backhoe` 1 camera (4.89, 4.15, 4.57) and `cad_wl` 1 camera `sync` (1.25, 1.41, 1.39). The reason was not checked (§5).
- **Overrun fraction:** Cases with cameras and an overrun fraction of a few % or less include `fast` for `cad_backhoe`, `cad_dozer` and `cad_truck` (all 0%), most of `balanced` (0%), `cad_wl` `fast` `async` (0 to 3%), and 1 camera with rendering at 10 Hz (`sync` 2%, `async` 0%). `cad_wl` `fast` `sync` 1 camera was 12%. `fleet` with cameras (cell 0.1, `sync`) is 89 to 99%.

**From the 58 optional runs** (one run each. The rows they are compared with differ in time of day and code. §2.4):

- **`async-drop --realtime`** (`cad_wl` fast1) gave RTF 1.00, overrun 0%, 19.8 frames per sim second (4 frames skipped in 15 seconds). When paced to real time, almost all frames arrive (§4.2).
- **The pool limit also matters for the `run_site.py` machines and fleet** (no camera, ratio to the row with limit 60). `cad_backhoe`: ×0.98 at 30, ×0.63 at 120; fleet (cell 0.2): ×1.11 at 30, ×0.68 at 120. `cad_wl` with limit 240 is 1.44, ×0.46 of 60 (§4.4).
- **`run_site.py` machines with the default (pool 60), 4 cameras `fast` `sync`:** `cad_dozer` 0.91 (overrun 68%), `cad_truck` 1.81. That is ×0.57 and ×0.66 of 1 camera (§4.1 (d)).
- **MPM:** For `cad_wl` region, an MPM grid of 20 /m gives ×0.46 (0.73), and particles of 0.2 and 0.3 m give ×1.11 and ×1.12. The 3 MPM profiles of fleet are 0.61 to 0.95 even with no camera. The combinations of dynamic `run_site.py` machines and MPM were 0.66 (`cad_backhoe`) and 0.71 (`cad_dozer`) (§4.6).

---

## 2. Measurement conditions and how to read them

### 2.1 PC, software and method

| Item | Details |
|---|---|
| PC | Intel Core i7-14700F (28 threads), NVIDIA GeForce RTX 4060 Ti 8 GB (driver 621.01) |
| OS | Ubuntu 22.04.5 on WSL2 (kernel 6.18.58.1) |
| Software | Python 3.12.16, genesis-world 1.5.0, numpy 2.5.5, numba 0.68.1, torch 2.11.0+cu128 |
| Rendering | Genesis rasterizer (pyrender), EGL offscreen, through the WSL GPU (Mesa D3D12, not llvmpipe). `GL_RENDERER` was not recorded in these sweeps |
| Code | The 221-run sweep at `sweep-2026-12-17`, the 58 optional runs at `optional-2026-12-17` (the version labels in the CSV). Both ran unmodified code. The only differences in `src/` and `scripts/run_*.py` between the two versions are 2 places: a help text and a docstring |
| Time of day | The two sweeps ran at different times of day (the start time of each run is `run_local` in the CSV) |
| Rates | Physics 100 Hz, control and terrain 20 Hz, camera 20 Hz (except 10 Hz in §4.2) |
| Method | 1 condition = 1 process. `scripts/rtf_sweep.py` ran them one at a time (MPM last). No two measurements used the GPU at the same time (waiting is outside the measurement). ROS 2 is not used (the bridge is in §9) |
| Terrain models | Digging resistance `simple`, relaxation `axis`. With the current defaults (`auto`, `isotropic`), the RTF of the dynamic fleet and `cad_backhoe20` is about 6% lower (no camera, median of 4 runs, 2026-12-27) |
| Number of runs | **One run per condition**. Only 10 representative conditions of the 221-run sweep were repeated 3 times (§5). All of the 58 optional runs are one run |
| Length | `cad_wl` 15 seconds (raytrace 8 seconds), the `run_site.py` machines and fleet 20 seconds requested, loading 30 seconds (`seconds_scale` is 1.0 for all) |
| Excluded | Scene build (`build_s`) and reset are not included in the RTF. `build_s` is listed separately in §6. numba preparation (warm-up) is done inside the scene build, so it is in `build_s` and not in the RTF |
| numba | Default (enabled). Only the rows comparing numba and NumPy disabled it with 5 `COARIA_*_KERNEL=numpy` variables (§4.8) |

### 2.2 Scenes and commands

| Scene | Contents | Command (excerpt) | Length |
|---|---|---|---|
| `cad_wl` (dig) | Wheel loader digging (soil). Genesis rigid-body physics + T0 terrain + rigid grain pool (default 60 grains, soil with cohesion and viscous damping) | `scripts/run_dig.py --machine cad_wl --plant cad --material soil --seconds 15 --no-plots` | 15 seconds (raytrace 8 seconds) |
| `cad_backhoe` | Excavator (backhoe) digging and loading. Pool 60: kinematic motion model (NumPy) + T0 terrain, with a Genesis scene added for the pool. Rows with `--grains 0` are **kinematic motion model (NumPy) + T0 terrain only**, and a Genesis scene is built for rendering only when there is a camera | `scripts/run_site.py --machine cad_backhoe --motion kinematic --cycles 1 --seconds 20 --grains 0 --render sync` | 20 seconds requested (the work finishes in 17 seconds. The actual length is `sim_s` in the CSV) |
| `cad_dozer` / `cad_truck` | Bulldozer pushing / dump truck (loaded by conveyor). Same method as `cad_backhoe` | `scripts/run_site.py --machine cad_dozer --motion kinematic ...` etc. | 20 seconds requested |
| `cad_backhoe20` | 20 t class excavator. Same method as `cad_backhoe` | `scripts/run_site.py --machine cad_backhoe20 --motion kinematic --cycles 1 --seconds 20` | 20 seconds requested (finishes in 18.6 seconds kinematic, 19.4 seconds dynamic) |
| Loading (TL) | `cad_wl` → `cad_truck`. Genesis rigid-body physics, crushed_stone, pool 60 | `scripts/run_truck_loading.py --seconds 30` | 30 seconds |
| `fleet` | Multi-machine site (loader, excavator, dump truck). Rigid grain pool (60 grains shared by 2 tools, crushed_stone) | `scripts/run_fleet.py --models cad --motion kinematic --seconds 20` (default cell 0.2. Rows with cell 0.1 use `--cell 0.1 --render sync`) | 20 seconds |

In this document, "the `run_site.py` machines" are `cad_backhoe`, `cad_backhoe20`, `cad_dozer` and `cad_truck` (one machine per run of `scripts/run_site.py`).

Camera combinations: 1 camera = `side`, 2 cameras = `side,front`, 4 cameras = `side,front,chase,closeup` (`fleet`: 1 camera = `overview`, 4 cameras = `overview,excavator,loader,follow_b`). The exact command of each run is in the `cmd` column of the CSV.

### 2.3 Condition axes

| Axis | Value | Meaning | Current default |
|---|---|---|---|
| Rendering mode (`--render`) | `sync` | Render inside the `step()` call (the control step, every camera period) | `deferred` (4 scripts) |
| | `async` | Render worker in a separate process, waiting. No frames dropped, 1 frame late | |
| | `async-drop` | Render worker, not waiting. Skips camera periods | |
| | `deferred` | Readback in the next camera period. 1 period late | |
| Render settings (`--renderer`, `--quality`) | `fast` / `balanced` / `photo` | Rasterizer (`--renderer rasterizer`). `balanced` adds sunlight, terrain detail and the image post-processing; `photo` (= `--quality camera`) further adds 2x supersampling, sky and haze, and lens distortion | `fast` |
| | `raytrace` | Path tracer (LuisaRender, CUDA): `--renderer raytracer --quality camera` | |
| Resolution (`--res`) | 640x360 / 1280x720 | | 640x360 |
| Camera rate (`--camera-hz`) | 20 / 10 Hz | 10 Hz renders only once every 2 steps | 20 Hz |
| Physics backend (`--device`) | Genesis CPU / GPU | The GPU physics backend is only for `cad_wl` (§4.7). MPM (§4.6) needs the GPU | CPU |
| Motion model (`--motion`) | kinematic / dynamic | The sweep measured the `run_site.py` machines and fleet with kinematic, their default at that time | Dynamic |
| Rigid grain pool limit (`--grains`) | 0 / 30 / 60 / 120 / 240 | Upper limit of rigid grains that can be active at once. 0 means no pool | 60 |
| Soil type (`--material`) | soil / crushed_stone / coarse_rock / soil_dry | soil_dry is soil with cohesion 0 | soil for `cad_wl`, crushed_stone for the others |
| Height-field cell (`--cell`) | 0.05 / 0.1 / 0.2 / 0.3 m | | 0.1 m, 0.2 m for fleet |
| Particles (`--granular`) | T0 / MPM (region, cut, large particles, fleet profiles) | With MPM the pool becomes 0. Particle size, count, grid, display and substeps were also changed (§4.6) | T0 |
| CPU kernels | numba / NumPy | Switch back to NumPy with 5 environment variables `COARIA_*_KERNEL=numpy` | numba |
| Field (`--field`) | pit / river | | pit |
| Switches | `--show-parked-grains`, `--randomize-camera`, `--no-scenery`, `--no-shadow`, `--no-wheel-support`, `--telemetry`, `--stream-video`, `--realtime` | Used only in the 58 optional runs (`flags` in the CSV. §4.2, §4.4, §4.9) | None of them |

The labels `fast`, `balanced`, `photo` and `raytrace` in this document, its figures and the CSV column `quality` are the cell names of the single-word presets used when the runs were made. The current options spell the same settings with two options: `photo` = `--quality camera` (rasterizer) and `raytrace` = `--renderer raytracer --quality camera`; `fast` and `balanced` keep their names. The settings are unchanged, so the measurements apply to the new spelling.

The `--render` of `run_site.py` and `run_fleet.py` accepts only `sync` and `deferred`. `async` and `async-drop` were measured with `cad_wl` and loading. How the rendering modes work is in [realtime_performance.md](realtime_performance.md) §10.

### 2.4 How to read

- **RTF**, **p99** and **overrun** are as defined in [realtime_performance.md](realtime_performance.md) §2 (RTF excludes the build). Because these are single runs, p99 fluctuates a lot from run to run (§5).
- Unless noted, values in the tables are the first measurement of that condition (`run_kind` = `main`). For repeated conditions, the median of the 3 runs is also given (§5).
- **fast1** = 1 camera (`side` for dig, site and loading; `overview` for fleet), 640x360, `fast`, `--render sync`, 20 Hz.
- **†** marks rows where, during the measurement of that run, processes outside the measurement such as `python` (including `MainThread`) used 1 core or more; **‡** marks rows that overlapped with `git` processes (`cpu_overlap` in the CSV, §8.1). The values may be lower.
- "—" means a combination that was not measured (§7).
- Values marked **"optional"** are one run from the 58 optional runs (`optional-2026-12-17`). Unless noted, the row they are compared with is the row of the 221-run sweep (`sweep-2026-12-17`) with the same scene, cameras, quality, rendering mode and rate. No condition was measured in both sweeps, so the spread across sweeps was not measured. Use the spread in §5 (no camera 0.1 to 4.0%; with cameras 8.7 to 16.4% for `cad_wl` and `cad_backhoe`, 0.8% for fleet) as a guide, and do not treat smaller differences as real differences.
- In the 58 optional runs, `cpptools` outside the measurement used a little over 1 core (100 to 119%) in 56 runs (§8.1). This is almost every row, so these rows are not marked.
- With `deferred` and `async`, images arrive 1 period (1 frame) late. They cannot be compared by RTF alone.
- The RTF of `async-drop` is higher by the skipped camera periods, so it cannot be compared with the RTF of `sync` / `async` (§4.2).
- Some rows were measured on purpose under conditions different from the current defaults. The quality, camera count and resolution grid of the `run_site.py` machines uses `--grains 0 --render sync`, and the camera grid of fleet uses `--cell 0.1 --render sync`. This is because the list of conditions is made from the condition CSVs (§8). The 58 optional runs change conditions starting from the defaults (pool 60, cell 0.2 for fleet) (with cameras, `--render sync` except for rows that change the rendering mode). The conditions are written in the heading of each table. The values for the defaults at the time of the sweep are in §3.

---

## 3. RTF with the default settings at the time of the sweep

Conditions = pool 60, cell 0.1 (0.2 for fleet; "cell" in this document is the T0 grid cell size in m, `--cell`), dynamic for `cad_wl` and loading, kinematic for the `run_site.py` machines and fleet, CPU, numba. The default motion model is now dynamic in every script; §4.3 compares the two.

| Scene | No camera | fast1 `sync` | fast1 `deferred` | Active grains (mean / max / fraction at the limit) |
|---|---|---|---|---|
| `cad_wl` | **3.14**<br><sub>p99 25 ms, overrun 0%</sub> | **1.25** (median of 3 runs 1.39)<br><sub>p99 63 ms, overrun 12%</sub> | **1.72**<br><sub>p99 49 ms, overrun 1%</sub> | 8.73 / 60 / 7.0% |
| `cad_backhoe` | **4.61** (median of 3 runs 4.52)<br><sub>p99 17 ms, overrun 0%</sub> | **1.80**<br><sub>p99 41 ms, overrun 0%</sub> | **2.28**<br><sub>p99 37 ms, overrun 1%</sub> | 9.55 / 60 / 5.3% |
| `cad_backhoe20` | **4.14**<br><sub>p99 18 ms, overrun 0%</sub> | **1.48**<br><sub>p99 47 ms, overrun 1%</sub> | **2.13**<br><sub>p99 35 ms, overrun 0%</sub> | 12.47 / 60 / 5.4% |
| `cad_dozer` | **3.79**<br><sub>p99 18 ms, overrun 0%</sub> | **1.60**<br><sub>p99 45 ms, overrun 0%</sub> | **2.04**<br><sub>p99 37 ms, overrun 0%</sub> | 5.2 / 12 / 0% |
| `cad_truck` | **8.20**<br><sub>p99 7 ms, overrun 0%</sub> | **2.75**<br><sub>p99 35 ms, overrun 0%</sub> | **3.59**<br><sub>p99 22 ms, overrun 0%</sub> | 0 / 0 / 0% (releases no grains) |
| Loading | **3.64**<br><sub>p99 24 ms, overrun 0%</sub> | **1.23**<br><sub>p99 59 ms, overrun 13%</sub> | **1.97**<br><sub>p99 38 ms, overrun 0%</sub> | 2.63 / 16 / 0% |
| fleet (cell 0.2) | **2.02**<br><sub>p99 30 ms, overrun 1%</sub> | **0.74**<br><sub>p99 87 ms, overrun 90%</sub> | **1.34**<br><sub>p99 48 ms, overrun 1%</sub> | 2.76 / 18 / 0% |

- The comparison of `deferred` and `sync` is in §4.2, the values of the dynamic variant are in §4.3, and `photo` for fleet is in §4.1.

---

## 4. Comparison by combination

### 4.1 Rendering quality × sync mode × number of cameras and resolution

#### (a) `cad_wl` (Genesis rigid-body physics + rigid grain pool 60, CPU backend, camera 20 Hz, 15 seconds)

Each cell shows the **RTF** (bold), with the step-time p99 and 50 ms overrun fraction below it.

![RTF of cad_wl (colors split at RTF=1: blue is faster than real time, red is slower)](images/rtf_matrix/cad_wl_heatmap.png)

*Figure 1: RTF of `cad_wl` (rigid grain pool 60). Rows are number of cameras × resolution, columns are rendering quality × synchronous / asynchronous. Hatched cells are not measured. Generated by: `scripts/docs_figures/rtf_matrix.py`.*

| Cameras × resolution | fast sync | fast async | balanced sync | balanced async | photo sync | photo async |
|---|---|---|---|---|---|---|
| 0 cameras | **3.14**<br><sub>p99 25 ms, overrun 0%</sub> | — | — | — | — | — |
| 1 camera 640x360 | **1.25**<br><sub>p99 63 ms, overrun 12%</sub> | **2.15**<br><sub>p99 43 ms, overrun 0%</sub> | **1.08**<br><sub>p99 72 ms, overrun 35%</sub> | **1.95**<br><sub>p99 38 ms, overrun 0%</sub> | **0.87**<br><sub>p99 82 ms, overrun 76%</sub> | **1.34**<br><sub>p99 62 ms, overrun 10%</sub> |
| 1 camera 1280x720 | **1.15**<br><sub>p99 67 ms, overrun 25%</sub> | **1.97**<br><sub>p99 46 ms, overrun 0%</sub> | **1.00**<br><sub>p99 71 ms, overrun 65%</sub> | **1.54**<br><sub>p99 53 ms, overrun 3%</sub> | **0.51**<br><sub>p99 123 ms, overrun 92%</sub> | **0.72**<br><sub>p99 96 ms, overrun 92%</sub> |
| 2 cameras 640x360 | **1.16**<br><sub>p99 81 ms, overrun 28%</sub> | **2.31**<br><sub>p99 33 ms, overrun 0%</sub> | **0.93**<br><sub>p99 87 ms, overrun 67%</sub> | **1.48**<br><sub>p99 67 ms, overrun 5%</sub> | **0.64**<br><sub>p99 116 ms, overrun 86%</sub> | **0.90**<br><sub>p99 88 ms, overrun 68%</sub> |
| 2 cameras 1280x720 | **0.96**<br><sub>p99 80 ms, overrun 62%</sub> | **2.01**<br><sub>p99 42 ms, overrun 0%</sub> | **0.75**<br><sub>p99 98 ms, overrun 74%</sub> | **1.01**<br><sub>p99 78 ms, overrun 52%</sub> | **0.29**<br><sub>p99 206 ms, overrun 100%</sub> | **0.40**<br><sub>p99 175 ms, overrun 100%</sub> |
| 4 cameras 640x360 | **1.19**<br><sub>p99 73 ms, overrun 15%</sub> | **1.84**<br><sub>p99 51 ms, overrun 2%</sub> | **0.71**<br><sub>p99 120 ms, overrun 81%</sub> | **1.31**<br><sub>p99 64 ms, overrun 6%</sub> | **0.42**<br><sub>p99 181 ms, overrun 100%</sub> | **0.63**<br><sub>p99 121 ms, overrun 100%</sub> |
| 4 cameras 1280x720 | **1.01**<br><sub>p99 87 ms, overrun 39%</sub> | **1.39**<br><sub>p99 66 ms, overrun 3%</sub> | **0.49**<br><sub>p99 152 ms, overrun 95%</sub> | **0.71**<br><sub>p99 125 ms, overrun 92%</sub> | **0.20**<br><sub>p99 428 ms, overrun 100%</sub> | **0.25**<br><sub>p99 231 ms, overrun 100%</sub> |

- Every `async` cell delivered all frames without dropping any (`frames_skipped` = 0, 20.07 frames per sim second).
- With `async`, the "rendering" time inside the physics loop is the **time spent waiting for the worker**. The time of the rendering itself is in the "render worker" column of §6.
- The first run of 1 camera 640x360 `fast` `sync` (1.25) is slower than the 2 repeats (1.41, 1.39) (§5).

**Ratios** (ratios between the RTF values in the table above. The conditions of the same row and column are kept, and only one is changed):

| Compared | `sync` | `async` |
|---|---|---|
| `async` ÷ `sync` (same quality, camera count and resolution, 18 cells) | ×1.26–2.10 | |
| `balanced` ÷ `fast` (same camera count and resolution, 6 cells) | ×0.49–0.87 | ×0.50–0.91 |
| `photo` ÷ `fast` (same camera count and resolution, 6 cells) | ×0.20–0.70 | ×0.18–0.63 |

| Quality | 1280x720 ÷ 640x360 (1 / 2 / 4 cameras) `sync` | Same, `async` | 2 cameras ÷ 1 camera (640x360 / 1280x720) `sync` | Same, `async` | 4 cameras ÷ 1 camera (640x360 / 1280x720) `sync` | Same, `async` |
|---|---|---|---|---|---|---|
| `fast` | ×0.93 / 0.83 / 0.85 | ×0.92 / 0.87 / 0.76 | ×0.93 / 0.83 | ×1.08 / 1.02 | ×0.96 / 0.87 | ×0.86 / 0.71 |
| `balanced` | ×0.93 / 0.80 / 0.69 | ×0.79 / 0.68 / 0.54 | ×0.86 / 0.75 | ×0.76 / 0.66 | ×0.65 / 0.49 | ×0.67 / 0.46 |
| `photo` | ×0.59 / 0.46 / 0.48 | ×0.54 / 0.44 / 0.39 | ×0.73 / 0.57 | ×0.67 / 0.56 | ×0.48 / 0.39 | ×0.47 / 0.35 |

- The higher the quality, the larger the drop when the number of cameras or the resolution increases. With `fast`, 4 cameras still give ×0.71 to 0.96, but with `photo` it is ×0.35 to 0.48.
- Ratios with 1 camera 640x360 `fast` `sync` (1.25) as the denominator use the slower first run (the median of 3 runs is 1.39. §5). Dividing by the median makes these ratios about 10% smaller.
- `fast` `async` 2 cameras ÷ 1 camera (×1.08, 1.02) is above 1, but within the spread of the `async` 1-camera repeats (8.7%).

#### (b) `cad_backhoe` (kinematic motion model + T0 terrain, `--grains 0`, rendering by Genesis, `sync` only, 20 seconds requested)

| Cameras × resolution | fast sync | balanced sync | photo sync | raytrace sync (8 seconds) |
|---|---|---|---|---|
| 0 cameras | **23.16**<br><sub>p99 5 ms, overrun 0%</sub> | — | — | — |
| 1 camera 640x360 | **4.89**<br><sub>p99 19 ms, overrun 0%</sub> | **2.96**<br><sub>p99 23 ms, overrun 0%</sub> | **1.86**<br><sub>p99 34 ms, overrun 0%</sub> | **0.29**<br><sub>p99 287 ms, overrun 100%</sub> |
| 1 camera 1280x720 | **4.22**<br><sub>p99 18 ms, overrun 0%</sub> | **2.31**<br><sub>p99 28 ms, overrun 0%</sub> | **0.75**<br><sub>p99 90 ms, overrun 86%</sub> | — |
| 2 cameras 640x360 | **3.94**<br><sub>p99 21 ms, overrun 0%</sub> | **2.73**<br><sub>p99 28 ms, overrun 0%</sub> | **1.06**<br><sub>p99 76 ms, overrun 17%</sub> | **0.17**<br><sub>p99 364 ms, overrun 100%</sub> |
| 2 cameras 1280x720 | **3.12**<br><sub>p99 26 ms, overrun 0%</sub> | **1.42**<br><sub>p99 44 ms, overrun 0%</sub> | **0.43**<br><sub>p99 161 ms, overrun 100%</sub> | — |
| 4 cameras 640x360 | **2.78**<br><sub>p99 35 ms, overrun 0%</sub> | **1.77**<br><sub>p99 45 ms, overrun 0%</sub> | **0.68**<br><sub>p99 111 ms, overrun 99%</sub> | — |
| 4 cameras 1280x720 | **2.00**<br><sub>p99 42 ms, overrun 0%</sub> | **0.87**<br><sub>p99 74 ms, overrun 65%</sub> | **0.23**<br><sub>p99 240 ms, overrun 100%</sub> | — |

| Compared | Ratio |
|---|---|
| `balanced` ÷ `fast` (same camera count and resolution, 6 cells) | ×0.43–0.69 |
| `photo` ÷ `fast` (same camera count and resolution, 6 cells) | ×0.12–0.38 |

| Quality | 1280x720 ÷ 640x360 (1 / 2 / 4 cameras) | 2 cameras ÷ 1 camera (640x360 / 1280x720) | 4 cameras ÷ 1 camera (640x360 / 1280x720) |
|---|---|---|---|
| `fast` | ×0.86 / 0.79 / 0.72 | ×0.81 / 0.74 | ×0.57 / 0.47 |
| `balanced` | ×0.78 / 0.52 / 0.49 | ×0.92 / 0.61 | ×0.60 / 0.38 |
| `photo` | ×0.40 / 0.40 / 0.35 | ×0.57 / 0.57 | ×0.36 / 0.31 |

- With no camera and no pool, Genesis is not used (only the NumPy kinematic motion model and T0 terrain. `build_s` 0). For this reason the drop when a camera is added looks larger than for `cad_wl`.
- The work finishes in 17 seconds, so the simulation time is 17 seconds (20 seconds requested).
- `cad_backhoe` with pool 60 (kinematic) is 4.61 with no camera and 1.80 with 1 camera `fast` `sync` (§3).
- The first run of 1 camera 640x360 `fast` (4.89) is the fastest of the 3 runs (median 4.57, spread 16.4%. §5).

#### (c) `raytrace` (`cad_wl`, 640x360, 8 seconds, pool 60)

| Condition | 1 camera | 2 cameras |
|---|---|---|
| `raytrace` `sync` | **0.18**<br><sub>p99 278 ms, overrun 100%</sub> | **0.11**<br><sub>p99 451 ms, overrun 100%</sub> |
| `raytrace` `async` | **0.19**<br><sub>p99 263 ms, overrun 99%</sub> | — |
| `raytrace` `deferred` (optional) | **0.18**<br><sub>p99 260 ms, overrun 100%</sub> | — |

- `raytrace` hardly changes with either `async` or `deferred` (one `async` worker frame takes 305 ms. `deferred` 0.183 is ×1.01 of `sync` 0.181, and the rendering inside the loop is 247 ms, about the same as 249 ms for `sync`). It is meant for offline use. The combination with and without the pool is in §4.3.

#### (d) Other scenes (640x360, `sync`)

| Scene | No camera | 1 camera fast | 1 camera balanced | 1 camera photo | 4 cameras fast |
|---|---|---|---|---|---|
| cad_dozer (`--grains 0`) | **17.98**<br><sub>p99 5 ms, overrun 0%</sub> | **3.67**<br><sub>p99 23 ms, overrun 0%</sub> | — | — | — |
| cad_truck (`--grains 0`) | **64.82**<br><sub>p99 1 ms, overrun 0%</sub> | **6.05**<br><sub>p99 17 ms, overrun 0%</sub> | — | — | — |
| fleet (cell 0.1, pool 60) | **1.81**<br><sub>p99 35 ms, overrun 1%</sub> | **0.79**<br><sub>p99 83 ms, overrun 89%</sub> | **0.68**<br><sub>p99 120 ms, overrun 99%</sub> | — | **0.77**<br><sub>p99 115 ms, overrun 93%</sub> |
| fleet (cell 0.2, pool 60) | **2.02** (§3) | **0.74** (§3) | — | **0.54**<br><sub>p99 106 ms, overrun 99%</sub> | — |

- `photo` for fleet was measured only with cell 0.2. The cell differs from `fast` and `balanced` with cell 0.1.
- fleet hardly changes from 1 camera → 4 cameras, 0.79 → 0.77 (breakdown in §6).

**`cad_dozer` and `cad_truck` with the default pool 60, and fleet with cell 0.2** (`sync`. 1 camera `fast` 640x360 is the value from §3. The others are optional):

| Scene | 1 camera `fast` 640x360 | 4 cameras `fast` 640x360 | 1 camera `balanced` 640x360 | 2 cameras `fast` 640x360 | 1 camera `fast` 1280x720 |
|---|---|---|---|---|---|
| `cad_dozer` | **1.60**<br><sub>p99 45 ms, overrun 0%</sub> | **0.91** (×0.57)<br><sub>p99 88 ms, overrun 68%</sub> | **1.21** (×0.76)<br><sub>p99 56 ms, overrun 12%</sub> | — | — |
| `cad_truck` | **2.75**<br><sub>p99 35 ms, overrun 0%</sub> | **1.81** (×0.66)<br><sub>p99 52 ms, overrun 2%</sub> | **1.78** (×0.64)<br><sub>p99 47 ms, overrun 0%</sub> | — | — |
| fleet (cell 0.2) | **0.74**<br><sub>p99 87 ms, overrun 90%</sub> | — | — | **1.02** (×1.38)<br><sub>p99 73 ms, overrun 18%</sub> | **0.74** (×1.01)<br><sub>p99 88 ms, overrun 97%</sub> |

(Values in parentheses are ratios to 1 camera `fast` 640x360)

- `cad_dozer` with 4 cameras was RTF < 1 with the default pool 60. The rendering inside the loop is 13.8 ms for 1 camera and 33.4 ms for 4 cameras. The ratio is about the same as 4 cameras ÷ 1 camera for `cad_backhoe` with `--grains 0` (×0.57, §4.1 (b)).
- `balanced` ÷ `fast` is ×0.76 (`cad_dozer`) and ×0.64 (`cad_truck`), within or slightly above the range ×0.43 to 0.69 of `cad_backhoe` with `--grains 0`.
- **fleet with 2 cameras (`overview,excavator`) was faster than with 1 camera** (1.02 and 0.74). The rendering inside the loop is 19.4 ms for 2 cameras and 36.5 ms for 1 camera, so 2 cameras is shorter. With cell 0.1, 4 cameras was also almost the same as 1 camera (0.77 and 0.79). Both are one run each, and the reason was not checked (not verified).
- fleet at 1280x720 was the same as at 640x360 (0.744 and 0.737).

![RTF of all scenes (640x360, fast)](images/rtf_matrix/scenes_heatmap.png)

*Figure 2: RTF of all scenes (640x360, quality fast, camera 20 Hz, `sync` except for `cad_wl`). `cad_wl` with pool 60, the `run_site.py` machines with `--grains 0`, fleet with cell 0.1. Gray marks combinations not measured under this condition (the pool 60 and cell 0.2 values in the table above are under different conditions, so they are not in the figure).*

**Not measured:** `async` and `async-drop` for the `run_site.py` machines and fleet (not in the scripts). `balanced` / `photo` and 1280x720 for `cad_backhoe20` and loading. 2 cameras, `photo` and 1280x720 for `cad_dozer` and `cad_truck`. fleet 4 cameras and `balanced` with cell 0.2, 2 cameras and 1280x720 with cell 0.1. `raytrace` with 4 cameras and 1280x720, and `async` with 2 or more cameras. Quality and camera-count comparison of `cad_backhoe` and `cad_backhoe20` with pool 60. Combinations of `deferred` with quality and camera count (only 3 cells. §4.2).

### 4.2 Rendering mode (`sync` / `async` / `async-drop` / `deferred`) and rendering rate

**`async` and `sync`** (`cad_wl`, table in §4.1 (a)): `async` was ×1.26 to 2.10 of `sync` under the same conditions. The time the worker spends rendering 1 frame (`worker_ms_mean`) is 19 to 196 ms depending on the cell, and no cell dropped frames (`frames_skipped` 0). The `build_s` of `async` includes the scene build on the worker side, so it is about 30 seconds longer than `sync`, and the maximum RSS is about 7 GB (§6).

**`deferred` and `sync`** (fast1, default pool 60. `sync` is the value from §3):

| Scene | `sync` | `deferred` | Ratio | Rendering inside the loop [ms] (`sync` → `deferred`) |
|---|---|---|---|---|
| `cad_wl` | 1.25 (median 1.39) | 1.72 | ×1.38 (×1.24 against the median) | 18.6 → 7.1 |
| `cad_backhoe` | 1.80 | 2.28 | ×1.27 | 12.3 → 6.0 |
| `cad_backhoe20` | 1.48 | 2.13 | ×1.43 | 16.6 → 6.5 |
| `cad_dozer` | 1.60 | 2.04 | ×1.28 | 13.8 → 6.8 |
| `cad_truck` | 2.75 | 3.59 | ×1.30 | 8.8 → 4.5 |
| Loading | 1.23 | 1.97 | ×1.61 | 21.5 → 6.5 |
| fleet (cell 0.2) | 0.74 | 1.34 | ×1.81 | 36.5 → 8.2 |

- **`deferred` was ×1.27 to 1.81 of `sync`.** The rendering time inside the loop (`render_ms`) went from 8.8 to 36.5 ms with `sync` to 4.5 to 8.2 ms. Images are delayed by 1 period.
- `cad_wl` with 4 cameras and with `photo` (one run each, both †): 4 cameras 640x360 `fast` 1.26 (overrun 12%. `sync` is 1.19, median of 3 runs 1.09), 1 camera 640x360 `photo` 0.89 (overrun 70%. `sync` is 0.87). With `photo`, `deferred` hardly changes anything.

**`async-drop`** (`cad_wl`, 640x360 `fast`, without `--realtime`):

| Condition | 1 camera | 2 cameras | 4 cameras |
|---|---|---|---|
| async-drop | **2.69**<br><sub>p99 29 ms, overrun 0%</sub><br><sub>14.2 frames per sim second</sub> | **2.57**<br><sub>p99 38 ms, overrun 0%</sub><br><sub>12.8 frames per sim second</sub> | **2.68**<br><sub>p99 30 ms, overrun 0%</sub><br><sub>9.1 frames per sim second</sub> |

`async-drop` was run without `--realtime`, so the physics loop runs fast without waiting for rendering, and **the camera periods during that time are skipped**. This is why the RTF is high, and it cannot be compared with the RTF of `sync` / `async`. "Frames per sim second" in a cell is the number of images that actually arrived per second of simulation (20 at 20 Hz). For real-time use, add `--realtime` (the RTF then caps at 1.00. [realtime_performance.md](realtime_performance.md) §10).

**`async-drop --realtime`** (optional. `cad_wl`, 1 camera 640x360 `fast`): RTF **1.00**, p99 33 ms, overrun 0%, **19.8 frames per sim second** (4 frames skipped in 15 seconds), and one worker frame took 31.6 ms. More images arrived than with 1 camera without `--realtime` (14.2 frames per sim second). Our estimate is that when the loop is paced to the wall clock, one worker frame (31.6 ms) fits within one camera period (50 ms) (not verified). Images are delayed by 1 frame. The RTF caps at 1.00 because of the `--realtime` wait, so it cannot be compared with the RTF of the other modes. The time inside the loop was almost the same as 1 camera without `--realtime` (physics 10.2 / 10.1 ms, terrain 5.5 / 5.2 ms), but one worker frame took 31.6 ms, longer than 19.5 ms without `--realtime`. These are single values from different sweeps, and the reason was not checked (not verified).

**`async` and `async-drop` for loading** (optional. 1 camera 640x360 `fast`. `sync` and `deferred` are the values from §3):

| Condition | RTF | Ratio (÷ `sync` 1.23) | Frames per sim second | One worker frame |
|---|---|---|---|---|
| `sync` | **1.23**<br><sub>p99 59 ms, overrun 13%</sub> | — | 20 | — |
| `deferred` | **1.97**<br><sub>p99 38 ms, overrun 0%</sub> | ×1.61 | 20 (1 period late) | — |
| `async` | **2.11**<br><sub>p99 32 ms, overrun 0%</sub> | ×1.71 (×1.07 of `deferred`) | 20.03 (none skipped) | 21.6 ms |
| `async-drop` (without `--realtime`) | **3.13**<br><sub>p99 32 ms, overrun 0%</sub> | Not comparable | 10.13 (297 frames skipped) | 24.2 ms |

- `async` for loading gained about as much as `cad_wl` 1 camera `fast` (×1.72 of `sync`, ×1.56 between repeat medians). The difference between `async` and `deferred` (×1.07) is from one run each and from different sweeps, so it cannot be called a real difference.

**Rendering at 10 Hz and 20 Hz** (`cad_wl`, 640x360 `fast`):

| Condition | 10 Hz | 20 Hz | Ratio (10 Hz ÷ 20 Hz) |
|---|---|---|---|
| 1 camera `sync` | **1.81**<br><sub>p99 51 ms, overrun 2%</sub> | 1.25 (median 1.39)<br><sub>p99 63 ms, overrun 12%</sub> | ×1.45 |
| 1 camera `async` | **2.65**<br><sub>p99 33 ms, overrun 0%</sub> | 2.15<br><sub>p99 43 ms, overrun 0%</sub> | ×1.24 |
| 4 cameras `sync` | **1.48**<br><sub>p99 80 ms, overrun 20%</sub> | 1.19<br><sub>p99 73 ms, overrun 15%</sub> | ×1.24 |
| 4 cameras `async` | **2.52**<br><sub>p99 33 ms, overrun 0%</sub> | 1.84<br><sub>p99 51 ms, overrun 2%</sub> | ×1.37 |

- `--camera-hz 10` renders only once every 2 steps. The time of a step that renders does not change, so p99 does not drop much.
- The 1 camera `sync` ratio (×1.45) is divided by the slower first run at 20 Hz.
- `async` with rendering at 10 Hz delivers 10.07 frames per sim second without dropping frames.

**Rendering at 10 Hz and 20 Hz for `cad_backhoe` (pool 60) and loading** (optional 10 Hz and 20 Hz from §3. 1 camera 640x360 `fast` `sync`):

| Scene | 10 Hz | 20 Hz | Ratio (10 Hz ÷ 20 Hz) |
|---|---|---|---|
| `cad_backhoe` | **2.07**<br><sub>p99 43 ms, overrun 1%</sub> | 1.80<br><sub>p99 41 ms, overrun 0%</sub> | ×1.15 |
| Loading | **1.65**<br><sub>p99 59 ms, overrun 11%</sub> | 1.23<br><sub>p99 59 ms, overrun 13%</sub> | ×1.34 |

- As with `cad_wl` 1 camera `sync` (×1.45, ×1.30 against the median), p99 does not drop. The ×1.15 of `cad_backhoe` is within the spread of the `cad_backhoe` fast1 repeats (16.4% with `--grains 0`), and both sweeps are one run each, so it cannot be called a real gain.

**Not measured:** `deferred` with 2 and 4 cameras (except one run of 4 cameras `fast`), `balanced`, 1280x720. Rendering at 10 Hz with 2 cameras, `balanced` / `photo`, `run_site.py` machines other than `cad_backhoe`, `deferred`. Repeats of `deferred`. `async-drop --realtime` with 2 and 4 cameras and for scenes other than `cad_wl`. `--realtime` with `sync` and `async`.

### 4.3 Motion model × rigid grain pool

`--grains N` is the **upper limit** of rigid grains that can be active at once. Parked grains are also in the Genesis scene, so there is a fixed overhead that depends on N. The number of grains that actually move is decided by how the machine digs.

**No camera** (RTF. Ratio = pool 60 ÷ no pool):

| Scene | Kinematic pool 60 | Kinematic no pool | Ratio | Dynamic pool 60 | Dynamic no pool | Ratio |
|---|---|---|---|---|---|---|
| `cad_wl` | 3.21 | 19.84 | ×0.16 | 3.14 | 4.56 | ×0.69 |
| `cad_backhoe` | 4.61 (median 4.52) | 23.16 | ×0.20 | 2.67 (median 2.78) | 4.06 | ×0.66 |
| `cad_backhoe20` | 4.14 | 19.32 | ×0.21 | 2.61 | 3.99 | ×0.65 |
| `cad_dozer` | 3.79 | 17.98 | ×0.21 | 2.61 | 3.77 † | ×0.69 |
| `cad_truck` | 8.20 | 64.82 | ×0.13 | 4.52 | 7.00 | ×0.65 |
| Loading | 4.00 | 15.14 † | ×0.26 | 3.64 | 4.88 | ×0.75 |
| fleet (cell 0.2) | 2.02 | 3.54 | ×0.57 | 1.39 (median 1.38) | 1.75 † | ×0.79 |
| fleet (cell 0.1) | 1.81 | 3.07 | ×0.59 | — | — | — |

| Scene | Motion model | Physics [ms] (60 / none) | Active grains (mean / max / fraction at the limit) | Grains released |
|---|---|---|---|---|
| `cad_wl` | Dynamic | 8.9 / 4.5 | 8.73 / 60 / 7.0% | 184 |
| `cad_wl` | Kinematic | 11.6 / 0.0 | 9.85 / 60 / 8.0% | 169 |
| `cad_backhoe` | Kinematic | 8.7 / 0.6 | 9.55 / 60 / 5.3% | 108 |
| `cad_backhoe` | Dynamic | 10.2 / 4.0 | 10.32 / 60 / 6.2% | 115 |
| `cad_backhoe20` | Kinematic | 9.4 / 0.6 | 12.47 / 60 / 5.4% | 143 |
| `cad_backhoe20` | Dynamic | 10.3 / 4.0 | 12.57 / 60 / 7.0% | 180 |
| `cad_dozer` | Kinematic | 9.2 / 0.6 | 5.2 / 12 / 0% | 558 |
| `cad_dozer` | Dynamic | 10.0 / 4.3 | 3.86 / 10 / 0% | 508 |
| `cad_truck` | Kinematic | 5.5 / 0.3 | 0 / 0 / 0% | 0 |
| `cad_truck` | Dynamic | 7.8 / 4.9 | 0 / 0 / 0% | 0 |
| Loading | Dynamic | 6.8 / 3.7 | 2.63 / 16 / 0% | 100 |
| Loading | Kinematic | 8.6 / 0.0 | 9.56 / 60 / 4.5% | 294 |
| fleet (cell 0.2) | Kinematic | 24.6 / 14.0 | 2.76 / 18 / 0% | 62 |
| fleet (cell 0.2) | Dynamic | 35.9 / 28.4 | 8.43 / 60 / 2.5% | 179 |
| fleet (cell 0.1) | Kinematic | 27.0 / 15.7 | 18.0 / 60 / 9.5% | 327 |

(Active grains and grains released are the values of the pool 60 rows)

**fast1 (`sync`)** (RTF):

| Scene | Kinematic pool 60 | Kinematic no pool | Dynamic pool 60 | Dynamic no pool |
|---|---|---|---|---|
| `cad_wl` | 1.18 † | — | 1.25 (median 1.39) | 1.80 |
| `cad_backhoe` | 1.80 | 4.89 | 1.32 | — |
| `cad_backhoe20` | 1.48 | 3.21 | 1.19 | — |
| `cad_dozer` | 1.60 | 3.67 | 1.36 | — |
| `cad_truck` | 2.75 | 6.05 | 1.84 | — |
| Loading | 1.18 † | — | 1.23 | 1.47 |
| fleet (cell 0.2) | 0.74 | 1.35 | 0.56 | — |
| fleet (cell 0.1) | 0.79 | 1.22 | — | — |

- Even with a camera, pool 60 is 0.37 to 0.83 times no pool.
- fast1 of the dynamic variant of `cad_backhoe20` (1.19) had 7% overrun and overlapped with `ffmpeg` (§8.1).

**Motion model ratio** (pool 60. Ratio = dynamic ÷ kinematic):

| Scene | No camera, kinematic / dynamic | Ratio | fast1 kinematic / dynamic | Ratio |
|---|---|---|---|---|
| `cad_backhoe` | 4.61 / 2.67 (median 4.52 / 2.78) | ×0.58 | 1.80 / 1.32 | ×0.74 |
| `cad_backhoe20` | 4.14 / 2.61 | ×0.63 | 1.48 / 1.19 | ×0.80 |
| `cad_dozer` | 3.79 / 2.61 | ×0.69 | 1.60 / 1.36 | ×0.85 |
| `cad_truck` | 8.20 / 4.52 | ×0.55 | 2.75 / 1.84 | ×0.67 |
| fleet (cell 0.2) | 2.02 / 1.39 (dynamic median 1.38) | ×0.69 | 0.74 / 0.56 | ×0.77 |
| `cad_wl` | 3.21 / 3.14 | ×0.98 | 1.18 † / 1.25 (median 1.39) | — |
| Loading | 4.00 / 3.64 | ×0.91 | 1.18 † / 1.23 | — |

**Pool × camera** (`cad_wl` dynamic, fleet kinematic with cell 0.1. `sync`):

| Condition | Pool 60 | No pool | Ratio | Rendering [ms] (60 / none) |
|---|---|---|---|---|
| `cad_wl` no camera | 3.14 | 4.56 | ×0.69 | — |
| `cad_wl` fast1 | 1.25 | 1.80 | ×0.69 | 18.6 / 11.2 |
| `cad_wl` `raytrace` 1 camera (8 seconds) | 0.181 | 0.244 | ×0.74 | 249 / 183 |
| fleet (cell 0.1) no camera | 1.81 | 3.07 | ×0.59 | — |
| fleet (cell 0.1) fast1 | 0.79 | 1.22 | ×0.65 | 26.8 / 17.5 |

- With the pool, the rendering time is also longer. Our estimate is that this is because the rigid grains are added to the rendered scene, but this was not checked (not verified).
- The fast1 rendering time of 18.6 ms for `cad_wl` is from the first run, which has the slower rendering (repeats: 13.3 and 13.6 ms. §5).

**How to read:**

- For the `run_site.py` machines and fleet, the dynamic variant is 0.55 to 0.69 times the kinematic variant with no camera, and 0.67 to 0.85 times at fast1.
- **Our estimate is that the pool overhead is large for kinematic `run_site.py` machines because, with the pool, a Genesis scene is built and stepped (not isolated).** Kinematic `run_site.py` machines without a pool do not build a scene (`build_s` 0, `physics` = `kinematic_numpy`), and the physics time is 0.3 to 0.6 ms. With pool 60 a scene is built (`build_s` 8.8 to 9.1 s, `kinematic_numpy+genesis`), and physics becomes 5.5 to 9.4 ms. The overhead of building the scene, of stepping it, and of parked and active grains was not separated (not verified).
- **In this sweep the kinematic variants of `cad_wl` and loading built a Genesis scene even without the pool** (`physics` = `genesis_kinematic`, `build_s` 7.0 s and 7.7 s without the pool). Even so, pool 60 gives ×0.16 and ×0.26, so the overhead for these 2 cannot be explained by building the scene. Our estimate is that it is the overhead of stepping rigid bodies including the grains, but this was not checked (not verified).
- **The pool rows for `cad_truck` measure only the fixed overhead of the parked grains.** It does not release a single grain in 20 seconds (`spawned` 0 and `active_max` 0 in `rock_stats`). Even so, kinematic goes from 64.82 → 8.20. The overhead of the parked grains themselves and the overhead of building and stepping the scene were not separated.
- **Dynamic scenes already have a scene**, so the pool ratio is ×0.65 to 0.79.
- For `cad_wl` and loading, the kinematic and dynamic variants are almost the same when there is a pool (both have a Genesis scene, and the physics time is longer in the kinematic variant: `cad_wl` 11.6 / 8.9 ms, loading 8.6 / 6.8 ms). The number of active grains also differs (loading 9.56 / 2.63).
- **Reading the 2×2** (no camera): Without the pool, the kinematic variant is 2.0 to 9.3 times faster than the dynamic variant (`cad_backhoe` 23.16 / 4.06, `cad_backhoe20` 19.32 / 3.99, `cad_dozer` 17.98 / 3.77 †, `cad_truck` 64.82 / 7.00, `cad_wl` 19.84 / 4.56, loading 15.14 † / 4.88, fleet 3.54 / 1.75 †). With pool 60, the difference shrinks to about 1.8 times or less. The gain from removing the pool is 1.3 to 1.5 times for the dynamic variant and 1.8 to 7.9 times for the kinematic variant.

**Not measured:** fast1 dynamic without the pool (`cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck`, fleet cell 0.2), and kinematic without the pool (`cad_wl`, loading). Combinations of the pool on/off with `balanced` / `photo` / `async` / `deferred` (except `raytrace` 1 camera). Combinations of the pool on/off with the GPU backend. For the `run_site.py` machines with pool 60, cameras were measured only at fast1 plus 4 cameras and `balanced` for `cad_dozer` and `cad_truck`, 10 Hz and `river` for `cad_backhoe`, and `deferred` at fast1 (§3) (§3, §4.1 (d), §4.2, §4.9).

### 4.4 Pool limit and active grains

**Limit** (`cad_wl`, no camera, dynamic):

| Limit | RTF | Physics [ms] | Of which rigid grains [ms] | Mean active grains | Max | Fraction at the limit | Grains released |
|---|---|---|---|---|---|---|---|
| 0 | 4.56 | 4.5 | 0.0 | — | — | — | — |
| 30 | 3.31 | 7.6 | 1.36 | 6.47 | 30 | 7.7% | 132 |
| 60 (default) | 3.14 | 8.9 | 1.39 | 8.73 | 60 | 7.0% | 184 |
| 120 | 2.33 | 13.5 | 1.83 | 12.8 | 120 | 5.7% | 277 |
| 240 (optional) | 1.44<br><sub>p99 97 ms, overrun 11%</sub> | 25.4 | 3.22 | 18.6 | 240 | 3.0% | 441 |

- At every limit, grains reached the limit at least once (`active_max` = limit, fraction at the limit 3.0 to 7.7%). Raising the limit also increases the mean number of active grains (6.47 → 8.73 → 12.8 → 18.6) and the number of grains released.
- So changing the limit changes both the number of rigid bodies including parked ones (fixed overhead) and the number of active grains. The `cad_wl` rows cannot separate the two.
- The rigid grain pool processing itself (`rocks_ms`) is 1.4 to 3.2 ms; most of the increase in physics is the Genesis rigid-body step including the grains.
- Limit 240 is ×0.62 of 120 and ×0.46 of 60, and the overrun reached 11% even with no camera (one optional run).

**Limit for the `run_site.py` machines and fleet** (no camera, kinematic. Limit 60 is the value from §3, 30 and 120 are optional. fleet with cell 0.2):

| Scene | 0 | 30 | 60 (default) | 120 | Physics [ms] (0 / 30 / 60 / 120) | Mean / max active grains (30 / 60 / 120) | Grains released (30 / 60 / 120) |
|---|---|---|---|---|---|---|---|
| `cad_backhoe` | 23.16 | 4.51 (×0.98) | 4.61 (median 4.52) | 2.92 (×0.63) | 0.6 / 8.6 / 8.7 / 14.5 | 6.27 / 30, 9.55 / 60, 18.1 / 120 | 72 / 108 / 172 |
| fleet | 3.54 | 2.24 (×1.11) | 2.02 | 1.37 (×0.68) | 14.0 / 22.2 / 24.6 / 36.3 | 2.76 / 18 (all 3) | 62 (all 3) |

(Values in parentheses are ratios to limit 60)

- **For fleet, changing the limit did not change the active grains (mean 2.76, max 18) or the grains released (62).** So the differences between the 3 fleet rows show the fixed overhead from the number of parked grains. The physics time increases by +2.4 ms from 30 → 60 and +11.7 ms from 60 → 120, more than proportional to the limit. The reason was not checked (not verified).
- For `cad_backhoe`, limits 30 and 60 are almost the same (×0.98. Within the 2.9% spread of the `cad_backhoe` default no-camera repeats), and the physics time was 8.6 / 8.7 ms. At limit 120 the mean number of active grains rises to 18.1, and physics is 14.5 ms.
- The limit 0 (no pool) rows either do not build a Genesis scene (`cad_backhoe`) or build one with no rigid grains (fleet), so the difference to limit 30 includes the scene overhead of §4.3.

**Limit × camera** (`cad_wl`, 1 camera 640x360 `fast` `sync`): Limit 120 (optional) was 1.03 (p99 82 ms, overrun 41%), ×0.83 of 1.25 at limit 60 (median 1.39) (×0.75 against the median). This is about the same as the no-camera ratio (120 ÷ 60 = ×0.74).

**Rendering of parked grains** (`--show-parked-grains`. Optional. `cad_wl`, 1 camera 640x360 `fast` `sync`): 0.97 † (p99 101 ms, overrun 55%), ×0.78 of 1.25 for the row without it (median 1.39) (×0.70 against the median). The rendering inside the loop is 24.9 ms (18.6 ms for the row without it; repeats 13.3 and 13.6 ms), and physics is 11.5 ms (9.3 ms). This run overlapped with a period when a `python` process outside the measurement used 2.8 to 6.5 cores (†, §8.1), so how much is the overhead of the switch cannot be separated.

**Number of active grains and RTF**: Even in the same scene with the same limit, the number of active grains changes with how the machine digs (example: kinematic fleet has a mean of 18.0 with cell 0.1 and 2.76 with 0.2; loading has 2.63 dynamic and 9.56 kinematic). So the comparisons in §4.3 and §4.5 also include differences in the number of grains. Read `active_mean`, `active_max` and `cap_hit_pct` of each row side by side.

**Not measured:** Limit 240 for the `run_site.py` machines, fleet and with cameras. Combinations of limit and camera (except fast1 at 120 for `cad_wl`). Limits for `run_site.py` machines other than `cad_backhoe`. A measurement of `--show-parked-grains` without overlap, and for scenes other than `cad_wl`.

### 4.5 Soil type × height-field cell

**Soil type** (no camera, pool 60, cell 0.1 (0.2 for fleet). Values in parentheses are mean / max active grains):

| Scene | soil | crushed_stone | coarse_rock | soil_dry (cohesion 0) |
|---|---|---|---|---|
| `cad_wl` | **3.14** (8.73 / 60) | 3.32 (8.07 / 60) | 3.21 (8.59 / 60) | 3.21 (9.31 / 60) |
| `cad_backhoe` | 3.77 (11.31 / 60) | **4.61** (9.55 / 60) | 4.36 (2.98 / 12) | — |
| `cad_backhoe20` | 3.28 (13.34 / 60) | **4.14** (12.47 / 60) | 3.91 ‡ (12.36 / 60) | — |
| `cad_dozer` | 3.17 (4.94 / 11) | **3.79** (5.2 / 12) | 3.45 (6.5 / 15) | — |
| `cad_truck` | 7.89 (0 / 0) | **8.20** (0 / 0) | 8.26 (0 / 0) | — |
| Loading | 3.50 (2.33 / 12) | **3.64** (2.63 / 16) | 3.68 (2.5 / 16) | — |
| fleet (cell 0.2) | 1.89 (2.94 / 20) | **2.02** (2.76 / 18) | 2.01 (2.54 / 17) | — |

(Bold is the default soil type)

- For the `run_site.py` machines, soil was 16 to 21% slower than the default (crushed_stone) (`cad_backhoe` ×0.82, `cad_backhoe20` ×0.79, `cad_dozer` ×0.84), and coarse_rock was 5 to 9% slower. For `cad_truck`, loading, fleet and `cad_wl` the difference is −6 to +6%.
- With soil, the rigid grain pool processing (`rocks_ms`) takes longer (`cad_backhoe` 4.3 ms, crushed_stone 2.5 ms, coarse_rock 2.6 ms. `cad_wl`: soil 1.39 ms, crushed_stone 0.42 ms). Our estimate is that this comes from the cohesion and viscosity processing of soil. soil_dry for `cad_wl` (soil with cohesion 0) was 0.46 ms, about the same as crushed_stone and coarse_rock.
- With coarse_rock, `cad_backhoe` had fewer active grains (mean 2.98, max 12). Our estimate is that larger grains reduce the number of grains per dug volume (not verified).

**Height-field cell** (no camera, default soil type, pool 60):

| Scene | 0.1 m | 0.2 m | 0.3 m | Terrain [ms] (0.1 / 0.2 / 0.3) |
|---|---|---|---|---|
| `cad_wl` | 3.14 | 3.21 | 3.34 | 4.6 / 4.0 / 3.8 |
| `cad_backhoe` | 4.61 | 4.63 | 4.72 | 1.9 / 1.7 / 1.5 |
| `cad_backhoe20` | 4.14 | 4.49 | 4.57 | 2.4 / 1.8 / 1.7 |
| `cad_dozer` | 3.79 | 4.47 | 4.65 | 3.9 / 2.1 / 1.8 |
| `cad_truck` | 8.20 | 8.53 | 8.56 | 0.5 / 0.4 / 0.4 |
| Loading | 3.64 | 3.72 | 3.81 | 4.1 / 3.6 / 3.4 |
| fleet | 1.81 | 2.02 | 1.93 | Included in physics |

- Making the cell coarser from 0.1 → 0.3 m gave +2 to +23% RTF (the largest is ×1.23 for `cad_dozer`). The terrain time drops, but the other times (pool, Genesis step) are large, so the effect on the RTF is smaller.
- The cell also changes how the soil is dug, which changes the number of active grains (`cad_dozer` grains released 558 → 350 → 286; fleet mean 18.0 at 0.1, 2.76 at 0.2, 2.77 at 0.3). The fleet 0.1 value is the fleet run with cell 0.1 (`--cell 0.1 --render sync`. There is no camera, so the rendering option has no effect), so comparing it with the 0.2 and 0.3 rows mixes in the difference in the number of grains.

**Cell 0.05 m** (optional. `cad_wl`, no camera, soil, pool 60): 2.30 (p99 39 ms, overrun 0%), ×0.73 of 3.14 at 0.1 m. Terrain is 8.5 ms (4.6 ms at 0.1 m), physics is 10.0 ms (8.9 ms), and the mean number of active grains is 9.15 (8.73).

**Cell without the pool** (optional. `cad_wl`, no camera, `--grains 0`): 0.2 m 4.45, 0.3 m 4.45, ×0.98 of 4.56 at 0.1 m (221-run sweep). Terrain is 3.7 ms (4.1 ms at 0.1 m), but physics was 4.9 to 5.0 ms (4.5 ms). The differences are single values from different sweeps, and compared with +2% and +6% with pool 60 (table above), no effect of the coarser cell is visible.

**Soil type and cell × camera** (optional. 1 camera 640x360 `fast` `sync`, pool 60. The compared row is fast1 of the 221-run sweep):

| Scene | Condition | RTF | Compared row | Ratio | Display update / rendering [ms] (compared row) |
|---|---|---|---|---|---|
| `cad_wl` | crushed_stone | **1.27**<br><sub>p99 59 ms, overrun 9%</sub> | soil 1.25 (median 1.39) | ×1.02 (×0.91 against the median) | 4.1 / 18.7 (4.7 / 18.6) |
| `cad_wl` | coarse_rock | **1.08**<br><sub>p99 76 ms, overrun 43%</sub> | soil 1.25 (median 1.39) | ×0.87 (×0.78 against the median) | 7.3 / 22.2 (4.7 / 18.6) |
| `cad_wl` | Cell 0.3 m | **1.48**<br><sub>p99 48 ms, overrun 1%</sub> | Cell 0.1 m 1.25 (median 1.39) | ×1.19 (×1.06 against the median) | 2.5 / 14.6 (4.7 / 18.6) |
| fleet | Cell 0.3 m | **0.78**<br><sub>p99 82 ms, overrun 86%</sub> | Cell 0.2 m 0.74 | ×1.06 | 4.3 / 34.1 (5.3 / 36.5) |

- The soil type difference for `cad_wl` is, as with no camera (+2 to +6% compared with soil, table above), within the spread of the repeats (12.5%) for crushed_stone. coarse_rock is ×0.78 against the median, and the display update increases from 4.7 → 7.3 ms. The reason for the increase in display update was not checked (not verified).
- With cell 0.3 m and a camera, the display update (4.7 → 2.5 ms) and rendering (18.6 → 14.6 ms) became shorter. The rendering value of 18.6 ms is from the slower first run (repeats 13.3 and 13.6 ms. §5). The ×1.06 against the median is within the spread.

**Not measured:** Combinations of soil type and cell (each was changed one at a time). Combinations of soil type and motion model. Combinations of soil type and camera for scenes other than `cad_wl`. Cell 0.05 for scenes other than `cad_wl`. soil_dry for scenes other than `cad_wl`.

### 4.6 T0 × MPM (GPU)

The arguments are the same as in the demo manifest (`[methods.*]` in `configs/demos/manifest.toml`). With MPM the pool becomes 0, so the compared T0 rows also use no pool (`--grains 0`).

**`cad_wl` (dig, `--device gpu`)**:

| Method | No camera | fast1 | Physics [ms] (no camera) |
|---|---|---|---|
| T0 (`--granular-scene small_pile --grains 0`) | **2.00**<br><sub>p99 63 ms, overrun 1%</sub> | **1.46**<br><sub>p99 51 ms, overrun 3%</sub> | 12.0 |
| region (`--granular mpm`) | **1.57** (3 runs 1.546–1.578)<br><sub>p99 44 ms, overrun 0%</sub> | **1.11**<br><sub>p99 56 ms, overrun 14%</sub> | 16.7 |
| cut (`hybrid_dig.yaml`) | **1.63**<br><sub>p99 53 ms, overrun 3%</sub> | **1.11**<br><sub>p99 74 ms, overrun 25%</sub> | 15.1 |
| Large particles (`coarse_0.1.yaml`, 0.1 m, 4096 particles) | **1.77**<br><sub>p99 45 ms, overrun 0%</sub> | **1.37**<br><sub>p99 55 ms, overrun 5%</sub> | 15.1 |

- MPM for `cad_wl` is 0.78 to 0.89 times the T0 GPU run with no camera, and 0.76 to 0.94 times at fast1, and all reached RTF ≥ 1.

**`run_site.py` machines (`--device gpu`)**:

| Machine type | T0 no camera | region no camera | region fast1 | cut no camera | Large particles (0.1 m) no camera |
|---|---|---|---|---|---|
| `cad_backhoe` (`small_pile`) | 23.23 | **0.98**<br><sub>overrun 71%</sub> | **0.79**<br><sub>overrun 100%</sub> | **1.32**<br><sub>overrun 5%</sub> | **1.42**<br><sub>overrun 1%</sub> |
| `cad_dozer` (`small_windrow`) | 28.46 | **1.10**<br><sub>overrun 5%</sub> | **0.88**<br><sub>overrun 91%</sub> | **1.16** (`dozer_cut.yaml`)<br><sub>overrun 43%</sub> | **1.56**<br><sub>overrun 0%</sub> |
| `cad_truck` (`dump`) | 62.89 | **1.46**<br><sub>overrun 0%</sub> | **0.99**<br><sub>overrun 39%</sub> | — (cannot be set up) | **1.46**<br><sub>overrun 0%</sub> |

- The T0 rows for the `run_site.py` machines have no camera and no pool, so no Genesis scene is built (`build_s` 0), and the values are NumPy only. This is not a like-for-like comparison with MPM.
- In the kinematic particle mode, the step of the Genesis scene (MPM) is included in `granular_ms`. It was 32.6 to 49.5 ms for region, 34.0 to 41.1 ms for cut, and 30.6 to 32.7 ms for large particles.
- MPM for the `run_site.py` machines was 0.98 to 1.56 with no camera and 0.79 to 0.99 at fast1. All 3 fast1 runs are RTF < 1.
- The `sim_s` of the `--device gpu` runs (T0 and MPM) is 16.8 seconds for `cad_backhoe` and 19.45 seconds for `cad_dozer`. The CPU runs are 17.0 seconds and 20.0 seconds with or without the pool (the same for the `--grains 0` rows). The reason the work finishes at a different time is not verified.

**MPM settings** (optional. Each changes one thing from `cad_wl` region (`--device gpu --granular mpm`, no camera). The region defaults are particle size 0.05 m, automatic particle count (32768 particles at 0.1 m or below; for coarser particles, the count that gives the same volume as 32768 particles at 0.05 m), automatic MPM grid (10 /m if the particles are 0.1 m cell or below, otherwise 0.5 / particle size), and particle display. The compared row is region 1.57 of the 221-run sweep (3 runs 1.546–1.578, spread 2.0%)):

| Changed | RTF | Ratio (÷ region 1.57) | Physics [ms] | Particles [ms] |
|---|---|---|---|---|
| None (region, 221-run sweep) | **1.57**<br><sub>p99 44 ms, overrun 0%</sub> | — | 16.7 | 0.88 |
| Particles 0.2 m (`--granular-psize 0.2`) | **1.74**<br><sub>p99 48 ms, overrun 1%</sub> | ×1.11 | 15.4 | 0.21 |
| Particles 0.3 m (`--granular-psize 0.3`) | **1.75**<br><sub>p99 49 ms, overrun 0%</sub> | ×1.12 | 15.5 | 0.20 |
| Particle count 65536 (`--particle-budget 65536`) | **1.55**<br><sub>p99 45 ms, overrun 0%</sub> | ×0.99 | 16.9 | 0.94 |
| cut + particle count 16384 (`--granular-scheme cut --particle-budget 16384`) | **1.58**<br><sub>p99 57 ms, overrun 6%</sub> | ×1.01 | 15.9 | 1.74 |
| MPM grid 20 /m (`--granular-grid-density 20`) | **0.73**<br><sub>p99 172 ms, overrun 50%</sub> | ×0.46 | 35.2 | 0.88 |
| Soil type crushed_stone | **1.55**<br><sub>p99 46 ms, overrun 0%</sub> | ×0.99 | 16.9 | 0.93 |

- **A finer MPM grid made it much slower** (10 → 20 /m gives ×0.46, physics 16.7 → 35.2 ms). Larger particles give ×1.11 to 1.12, with no difference between 0.2 m and 0.3 m. The differences for particle count (65536), cut (16384 particles) and soil type are ±1%, within the spread of the region repeats (2.0%).
- A finer grid increases the physics time while particles [ms] does not change, so for `cad_wl` this reads as the MPM step being included in physics (`phys_ms`) (not checked).

**MPM × camera** (optional. `cad_wl` region, 1 camera 640x360 `fast`. The compared row is region fast1 `sync` 1.11 of the 221-run sweep):

| Condition | RTF | Ratio (÷ 1.11) | Rendering inside the loop [ms] | Frames per sim second |
|---|---|---|---|---|
| region, `sync` (221-run sweep) | **1.11**<br><sub>p99 56 ms, overrun 14%</sub> | — | 10.5 | 20 |
| levelset display (`--granular-vis levelset`), `sync` | **0.77**<br><sub>p99 111 ms, overrun 52%</sub> | ×0.70 | 26.8 | 20 |
| region, `async` | **1.33**<br><sub>p99 52 ms, overrun 3%</sub> | ×1.20 | 1.5 (wait. One worker frame 10.2 ms) | 20.07 (none skipped) |

- The levelset display took 16 ms longer to render than the particle display, and gave RTF < 1.
- With MPM, `async` was also faster than `sync` and did not drop frames (`frames_skipped` 0). The gain is smaller than `async` ÷ `sync` for T0 `cad_wl` (×1.26 to 2.10, §4.2).

**MPM substeps for the `run_site.py` machines** (optional. `cad_backhoe`, region, `small_pile`, no camera. The default is 5. The compared row is region 0.98 of the 221-run sweep):

| Substeps | RTF | Ratio (÷ 0.98) | Particles [ms] |
|---|---|---|---|
| 3 | **0.90**<br><sub>p99 60 ms, overrun 100%</sub> | ×0.92 | 53.4 |
| 5 (default, 221-run sweep) | **0.98**<br><sub>p99 55 ms, overrun 71%</sub> | — | 49.5 |
| 10 | **0.50**<br><sub>p99 107 ms, overrun 100%</sub> | ×0.51 | 97.7 |

- At 10, the MPM step (`granular_ms`) almost doubled, and the RTF dropped to about half.
- **3 was slower than 5** (particles 53.4 ms and 49.5 ms). These are one run each, from different sweeps. At grid 10, a request of 3 is raised to 5 ([granular_entities.md](granular_entities.md) §2.2), so this is probably the spread of two runs with the same setting; the value these runs used is not in the record, so this was not verified.

**MPM for fleet** (optional. `run_fleet.py --models cad --motion kinematic --device gpu`, cell 0.2, kinematic. With MPM the pool becomes 0, so the compared row also uses `--grains 0`):

| Method (`--granular-config`) | No camera | Ratio (÷ T0 GPU 3.36) | Physics [ms] | Particles [ms] |
|---|---|---|---|---|
| T0, GPU (`--grains 0`) | **3.36**<br><sub>p99 18 ms, overrun 1%</sub> | — | 14.7 | — |
| `fleet_region.yaml` (region for both loader and excavator, 0.05 m, 65536 particles) | **0.61**<br><sub>p99 150 ms, overrun 75%</sub> | ×0.18 | 82.4 | 10.0 |
| `fleet_loader_cut.yaml` (cut for the loader only, 0.05 m) | **0.95**<br><sub>p99 109 ms, overrun 25%</sub> | ×0.28 | 52.7 | 1.2 |
| `fleet_cut_0.1.yaml` (cut for both machines, 0.1 m, 4096 particles) | **0.89**<br><sub>p99 80 ms, overrun 76%</sub> | ×0.27 | 55.8 | 0.6 |

- **MPM for fleet was RTF < 1 with no camera for all 3 profiles.** Adding fast1 `sync` to `fleet_region` gives 0.45 (p99 178 ms, overrun 100%, ×0.74 of no camera).
- T0 on GPU for fleet (3.36) was ×0.95 of CPU T0 without the pool (3.54 in the 221-run sweep).
- The physics time of fleet is the update of all machines. Our estimate is that the MPM step is also included there, but this was not checked (not verified).

**MPM × the other motion model** (optional. No camera, `--device gpu`, region. The compared row is region with the motion model of the 221-run sweep):

| Scene | Motion model of the sweep | The other motion model | Ratio | Physics [ms] (sweep → other) |
|---|---|---|---|---|
| `cad_wl` (dynamic → kinematic) | 1.57 (3 runs 1.546–1.578) | **2.18**<br><sub>p99 32 ms, overrun 0%</sub> | ×1.39 | 16.7 → 18.8 |
| `cad_backhoe` (kinematic → dynamic, `small_pile`) | 0.98 | **0.66**<br><sub>p99 84 ms, overrun 100%</sub> | ×0.67 | 1.1 → 49.4 |
| `cad_dozer` (kinematic → dynamic, `small_windrow`) | 1.10 | **0.71**<br><sub>p99 79 ms, overrun 100%</sub> | ×0.65 | 1.2 → 45.3 |

- MPM for `cad_wl` was faster in the kinematic variant (×1.39). The physics time is longer in the kinematic variant, so the speedup is in parts other than physics (terrain 5.1 → 2.7 ms and others). The breakdown was not checked (not verified).
- The combination of dynamic `run_site.py` machines and MPM was RTF < 1 with 100% overrun even with no camera. The ratio to the kinematic variant (×0.65 to 0.67) is about the same as dynamic ÷ kinematic for T0 with pool 60 (×0.55 to 0.69, §4.3). In the dynamic variant, the MPM step appears to be included in the physics time (physics 45 to 49 ms, particles 6.7 to 7.4 ms), but this was not checked (not verified).
- The `sim_s` of the dynamic variant was 16.85 seconds for `cad_backhoe` and 19.5 seconds for `cad_dozer`.

**Not measured:** T0 fast1 (GPU) for the `run_site.py` machines. cut and large-particle fast1 for the `run_site.py` machines. cut for `cad_truck` (cannot be set up), and the combination of dynamic `cad_truck` and MPM. Combinations of MPM and the pool (with MPM the pool is 0). For MPM with cameras in fleet, only fast1 of `fleet_region`. Particle size, count, grid and display of MPM for the `run_site.py` machines and fleet. Substeps only for region of `cad_backhoe`. MPM repeats only for region of `cad_wl` (§5).

### 4.7 CPU / GPU physics backend

`cad_wl` (dynamic, pool 60, 640x360 `fast`):

| Condition | CPU | GPU | Ratio (GPU ÷ CPU) |
|---|---|---|---|
| No camera | **3.14**<br><sub>p99 25 ms, overrun 0%</sub> | **1.24**<br><sub>p99 89 ms, overrun 23%</sub> | ×0.40 |
| 1 camera `sync` | **1.25** (median 1.39)<br><sub>p99 63 ms, overrun 12%</sub> | **0.83**<br><sub>p99 120 ms, overrun 72%</sub> | ×0.67 |
| 1 camera `async` | **2.15** (median 2.16)<br><sub>p99 43 ms, overrun 0%</sub> | **1.06**<br><sub>p99 95 ms, overrun 39%</sub> | ×0.49 |
| 4 cameras `sync` | **1.19** (median 1.09)<br><sub>p99 73 ms, overrun 15%</sub> | **0.74** (optional)<br><sub>p99 124 ms, overrun 84%</sub> | ×0.62 (×0.68 against the median) |
| 1 camera `balanced` `sync` | **1.08**<br><sub>p99 72 ms, overrun 35%</sub> | **0.78** (optional)<br><sub>p99 117 ms, overrun 82%</sub> | ×0.72 |

- Time per step (CPU → GPU, §6): physics 8.9 → 25.5 ms (no camera), 9.3 → 28.6 ms (1 camera `sync`), 9.5 → 28.8 ms (1 camera `async`). Of this, rigid grains 1.4 to 1.5 → 2.8 to 3.1 ms. Terrain 4.6 → 7.9 ms (no camera). `sync` rendering was 18.6 → 9.9 ms, and one `async` worker frame was 20.9 → 17.9 ms.
- In this scene, computing physics (Genesis rigid bodies) on the GPU takes longer than on the CPU. The reason was not checked (not verified).
- Within the GPU backend, against 1 camera `fast` `sync` 0.83, 4 cameras gave 0.74 (×0.88) and `balanced` 0.78 (×0.94), so the drop from camera count and quality was about the same as on CPU (4 cameras ×0.96, `balanced` ×0.87. §4.1 (a)). The GPU 4-camera and `balanced` values are one optional run each, from a different sweep than the GPU 1-camera row. Physics is 26.1 ms (4 cameras) and 30.0 ms (`balanced`), and the rendering inside the loop is 21.0 ms and 10.9 ms.
- The T0 GPU rows in the MPM section (§4.6) are not a backend comparison even when compared with the CPU rows. For `cad_wl`, `--granular-scene small_pile` is added; for the `run_site.py` machines, the CPU rows are kinematic NumPy only (no Genesis scene), and `sim_s` also differs.

**Not measured:** GPU backend with 2 cameras, 1280x720, `photo`, `async` with `balanced` / 4 cameras, no pool, dynamic `run_site.py` machines, `deferred`.

### 4.8 numba × NumPy kernels

The NumPy rows set the 5 environment variables `COARIA_TERRAIN_KERNEL`, `COARIA_WHEEL_SUPPORT_KERNEL`, `COARIA_KINEMATICS_KERNEL`, `COARIA_CAMERA_KERNEL` and `COARIA_PAYLOAD_HEAP_KERNEL` to `numpy`. The code is the same (`sweep-2026-12-17`); only the kernels differ.

| Condition | numba | numpy | Ratio (numba ÷ numpy) | Terrain [ms] (numba / numpy) | Spread of numba repeats (§5) |
|---|---|---|---|---|---|
| `cad_wl` no camera | 3.14 (3 runs 3.135–3.138) | 2.65 | ×1.18 | 4.6 / 6.3 | 0.1% |
| `cad_wl` 1 camera `sync` `fast` | 1.25 (median 1.39) | 1.30 | ×1.07 by median | 4.8 / 6.4 | 12.5% |
| `cad_wl` 1 camera `async` `fast` | 2.15 (median 2.16) | 2.07 | ×1.05 by median | 5.0 / 6.8 | 8.7% |
| `cad_wl` 4 cameras `sync` `fast` | 1.19 (median 1.09) | 1.09 | ×1.00 by median | 5.0 / 6.5 | 10.1% |
| `cad_wl` 1 camera `sync` `photo` | 0.87 | 0.51 | ×1.69 | 5.5 / 6.6 (post-processing 4.8 / 38.8 ms) | — |
| `cad_backhoe` fast1 (`--grains 0`) | 4.89 (median 4.57) | 3.55 | ×1.29 by median | 1.5 / 2.6 | 16.4% |
| `cad_backhoe` `photo` 1 camera (`--grains 0`) | 1.86 | 0.70 | ×2.64 | 2.0 / 2.7 | — |
| fleet fast1 (cell 0.1) | 0.79 (median 0.79) | 0.72 | ×1.09 by median | Included in physics | 0.8% |
| fleet `photo` 1 camera (cell 0.2) | 0.54 | 0.37 | ×1.45 | Included in physics (post-processing 5.4 / 39.5 ms) | — |
| `cad_backhoe` default no camera | 4.61 (median 4.52) | 3.51 † | ×1.29 by median | 1.9 / 3.4 | 2.9% |
| `cad_backhoe20` default no camera | 4.14 | 3.26 † | ×1.27 | 2.4 / 4.4 | — |
| `cad_dozer` default no camera | 3.79 | 2.92 † | ×1.30 | 3.9 / 6.7 | — |
| `cad_truck` default no camera | 8.20 | 7.71 † | ×1.06 | 0.5 / 0.9 | — |
| Loading default no camera | 3.64 | 3.12 | ×1.17 | 4.1 / 5.5 | — |
| fleet default no camera (cell 0.2) | 2.02 | 1.71 | ×1.18 | Included in physics | — |
| `cad_backhoe` dynamic no camera | 2.67 (median 2.78) | 2.31 | ×1.20 by median | 6.8 / 9.4 | 4.0% |

(For the terrain column, numba uses the value of the first run)

- With no camera it is ×1.06 to 1.30. However, in the 4 rows marked †, other `python` processes overlapped during the measurement, so the numpy values may be low and the ratios too large.
- With `photo` it is ×1.45 to 2.64, the largest effect. The camera post-processing (`post_ms_per_step`) goes from about 39 ms to about 5 ms.
- For `cad_wl` `fast` with cameras, the difference is smaller than the spread of the repeats (8.7 to 12.5%) and cannot be called a real difference. `cad_backhoe` fast1 (×1.29) and fleet fast1 (×1.09) are differences larger than the spread.

**Time handled by numba** (numpy → numba. For conditions with repeats, numba is the median of 3 runs):

- Terrain: `cad_wl` no camera 6.32 → 4.57 ms, `cad_backhoe` 1 camera `fast` 2.58 → 1.58 ms.
- Display update: `cad_wl` 1 camera `sync` `fast` 5.19 → 4.71 ms, fleet 1 camera `fast` 7.75 → 7.13 ms.
- Physics: −0.1 to −1.1 ms for `cad_wl` (no camera 9.94 → 8.89, 1 camera `sync` 10.19 → 9.57, 1 camera `async` 10.76 → 9.83, 4 cameras 10.50 → 10.42), −2.6 to −4.5 ms for fleet (1 camera `fast` 33.65 → 29.18, cell 0.2 no camera 29.08 → 24.60, cell 0.2 `photo` (one run each) 30.53 → 27.95). Our estimate is that the wheel support and kinematics kernels are included in the physics time, but which kernel was not checked (not verified).
- `photo` camera post-processing: 38.8 → 4.8 ms for `cad_wl` 1 camera `sync` `photo`. The rendering excluding post-processing is 32.7 ms with numpy and 28.1 ms with numba. For `cad_wl` `sync`, `render_ms` includes the post-processing (note in §6). The `run_site.py` machine rows have no post-processing column. Our estimate is that it is included in `render_ms`, but this was not checked (not verified).
- The numba camera post-processing is compiled and runs in parallel (up to 8 threads by default, configurable with `COARIA_CAMERA_THREADS`).

**Effect by combination:**

- **Quality:** For `cad_wl` 1 camera `sync`, `fast` ×1.07 (median), `photo` ×1.69. For `cad_backhoe` (`--grains 0`), `fast` ×1.29 (median), `photo` ×2.64. For fleet, `fast` ×1.09 and `photo` ×1.45, but `fast` is cell 0.1 and `photo` is cell 0.2.
- **Rendering mode:** For `cad_wl` 1 camera `fast`, `sync` ×1.07 and `async` ×1.05 (both medians. Within the spread).
- **Number of cameras:** For `cad_wl` `fast` `sync`, 1 camera ×1.07 and 4 cameras ×1.00 (both medians. Within the spread).
- **Motion model:** For `cad_backhoe` (pool 60, no camera), kinematic ×1.29 and dynamic ×1.20 (both medians).
- **Scene (default, no camera):** ×1.06 (`cad_truck` †) to ×1.30 (`cad_dozer` †). Rows without †: loading ×1.17, fleet ×1.18.

**Not measured:** numba and NumPy for the `run_site.py` machines with no pool and no camera (no pool only for fast1 and `photo`). numba and NumPy with 1280x720, `balanced`, `deferred`, the GPU backend and MPM.

### 4.9 Field, background, shadows and other switches

These are rows from the 58 optional runs. Each adds one switch to, or changes the field of, the defaults (pool 60, cell 0.2 for fleet). The compared row is the row of the 221-run sweep with the same scene and the same cameras (no camera: §3; fast1 `sync`: the `sync` column of §3). For `cad_wl` fast1, the ratio to the median of the repeats (1.39) is also given.

| Scene | Condition | RTF | Compared row | Ratio | Rendering inside the loop [ms] (compared row) | GPU increase [MB] (compared row) |
|---|---|---|---|---|---|---|
| `cad_wl` | `--field river`, no camera | **2.97**<br><sub>p99 29 ms, overrun 0%</sub> | 3.14 | ×0.95 | — | 16 (30) |
| `cad_wl` | `--field river`, fast1 | **1.20**<br><sub>p99 63 ms, overrun 23%</sub> | 1.25 (median 1.39) | ×0.96 (×0.87) | 19.1 (18.6) | 171 (170) |
| `cad_wl` | `--no-scenery`, fast1 | **1.29**<br><sub>p99 59 ms, overrun 10%</sub> | 1.25 (median 1.39) | ×1.04 (×0.93) | 15.7 (18.6) | 164 (170) |
| `cad_wl` | `--no-shadow`, fast1 | **1.29**<br><sub>p99 60 ms, overrun 12%</sub> | 1.25 (median 1.39) | ×1.03 (×0.93) | 16.1 (18.6) | **42** (170) |
| `cad_wl` | `--randomize-camera`, fast1 | **1.19**<br><sub>p99 64 ms, overrun 21%</sub> | 1.25 (median 1.39) | ×0.96 (×0.86) | 19.1 (18.6) | 170 (170) |
| `cad_wl` | `--no-wheel-support`, no camera | **3.31**<br><sub>p99 23 ms, overrun 0%</sub> | 3.14 | ×1.05 | — | 16 (30) |
| `cad_backhoe` | `--field river`, fast1 | **1.43**<br><sub>p99 49 ms, overrun 1%</sub> | 1.80 | ×0.79 | 16.1 (12.3) | 165 (164) |
| fleet | `--field river`, fast1 | **0.75**<br><sub>p99 85 ms, overrun 93%</sub> | 0.74 | ×1.01 | 36.1 (36.5) | 187 (210) |
| fleet | `--no-scenery`, fast1 | **0.80**<br><sub>p99 79 ms, overrun 80%</sub> | 0.74 | ×1.09 | 31.4 (36.5) | 181 (210) |
| fleet | `--no-shadow`, fast1 | **0.78**<br><sub>p99 74 ms, overrun 86%</sub> | 0.74 | ×1.05 | 33.6 (36.5) | **58** (210) |
| fleet | `--telemetry`, no camera | **2.00**<br><sub>p99 32 ms, overrun 1%</sub> | 2.02 | ×0.99 | — | 16 (17) |
| fleet | `--stream-video`, fast1 | **0.71**<br><sub>p99 89 ms, overrun 95%</sub> | 0.74 | ×0.96 | 38.0 (36.5) | 187 (210) |

- **The 4 `cad_wl` fast1 rows (1.19 to 1.29) are all within the range of the `cad_wl` fast1 repeats (1.25 to 1.41) or slightly below it.** Changing the field, background, shadows or the random values of the camera image post-processing (`--randomize-camera`) shows no real difference for `cad_wl`. Without background and without shadows the rendering was 2 to 3 ms shorter, but the compared value of 18.6 ms is from the slower first run (repeats 13.3 and 13.6 ms. §5).
- **Without shadows (`--no-shadow`), the increase in total GPU memory use became smaller: 170 → 42 MB for `cad_wl` and 210 → 58 MB for fleet.** The RTF difference for `cad_wl` (×1.03) is within the spread of the repeats. For fleet (×1.05) it is larger than the spread of the fleet fast1 repeats (0.8% with cell 0.1), but the spread across sweeps was not measured, so it cannot be called a real difference.
- **`river` for `cad_backhoe` was ×0.79** (rendering 12.3 → 16.1 ms, physics 9.7 → 12.0 ms, display update 3.5 → 4.1 ms). The difference slightly exceeds the spread of the `run_site.py` fast1 repeats (16.4% for `cad_backhoe` with `--grains 0`). These are one run each, from different sweeps.
- `river` for `cad_wl` (no camera) was ×0.95, with physics 8.9 → 9.4 ms. This is larger than the spread of the `cad_wl` no-camera repeats (0.1%), but the spread across sweeps was not measured, so it cannot be called a real difference.
- `--no-wheel-support` (do not create the 4 fixed support boxes under the wheels in the Genesis scene) was ×1.05, physics 8.9 → 7.1 ms. The mean number of active grains was 9.18 (8.73) and grains released 204 (184), so the way the soil is dug also changed.
- The differences for fleet `--telemetry` (×0.99) and `--stream-video` (×0.96) are small and cannot be called real differences. The ×0.96 of `--stream-video` is larger than the spread of the fleet fast1 repeats (0.8%), but the spread across sweeps was not measured.

**Not measured:** `river` for `run_site.py` machines other than `cad_backhoe` and for loading. `--no-scenery` and `--no-shadow` for the `run_site.py` machines and loading, and combinations with quality and camera count. `--randomize-camera` for scenes other than `cad_wl`. `--no-wheel-support` with cameras. `--telemetry` and `--stream-video` for scenes other than fleet and in combination with cameras.

---

## 5. Repeats (spread)

| Condition | Runs | RTF (in run order) | Spread (max − min) / mean | p99 [ms] |
|---|---|---|---|---|
| cad_wl 0 cameras cpu | 3 | 3.137, 3.135, 3.138 | 0.1% | 25, 26, 25 |
| cad_wl 1 camera 640x360 sync fast cpu | 3 | 1.245, 1.414, 1.387 | 12.5% | 63, 62, 56 |
| cad_wl 1 camera 640x360 async fast cpu | 3 | 2.145, 2.337, 2.162 | 8.7% | 43, 29, 34 |
| cad_wl 4 cameras 640x360 sync fast cpu | 3 | 1.190, 1.087, 1.077 | 10.1% | 73, 82, 84 |
| cad_backhoe 1 camera 640x360 sync fast (`--grains 0`) | 3 | 4.889, 4.147, 4.569 | 16.4% | 19, 20, 21 |
| fleet 1 camera 640x360 sync fast (cell 0.1) | 3 | 0.794, 0.788, 0.791 | 0.8% | 83, 86, 85 |
| `cad_backhoe` default no camera (pool 60) | 3 | 4.608, 4.519, 4.476 | 2.9% | 17, 17, 19 |
| `cad_backhoe` dynamic no camera (pool 60) | 3 | 2.665, 2.775, 2.775 | 4.0% | 28, 27, 27 |
| fleet dynamic no camera (cell 0.2) | 3 | 1.388, 1.375, 1.336 | 3.8% | 48, 52, 48 |
| `cad_wl` MPM region no camera (GPU) | 3 | 1.565, 1.546, 1.578 | 2.0% | 44, 44, 43 |

- The first run is the value shown in the tables (§3, §4). The repeats of the 6 representative conditions (the top 6 rows) were run as runs 80 to 91 of the 221, and the repeats of the remaining 4 conditions as runs 192 to 197 and 220 and 221.
- Conditions with no camera are 0.1 to 4.0%, and `cad_wl` and `cad_backhoe` with cameras are 8.7 to 16.4%. The reason for the larger spread with cameras was not checked.
- In the first run of `cad_wl` 1 camera `sync`, the rendering time (`render_ms`) is 18.6 ms, longer than 13.3 and 13.6 ms in the 2nd and 3rd runs. Physics, terrain and display update were almost the same. The NumPy row of the same condition (§4.8) is 13.9 ms.
- GPU memory at start (whole GPU) was 1039 to 1235 MB for runs 1 to 79 (the first run of each condition), and 998 to 1042 MB from run 80 on. For `cad_wl` 1 camera `sync`, the first run was 1091 MB, and the 2nd and 3rd were 1021 and 1022 MB. The relation between this difference and the two `render_ms` values was not checked (not verified).
- In §4, differences smaller than this spread are not treated as real differences.
- The 58 optional runs have no repeats, and no condition was measured in both sweeps. Ratios across sweeps (optional row ÷ row of the 221-run sweep) can include, besides the spread in this table, variation from the different time of day. Its size was not measured. For reference: the 5 optional `cad_wl` fast1 rows (field river, no background, no shadows, sensor random values, soil type crushed_stone) are 1.19 to 1.29, within the range of the 3 fast1 runs of the 221-run sweep (1.25, 1.41, 1.39) or slightly below it (§4.5, §4.9).

---

## 6. Time breakdown, build time and memory (`cad_wl` and fleet with pool 60, the `run_site.py` machines with `--grains 0`, fast, 640x360, 20 Hz, first run)

Mean per control step (50 ms) [ms].

| Scene | Condition | Physics | Of which rigid grains | Terrain | Display update | Rendering (sync) / wait (async) | Render worker | build_s | GPU increase [MB] | Max RSS [MB] |
|---|---|---|---|---|---|---|---|---|---|---|
| cad_wl | 0 cameras - cpu | 8.9 | 1.4 | 4.6 | 0.0 | 0.0 |  | 8.9 | 30 | 1413 |
| cad_wl | 1 camera sync cpu | 9.3 | 1.4 | 4.8 | 4.7 | 18.6 |  | 9.9 | 170 | 1681 |
| cad_wl | 1 camera async cpu | 9.5 | 1.5 | 5.0 | 0.0 | 6.1 | 20.9 | 42.3 | 186 | 7078 |
| cad_wl | 2 cameras sync cpu | 9.5 | 1.5 | 5.0 | 4.7 | 21.2 |  | 9.7 | 176 | 2258 |
| cad_wl | 2 cameras async cpu | 10.1 | 1.6 | 5.3 | 0.0 | 3.4 | 19.1 | 41.4 | 195 | 7031 |
| cad_wl | 4 cameras sync cpu | 9.7 | 1.5 | 5.0 | 4.7 | 19.7 |  | 9.7 | 196 | 3054 |
| cad_wl | 4 cameras async cpu | 10.2 | 1.5 | 5.2 | 0.0 | 8.9 | 25.7 | 43.0 | 207 | 7163 |
| cad_backhoe | 0 cameras - cpu | 0.6 |  | 1.4 | 0.0 | 0.0 |  | 0.0 | 0 | 257 |
| cad_backhoe | 1 camera sync cpu | 0.7 |  | 1.5 | 3.2 | 4.6 |  | 7.3 | 163 | 1637 |
| cad_backhoe | 2 cameras sync cpu | 0.7 |  | 1.5 | 3.3 | 6.9 |  | 7.3 | 173 | 2310 |
| cad_backhoe | 4 cameras sync cpu | 0.7 |  | 1.6 | 3.4 | 12.1 |  | 7.4 | 189 | 3081 |
| cad_dozer | 0 cameras - cpu | 0.6 |  | 2.1 | 0.0 | 0.0 |  | 0.0 | 0 | 262 |
| cad_dozer | 1 camera sync cpu | 0.8 |  | 2.3 | 3.4 | 7.1 |  | 7.3 | 162 | 1664 |
| cad_truck | 0 cameras - cpu | 0.3 |  | 0.4 | 0.0 | 0.0 |  | 0.0 | 0 | 264 |
| cad_truck | 1 camera sync cpu | 0.5 |  | 0.5 | 2.6 | 4.6 |  | 7.5 | 168 | 1707 |
| fleet | 0 cameras - cpu | 27.0 | 1.1 | Included in physics | 0.0 | 0.0 |  | 10.5 | 12 | 1674 |
| fleet | 1 camera sync cpu | 29.9 | 1.2 | Included in physics | 7.1 | 26.8 |  | 11.0 | 225 | 2014 |
| fleet | 4 cameras sync cpu | 28.8 | 1.1 | Included in physics | 7.1 | 30.1 |  | 11.6 | 198 | 2815 |
| cad_wl | 1 camera async-drop cpu | 10.1 | 1.6 | 5.2 | 0.0 | 0.5 | 19.5 | 46.6 | 178 | 7044 |
| cad_wl | 2 cameras async-drop cpu | 10.5 | 1.7 | 5.4 | 0.0 | 0.6 | 22.7 | 44.5 | 270 | 7163 |
| cad_wl | 4 cameras async-drop cpu | 10.0 | 1.5 | 5.2 | 0.0 | 0.7 | 29.5 | 44.3 | 220 | 7157 |
| cad_wl | 0 cameras - gpu | 25.5 | 2.8 | 7.9 | 0.0 | 0.0 |  | 7.9 | 484 | 1956 |
| cad_wl | 1 camera sync gpu | 28.6 | 3.0 | 8.3 | 5.7 | 9.9 |  | 8.3 | 716 | 2545 |
| cad_wl | 1 camera async gpu | 28.8 | 3.1 | 9.1 | 0.0 | 1.3 | 17.9 | 46.0 | 645 | 7037 |

- **Physics:** For `cad_wl`, Genesis rigid-body physics (including support and the rigid grain pool); for the `run_site.py` machines, the kinematic motion model; for `fleet`, the update of all machines (including the dump truck, terrain and rigid grains. `fleet` does not time the terrain separately).
- **Of which rigid grains:** The part of physics spent in rigid grain pool processing (`rocks_s` for `cad_wl`, `timing_s.grains` for `fleet`. Grain spawning, the 20 Hz update, cohesion and viscous damping). The Genesis step itself, including grains, is not here but in the rest of physics.
- **Render worker:** Mean time the `async` / `async-drop` worker spent rendering 1 frame.
- **build_s:** `async` includes the scene build on the worker side (about 30 seconds longer than `sync`), so it cannot be compared with the build_s of `sync`. For the `run_site.py` machines with no camera and no pool, no Genesis scene is built, so it is 0. `build_s` also includes the numba preparation.
- **GPU increase:** The maximum total GPU memory use from `nvidia-smi`, minus the value at start (998 to 1235 MB). It is not a per-process value.
- **Max RSS:** `%M` of GNU time. The value of the single largest process, not the sum of the 2 `async` processes.
- **photo camera post-processing:** `post_ms_per_step` in the CSV (`camera_post_s` in `report.json` divided by the number of steps). 4.8 ms for `cad_wl` 1 camera 640x360 `photo` `sync`. For `cad_wl` `sync`, post-processing is included in `render_ms` (the remainder of `step_mean_ms` minus physics, terrain, display update and rendering stays at 2.6 to 3.4 ms regardless of the post-processing length, even in rows where post-processing is 700 ms). The `run_site.py` machine rows do not have this value. Our estimate is that it is included for the `run_site.py` machines too, but this was not checked.

---

## 7. What was not measured and what was not checked

### 7.1 Conditions not measured

| Condition | Reason |
|---|---|
| Nyx (the high-quality renderer of Genesis) | Does not run on the measurement PC (WSL2, §2.1) (it also crashes in Docker because it cannot create the device; [rendering_basics.md §6.4](rendering_basics.md#64-nyx-and-madrona)) |
| `async` and `async-drop` for `cad_backhoe` / `cad_dozer` / `cad_truck` / `cad_backhoe20` / `fleet` | Not in `run_site.py` and `run_fleet.py` (only `sync` and `deferred`) |
| 2 and 4 cameras, `balanced` / `photo` and 1280x720 for `cad_backhoe20` and loading. 2 cameras, `photo` and 1280x720 for `cad_dozer` and `cad_truck` | Conditions were narrowed (`cad_backhoe` was used as the representative of the `run_site.py` machines. For `cad_dozer` and `cad_truck`, only 4 cameras `fast` and 1 camera `balanced` with pool 60) |
| `fleet` 2 cameras and 1280x720 with cell 0.1, 4 cameras and `balanced` with cell 0.2. `photo` only for 1 camera with cell 0.2 | Same as above |
| Quality, camera count and resolution for `cad_backhoe` and `cad_backhoe20` with pool 60 | The quality grid is only for `--grains 0` |
| `raytrace` with 4 cameras, 1280x720, and `async` with 2 or more cameras | Too slow (0.18 to 0.29 even with 1 camera) |
| GPU backend with 2 cameras, 1280x720, `photo`, `async` with `balanced` / 4 cameras, no pool, dynamic `run_site.py` machines, `deferred` | Conditions were narrowed (only 1 camera `fast`, 4 cameras `fast` and 1 camera `balanced` for `cad_wl`) |
| Rendering at 10 Hz with 2 cameras, `balanced` / `photo`, `run_site.py` machines other than `cad_backhoe`, `deferred` | Same as above |
| `async-drop --realtime` with 2 and 4 cameras and for scenes other than `cad_wl`, `--realtime` with `sync` and `async` | `--realtime` only for one run of `cad_wl` 1 camera `async-drop` (§4.2) |
| Repeats of `deferred`, `deferred` × 2 and 4 cameras (except one run of 4 cameras `fast`), `balanced`, 1280x720 | Only 10 runs of `deferred` |
| fast1 dynamic without the pool (`cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck`, fleet cell 0.2), kinematic without the pool (`cad_wl`, loading) | Conditions were narrowed (§4.3) |
| Pool on/off × `balanced` / `photo` / `async` / `deferred`, pool on/off × GPU | Same as above |
| Pool limit 240 for the `run_site.py` machines, fleet and with cameras, limits for `run_site.py` machines other than `cad_backhoe`, limit × camera (except fast1 at 120 for `cad_wl`) | Conditions were narrowed (§4.4) |
| A measurement of `--show-parked-grains` with no other overlapping processes, and for scenes other than `cad_wl` | Only one run, and a `python` process outside the measurement overlapped (§4.4) |
| Soil type × cell, soil type × motion model, soil type × camera for scenes other than `cad_wl`, cell 0.05 for scenes other than `cad_wl`, soil_dry for scenes other than `cad_wl` | Changed one at a time (§4.5) |
| T0 fast1 (GPU) for the `run_site.py` machines, cut and large-particle fast1, cut for `cad_truck`, dynamic `cad_truck` × MPM, particle size, count, grid and display of MPM for the `run_site.py` machines and fleet, substeps for scenes other than `cad_backhoe`, cameras for fleet MPM other than fast1 of `fleet_region` | cut for `cad_truck` cannot be set up. The others: conditions were narrowed (§4.6) |
| numba and NumPy for the `run_site.py` machines with no pool and no camera, numba × 1280x720, `balanced`, `deferred`, GPU, MPM | Only 16 NumPy runs (§4.8) |
| `river`, `--no-scenery` and `--no-shadow` for `run_site.py` machines other than `cad_backhoe` and for loading, and combinations with quality and camera count. `--randomize-camera` for scenes other than `cad_wl`. `--no-wheel-support` with cameras. `--telemetry` and `--stream-video` for scenes other than fleet | Conditions were narrowed (§4.9) |
| Through ROS 2, LiDAR | Outside the scope of these sweeps (the bridge values from [ros2.md](ros2.md) are summarized in §9). run_* has no LiDAR |
| Interactive viewer (`--viewer`), parallel processes, another PC, native Linux | Not measured |
| `--no-truck-walls` for loading, `--plant field` for `cad_wl` | Not the current configuration (by default the truck bed walls are collision shapes, and the equipment beside the floor is the CAD conveyor `--plant cad`), so they were removed from the optional conditions (`OPTIONAL_DROPPED` in `scripts/rtf_sweep.py`) |
| Repeats of most conditions, the same condition in both sweeps | Because of time, only the 10 conditions in §5 were repeated. All of the 58 optional runs are one run |

### 7.2 What was not checked

- Why physics takes longer on the GPU backend than on the CPU (§4.7).
- Whether `render_ms` of `sync` for the `run_site.py` machines includes the camera post-processing (§6, §4.8).
- Whether `ffmpeg` in `cpu_overlap` belongs to the run itself, whether `luisa_nvrtc` is the run's own shader compilation, and what the `python`, `MainThread` and `git` processes are (§8.1).
- The breakdown of the pool overhead into building the scene, stepping it, and parked and active grains (§4.3, §4.4).
- Whether the longer rendering time with the pool is because the rigid grains are added to the rendered scene (§4.3).
- Whether the drop in active grains with coarse_rock is due to the grain size (§4.5).
- Why the time when the `run_site.py` work finishes (`sim_s`) differs between `--device gpu` runs and CPU runs (§4.6).
- Which kernel reduces the physics time with numba (§4.8).
- Why the spread of the repeats is larger with cameras, and the relation between the GPU memory at start and the two `render_ms` values (§5).
- Why fleet with 2 cameras is faster than with 1 camera and also has a shorter rendering time (§4.1 (d)).
- Whether the `cad_backhoe` run that requested 3 MPM substeps actually ran with 5 (§4.6).
- The breakdown of why the kinematic variant is faster than the dynamic variant for `cad_wl` MPM, and which time column the MPM step falls into for dynamic `run_site.py` machines and fleet (§4.6).
- Why the physics time for the fleet limit increases more than proportionally to the limit (§4.4).
- Why one worker frame with `async-drop --realtime` is longer than without `--realtime` (§4.2).
- Why the display update gets longer for `cad_wl` with coarse_rock (§4.5).
- The effect of `cpptools` that overlapped with the 58 optional runs, and the size of the variation from the time of day between the 2 sweeps (§5, §8.1).

---

## 8. Raw data and reproduction

| File | Contents |
|---|---|
| [bench/rtf_matrix.csv](bench/rtf_matrix.csv) | All 279 runs (1 row = 1 run, excluding the header row). Data rows 1 to 221 are the 221-run sweep (`sweep-2026-12-17`) and rows 222 to 279 are the 58 optional runs (`optional-2026-12-17`), each in run order. The meaning of the columns is in the table below |
| [bench/rtf_matrix_2026-12-09.csv](bench/rtf_matrix_2026-12-09.csv), [bench/rtf_matrix_controls_rocks0_2026-12-09.csv](bench/rtf_matrix_controls_rocks0_2026-12-09.csv) | Source of the list of conditions (`rtf_sweep.py` and the test build the conditions from these) |
| [../scripts/rtf_sweep.py](../scripts/rtf_sweep.py) | Sweep driver (list of conditions, validation, execution, aggregation) |
| [../scripts/docs_figures/rtf_matrix.py](../scripts/docs_figures/rtf_matrix.py) | Draws Figures 1 and 2 from the CSV (does not use Genesis) |

The CSVs keep the column names they were recorded with. `rtf_sweep.py` now writes the pool columns as `grains`, `grains_req`, `grains_ms` and `grain_stats` and the motion model as `motion` (value `dynamic`), and reads both spellings; the commands in the `cmd` column use the old flags `--rocks` (now `--grains`), `--dynamics physical|kinematic` (now `--motion dynamic|kinematic`) and `--model` of `run_dig.py` / `run_truck_loading.py` (now `--machine`).

| Column | Meaning |
|---|---|
| `run_id` / `cell_id` | Name of the run / name of the condition (repeats have the same `cell_id`) |
| `prev_cell_id` | The `cell_id` of the same condition in the CSV the list of conditions was made from (used by `rtf_sweep.py`. Empty for conditions not in the source CSV) |
| `group` / `priority` | Group in the run list of `scripts/rtf_sweep.py` (A-dig, A-site, A-fleet, A-rep, A-rocks0, B1–B6, C0–C4, C5a, C5b, C6, C7a, C7b, C9, R2, R2-mpm. Optional: C1x, C2x, C3x, C4x, C5x, C6x, C7x, C8, C10) / required (`required`), recommended (`recommended`), optional (`optional`). Usually the same as the prefix of `run_id`. Exceptions: A-rocks0 is the rows ending in `-rocks0`; A-rep, R2 and R2-mpm are repeats of the A, C0, B2, B5 and C5a rows with `-r2` / `-r3` appended |
| `run_kind` | `main` = the first run of that condition (the value shown in the tables). `repeat2` / `repeat3` = repeats. `control_rocks0` = rows with `--grains 0` |
| `scene` | `dig` (= `cad_wl`), `cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck`, `tl` (loading), `fleet` |
| `physics` | `genesis_rigid` / `genesis_kinematic` / `genesis_rigid_site` / `kinematic_numpy` / `kinematic_numpy+genesis` (builds a Genesis scene for the pool) / `kinematic_numpy+genesis_render` / `genesis_fleet` / `genesis_fleet_physical` |
| `material`, `cell`, `dynamics`, `rocks`, `rocks_req` | Soil type, height-field cell [m], motion model (`kinematic` / `physical`; written now as `motion` with `dynamic`), rigid grain pool limit (value in `report.json`) / requested (`auto` is the default; written now as `grains` / `grains_req`) |
| `granular`, `granular_opts` | `t0` / `mpm` / `profile:<name>`, particle arguments |
| `numba`, `env` | `numba` / `numpy`, environment variables set |
| `field` | Field (`pit`; `river` only for the optional rows of §4.9) |
| `flags` | Switches given to the run (`store_true` arguments not in other columns. Sorted and space-separated. Example: `--no-shadow`, `--realtime`). Empty for the rows of the 221-run sweep because no switches were given. Rows with `--realtime` wait to match the wall clock, so the RTF caps near 1 |
| `sim_s`, `loop_wall_s`, `rtf` | Simulation time and wall-clock time of the loop, and their ratio (excluding the build) |
| `step_p50_ms` / `step_p99_ms` / `step_max_ms` / `step_mean_ms` | Wall-clock time of 1 control step |
| `overrun_pct` | Fraction of steps over 50 ms [%] |
| `phys_ms` / `terrain_ms` / `vis_ms` / `render_ms` | Mean per step [ms] (see the notes in §6) |
| `rocks_ms` / `granular_ms` | Rigid grain pool processing / particle processing per step [ms]. In the recorded table, the step of the Genesis scene of the site kinematic particle mode is included in `granular_ms`; new runs count it in `phys_ms` (note in `rtf_sweep.py`; `rocks_ms` is written now as `grains_ms`) |
| `post_ms_per_step` | Camera post-processing (`camera_post_s`) per step [ms] |
| `worker_ms_mean` / `worker_ms_p99` / `latency_ms_mean` | Rendering time of the asynchronous rendering worker, image delay |
| `frames_delivered` / `frames_skipped` / `frames_per_sim_s` | Frames delivered / skipped by asynchronous rendering, frames per second of simulation |
| `build_s` | Scene build [s] (not included in the RTF) |
| `active_mean` / `active_max` / `cap_hit_pct` | Mean / max number of active rigid grains, fraction of steps at the limit [%] (from `active_rocks`, `grains_active` and `active_grains` in `log.csv`) |
| `rock_stats` | Total number of grains released and where they went (`report.json`; written now as `grain_stats`) |
| `gpu_mem_base_mb` / `gpu_mem_peak_mb` / `gpu_mem_delta_mb` | Total GPU memory use (at start / max / difference) |
| `peak_rss_mb` | Max RSS [MB] (GNU time) |
| `cpu_overlap` | Other processes that overlapped during the measurement (`clean` = no overlap. §8.1) |
| `run_local` / `lock_wait_s` / `run_wall_s` | Time the run left the GPU queue / time waited / run time after the lock |
| `seconds_scale` | Length multiplier (1.0 for all) |
| `git_sha` / `commit` | Code that was run (recorded in `report.json`. `-dirty` is appended if dirty) |
| `cmd` | Command that was run (`OUT` is the output directory) |

**Sections and the rows used (prefix of `run_id`)**:

| Section | Prefix of `run_id` |
|---|---|
| §3 | C0, B3-cad_backhoe20-kine, B4, C7a, A-dig-c0, A-dig-c1-640-fast-sync |
| §4.1 | A-dig, A-cad_*, A-fleet, B6-fleet-c1-640-photo-sync, C7x-dig-c1-640-raytrace-deferred-8s, C7x-cad_dozer-*, C7x-cad_truck-*, C7x-fleet-* (compared rows are C0) |
| §4.2 | `async`, `async-drop` and `-10hz` of A-dig, C7a, C7b, C7x-tl-*, C7x-dig-c1-640-fast-async-drop-realtime, C7x-cad_backhoe-c1-640-fast-sync-10hz (compared rows are B4 and C0) |
| §4.3 | A-*, A-*-rocks0, B2, B3, B4, B5, C0, C1, C6 (rows without the pool: A-*-rocks0 for `cad_wl` dynamic and fleet cell 0.1; A-site for the kinematic `run_site.py` machines (C1 for `cad_backhoe20`); C6 for dynamic; C1 for loading dynamic and fleet kinematic cell 0.2; C6 for the kinematic variants of `cad_wl` and loading) |
| §4.4 | C4, A-dig-c0, A-dig-c0-rocks0, C4x, C1x (compared rows are C0, A-cad_backhoe-c0, C1-fleet-rocks0-c0, A-dig-c1-640-fast-sync) |
| §4.5 | C2, C3, C2x, C3x (compared rows are A-dig-c0, A-dig-c0-rocks0, A-dig-c1-640-fast-sync, C0-fleet-c1-640-fast-sync) |
| §4.6 | C5a, C5b, R2-mpm, C5x, C6x (T0 on CPU for fleet is C1-fleet-rocks0-c0) |
| §4.7 | A-dig-*-gpu, C7x-dig-*-gpu (t0gpu of C5a is not used for the comparison) |
| §4.8 | B1, B6, C9 |
| §4.9 | C8, C10, C7x-dig-randcam-c1-640-fast-sync (compared rows are A-dig-c0, A-dig-c1-640-fast-sync, C0) |
| §5 | Rows ending in `-r2` / `-r3` (groups A-rep, R2) |

**Steps to reproduce** (run at the repository root with the project's Python):

```
python scripts/rtf_sweep.py list --priority required        # list of conditions (narrow with --priority recommended / optional / all, --group A-dig,B2, --ids 'C5*')
python scripts/rtf_sweep.py validate                        # check the arguments and backend settings of all conditions (does not build scenes)
python scripts/rtf_sweep.py run --out-root OUT [--gpu-run <wrapper that runs GPU jobs one at a time>]                    # the 221 required + recommended runs
python scripts/rtf_sweep.py run --priority optional --out-root OUT2 [--gpu-run <wrapper>]                          # the 58 optional runs
python scripts/rtf_sweep.py collect --out-root OUT --csv OUT/collected.csv
python scripts/rtf_sweep.py collect --priority optional --out-root OUT2 --csv OUT2/optional.csv
```

- `run` runs them one at a time in the order of the list and writes each run to `OUT/<run_id>/`. If you stop it partway, it can continue from where it stopped, skipping runs that are `ok` in `results.csv`. The Python used for the runs is `--python`; if not given, the environment variable `RTF_SWEEP_PYTHON`; if not set, the Python running `rtf_sweep.py`.
- `--gpu-run` accepts a wrapper that runs GPU jobs one at a time (it is put in front of each run's command to launch it). If not given, the environment variable `RTF_SWEEP_GPU_RUN` is used; if that is not set either, the runs are launched directly without a wrapper. When launching directly, do not run other GPU jobs during the measurement. The tool used in this measurement is a local tool of the owner and is not in the repository.
- `list`, `validate` and `run` without `--priority` select the 221 required + recommended runs. The 58 optional runs are selected only with `--priority optional` (or `all`), or when a group is specified with `--group`.
- `collect` rebuilds the rows from each run's `report.json`, `log.csv` and `monitor.json`. The CSV in docs is `collected.csv` of the 221-run sweep and `optional.csv` of the 58 optional runs, joined into one in this order, with the `log_tail` column removed (the tail of the console on failure; empty for all 279 runs) (279 rows. `flags` is empty for the 221-run rows).
- The 58 optional runs write each run's folder, `driver.log` and `results.csv` to `outputs/rtf_optional_<label>/` (not tracked by git). The CSV rows were made with `python scripts/rtf_sweep.py collect --priority optional --out-root outputs/rtf_optional_<label> --csv <output path>` (58 rows, all `ok`).
- To run just one, replace `OUT` in `cmd` of the CSV with the output directory and run it, then compute from the output `report.json` (`sim_s`, `wall_s`) and `log.csv` (`wall_step_s` and others).

### 8.1 Measurement notes

- **Overlap with other processing:** During the measurement, about every 6 seconds (take the second sample of `top` at 1-second intervals, then wait 4 seconds), `top` recorded processes, other than descendants of the measured process, that used 1 core or more (`cpu_overlap` in the CSV). In the 221-run sweep, 175 runs are `clean`. In the 58 optional runs, 2 runs are `clean`.
  - `ffmpeg` 32 runs: all are runs with cameras. It is likely the `ffmpeg` that the run itself starts at the end to write the video (launched after the list of descendants was taken), but this was not checked.
  - `luisa_nvrtc` 2 runs: raytrace runs. Our estimate is that this is the run's own shader compilation (not verified).
  - **`python` 11 runs** (C6 5 runs, C9 4 runs, C7b 2 runs), `MainThread` 1 run (the 2nd run of `cad_wl` 4 cameras `sync` in A-rep), `git` 1 run (`cad_backhoe20` coarse_rock in C2): processes outside the measurement. What these processes are was not checked. The values of these rows may have been affected by the other processes. In §3 and §4, the affected rows are marked († / ‡).
  - **`cpptools` in the 58 optional runs**: in 56 runs, one or more `cpptools` processes used 100 to 119% (0 runs in the 221-run sweep). These are processes outside the measurement. The measurement PC has 28 threads and the overlap is a little over 1 core, but the effect on the RTF was not checked. This is almost every row, so these rows are not marked.
  - One `python` run in the 58 optional runs (C1x-dig-parked-c1-640-fast-sync. `python` 282% and 652%) is marked † (§4.4). One `ffmpeg` run (C5x-dig-region-async-c1-640-fast-async) is a run with cameras.
  - Processing that finishes in a few seconds can be missed by recording at this interval.
- **The "rendering" column of `async`:** The time the physics loop waited for the worker, not the time of the rendering itself. The rendering time is `worker_ms_mean`.
- **`build_s` of `async`:** Includes the scene build on the worker side, so it is about 30 seconds longer than `sync`. It is not included in the RTF.
- **Physics time of `fleet`:** The update of all machines (including the dump truck, terrain and rigid grains). The terrain time is not timed separately.
- **GPU memory:** The value of `nvidia-smi` for the whole GPU. The value at start was 998 to 1235 MB in the 221-run sweep (§5) and 1026 to 1045 MB in the 58 optional runs. It is not a per-process value. The effect of the difference was not checked.

---

## 9. ROS 2 bridge

The current values of the ROS 2 bridge (SIM), collected in one place from the measurement records in [ros2_measurements.md](ros2_measurements.md). They are not from the sweeps above: they were measured separately in Docker on the same PC (§2.1) with `scripts/bench_ros2_genesis_rtf.py` and `scripts/bench_ros2_bridge.py`, mostly 3 runs per condition, Fast DDS, physics on the CPU. The conditions, commands and raw data are in the section given in each row (same section numbers as [ros2.md](ros2.md)). **Bridge overhead** = 1 − lockstep RTF / direct RTF of the same pair (target 10% or less).

### 9.1 Bridge overhead in lockstep

| Machine and condition | Bridge | 100 Hz commands | 50 Hz commands | Details in ros2_measurements.md |
|---|---|---|---|---|
| `cad_wl`, no sensors, rigid grain pool (default) | rclpy (default) | 19.7% | 10.9% | §15.7 (S0) |
| `cad_wl`, no sensors, height field only (`--grains 0`) | rclpy | 22.0–23.6% | 12.2–13.5% | §12.10.1, §15.7 (R0) |
| `cad_wl`, ego camera + IMU and others | rclpy | 27.6% | 23.1% | §15.7 (S3) |
| `cad_wl`, no sensors, height field only | C++ frontend (`--frontend cpp --spin-us 0`) | **8.6%** | **4.5%** | §12.10.1 |
| `cad_backhoe`, `cad_dozer`, `cad_truck`, kinematic, no sensors | rclpy | — | 34–43% | §16.7 |
| `cad_backhoe` / `cad_dozer`, dynamic, no sensors | rclpy | — | **9%** / 12% | §16.7 |
| `cad_backhoe` / `cad_dozer`, kinematic, no sensors | C++ frontend + C++ client | — | 22–24% / 31–33% | §13.7 |

- Only the C++ frontend with `cad_wl` and the dynamic `cad_backhoe` meet the target of 10% or less (`cad_wl` 100 Hz with one rep at 10.0%; ros2_measurements.md §12.10.1). The default rclpy bridge does not. The `cad_wl` rows are 3 runs each in one session.
- The bridge costs about 0.44 to 0.63 ms per `step` call regardless of the machine (ros2_measurements.md §16.7.2). The kinematic `cad_backhoe`, `cad_dozer` and `cad_truck` have light ticks, so this fixed cost is a large share. More ticks per `step` call lower the cost per tick, but the command rate is to be agreed with the real-machine integrator and is not changed for speed (ros2.md §16.7.2).
- Sensors in lockstep (ratio to the same machine without that sensor): LiDAR generic16 −20 to −21% for kinematic `cad_backhoe`, −8 to −9% for dynamic `cad_backhoe` (ros2_measurements.md §17.6). Depth −24% for kinematic `cad_backhoe` (ros2_measurements.md §18.5).

### 9.2 realtime (paced at RTF 1)

- RTF 1.000 was kept in the realtime runs of ros2_measurements.md §12.6, §15.7 and §16.7 (`cad_wl` with and without sensors, `cad_backhoe`, `cad_dozer` and `cad_truck`, kinematic and dynamic). Overruns are the measure to watch (below).
- `cad_backhoe`, `cad_dozer` and `cad_truck` with a camera: with the realtime default `split`, overruns almost disappear without depth (0 to 1 per run) and are 0.03 to 2.9% of ticks with depth (kinematic / dynamic `cad_backhoe`). With `--render-mode deferred` they are about 2 to 10% of ticks, and about 19% with depth (ros2_measurements.md §16.7, §16.7.2, §16.7.3, §16.7.4, §18.5).
- Latency from command to accepted feedback: p99 15 ms or less for `cad_backhoe`, `cad_dozer`, `cad_truck` and `cad_wl` with the single executor (including the wait for one 10 ms physics tick). The provisional target "P99 within 5 ms" is not met (ros2_measurements.md §12.5, §16.7).

### 9.3 Recommended settings

| Use | Setting | Details |
|---|---|---|
| Default | rclpy bridge (`--frontend python`), single executor | ros2_internals.md §13.5 |
| Fast lockstep for the wheel loader | `--frontend cpp --spin-us 0` (no machine I/O profiles, cameras or LiDAR) | ros2_measurements.md §12.10.1, ros2_internals.md §13.5 |
| Camera images for training, exact pixels, lockstep RTF | raw (default) | ros2_sensors.md §15.8.5 |
| realtime monitoring and remote display | JPEG q75 (more realtime overruns than raw and H.264; cause unknown) | ros2_sensors.md §15.8.5 |
| Low-bandwidth links, long logs | H.264 | ros2_sensors.md §15.8.5 |
| `cad_backhoe`, `cad_dozer`, `cad_truck` with cameras in realtime | the default (`split`); avoid `--render-mode deferred` with depth | ros2_sensors.md §16.7.3, §18.5 |

### 9.4 Not measured

- CycloneDDS (except the `cad_wl` latency and realtime runs, ros2_measurements.md §12.5, §12.6), native Linux, the C++ frontend with sensors and in realtime, lockstep RTF through the tracker, two cameras (ros2.md §12.7; ros2_internals.md §13.5; ros2_sensors.md §18.6; ros2_measurements.md §15.7).
