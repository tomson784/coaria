# Real-time performance of simulation with video — approach and measurement

English | [日本語](realtime_performance.ja.md)

This document summarizes the approach to running a simulation with video (cameras) in step with the wall clock: the criteria, where the time goes, the rendering methods, the rendering rate and process parallelism, and how to measure. It holds no measured values. **The numbers are in [rtf_matrix.md](rtf_matrix.md)** (public CAD models, RTF per combination of conditions, time breakdown, build time, memory, and the ROS 2 bridge in §9).

> **Goal:** not "correct in simulation time", but **running in step with the wall clock and usable in real time**.
> This means usable for teleoperation practice, checking what the operator sees, connecting to control and ROS 2 nodes that run in real time, and so on.

## Contents

<!-- toc:start -->
- [1. Summary](#1-summary)
- [2. Criteria for "usable in real time"](#2-criteria-for-usable-in-real-time)
- [3. How to measure](#3-how-to-measure)
- [4. Where the time goes](#4-where-the-time-goes)
- [5. How display and rendering work](#5-how-display-and-rendering-work)
- [6. Behavior of `--realtime` (matching the wall clock)](#6-behavior-of---realtime-matching-the-wall-clock)
- [7. Settings by use](#7-settings-by-use)
- [8. Options to go faster (not done; effect not measured)](#8-options-to-go-faster-not-done-effect-not-measured)
- [9. Rendering rate and process parallelism (for VLA and training data collection)](#9-rendering-rate-and-process-parallelism-for-vla-and-training-data-collection)
  - [9.1 Rendering rate (`--camera-hz`)](#91-rendering-rate---camera-hz)
  - [9.2 Effect of rendering at 10 Hz](#92-effect-of-rendering-at-10-hz)
  - [9.3 N parallel copies of the same job](#93-n-parallel-copies-of-the-same-job)
- [10. Rendering methods (rendering out of the physics loop)](#10-rendering-methods-rendering-out-of-the-physics-loop)
  - [10.1 Properties that do not depend on measurement](#101-properties-that-do-not-depend-on-measurement)
- [11. Cost of the rigid grain pool](#11-cost-of-the-rigid-grain-pool)
  - [11.1 GPU backend](#111-gpu-backend)
  - [11.2 Parallel runs and file writes](#112-parallel-runs-and-file-writes)
  - [11.3 Hiding parked grains](#113-hiding-parked-grains)
- [12. Real-time performance per rendering method](#12-real-time-performance-per-rendering-method)
- [13. Not verified](#13-not-verified)
<!-- toc:end -->

---

## 1. Summary

- With cameras, the longest part of one control step is camera rendering in many scenes (§4, [rtf_matrix.md](rtf_matrix.md) §6).
- There are methods that move rendering out of the physics loop (`async`, `async-drop`) and a method that moves only the readback to the next period (`deferred`, the current default) (§10). In both, images arrive one period late.
- For collecting training data, you can lower the rendering rate (`--camera-hz 10`) or run processes in parallel to gain throughput (§9). Both only raise the mean; they do not lower the time of steps that render (p99). They are not suited to real-time use.
- RTF ≥ 1 is only a necessary condition. Also look at the overrun fraction and the lag behind the wall clock (§2).

---

## 2. Criteria for "usable in real time"

Control runs at 20 Hz, so the **budget for one control step** (5 physics ticks + terrain + rendering) **is 50 ms**.

| Metric | Meaning | Pass guideline |
|---|---|---|
| RTF | simulation time ÷ wall-clock time (mean over the whole run) | ≥ 1 (only a necessary condition) |
| Step time p50 / p99 | median / 99th percentile of the processing time of one step | if p99 ≤ 50 ms, almost every step is in time |
| Overrun fraction `overrun` | fraction of steps that exceeded 50 ms | a few % or less |
| Maximum lag `max_behind_wall_s` | the largest amount behind the wall clock [seconds] | about 0.1 s or less (with `--realtime`) |

> **RTF ≥ 1 alone is not enough.** Even if the mean is fast, when many steps exceed 50 ms, video and control do not arrive on period. This document judges with the overrun fraction and the maximum lag as well.

---

## 3. How to measure

- Each script (`scripts/run_dig.py`, `scripts/run_site.py`, `scripts/run_truck_loading.py`, `scripts/run_fleet.py`) writes `report.json` and `log.csv` to the output directory.
  - `report.json`: `sim_s`, `wall_s`, `rtf`, `step_wall_ms` (mean / p50 / p99 / max), `overrun_fraction`, `max_behind_wall_s`, `build_s`, `render_stats` (asynchronous rendering) and so on (the fields differ by script: `run_fleet.py` has no `step_wall_ms`, `overrun_fraction` or `max_behind_wall_s`, and only `run_dig.py` and `run_truck_loading.py` have `render_stats`).
  - `log.csv`: `wall_step_s` per control step, and the time of each part (physics, terrain, display mesh update, rendering and so on).
- Scene build (`build_s`) is not included in the RTF.
- Run measurements one at a time in order, and do not overlap them with other heavy work (overlapping changes the values).
- To measure combinations of conditions together, use `scripts/rtf_sweep.py` (procedure in [rtf_matrix.md](rtf_matrix.md) §8).
- Individual benchmark scripts (run each one at a time; set the output directory with `OUT`):

| Script | What it measures | Summary |
|---|---|---|
| `scripts/bench_realtime.sh` | Number of cameras, resolution and `--realtime` for `cad_backhoe`, `cad_dozer`, `cad_truck` and `cad_wl` | `scripts/bench_summary.py`; breakdown figures with `scripts/bench_breakdown_svg.py` |
| `scripts/bench_render_parallel.sh` | Rendering at 20 Hz and 10 Hz, N parallel copies of the same job (§9) | `scripts/bench_parallel_summary.py` |
| `scripts/bench_async_render.sh` | `sync`, `async`, `async-drop` with `cad_wl` (§10) | `scripts/bench_async_summary.py` |
| `scripts/bench_rock_pool.sh`, `scripts/bench_rock_vla.sh` | Rigid grain pool size, rendering method, GPU backend, rendering at 10 Hz and parallel runs (§11) | `scripts/bench_rock_summary.py` |

- The measurement PC and software are in [rtf_matrix.md](rtf_matrix.md) §2.1. Rendering uses the Genesis rasterizer (pyrender) with EGL offscreen. Check `GL_RENDERER` on a new machine before measuring (it should use the GPU, not a software renderer such as llvmpipe).

---

## 4. Where the time goes

The time of one control step splits into physics (machine), terrain T0, display mesh update, and camera rendering (and readback). The values for the current models are in [rtf_matrix.md](rtf_matrix.md) §6.

- **Camera rendering:** in the CPU-backend `sync` rows with cameras in the table of §6, rendering is the longest part of a step in every scene except fleet. In fleet, updating all machines takes longer than rendering with one camera, and rendering is the longest part with four cameras. The "wait" in the `async` rows is not the rendering time itself (rendering happens in the worker's column).
- **GPU → CPU readback:** image readback costs time per camera and includes a synchronization wait. It is not zero-copy. `deferred` moves this wait to the next camera period (§10).
- **Display mesh update:** the display meshes of the terrain and payload rebuild only the changed parts and send them to the GPU (§5). Scenes where the terrain changes over a wide area take longer.
- **Number of cameras and resolution:** their effect depends on the rendering quality ([rtf_matrix.md](rtf_matrix.md) §4.1).

---

## 5. How display and rendering work

| Mechanism | Content |
|---|---|
| Terrain display tiles | The terrain display mesh is split into tiles of 32×32 cells, and only tiles whose height changed are rebuilt and sent to the GPU (`scene_assets.TerrainTiles`). The whole grid is colored at once only on the first render and when the changed tiles exceed half of the grid |
| Removing unused vertices | Vertices not used by any face are removed from the display mesh (`grid_mesh`) |
| Warm-up | For `cad_backhoe`, `cad_backhoe20`, `cad_dozer` and `cad_truck` (`genesis_site`), one render is done during scene build, so that the first render (shader compilation and transfer of all meshes) does not stall the first control step. The wheel loader (`genesis_wl`) runs a few dozen physics steps during build to compile the grain and contact kernels ahead of time (`_warmup`, so that the first contact does not stall a control step). Neither time is included in the measurement |
| Shadows on/off | `--no-shadow` turns off shadow rendering. The default is shadows on. The effect on RTF and GPU memory is in [rtf_matrix.md](rtf_matrix.md) §4.9 |
| Hiding parked grains | Parked grains of the rigid grain pool are not drawn in camera images (`hide_parked_grains`, enabled by default; §11.3) |

All of these are display-only mechanisms and do not affect physics, the terrain ledger or control (the tile unit tests are in `tests/test_scene_assets.py`).

---

## 6. Behavior of `--realtime` (matching the wall clock)

- `--realtime` waits only when the simulation is ahead of the wall clock. When it is behind, it continues without waiting, and it does not bank time it was ahead.
- In a configuration whose mean is just at real time, the waiting intervals (fast steps) do not bank time, so lag accumulates in slow steps. `sync` has no way to catch up (such as skipping renders). The asynchronous `async-drop` skips camera periods that the rendering cannot keep up with (§10).
- With `--realtime`, the processing time of one step itself can become longer than without it (seen for one worker frame of `cad_wl` `async-drop`). Our estimate is that the CPU/GPU clock drops during the waits, but this is not verified (§13).
- The `--realtime` values for the current models are in [rtf_matrix.md](rtf_matrix.md) §4.2 (only `cad_wl` with one camera and `async-drop`; `--realtime` with `sync` and `async` is not measured).

---

## 7. Settings by use

For the values, see [rtf_matrix.md](rtf_matrix.md) (§3 is the defaults at the time of the sweep, §4.2 the rendering methods and rates, §4.3 the motion models).

| Use | Settings |
|---|---|
| Learning, large-scale data generation | No camera. If images are needed, `--camera-hz 10`, and for the wheel loader (`run_dig.py`) and loading (`run_truck_loading.py`) `--render async` (no dropped frames). Then run multiple processes in parallel (§9) |
| Watching or operating `cad_backhoe`, `cad_backhoe20`, `cad_dozer` or `cad_truck` (`run_site.py`) in real time | One camera, 640x360, the default `--render deferred`, `--realtime` |
| Running the wheel loader in real time | With one camera, `--render async-drop --realtime` (§10; measured once with one camera, [rtf_matrix.md](rtf_matrix.md) §4.2) |
| Recording training data with the wheel loader (no dropped frames) | `--render async` (§10). For more speed, `--camera-hz 10` |
| Recording training data in loading (no dropped frames) | `--render async` (§10; measured once with one 640x360 `fast` camera, [rtf_matrix.md](rtf_matrix.md) §4.2) |
| Videos from multiple views | For recording (without `--realtime`) |

---

## 8. Options to go faster (not done; effect not measured)

| Idea | Expected | Concern |
|---|---|---|
| Asynchronous readback (PBO etc.) | A few ms less per machine | Needs changes to pyrender/Genesis |
| Simplify the distant view (make the equivalent of `--no-scenery` the default) | Shorter forward pass | Looks worse. The values of `--no-scenery` are in [rtf_matrix.md](rtf_matrix.md) §4.9 |
| Separate-process rendering (`async`) for `run_site.py` (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck) and fleet | Physics and control on period regardless of rendering | `run_site.py` and `run_fleet.py` have only `sync` and `deferred` |
| Nyx (high-quality renderer, experimental) | Photorealism | About 4 ms more render time with one wheel loader camera (RTF 1.17 → 1.10, RTX 2080 Ti; [architecture.md §8.5](architecture.md#85-nyx-experimental)). Fast rendering stays the default |

---

## 9. Rendering rate and process parallelism (for VLA and training data collection)

For VLA data collection and closed-loop evaluation, a lower image rate is often enough, and you can also run multiple processes in parallel to gain throughput.

### 9.1 Rendering rate (`--camera-hz`)

- `--camera-hz` (`run_dig.py`, `run_truck_loading.py`, `run_site.py`) skips only camera rendering, keeping physics at 100 Hz and control at 20 Hz.
  - Steps that do not render hold the previous frame, so the video at 20 fps shows each frame twice.
  - The sensor timestamp stays at the time of rendering (acquisition time).
- The wheel loader (`genesis_wl`), when it has cameras, updates the display meshes (terrain, load) only right before rendering. With the interactive viewer it updates at 20 Hz.
- `cad_backhoe`, `cad_backhoe20`, `cad_dozer` and `cad_truck` (`genesis_site`) use `SiteConfig.camera_hz`.
- The default is 20 Hz.

### 9.2 Effect of rendering at 10 Hz

The values are in [rtf_matrix.md](rtf_matrix.md) §4.2.

- Rendering happens only once every 2 steps, so the mean (RTF) goes up.
- **The time of steps that render does not change.** p99 does not go down much.
  - For learning and recording (advancing in sync step by step), the mean is what matters, so it is effective.
  - For uses that keep 50 ms on every step in step with the wall clock, configurations with heavy rendering steps overrun. Use the methods that take rendering out of the physics loop (§10).

### 9.3 N parallel copies of the same job

- Parallel runs use separate processes (one machine per scene; Genesis `n_envs` batching is not used). The script is the second half of `scripts/bench_render_parallel.sh`.
- Not measured with the public models ([rtf_matrix.md](rtf_matrix.md) §7.1).
- What to expect (not measured):
  1. Total throughput goes up with parallelism. RTF per copy goes down because of contention for the CPU and GPU (the breakdown was not measured).
  2. The limit is set by memory.
  3. p99 grows with the number of parallel copies, so parallelism is not suited to real-time use. It is for training data collection and offline evaluation.
  4. With short episodes, build takes a large share, so the premise is to reuse `reset()` inside the process and build only once.
- The problem of parallel runs writing the same file is covered in §11.2.

---

## 10. Rendering methods (rendering out of the physics loop)

Design: [architecture.md §6](architecture.md#6-processes-and-threads) and [rendering_basics.md §6.2](rendering_basics.md#62-render-modes-when-the-image-is-read). `async` and `async-drop` do camera rendering in a separate process (render worker), and the physics side only sends state snapshots. The values are in [rtf_matrix.md](rtf_matrix.md) §4.2.

| Mode | Option | Behavior |
|---|---|---|
| Synchronous | `--render sync` | Renders inside the `step()` call (the control step, every camera period) |
| Asynchronous, waiting | `--render async` | Waits for the previous frame to arrive before sending the next. No frames are dropped (for learning and recording) |
| Asynchronous, not waiting | `--render async-drop` | If the worker is rendering, that camera period is skipped (newest first, for real time) |
| Deferred readback | `--render deferred` | Renders in the same process inside the `step()` call (the control step, every camera period), and does only the image readback in the next camera period. As with `async`, frames arrive one period late, with acquisition time, and none are dropped (wheel loader, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck, multi-machine). The current default |

`async` and `async-drop` exist in `run_dig.py` (wheel loader) and `run_truck_loading.py` (loading). `run_site.py` and `run_fleet.py` have only `sync` and `deferred`.

### 10.1 Properties that do not depend on measurement

- Physics results are the same in all modes (`tests/test_async_render.py` also checks that images match pixel for pixel).
- In the non-waiting mode, the physics period is not affected by rendering. Camera periods that the rendering cannot keep up with are skipped, so **the effective camera rate goes down**. The number skipped is recorded in `render_stats.skipped`. Without `--realtime` the physics loop runs fast, so the RTF cannot be compared with `sync` / `async` ([rtf_matrix.md](rtf_matrix.md) §4.2). For real-time use, add `--realtime` (RTF levels off at 1.00).
- In the waiting mode, if the worker's rendering time is longer than the camera period (50 ms), the physics side waits for rendering.
- **Observation delay:** the frame stamp is the acquisition time (the time the snapshot was taken). It reaches the physics side one camera period (50 ms) or more later. The wall-clock time from sending to arrival is recorded in `render_stats.latency_ms_mean`. Policies need to handle the difference between the image stamp and the state stamp.
- **Cost:** the worker adds one process (memory in [rtf_matrix.md](rtf_matrix.md) §6). The GPU→CPU readback remains (not zero-copy).

---

## 11. Cost of the rigid grain pool

- Grains with physics are a rigid grain pool with an upper limit (default 60). RTF per pool limit, soil type and motion model is in [rtf_matrix.md](rtf_matrix.md) §4.3 to §4.5.
- Individual benchmarks: `scripts/bench_rock_pool.sh` (material × rendering method, pool size, GPU backend), `scripts/bench_rock_vla.sh` (rendering at 10 Hz and parallel runs). Summary with `scripts/bench_rock_summary.py`.

### 11.1 GPU backend

- With a single environment and a small scene, the GPU is slower than the CPU. The values for `cad_wl` are in [rtf_matrix.md](rtf_matrix.md) §4.7.
- The setup for running the GPU backend is in [manual.md §2.3](manual.md#23-gpu-backend).
- Batch runs with many environments side by side (the use the GPU is good at) are out of scope.

### 11.2 Parallel runs and file writes

- Each process writes the grain meshes (`<out_dir>/rocks/<prefix>_{k}.obj`, where `out_dir` is the config value, `outputs` by default, and `<prefix>` depends on the grain shape) and URDF at startup. If another process reads a half-written file, a rigid body is built from a broken mesh and the run stops with "Invalid constraint forces causing 'nan'".
- Therefore, a file is not written if its content is the same, and if it differs, it is written to a temporary file and then replaced with `os.replace` (`_write_atomic` in `backends/parts/util.py`, `urdf_path` of `wheel_loader` and `site_machines`; tests in `tests/test_atomic_write.py`).

### 11.3 Hiding parked grains

- The rigid bodies of the rigid grain pool are placed off screen while not in use, but they still cost rendering time. Parked grains are not drawn in camera images (`hide_parked_grains`, enabled by default).
- A candidate for making rendering lighter still is reducing the face count of the display-only rocks on the terrain. Not implemented.

---

## 12. Real-time performance per rendering method

RTF per rendering quality in the current scenes is in [rtf_matrix.md](rtf_matrix.md) §4.1.

---

## 13. Not verified

- Conditions that are not measured (process parallelism with the public models, most of `--realtime`, the interactive viewer `--viewer`, other PCs, native Linux and others) are listed in [rtf_matrix.md](rtf_matrix.md) §7.1.
- The breakdown of CPU/GPU usage during parallel runs is not measured.
- Why one step becomes longer with `--realtime` (whether it is a clock drop) is not verified.
- The effect of asynchronous readback (PBO etc.) is not verified.
- Performance over ROS 2: the current values are summarized in [rtf_matrix.md](rtf_matrix.md) §9, with the details in [ros2_measurements.md](ros2_measurements.md).
