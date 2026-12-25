# Benchmarks

English | [日本語](README.ja.md)

Measurement policy and where the results are. Values are measured on one machine (see
docs/rtf_matrix.md §2.1 for the conditions); other hardware has not been measured.

## Contents

<!-- toc:start -->
- [What exists](#what-exists)
- [Not measured](#not-measured)
- [Rules](#rules)
<!-- toc:end -->

## What exists

- `coaria benchmark --config configs/mock.toml`: the toy Mock loop only. It does not measure
  Genesis, rendering or ROS 2.
- Simulation benchmarks: `scripts/bench_*.sh` / `scripts/bench_*.py` (real-time factor, step-time
  percentiles, overrun rate, per-stage breakdown, rendering methods, async rendering, grain pool,
  process-parallel runs, ray tracer). Each script's header gives the command line.
- Results: docs/rtf_matrix.md (current values), docs/realtime_performance.md (method and criteria),
  docs/bench/*.csv (raw tables). Each run also writes `report.json` under `outputs/`.

- CPU micro-benchmarks of the numba kernels, here in `benchmarks/`. No Genesis
  (except `--scene` of the wheel-support bench), no GPU. Each one times the NumPy path and the
  numba kernel on the same inputs; the kernel is chosen by its environment variable
  (`=numpy` forces NumPy), set by the script itself where noted. Run from the repository root,
  one at a time:

  | Script | Times | Kernel switch | Command |
  |---|---|---|---|
  | `bench_numba_terrain_heightfield.py` | `interact`, `bucket_capacity`, `relax_local`, `relax`, `fill_polygon` in scripted CAD tool passes (cad_wl / cad_backhoe / cad_dozer) | `COARIA_TERRAIN_KERNEL` (run twice) | `PYTHONPATH=src python benchmarks/bench_numba_terrain_heightfield.py [--reps 3]` |
  | `bench_camera_postprocess.py` | `CameraModel.process` (photo 1280x720 -> 640x360 with depth, balanced 640x360) | `COARIA_CAMERA_KERNEL` (the script runs both; `COARIA_CAMERA_THREADS` for the thread count) | `PYTHONPATH=src python benchmarks/bench_camera_postprocess.py [--n 50] [--kernel both]` |
  | `bench_numba_payload_heap.py` | `payload_heap.heap_surface` on inputs captured from `payload_heap` in `backends/parts/scene_draw.py` (cad_wl) | `COARIA_PAYLOAD_HEAP_KERNEL` (run twice) | `PYTHONPATH=src python benchmarks/bench_numba_payload_heap.py [--reps 200]` |
  | `bench_numba_wheel_support.py` | `wheel_support_poses` in `backends/parts/wheel_support.py` (4 wheels, float32 poses); `--scene`: inside a dynamic cad_wl dig (Genesis CPU) | `COARIA_WHEEL_SUPPORT_KERNEL` (the script runs both) | `PYTHONPATH=src python benchmarks/bench_numba_wheel_support.py [--n 20000] [--scene]` |
  | `bench_kinematics_fk.py` | `URDFKinematics.link_transform` / `link_twist`, `site_physical.holding_torques` (cad_backhoe, cad_dozer) | `COARIA_KINEMATICS_KERNEL` (run twice) | `PYTHONPATH=src python benchmarks/bench_kinematics_fk.py [--n 2000]` |

  The first numba call of a process compiles the kernels or loads them from numba's cache
  (`__pycache__`, gitignored); the scripts warm up before timing. The numbers are in docs/rtf_matrix.md §4.8;
  they are per-function micro-benchmarks, not whole-scene RTF.

## Not measured

Of the benchmarks named in DEVELOPMENT_ROADMAP.md (B01–B13), B10 (Zenoh), B11 (RViz) and B12
(MCAP) have not been measured. The ROS 2 bridge benchmarks (`scripts/bench_ros2_bridge.py`,
`scripts/bench_ros2_genesis_rtf.py`, `scripts/bench_ros2_camera_transport.py`) and what they
measured (B05, B06, B08, B09 with Mock; the experimental C++ / SHM frontend for B07; the bridge
with Genesis) are in docs/ros2.md and docs/rtf_matrix.md §9. LiDAR scan times
(`scripts/bench_lidar_scan_time.py`, `scripts/bench_lidar_mesh.py`) are in docs/lidar_viz.md.

## Rules

- Record hardware, versions, profile, seeds, warm-up, number of repeats, RTF, latency
  percentiles, drops, CPU / GPU / VRAM.
- Compare equal workloads (same scene, commands, resolution, rates, GPU conditions) with no
  real-time throttling; measure wall-clock overruns separately.
- Run one heavy job at a time unless the benchmark is about parallel runs.
- Do not state a number that was not measured.
- Dynamic layer: the wheel-loader runs (`run_dig.py`, `run_truck_loading.py`) use the rigid
  grain pool for every material by default. Pass `--grains 0` to measure T0 only (the bench
  scripts other than the grain-pool ones do), and record `grain_pool_size` / `dynamic_layer`
  from `report.json` with every result.
