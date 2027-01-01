# COARIA manual

English | [日本語](manual.ja.md)

Audience: people who use the COARIA simulator to develop policies, collect training data and measure performance.
Tested environment: Genesis 1.5.0, CPU physics, WSL2 (§2.1). The numbers are measurements under the conditions given in each section.

Reading order for a first run: the Quick start in the [README](../README.md#quick-start) → §2 (environment and installation) → the start of §4 (what each script does, one command per machine) → §9.4 to §9.6 (how to read the plots and `log.csv`). The other sections are reference: all options, use from Python, output files and how to extend COARIA.

The numbers in the outputs (loaded amount, work time and so on) are scenario outputs, not real-machine performance values.

---

## Contents

<!-- toc:start -->
- [1. Overall structure](#1-overall-structure)
- [2. Environment and installation](#2-environment-and-installation)
- [3. Common conventions (rates, time, contract)](#3-common-conventions-rates-time-contract)
- [4. Scenarios and scripts](#4-scenarios-and-scripts)
- [5. Cameras and rendering](#5-cameras-and-rendering)
- [6. Terrain and materials](#6-terrain-and-materials)
- [7. Machine models](#7-machine-models)
- [8. Using COARIA from Python](#8-using-coaria-from-python)
- [9. Output files](#9-output-files)
- [10. Measurement and helper scripts](#10-measurement-and-helper-scripts)
- [11. Tests](#11-tests)
- [12. Adding policies and backends](#12-adding-policies-and-backends)
- [13. Troubleshooting](#13-troubleshooting)
- [14. Limitations and unsupported features](#14-limitations-and-unsupported-features)
<!-- toc:end -->

---

## 1. Overall structure

```
src/coaria/
  core/        contract (Observation / Action / Stamp), interfaces, run loop. Does not depend on Genesis, ROS or torch
  terrain/     T0 terrain (height field + volume ledger), payload in the truck bed. NumPy only
  rendering/   rendering quality presets, camera image post-processing, terrain display colors. NumPy only
  robots/      machine dimensions and joint definitions (wheel loader, dump truck and the other CAD machines)
  policies/    scripted policies (digging, truck loading, backhoe / dozer / truck work, idle that does nothing)
  backends/    backends that use Genesis (wheel loader, site scene, multi-machine), render worker, Mock
  adapters/    external adapters. ROS 2 (ros2/), recordings for LeRobot datasets (lerobot/)
scripts/       scripts for running, measuring and plotting
tests/         pytest
docs/          documentation, raw measurement data (docs/bench/), images
assets/        machine descriptions (some are not tracked by git; §7)
outputs/       run results (not tracked by git). Video organization: outputs/videos/README.md
```

Relationship between the layers:

| Layer | Role | Allowed dependencies |
|---|---|---|
| `core` | Contract and run loop. Shared by the real machine and the simulator | Standard library |
| `terrain`, `rendering`, `robots` (most of it) | Pure computation | NumPy (part of `robots` uses trimesh) |
| `policies` | Receive a contract Observation and return an Action | `core`, NumPy |
| `backends` | Simulate with Genesis and build the contract Observation | Genesis, all of the above |

The policy and the backend are connected only through the contract, so each can be replaced independently.

![What happens in one run](images/overview_flow.svg)

*What happens in one run: the command, the 20 Hz control loop (policy, machine model, T0 terrain, optional camera rendering) and the output files (§9). The text in the figure is in Japanese.*

---

## 2. Environment and installation

### 2.1 Tested environment

| Item | Value |
|---|---|
| OS | Ubuntu 22.04.5 on WSL2 |
| GPU | RTX 4060 Ti 8 GB (used for rendering; physics runs on the CPU) |
| Python | 3.12 (uv venv) |
| Main packages | genesis-world 1.5.0, torch 2.11.0+cu128, numpy 2.5.5, trimesh 5.2.2, imageio 2.38.2, imageio-ffmpeg 0.8.2, matplotlib 3.11.2, numba 0.68.1, pycollada 0.9.3 |

### 2.2 Installation

```bash
cd coaria   # repository root
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128
uv pip install --python .venv/bin/python -e '.[dev,sim]'
```

`[sim]` also installs numba 0.68.1. It is used when the LiDAR sees machines and trucks with the same triangle meshes as the renderer (when `lidar_objects` is `scene` / `all`). In an environment without numba, the LiDAR computes with NumPy: one warning is shown, and one scan takes 85 to 485 ms (it does not fit 10 Hz; [ros2_sensors.md](ros2_sensors.md) §17, [lidar_viz.md](lidar_viz.md)).

numba is also used for kernels in the CPU-heavy parts. When numba cannot be imported, each of them runs with a NumPy implementation of the same processing (the LiDAR mesh also runs with NumPy, with the warning described above). Setting the following environment variables to `numpy` forces NumPy for that part only (for comparison and isolating problems; the default is numba).

| Environment variable | Scope | Match with NumPy |
|---|---|---|
| `COARIA_TERRAIN_KERNEL` | T0 terrain (`relax` / `relax_local`, column cutting in `interact`, `bucket_capacity`, `fill_polygon`) | Heights and volumes are identical bit for bit. `fill_polygon` (display) within rounding |
| `COARIA_WHEEL_SUPPORT_KERNEL` | Wheel support boxes (`wheel_support_poses` in `backends/parts/wheel_support.py`; dynamic digging, loading, multi-machine and site dump truck) | `active` and the sampled heights are identical; poses within rounding |
| `COARIA_KINEMATICS_KERNEL` | Forward kinematics (`URDFKinematics.link_transform` / `link_transforms` / `link_twist`), holding torques of the dynamic crawlers and truck bed of `run_site.py` (`site_physical.holding_torques`) | Within 1e-12 relative (the test tolerance) |
| `COARIA_CAMERA_KERNEL` | Camera image post-processing (`CameraModel.process`, presets other than identity). Number of threads: `COARIA_CAMERA_THREADS` (default min(8, available CPUs)) | Within 1 in the uint8 output |
| `COARIA_PAYLOAD_HEAP_KERNEL` | Shape of the payload heap in the bucket (display only, `payload_heap.heap_surface`) | Within rounding |
| `COARIA_LIDAR_TERRAIN_KERNEL` | Ray casting of the LiDAR against the terrain (`terrain/raycast.py`) | Distances are identical bit for bit |
| `COARIA_LIDAR_MESH_KERNEL` | Ray casting against the LiDAR meshes (`numpy` gives a warning and does not reach 10 Hz). Number of threads: `COARIA_LIDAR_MESH_THREADS` | Same hits (within rounding) |

The kernels are compiled on first use and kept in the numba cache (`src/coaria/**/__pycache__`, gitignored). When there is no writable cache location (a read-only install with neither a writable `NUMBA_CACHE_DIR` nor a writable home), each module issues one RuntimeWarning and compiles in every process (`coaria.numba_cache`). The terrain, kinematics, wheel support, camera and payload heap kernels are loaded when the backend is built (the first tick does not wait for them).

Run the commands below with the venv active (`source .venv/bin/activate`), from the repository root, with `PYTHONPATH=src` (`export PYTHONPATH=src` also works).

### 2.3 GPU backend

To run physics on the GPU (`--device gpu`) under WSL, the following is required.

```bash
export LD_LIBRARY_PATH=/usr/lib/wsl/lib
```

The default is the CPU.

### 2.4 Machine descriptions (assets)

| Folder | Machines | git |
|---|---|---|
| `assets/models` | `cad_wl`, `cad_backhoe`, `cad_backhoe20` (20 t, converted from MJCF), `cad_dozer`, `cad_truck`, belt conveyor + hopper (CAD exports) | Tracked (Apache-2.0) |
| Local machine models (not distributed; location given in the local manifest `configs/local/local_models.toml`; for Docker kept in one folder `assets/<name>` named by `COARIA_LOCAL_ASSETS`, default `assets/local`) | Local-only wheel loaders (names registered in the local manifest) | Not tracked (the ROS 2 bridge and the machine I/O also require `COARIA_ALLOW_PRIVATE_MODELS=1`) |

Untracked descriptions can be used only when they are registered in the manifest and present locally (`--machine <name>` of the run scripts, `--model <name>` of the ROS bridge and so on; for the format, see `configs/local_models.example.toml` and [machine_io.md](machine_io.md) §11). If they are missing, the related tests are skipped automatically. The general way to bring your own machine is a machine package ([extending/tutorial_own_machine.md](extending/tutorial_own_machine.md)).

### 2.5 Running with Docker

The image contains only the Python environment. The source and `outputs/` are used by mounting the repository as is at `/workspace`. `assets/` is only mounted read-only and is not included in the image (because it contains descriptions that are not publicly released).

Prerequisites: Docker and the NVIDIA Container Toolkit (`nvidia` in the Runtimes of `docker info`).

```bash
cd coaria   # repository root
export COARIA_UID=$(id -u) COARIA_GID=$(id -g)   # make the output files owned by you
C="docker compose -f docker/compose.yaml -f docker/compose.wsl.yaml"   # for WSL2
# C="docker compose -f docker/compose.yaml"                            # native Linux (not verified)
$C build                                   # the first build takes time to download torch and others. The image is about 10 GB
$C run --rm coaria                         # pytest
$C run --rm coaria python scripts/run_dig.py --field river --quality fast --cameras side
```

| File | Role |
|---|---|
| `docker/Dockerfile` | Ubuntu 24.04, Python 3.12, torch 2.11.0+cu128, `[sim]` and `[dev]` from `pyproject.toml`, Mesa EGL / OSMesa |
| `docker/compose.yaml` | `gpus: all`, mounts of the repository and `assets/` (read-only), cache volumes, no network |
| `docker/compose.wsl.yaml` | For WSL2. Passes `/usr/lib/wsl` and `/dev/dxg`, and renders OpenGL on the GPU with `GALLIUM_DRIVER=d3d12` |
| `.dockerignore` | Limits the build context to `pyproject.toml` |

Notes:

- On WSL2 without `compose.wsl.yaml`, OpenGL falls back to llvmpipe (CPU software rendering) and becomes slow (`run_dig.py` fast: RTF 0.70; with it: 1.19).
- NVIDIA driver libraries are not in the image. The NVIDIA Container Runtime passes the host driver in at run time.
- The ray tracer (`--renderer raytracer`) is not in the image: building LuisaRender takes about an hour, and OptiX is part of the driver. `COARIA_OPTIX_DIR` is only passed through (§5.5).
- ROS 2 runs in separate images ([ros2.md](ros2.md) §2).
- Do not take a container with mounted machine descriptions outside, for example with `docker commit`.

### 2.6 Nyx in Docker (experimental)

A small image for `--renderer nyx` ([architecture.md §8.5](architecture.md#85-nyx-experimental)). It needs native Linux, an NVIDIA GPU with the Vulkan ray tracing extensions and the NVIDIA Container Toolkit; it does not work on WSL2. Source and `outputs/` are handled as in §2.5.

```bash
export COARIA_UID=$(id -u) COARIA_GID=$(id -g)
C="docker compose -f docker/compose.nyx.yaml"
$C build
$C run --rm coaria-nyx python scripts/run_dig.py --machine cad_wl --renderer nyx --cameras ego
$C run --rm coaria-nyx python scripts/run_site.py --machine cad_backhoe --renderer nyx --cameras ego,chase
$C run --rm coaria-nyx python scripts/run_fleet.py --renderer nyx --cameras overview
```

- **Disk space**: the image takes about 12.3 GB (8.2 GB unpacked and 4.1 GB of compressed layers; containerd storage of Docker 29). Right after the build about 19 GB are in use, with the build cache. The build cache can be removed if you do not rebuild (find the IDs with `docker buildx du --verbose`, then `docker buildx prune -a --filter id=<ID>`; `prune` without the filter also removes the cache of other projects).
- **Left out**: the compiler, `triton` (for `torch.compile`) and the cuDNN kernels (convolutions and RNNs on the GPU). The simulation and Nyx do not use them. `build --build-arg KEEP_CUDNN=1` keeps cuDNN (about 1 GB more unpacked, estimated; not tested). ROS 2 and the ray tracer (LuisaRender) are not included either.
- **First run**: compiling the kernels makes the scene build take about 100 s (about 23 s from the second run; `cad_wl`, RTX 2080 Ti). The result is kept in a volume.
- **Checked** (2026-12-26, Ubuntu 24.04, driver 580.196.07, Docker 29.10.2): the logs of `run_dig.py` (8 s) and `run_site.py` (`cad_backhoe`, dynamic motion, 12 s) equal those of the venv except for the wall times; `run_fleet.py` ran for 16 s. RTF of `cad_wl`: 1.12 (one ego camera, 640x360, `balanced`, 14 s, one run).

---

## 3. Common conventions (rates, time, contract)

### 3.1 Rates (initial targets)

| Target | Rate | Notes |
|---|---|---|
| Physics | 100 Hz (substeps 2) | `physics_hz` |
| Operation (policy Action) | 20 Hz | The scripts call `step` every `physics_hz // 20` ticks |
| Terrain update | 20 Hz | `terrain_hz` |
| Cameras | 20 Hz (changed with `--camera-hz`) | The previous frame is held in between |

### 3.2 Observation / Action (`coaria.core.contracts`)

This is a **provisional version** until agreement with the real-machine integrator.

| Type | Field | Unit and sign |
|---|---|---|
| `Stamp` | `ns`, `domain` (`SIM` etc.), `epoch` | Acquisition time. The epoch changes on every reset |
| `RobotState` | `vehicle_velocity` | m/s, forward is positive |
| | `articulation_angle` | rad, left is positive |
| | `boom_angle` | rad, raise is positive |
| | `bucket_angle` | rad, tilt (curl in) is positive |
| `Observation` | `stamp`, `state`, `sensors` (tuple of `SensorFrame`) | |
| `SensorFrame` | `name` (example `camera_chase`), `stamp`, `frame_id`, `encoding` (`rgb8`), `shape`, `dtype`, `device`, `payload` (array) | The sensor stamp is the time of rendering |
| `Action` | `stamp` (observation clock), `valid_until_ns` (exclusive), `sequence` | An Action past its expiry is not used |
| | `target_vehicle_velocity` | m/s |
| | `target_articulation_angle` | rad |
| | `target_boom_velocity`, `target_bucket_velocity` | rad/s |

### 3.3 Handling of ground truth

`backend.ground_truth()` returns values that only the simulator knows (loaded amount, cutting edge position, terrain volume and so on). **It is for evaluation and logging only and is not used as policy input** (because it is not available on a real machine). The scripted policies also run only on the Observation state and dead reckoning.

---

## 4. Scenarios and scripts

What you can do (one command per machine type; the options are in §4.1 to §4.5):

| Machine type | Command | Work | Screen example |
|---|---|---|---|
| Wheel loader `cad_wl` | `scripts/run_dig.py` | Drives into the pile and digs → reverses → dumps (§4.1) | ![](images/wl_cad_wl_crowd.jpg) |
| Excavator (backhoe) `cad_backhoe` | `scripts/run_site.py --machine cad_backhoe` | Digs a crushed stone pile → swings → dumps (3 cycles, §4.3) | ![](images/demo_motion/cad_backhoe_strip.jpg) |
| Bulldozer `cad_dozer` | `scripts/run_site.py --machine cad_dozer` | Pushes a crushed stone windrow with the blade (2 passes, §4.3) | ![](images/demo_motion/cad_dozer_berm.jpg) |
| Dump truck `cad_truck` (alone, conveyor scene) | `scripts/run_site.py --machine cad_truck` | Loading under a belt conveyor → hauling → dumping (§4.3) | ![](images/demo_motion/cad_truck_conveyor.jpg) |
| Wheel loader → dump truck | `scripts/run_truck_loading.py` | Scoops crushed stone and loads it into the dump truck bed (2 passes, §4.2) | ![](images/truck_dump_cad_wl.jpg) |
| Multi-machine (excavator + wheel loader + 2 dump trucks) | `scripts/run_fleet.py` | 2 dump trucks arrive, the excavator and the wheel loader each load one, and the dump trucks leave (§4.4) | ![](images/demo_motion/fleet_cad_overview.jpg) |
| Excavator → dump truck, a trench in the flat ground | `scripts/simulate.py configs/sim/trench_loading.toml` | Digs a trench and loads the soil into the dump truck beside it (5 cycles, §6.7) | – |
| Wheel loader, cutting flat ground | `scripts/simulate.py configs/sim/loader_cut.toml` | Cuts the ground in two layers of 0.1 m and tips the soil behind the area (§6.7) | – |
| Bulldozer and wheel loader, a pit with ramps | `scripts/simulate.py configs/sim/pit_entry.toml` | Both drive down a ramp into a pit, wait there and drive up on the other side (§6.7) | – |
| Any machines at any place | `scripts/simulate.py configs/sim/free_scene.toml` | Every machine takes commands under its own name; the sample only moves the joints to and fro (§4.5) | – |

All scripts select the material with `--material` (default `soil` for `run_dig.py` and `crushed_stone` for the others; §6.2) and use the rigid grain pool by default (§6.3). The exception is `run_scene.py`: it has no grains unless you set `--grains`.

What each machine supports (from the scripts' options, `adapters/ros2/backend.py`, `configs/demos/manifest.toml` and [ros2.md](ros2.md) §12 and §16; MPM is experimental and needs `--device gpu`, [granular_entities.md](granular_entities.md)):

| Machine | Entry script | Tasks and scenes | Motion models | Command levels | Soil methods | ROS 2 bridge |
|---|---|---|---|---|---|---|
| `cad_wl` | `run_dig.py` and `run_truck_loading.py` (default `--machine`); the wheel loader of `run_fleet.py` | Digging; truck loading; multi-machine | `dynamic` (default), `kinematic` | Machine-level `MachineCommand` with the wheel loader drive model; joint-level commands through a converter (`--joint-converter`). Both need `dynamic` | T0, grain pool, MPM (digging; multi-machine with `--granular-config`) | Yes (`--model cad_wl`): machine-level or joint-level, `dynamic` only. Scenarios `pile`, `flat`, `truck_loading` |
| `cad_backhoe` | `run_site.py --machine cad_backhoe` (default); the excavator of `run_fleet.py` | Site scene: dig → swing → dump; multi-machine | `dynamic` (default), `kinematic` | Joint-level commands through a converter only (no machine-level drive model) | T0, grain pool, MPM | Yes, joint-level only (`--joint-converter` required); `--motion kinematic\|dynamic` |
| `cad_backhoe20` | `run_site.py --machine cad_backhoe20` | Site scene: dig → swing → dump | `dynamic` (default), `kinematic` | Joint-level only | T0, grain pool (no MPM scene) | Yes, joint-level only; `--motion kinematic\|dynamic` |
| `cad_dozer` | `run_site.py --machine cad_dozer` | Site scene: pushes a windrow with the blade | `dynamic` (default), `kinematic` | Joint-level only | T0, grain pool, MPM | Yes, joint-level only; `--motion kinematic\|dynamic` |
| `cad_truck` | `run_site.py --machine cad_truck`; `run_truck_loading.py` (default `--truck`); the two dump trucks of `run_fleet.py` | Site scene: conveyor loading → haul → tip; loading target in truck loading; multi-machine | Site scene: `dynamic` (default), `kinematic`. Truck loading: fixed obstacle. Multi-machine: rigid body in both motion models | Joint-level only (bed + 6 wheels) | T0, grain pool, MPM (unloading patch in the site scene only; no `cut`) | Yes, joint-level only; `--motion kinematic\|dynamic`. Also the fixed truck of the wheel loader's `truck_loading` scenario |
| `fleet_cad` | `run_fleet.py --models cad` (default) | Multi-machine loading (cad_backhoe + cad_wl + 2 × cad_truck) | Excavator and wheel loader: `dynamic` (default), `kinematic`. Dump trucks: rigid bodies | No external command path (built-in `demo` / `idle` policies only) | T0, grain pool, MPM for the excavator and the wheel loader (`--granular-config`) | No (`run_fleet.py` only). Several machines on ROS 2: the scene bridge (ros2.md §20) |

![cad_wl dumping coarse rock](images/wl_cad_wl_coarse_dump.jpg)

*cad_wl dumping coarse rock (`coarse_rock`). Top left: side, top right: front, bottom left: chase, bottom right: closeup.*

Physics of each script:

| Script | Scenario | Physics |
|---|---|---|
| `scripts/run_dig.py` | A wheel loader digs into a pile and dumps | Genesis rigid bodies (wheel-ground contact) + T0 terrain |
| `scripts/run_truck_loading.py` | A wheel loader loads the bed of a dump truck (V-shape) | Same as above. The truck is a static obstacle |
| `scripts/run_site.py` | Work of an excavator, a bulldozer and a dump truck | Machines are Genesis rigid bodies (kinematic motion model with `--motion kinematic`); terrain is T0 |
| `scripts/run_fleet.py` | An excavator and a wheel loader load two arriving dump trucks | All four machines are rigid bodies (the dump trucks with suspension). With `--motion kinematic` all but the dump trucks use the kinematic motion model |

In the scripts of §4.1 to §4.5 the **motion model** of the machines is selected with `--motion dynamic|kinematic`: `dynamic` = Genesis solves the machine as rigid bodies under forces and torques, `kinematic` = the pose is set directly from the command. The default is `dynamic`; only a machine package (excavator, bulldozer, kind `custom`) without a `[dynamic]` table defaults to `kinematic`.
Deprecated aliases (during 0.4.x): `--dynamics physical|kinematic` (`physical` = `dynamic`).

| | `dynamic` | `kinematic` |
|---|---|---|
| Machine motion | Genesis rigid bodies (wheel-ground contact, joint PD, terrain reaction force applied to the bucket) | The pose (body and joints) is set directly from the same command (`KinematicLoader` in `backends/parts/loader_kinematics.py`; no slip, no stalling, no reaction force) |
| Terrain reaction force | Fed back to the machine | Computed and logged but not fed back (`terrain_reaction_fed_back: false` in `report.json`) |
| Rigid grain pool | Grains hit the bucket, wheels and body | Grains hit only the proxy of the bucket plates (MeshSet, same as fleet) |
| Supported in | `run_dig.py`, `run_truck_loading.py`, `run_site.py --machine cad_truck` / `cad_backhoe` / `cad_backhoe20` / `cad_dozer`, `run_fleet.py --models cad`, `run_scene.py` (default of all) | All five |

`run_site.py --machine cad_truck --motion dynamic`: the dump truck is the same rigid-body truck as in the multi-machine demo (6 wheels, suspension, driven by wheel speed), and the bed is tilted with PD on a rear hinge joint (`bed_tip`). The torque limit is an assumed value of 2.6e5 N·m (1.5 times the 1.74e5 N·m measured for tipping the 6.8 t full load of the default scene; the URDF effort of 1000 is not used). The wheels rest on the ground (z = 0) and on per-wheel support boxes that follow the height field. The CAD model is for rendering only (Kinematic). It is placed from the simulated truck's pose, wheels and bed angle, and the cylinders are placed by the display linkage. The dump truck has no tool, so the terrain reaction force is 0 (the feedback mechanism is `site_physical.dissipative_reaction`, which keeps only the component opposing the motion and clips it at 1.25 times the machine's weight). The `dynamic_summary` entry of `report.json` records the maximum bed torque, the number of times it hit the limit and so on. For the combination with particle mode (`--granular mpm`), see below.

`run_site.py --machine cad_backhoe|cad_dozer --motion dynamic`: the body is a rigid body made of a box and 5 track rollers on each side (velocity control, torque limit per roller = 0.5·W·r/N), and swing follows the command through yaw-rate feedback. Only joints with a command move (excavator: swing, boom, arm, bucket; dozer: blade raise/lower and tilt); the other links are merged into the link they are attached to. The joints use position PD plus feedforward of the holding torque (gravity and terrain reaction force), and the torque limits are assumed values (excavator 42 / 20 / 33 / 12.5 kN·m, dozer 260 / 20 kN·m; 1.5 times the requirement measured in the default scene). The terrain reaction force is applied to the tool link, keeping only the component opposing the motion and clipping it at 1.25 times the machine's weight. The excavator rests on a support plate when the soil under the tracks is higher than 0.15 m; the dozer has no support plate (only the ground z = 0). The dozer advances slowly because its pushing force is not enough (about 115 s for two pushes; 60 s with the kinematic motion model), and it has a rule to raise the blade slightly after stopping for 1.5 s. The default of `--seconds` with `--motion dynamic` is 180 s. The `dynamic_summary` entry of `report.json` records, per joint, the maximum torque, the ticks at the limit, vertical acceleration, roll and pitch, reaction force and so on, and `log.csv` gains `tau_<joint>`, `reaction_N` and `roll`. The points not verified are in [dynamics_scope.md](dynamics_scope.md).

`run_fleet.py --motion dynamic`: the four machines move as rigid bodies in one Genesis scene. The excavator (cad_backhoe) is the crawler with track rollers above (`PhysicalSiteCrawler`, same values). The wheel loader (cad_wl) is the dynamic wheel loader of `run_dig.py` and `run_truck_loading.py` placed as is (genesis_wl action mode: wheel speed and torque limits, position PD for articulation, boom and bucket, suspension, per-wheel support boxes) (`fleet_physical.PhysicalLoader`). The two dump trucks are rigid bodies (§4.4). The joint torque limits of the wheel loader are assumed values (articulation 140 kN·m, boom 1.5 MN·m, bucket 550 kN·m; 1.5 times the requirement measured by running this scene without limits; the genesis_wl action mode keeps 1e7 N·m). For both machines the terrain reaction force is applied to the tool link, keeping only the component opposing the motion and clipping it at 1.25 times the machine's weight. Grains of the rigid grain pool hit the thin-plate bucket itself for the wheel loader and the bucket proxy for the excavator. The yaw-rate correction of dead reckoning uses the dynamic value (0.94, same as `run_truck_loading.py`). For the combination with `--granular-config`, see below. The `dynamic_summary` entry of `report.json` records, per joint of the excavator and the wheel loader, the maximum torque, the ticks at the limit, the maximum reaction force and so on. The wheel loader is pushed back by the pile, so the amount that goes into dump truck B is smaller than with the kinematic motion model.

Motion model × MPM particles: `run_site.py --motion dynamic` can be combined with `--granular mpm` and `--granular-config` (`region`, `cut` and 0.1 m for the three machine types); `run_dig.py --motion kinematic` with `--granular mpm` (`region`, `cut`, `coarse_0.1.yaml`); and `run_fleet.py --motion dynamic` with `--granular-config` (`fleet_loader_cut.yaml`, `fleet_region.yaml`, `fleet_cut_0.1.yaml`). The particles touch the same tool proxy bodies as with the kinematic motion model (cad_backhoe, cad_dozer and cad_truck, the bucket of the kinematic dig, the excavator in multi-machine); the bodies, track rollers and beds of the dynamic machines do not hit the particles. Each proxy is placed by extrapolating the motion since the previous tick to the next pose, and the difference from the tool after the step is written to `particle_mode.proxy_tool_err_max_m` in `report.json`. The dynamic wheel loader in multi-machine has no proxy; the machine's own bucket is coupled with the particles (as in the dynamic `run_dig.py`, the particle forces act on the bucket). Machines that use a proxy receive no reaction force from the particles, and inside a `region` patch the T0 reaction force is also 0. Kinematic motion model × PBD (`run_dig.py --motion kinematic --granular pbd`) is an error (exit code 2).

The kinematic wheel loader does not have machine-level commands (`control_mode="machine"`), PBD particles or wheel support plates (the wheels do not touch the ground).

The work sequence of every scene has a per-phase timeout (wheel loader 30 s, `run_site.py` machines 60 s). A machine that does not reach its target moves on to the next phase instead of staying stuck, and this is recorded in `phase_timeouts` in `report.json` (in the built-in demos the longest phase is 16 s, and none fires).

The location of the code that decides the motion (policies and phases) and the conditions for advancing phases are in [demo_motion.md](demo_motion.md).

### Starting from a configuration file (`scripts/simulate.py`)

One TOML file gives the layout, the machines, the field, the material and the method. `scripts/simulate.py` reads it and starts the run script that fits.

```bash
# start
PYTHONPATH=src python scripts/simulate.py configs/sim/wheel_loader.toml
# change single values with the usual arguments
PYTHONPATH=src python scripts/simulate.py configs/sim/wheel_loader.toml --material coarse_rock --cameras side,ego
PYTHONPATH=src python scripts/simulate.py configs/sim/wheel_loader.toml --no-scenery --motion kinematic
# list the arguments of the script that the file starts
PYTHONPATH=src python scripts/simulate.py configs/sim/wheel_loader.toml --help
```

- `configs/sim/` has twelve files: `wheel_loader.toml`, `backhoe.toml`, `firm_soil.toml` (§6.6), `dig_area.toml` (§6.7), `dozer.toml`, `dump_truck.toml`, `truck_loading.toml`, `fleet.toml`, `free_scene.toml`, `trench_loading.toml` (§6.7), `pit_entry.toml` (§6.7) and `loader_cut.toml` (§6.7). Copy one and edit it to make your own.
- The file comes first. All arguments after it are arguments of the started script.
- The order is: default of the script < file < typed argument. A typed argument also wins when it equals the default.
- An omitted key keeps the default of the started script. The defaults of `material`, `motion` and `cell` differ between the scripts, so the shipped files write these three.
- An unknown key, a wrong type or a value that is not allowed stops the start. The message names the file and the key.

`layout` chooses the scene (start poses, piles, terrain area and fixed cameras):

| `layout` | Machines in the file | Started script |
|---|---|---|
| `single_machine` | One, of any kind (also a machine package) | Wheel loader: `run_dig.py`. Other machines: `run_site.py` |
| `truck_loading` | One wheel loader and one dump truck, which stays parked | `run_truck_loading.py` |
| `fleet` | Exactly `excavator` = `cad_backhoe`, `loader` = `cad_wl`, `truck_a` and `truck_b` = `cad_truck` | `run_fleet.py` |
| `free` | One or more, of any kind, each at its own `pose` | `run_scene.py` (§4.5) |

Keys of the file:

| Section | Key | Meaning | Argument |
|---|---|---|---|
| Top level | `format` | Required. `"coaria.sim/0.1"` | – |
| | `machine_files` | List of machine packages (manifest or folder). Not in `fleet` | `--machine-file` |
| | `args` | List of other options of the started script, for example `["--substeps", "4"]` | – |
| `[world]` | `layout` | Required. See the table above | – |
| | `terrain_origin`, `terrain_size` | Only in `free`. Terrain area (m): corner with the smallest x and y, `[length x, length y]`. Default `[-10, -15]` and `[40, 30]` | – |
| | `field` | `pit`, `river` | `--field` |
| | `scenery` | `true`, `false` | `--scenery`, `--no-scenery` |
| | `plant` | `field`, `cad`. Only with `run_dig.py` and `run_truck_loading.py` | `--plant` |
| | `material` | `soil`, `crushed_stone`, `coarse_rock` | `--material` |
| | `dig_area` | Part of the flat ground that can be dug (§6.7): `[x, y, length, width, depth]` (m). Only with an excavator or `pit_entry`, in `run_site.py`, `run_scene.py` and the ROS bridges | `--dig-area` |
| | `dig_ramp` | With `pit_entry`: `dig_area` starts as a pit of its full depth, with a ramp of this length per m of depth at each end along x (at least 3; §6.7). Omitted: not dug yet. Only with `run_site.py`, `run_scene.py` and the ROS bridges | `--dig-ramp` |
| `[[machines]]` | `name` | Required. Letters, digits and `_`; each name once | – |
| | `model` | Required. Built-in model or machine package | `--machine`, `--truck` |
| | `actuators` | Response of the machine to its commands (§4.6): a model name or `{ model = ..., channels = { ... } }`. Omitted: that of the machine package, else none. Not for the parked truck of `truck_loading` | `--actuators` |
| | `pose` | Only in `free`, required there. `{ x = 0.0, y = 8.0, yaw_deg = 90.0 }` (m, degrees; 0 looks along +x). Point between the tracks or wheels; for a wheel loader the middle of the rear axle | – |
| | `motion` | Only in `free`. `dynamic`, `kinematic`; omitted = `method.motion` | – |
| | `lidars` | Only in `free`. List of LiDAR mounts of the model, e.g. `["roof"]` (§4.5) | – |
| | `sensor_suite` | Only in `free`. Sensor suite: an id such as `cad_wl_basic/0.1`, or the path of a `.yaml` file ([machine_io.md](machine_io.md) §5) | – |
| | `joint_converter` | Only in `free`, for the ROS bridge ([ros2.md](ros2.md) §20.4); `run_scene.py` names it and goes on. Converter of the command signal: `identity`, `sample_wl_drive`, `sample_skid_drive`, `package`, `package.module:Factory` or `file.py:Factory` | – |
| | `demo` | `{ cycles = 3 }` for an excavator, or a bulldozer with `dig_area` and `pit_entry`; `{ passes = 2 }` for a wheel loader that loads a truck. Not in `free` | `--cycles`, `--passes` |
| `[[piles]]` | `name`, `x`, `y`, `radius`, `height`, `top_radius`, `length` | Only in `free`. A pile (m): cone with `radius` at the ground; `top_radius` makes its top flat, `length` stretches it along y. The last two may be omitted (0) | – |
| | `soil` | Only in `free`. `loose`, `firm`: soil of this pile. Omitted = `method.pile_soil` | – |
| `[method]` | `motion` | `dynamic`, `kinematic` | `--motion` |
| | `resistance` | Digging resistance model of the terrain: `auto` (default), `simple`, `wedge`. `auto` is `wedge` where its force acts on the machine, else `simple`. In the kinematic motion model the force of `wedge` is only logged. In the dynamic motion model `wedge` is available for `cad_wl`, `cad_backhoe`, `cad_backhoe20` and `cad_dozer`, and acts on the machine | `--resistance` |
| | `relaxation` | How slopes steeper than the angle of repose collapse: `isotropic` (the same angle in every direction), `axis` | `--relaxation` |
| | `pile_soil` | Soil of the piles before they are dug: `loose` (default), `firm` (§6.6). `firm` needs `material = "soil"` | `--pile-soil` |
| | `ground_soil` | Soil of the ground of `dig_area`: `firm` (default), `loose` (§6.7) | `--ground-soil` |
| | `pit_entry` | `true`: the machines go down into the `dig_area` (§6.7). Default `false`. Only with `run_site.py`, `run_scene.py` and the ROS bridges | `--pit-entry` |
| | `track_support` | With `pit_entry`: what carries tracks: `surface` (default), `firm` (they press through loose soil, §6.7). Only with `run_site.py`, `run_scene.py` and the ROS bridges | `--track-support` |
| | `ground_grip` | Friction of wheels and tracks: `fixed` (default), `soil` (from the soil under them, §6.8) | `--ground-grip` |
| | `swell`, `firm_cohesion`, `firm_angle` | Values of the firm soil: volume after digging / before (at least 1), cohesion (kPa), steepest face (degrees). Omitted: those of the material. An error if neither a pile nor the ground of `dig_area` is firm | `--swell`, `--firm-cohesion`, `--firm-angle` |
| | `cell` | Terrain grid (m) | `--cell` |
| | `grains` | Number of rigid grains. 0 = heightfield only. Omitted = automatic (none in `free`) | `--grains` |
| | `particles` | Path of a particle profile (experimental, §6.4). Not in `truck_loading` and `free` | `--granular-config` |
| `[render]` | `cameras`, `resolution` | List of camera names, `[width, height]` (px) | `--cameras`, `--res` |
| | `camera_hz` | Rendering rate (Hz). Not in `fleet` | `--camera-hz` |
| | `renderer`, `quality` | §5.4. `free`: only the rasterizer | `--renderer`, `--quality` |
| `[lidar]` | `hz`, `pattern` | Only in `free`, for all LiDARs of the scene. Scans per second (at most 10); `generic16`, `generic32` | `--lidar-hz`, `--lidar-pattern` |
| | `fields`, `objects` | `xyzi`, `xyzirt`; `off`, `scene`, `all` (§4.5) | `--lidar-fields`, `--lidar-objects` |
| `[run]` | `policy`, `seconds` | `demo` or `idle` (`free`: `sample`, `trench`, `pit`, `strip` or `idle`), episode length (s) | `--policy`, `--seconds` |
| | `device` | `cpu`, `gpu`. Not in `truck_loading` and `free` | `--device` |

- The ROS bridge takes the same files with `--config` ([ros2.md](ros2.md) §12.1). Files with the layout `free` go to the scene bridge ([ros2.md](ros2.md) §20). The layout `fleet` cannot be used.
- Output folder, camera names and all other options are those of the started script (§4.1 to 4.5). Without `cameras` no video is written.
- Paths in a file are relative to that file. Paths in typed arguments are relative to the current folder.
- `args` takes options that have no key of their own. `--out` and `--tag` are typed arguments only.
- The file takes the current names only. Old names of options and values work only as typed arguments.
- `--machine` and `--truck` change the model of that machine, not its `name`. The script is chosen after this change. If the file has a key that the new machine does not use (such as `demo`), the start stops. Remove the key.
- If a typed `--renderer` does not go with `quality` in the file, or the other way round, the value in the file is dropped and one line says so.
- With a typed `--pile-soil loose` or `--ground-soil loose`, the values of the firm soil in the file are dropped if no soil of the scene is firm any more, and one line says so. A pile with its own `soil` keeps it.
- With `particles`, typed options such as `--granular` or `--granular-psize` are an error, because the profile sets them. `--particle-budget` can be used if the profile has no `budget`. `--granular-config ""` drops the profile.
- `grains` and `seconds` cannot be set back to automatic by an argument, and an on/off option in `args` cannot be switched off by one. Edit the file for that.

#### Repeating a run (`config.toml`)

Every run of the scripts writes `config.toml` into its output folder, also when it was started without a file. A run can be started again from it:

```bash
PYTHONPATH=src python scripts/simulate.py outputs/dig/cad_wl_soil/config.toml --tag repeat
```

- The file holds what the input file and the typed arguments set, and always the layout, the machines, `material` and `motion`. A key that is not in it was not set. Automatic values are therefore chosen again, also after a change by argument.
- Options without a key are in `args`. `--out` and `--tag` are not in the file: unless you type them, a repeat goes to the default output folder and overwrites earlier results there.
- Old names of options and values are written as the current names. Paths are absolute. The manifests of the machine packages that the run used are in `machine_files`, also when they came from `COARIA_MACHINE_PATH`.
- If the input file lies in the output folder, the script stops before it writes anything. Give another folder with `--tag` or `--out`. Any other run overwrites `config.toml` like the other results.
- A value that a file cannot hold (for example `--seconds inf`) is left out, and one line says so.
- Use the same commit for a repeat. Machine packages and particle profiles are referenced, not copied. Runs with `motion = "dynamic"` do not give exactly the same numbers each time.

### Idle mode (`--policy idle`)

In the scripts of §4.1 to §4.4, `--policy idle` gives a scene in which the machines appear in the field and do nothing (the default is `--policy demo`, the demo motion). The scene layout (pile, initial machine poses, cameras) is the same as in the demo (only the dump truck positions of `run_fleet.py` differ, see below); only the policy is replaced by `coaria.policies.idle`.

- Travel is 0, and the work equipment joints stay at the initial pose (commanded angular velocity 0). The wheel loader articulation keeps the angle of the first observation.
- With `kinematic` the pose does not change at all. With `dynamic` the joint PD targets stay at the initial pose, so the machine holds its pose with its own control (the arm does not drop; it may sink slightly by the PD steady-state error). The body only settles on the ground and does not travel. Values from one 10 s run per machine with `--no-scenery` (maximum change from the first row of `log.csv`): the work equipment joints are 0.0011 rad or less for all 5 machine types. The horizontal body position moves about 2 cm backward only for `cad_wl`, as it touches down right after appearing, and stops within about 2 s; for the other machine types it is 0.3 mm or less. The dynamic dump truck sinks about 1.3 cm as its suspension compresses.
- The phase is always `idle` and never becomes `done`, so it runs for the full `--seconds`. The default of `--seconds` is 30 s.
- The loader of `run_truck_loading.py` stays at its start position beside the truck; in `run_fleet.py` the two dump trucks are parked at their loading positions from the start and do not depart.
- Cameras (`--cameras`), `--viewer` and `--realtime` can be used as in the demo (`run_fleet.py` has neither `--viewer` nor `--realtime`; the sensors do not depend on the policy, so they are rendered as usual). `report.json` and `log.csv` are also written, and `policy` in `report.json` becomes `idle`. Demo quantities (loaded amount and so on) stay at 0.

```bash
# show a backhoe and look at it (interactive window, real time)
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe --policy idle --viewer --realtime
# check whether the rigid-body backhoe holds its pose (60 s, two cameras)
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe --motion dynamic --policy idle --seconds 60 --cameras side,ego
# wheel loader (digging scene), truck loading scene
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --policy idle --viewer --realtime
PYTHONPATH=src python scripts/run_truck_loading.py --policy idle --cameras truck_side,overview
# multi-machine (all four stay still)
PYTHONPATH=src python scripts/run_fleet.py --policy idle --cameras overview,aerial
```

To give commands from outside, use the ROS 2 bridge (it waits for external commands, [ros2.md](ros2.md)). `--policy idle` is for showing only the scene without ROS 2.

### 4.1 `run_dig.py` (wheel loader digging)

```bash
# no display (fastest)
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --material soil
# video with 4 views, closer-to-real appearance
PYTHONPATH=src python scripts/run_dig.py --cameras side,front,chase,closeup --quality balanced
```

- The results go to `outputs/dig/<machine>_<material>[_<tag>]/` (§9.1). At the end, part of `report.json` is printed (`rtf`, `step_wall_ms`, `overrun_fraction`, `max_load_kg` and others; §9.2).
- With cameras, `dig_grid.mp4` is the tiled video and `dig_<view>.mp4` is the video of each camera. More cameras make it slower (measured values in [rtf_matrix.md](rtf_matrix.md)).
- `--viewer` opens the Genesis window (on WSL2 it needs WSLg). The window is for watching and lowers the RTF. `--realtime` inserts waits so that the simulation does not run faster than the wall clock.

| Option | Default | Description |
|---|---|---|
| `--machine` | `cad_wl` | `cad_wl` (assets/models). Also the local models registered in the local manifest (§2.4) and wheel-loader machine packages on `COARIA_MACHINE_PATH` / `--machine-file` ([extending/tutorial_own_machine.md](extending/tutorial_own_machine.md)) |
| `--machine-file` | none | Registers a machine package (its `coaria_machine.toml` or directory) in front of `COARIA_MACHINE_PATH` (repeatable) |
| `--material` | `soil` | `soil`, `crushed_stone`, `coarse_rock` (§6) |
| `--policy` | `demo` | `demo` (digging demo), `idle` (does nothing; "Idle mode" in §4) |
| `--seconds` | 40 (30 with `--policy idle`) | Simulation time |
| `--cameras` | none | Comma-separated: `side,front,chase,closeup,overview,cab,ego` (`ego` is a forward-facing camera fixed to the machine, §5.1) |
| `--res` | `640x360` | Camera resolution (size of the output images) |
| `--camera-hz` | 20 | Rendering rate |
| `--render` | `deferred` (`sync` with `--viewer`) | `deferred` (deferred readback: render within the `step()` call, the control step, read back at the next camera period), `sync` (render and read within the `step()` call), `async` (separate process, waits for the previous frame), `async-drop` (separate process, skips when busy). §5.3 |
| `--renderer` | `rasterizer` | Rendering method: `rasterizer` (real time, §5.4) / `raytracer` (ray tracer, offline, §5.5) / `nyx` (experimental, [architecture.md §8.5](architecture.md#85-nyx-experimental)) |
| `--quality` | `fast` (rasterizer), `camera` (raytracer), `balanced` (nyx) | Look: `fast` / `balanced` / `camera` (§5.4). The ray tracer offers only `camera`, nyx `balanced` and `camera` |
| `--quality-set` | none | Individual overrides of the render settings (example `supersample=1,sky_haze=0`) |
| `--randomize-camera` | none | Draws the image post-processing parameters from ranges per camera (reproducible with the seed). Changes only the look of the image, not the camera pose or field of view |
| `--no-shadow` | none | Turns off shadow rendering (for any preset) |
| `--no-scenery` | none | Does not show the quarry or other background |
| `--plant` | `cad` | Equipment beside the floor: `cad` (belt conveyor + hopper from assets/models), `field` (the field's equipment) |
| `--field` | `pit` | Background field: `pit` (mine-type quarry with benched walls), `river` (gravel pit in a former riverbed). §6.5 |
| `--viewer` | none | View in an interactive window |
| `--realtime` | none | Waits to match real time |
| `--no-dump` | none | Does not dump (digs only) |
| `--no-wheel-support` | none | Turns off terrain support under the wheels (support plates that follow the T0 height) |
| `--grains` | auto | Size of the rigid grain pool. Auto = 60 for all materials with a `GrainSpec` (0 with `--granular`). `--grains 0` for the height field (T0) only |
| `--grain-cohesion` | 1.0 | Scale of the grain bonds (cohesion and viscous damping) of the material's grains (nonzero only for soil). 0 gives dry grains |
| `--show-parked-grains` | none | Also renders parked grains (for measurement) |
| `--device` | `cpu` | Genesis backend (`gpu`: §2.3) |
| `--substeps` | 2 | Physics substeps per tick |
| `--log-contacts` | none | Records the number of rigid-body contacts (for measurement) |
| `--motion` | `dynamic` | Motion model: `dynamic` (Genesis rigid bodies), `kinematic` (pose set directly from the same command; terrain reaction force is not fed back). Table in §4 |
| `--resistance` | `auto` | Digging resistance model: `auto`, `simple`, or `wedge` (soil wedge in front of the tool, uncalibrated soil values). `auto` is `wedge` where its force acts on the machine, else `simple`. In the kinematic motion model the force of `wedge` is only logged. In the dynamic motion model `wedge` is available for `cad_wl`, `cad_backhoe`, `cad_backhoe20` and `cad_dozer`, and acts on the machine. With `wedge`, `log.csv` has the parts of the force (§9.6) |
| `--relaxation` | `isotropic` | How slopes steeper than the angle of repose collapse: `isotropic` or `axis`. With `isotropic` the angle is the same in every direction; with `axis` a slope diagonal to the grid can stay steeper ([algorithms.md](algorithms.md) §1.8). It also holds for the loads of truck beds |
| `--pile-soil`, `--swell`, `--firm-cohesion`, `--firm-angle` | `loose`, values of the material | `--pile-soil firm`: the piles are firm soil, which has not been dug yet. The other three set its values (§6.6) |
| `--ground-grip` | `fixed` | `soil`: friction of wheels and tracks from the soil under them, less on loose soil (§6.8) |
| `--actuators` | None | Response of the machines to their commands: `none`, `DEADTIME,TAU` (s) or a `.toml` file (§4.6) |
| `--cell` | scene default | Grid of the T0 height field (m). Default 0.1 m. A coarser grid means fewer cells to dig, collapse and draw, so it runs faster, and the terrain appearance and dig marks become coarser ("T0 grid size" in GALLERY.md). Tried: 0.1, 0.2 and 0.3 m |
| `--no-plots` | none | Does not create plots |
| `--out`, `--tag` | `outputs/dig`, none | Output goes to `<out>/<machine>_<material>[_<tag>]/` |

Deprecated alias (during 0.4.x): `--model` (= `--machine`; also in `run_truck_loading.py`, `measure_machine_response.py` and `granular_probe_wl.py`).

The particle (experimental) options (`--granular`, `--granular-*`, `--particle-budget`) are in [granular_entities.md](granular_entities.md).

### 4.2 `run_truck_loading.py` (truck loading)

The wheel loader scoops a crushed stone pile and loads it into the dump truck bed from the side (V-shape loading, 2 passes). The default truck is the CAD model `cad_truck`.

```bash
PYTHONPATH=src python scripts/run_truck_loading.py --machine cad_wl \
    --cameras truck_side,bed,chase,overview
# coarse rock (rigid grain pool of 60 by default; --grains 120 for 120, --grains 0 for none)
PYTHONPATH=src python scripts/run_truck_loading.py --material coarse_rock
```

Differences from `run_dig.py`:

| Option | Default | Description |
|---|---|---|
| `--truck` | `cad_truck` | `cad_truck` (assets/models). Also dump-truck machine packages on `COARIA_MACHINE_PATH` / `--machine-file` |
| `--material` | `crushed_stone` | |
| `--passes` | 2 | Number of passes into the bed |
| `--policy` | `demo` | `demo` (loading demo), `idle` (does nothing at the start position) |
| `--seconds` | 160 (30 with `--policy idle`) | Upper limit |
| `--cameras` | none | Fixed `truck_side`, `bed`, `overview`, and `side,front,chase,closeup,cab,ego` |
| `--motion` | `dynamic` | Same as `run_dig.py`. With `kinematic`, the dead-reckoning yaw-rate correction `yaw_rate_scale` is set to 1.0 (no slip, same as fleet) |
| `--resistance` | `auto` | Same as `run_dig.py`. This script logs no digging force |
| `--relaxation` | `isotropic` | How slopes steeper than the angle of repose collapse: `isotropic` or `axis`. With `isotropic` the angle is the same in every direction; with `axis` a slope diagonal to the grid can stay steeper ([algorithms.md](algorithms.md) §1.8). It also holds for the loads of truck beds |
| `--pile-soil`, `--swell`, `--firm-cohesion`, `--firm-angle` | `loose`, values of the material | `--pile-soil firm`: the piles are firm soil, which has not been dug yet. The other three set its values (§6.6) |
| `--ground-grip` | `fixed` | `soil`: friction of wheels and tracks from the soil under them, less on loose soil (§6.8) |
| `--actuators` | None | Response of the machines to their commands: `none`, `DEADTIME,TAU` (s) or a `.toml` file (§4.6) |
| `--cell` | scene default | Grid of the T0 height field (m). Default 0.1 m. A coarser grid means fewer cells to dig, collapse and draw, so it runs faster, and the terrain appearance and dig marks become coarser ("T0 grid size" in GALLERY.md). Tried: 0.1, 0.2 and 0.3 m |
| `--no-truck-walls` | none | Does not place the 4 bed walls as collision shapes (`truck_wall_colliders` in §9.2, [contacts.md](contacts.md)) |
| `--out` | `outputs/truck` | |

`--no-dump`, `--no-wheel-support`, `--device`, `--substeps`, `--log-contacts`, `--show-parked-grains`, `--no-plots` and the particle (experimental) options are not available. The render settings (`--renderer`, `--quality` and others) and the rendering options (`--render`, `--camera-hz`) are the same.

Work flow (the code of each phase and the conditions for moving on are in [demo_motion.md](demo_motion.md)):

```text
approach (drive forward to the pile) → crowd → curl (scoop up) → reverse_turn (articulate while reversing)
   → to_truck (drive forward to the truck, raise the boom) → dump (discharge into the bed) → back_off (reverse)
   → return_turn → prepare_dig → ... 2 times → park → done
```

| Heading to the truck | Dumping into the bed |
|---|---|
| ![](images/truck_to_truck_cad_wl.jpg) | ![](images/truck_dump_cad_wl.jpg) |

- The output goes to `outputs/truck/<machine>_<material>[_<tag>]/`. It contains `load_grid.mp4`, `load_<view>.mp4`, `frame_<phase>.png`, `plot_truck.png`, `config.toml`, `report.json`, `log.csv` and `truck_bed_final.npy` (height of the payload in the bed).
- Main fields of `report.json` for the truck (other fields in §9.2):
  - `truck_load_m3` / `truck_load_kg`: loaded amount in the bed.
  - `truck_load_fraction_of_nominal`: fraction of the nominal payload.
  - `side_spill_m3`: amount spilled beside the truck.
  - `min_bucket_clearance_over_bed_m`: smallest gap between the bucket bottom and the bed rim while the bucket is over the bed.
  - `dumps`: dead-reckoning error and cutting edge position (truck frame) for each pass.
- The truck does not move (fixed collision shapes). The wheel loader estimates its own position by dead reckoning from the vehicle speed and the articulation angle (ground truth is not used); the truck position is treated as known. The loaded amount is not calibrated.

### 4.3 `run_site.py` (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck)

```bash
# backhoe: digs the crushed stone pile 3 times and dumps to the side
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe --cameras side,chase,closeup,front
# bulldozer: pushes the crushed stone windrow in 2 passes
PYTHONPATH=src python scripts/run_site.py --machine cad_dozer --cameras side,chase,closeup,front
# dump truck: loading under the conveyor → hauling → dumping
PYTHONPATH=src python scripts/run_site.py --machine cad_truck --cameras side,front,chase,overview
```

The output goes to `outputs/site/<machine>[_<tag>]/`. It contains `site_grid.mp4`, `site_<view>.mp4`, `frame_<phase>.png`, `plot_site.png`, `config.toml`, `report.json` and `log.csv`.

| Option | Default | Description |
|---|---|---|
| `--machine` | `cad_backhoe` | `cad_backhoe` (excavator), `cad_backhoe20` (20 t class excavator), `cad_dozer` (bulldozer), `cad_truck` (dump truck). CAD models from assets/models. Also the name of a machine package on `COARIA_MACHINE_PATH` / `--machine-file` |
| `--material` | `crushed_stone` | `soil`, `crushed_stone`, `coarse_rock` (§6). `coarse_rock` cannot be combined with `--granular mpm` |
| `--cycles` | 3 | Number of excavator dig cycles, or of layers that the bulldozer cuts (§6.7, at most 2) |
| `--policy` | `demo` | `demo` (work demo), `idle` (does nothing; "Idle mode" in §4) |
| `--seconds` | 180 (90 with `--motion kinematic`, 30 with `--policy idle`) | |
| `--cameras` | none | `side,front,chase,closeup,overview,cab,orbit,ego` |
| `--motion` | `dynamic` | Motion model: `dynamic`, `kinematic` (below the table in §4). Can be combined with `--granular mpm` and `--granular-config` (below the table in §4) |
| `--resistance` | `auto` | Digging resistance model: `auto`, `simple`, or `wedge` (soil wedge in front of the tool, uncalibrated soil values). `auto` is `wedge` where its force acts on the machine, else `simple`. In the kinematic motion model the force of `wedge` is only logged. In the dynamic motion model `wedge` is available for `cad_wl`, `cad_backhoe`, `cad_backhoe20` and `cad_dozer`, and acts on the machine. `wedge` with `cad_dozer` in the dynamic motion model is slow on the GPU. Use `--device cpu` (the default). With `wedge`, `log.csv` has the parts of the force (§9.6) |
| `--relaxation` | `isotropic` | How slopes steeper than the angle of repose collapse: `isotropic` or `axis`. With `isotropic` the angle is the same in every direction; with `axis` a slope diagonal to the grid can stay steeper ([algorithms.md](algorithms.md) §1.8). It also holds for the loads of truck beds, except while a bed is tipped |
| `--pile-soil`, `--swell`, `--firm-cohesion`, `--firm-angle` | `loose`, values of the material | `--pile-soil firm`: the piles are firm soil, which has not been dug yet. The other three set its values (§6.6) |
| `--ground-grip` | `fixed` | `soil`: friction of wheels and tracks from the soil under them, less on loose soil (§6.8) |
| `--dig-area`, `--ground-soil` | none, `firm` | `--dig-area X Y LENGTH WIDTH DEPTH`: part of the flat ground (m) that the excavator can dig; it digs a trench there instead of a pile. `--ground-soil`: `firm` or `loose` (§6.7) |
| `--pit-entry`, `--dig-ramp` | none | The machine goes down into the `--dig-area`; with `--dig-ramp RATIO` it starts as a pit with ramps (§6.7) |
| `--track-support` | `surface` | With `--pit-entry`: `firm` lets tracks press through loose soil down to the firm soil (§6.7) |
| `--actuators` | None | Response of the machines to their commands: `none`, `DEADTIME,TAU` (s) or a `.toml` file (§4.6) |
| `--grains`, `--grain-cohesion` | auto, 1.0 | Rigid grain pool. Auto = 60 when the material has a grain setting and `--granular` is `t0`, otherwise 0. `--grains 0` for the height field (T0) only |
| `--cell` | scene default | Grid of the T0 height field (m). Default 0.1 m. A coarser grid means fewer cells to dig, collapse and draw, so it runs faster, and the terrain appearance and dig marks become coarser ("T0 grid size" in GALLERY.md). Tried: 0.1, 0.2 and 0.3 m |
| `--device` | `cpu` | Genesis backend. The particles (`--granular mpm`) need `gpu` |
| `--render` | `deferred` (`sync` with `--viewer`) | `sync`, `deferred` (§5.3) |
| `--res`, `--camera-hz`, `--realtime`, `--viewer`, `--no-scenery`, `--field`, `--no-shadow`, `--machine-file`, `--out`, `--tag` | | Same as `run_dig.py` |

The render settings (`--renderer`, `--quality`, `--quality-set`, `--randomize-camera`) can also be used. The particle (experimental) options (`--granular`, `--granular-*`, `--particle-budget`) are in [granular_entities.md](granular_entities.md) §2.2 (MPM scenes exist only for `cad_backhoe`, `cad_dozer` and `cad_truck`, not for `cad_backhoe20`).

Work flow of each machine (the code of each phase and the conditions for moving on are in [demo_motion.md](demo_motion.md)):

```text
backhoe:    to_dig → penetrate → dig (pull in) → curl → swing_dump → dump → ... 3 times → home → done
bulldozer:  lower (blade) → push → raise → reverse → ... 2 times → done
dump truck: approach (to the conveyor) → load (conveyor on, slow forward) → settle → haul → tip → lower → drive_off → done
```

The crushed stone in front of the dozer blade is pushed forward as terrain (height field). It forms a berm at the angle of repose, and when the berm grows it spills to the left and right from both ends of the blade and forms windrows.

### 4.4 `run_fleet.py` (multi-machine demo)

```bash
# no display
PYTHONPATH=src python scripts/run_fleet.py
# 4 views
PYTHONPATH=src python scripts/run_fleet.py --cameras overview,excavator,loader,follow_b
```

| Option | Default | Description |
|---|---|---|
| `--models` | `cad` | Only `cad` (excavator, wheel loader, two dump trucks and belt conveyor from assets/models) |
| `--cameras` | none | Fixed `overview,excavator,loader,aerial,top`; dump truck following `follow_a,follow_b`; forward-facing cameras fixed to the machines `ego_excavator,ego_loader,ego_truck_a,ego_truck_b` (§5.1) |
| `--policy` | `demo` | `demo` (loading demo), `idle` (all four do nothing; the dump trucks are parked at their loading positions from the start) |
| `--seconds` | 150 (30 with `--policy idle`) | Upper limit. Ends when both dump trucks have left (with `idle` it runs to the end) |
| `--cycles` | 6 | Number of passes the excavator puts into dump truck A |
| `--passes` | 2 | Number of passes the wheel loader puts into dump truck B |
| `--motion` | `dynamic` | Motion model of the excavator and the wheel loader. Below the table in §4. Can be combined with `--granular-config` |
| `--resistance` | `auto` | Digging resistance model of the excavator and the wheel loader: `auto`, `simple`, or `wedge`. `auto` is `wedge` where its force acts on the machine, else `simple`. In the kinematic motion model the force of `wedge` is only logged; in the dynamic one it acts on both machines. Not together with particles of a tool `region` (`auto` is then `simple`). With `--telemetry`, `telemetry.csv` also has the parts of the force (`exc_R_*`, `wl_R_*`) |
| `--relaxation` | `isotropic` | How slopes steeper than the angle of repose collapse: `isotropic` or `axis`. With `isotropic` the angle is the same in every direction; with `axis` a slope diagonal to the grid can stay steeper ([algorithms.md](algorithms.md) §1.8). It also holds for the loads of truck beds |
| `--pile-soil`, `--swell`, `--firm-cohesion`, `--firm-angle` | `loose`, values of the material | `--pile-soil firm`: the piles are firm soil, which has not been dug yet. The other three set its values (§6.6) |
| `--ground-grip` | `fixed` | `soil`: friction of wheels and tracks from the soil under them, less on loose soil (§6.8) |
| `--actuators` | None | Response of the machines to their commands: `none`, `DEADTIME,TAU` (s) or a `.toml` file (§4.6) |
| `--cell` | scene default | Grid of the T0 height field (m). Default 0.2 m (`FleetConfig.cell`). A coarser grid means fewer cells to dig, collapse and draw, so it runs faster, and the terrain appearance and dig marks become coarser ("T0 grid size" in GALLERY.md). Tried: 0.1, 0.2 and 0.3 m |
| `--material` | `crushed_stone` | Terrain material (§6) |
| `--grains`, `--grain-cohesion` | auto, 1.0 | Same as `run_dig.py` (rigid grain pool) |
| `--device` | `cpu` | Genesis backend. `--granular-config` requires `gpu` |
| `--granular-config`, `--granular-substeps` | none, 5 | Per-machine settings for particles (experimental) ([granular_entities.md](granular_entities.md) §2.2, §2.3) |
| `--telemetry` | none | Writes values per control period to `telemetry.csv` (`coaria.backends.fleet_telemetry`): joint angles, bucket reaction forces (computed by the T0 terrain; not applied to machines with the kinematic motion model), loaded amounts, dump truck states and the time breakdown of one step. `scripts/make_fleet_telemetry_video.py <output directory> --view excavator` overlays them on the video (`telemetry_<view>.mp4`, [demo_motion.md](demo_motion.md) §6.1) |
| `--no-truck-genesis` | none | With `--telemetry`, does not read the dump truck values from Genesis (those columns are NaN) |
| `--stream-video` | none | Writes camera images to video during the run instead of keeping them in memory. `fleet_grid.mp4` is not created |
| `--render` | `deferred` | `sync`, `deferred` (§5.3) |
| `--renderer`, `--quality`, `--quality-set`, `--randomize-camera`, `--res`, `--no-scenery`, `--field`, `--no-shadow`, `--out`, `--tag` | | Same as above |

Coordination rules (dispatch signals):

- The excavator holds the scooped soil in its bucket and waits until dump truck A has stopped.
- The wheel loader stops short of the truck and waits until dump truck B has stopped.
- When the last loading is finished, the dump truck departs.

The dump trucks are rigid bodies.

- Each of the 6 wheels has a vertical spring and damper (`dump_truck.Suspension`).
- The weight of the payload in the bed is applied to the body.
- They collide with the quarry floor and slopes.
- The center of mass of the payload is computed from the shape of the payload in the bed.
- If a truck cannot advance 0.5 m in 3 seconds, for example on a slope, it stops as `blocked`.

The excavator and the wheel loader also move as rigid bodies by default (only `--models cad`; below the table in §4). With `--motion kinematic` they use the kinematic motion model and do not collide.

The output goes to `outputs/fleet/` (with `--tag`, a subfolder). It contains `fleet_grid.mp4`, `fleet_<view>.mp4`, `frame_<time>s.png`, `config.toml`, `report.json` (loaded amount of each dump truck, departure times, volume balance) and `log.csv`.

### 4.5 `run_scene.py` (any machines at any place)

The machines, their start poses and the piles come from a configuration file with `layout = "free"`:

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/free_scene.toml
# two cameras: from behind one machine, and the view of another
PYTHONPATH=src python scripts/simulate.py configs/sim/free_scene.toml --cameras follow_loader_1,ego_digger_1
# interactive window
PYTHONPATH=src python scripts/simulate.py configs/sim/free_scene.toml --viewer --realtime
```

The same model may be used more than once. The name of a machine is its address: commands, feedback, camera names and the report use it.

`--policy sample` (default) moves every joint and drive slowly to and fro. It does no work. `--policy trench` digs a trench and loads a dump truck, `--policy pit` drives through a pit, `--policy strip` cuts flat ground in thin layers with a wheel loader (all §6.7). For another task, send your own commands, for example from Python:

```python
from coaria.backends.genesis_site import Pile
from coaria.backends.machine_scene import MachineEntry, MachineScene, MachineSceneConfig

scene = MachineScene(MachineSceneConfig(
    machines=(MachineEntry("loader_1", "cad_wl", (0.0, 0.0, 0.0)),       # x, y [m], yaw [rad]
              MachineEntry("digger_1", "cad_backhoe", (2.0, 8.0, 0.0))),
    piles=(Pile((8.0, 0.0), radius=2.0, height=1.1),)))
scene.connect()
obs = scene.reset()                              # {name: Observation}
digger = scene.machines["digger_1"]
for k in range(100):
    st = obs["digger_1"].stamp
    digger.send_command(digger.schema.command(   # inputs that are left out are 0
        st, st.ns + 100_000_000, k, boom_joint=-0.2))
    obs = scene.step(5)                          # 5 ticks of 10 ms
print(digger.schema.named(obs["digger_1"].machine.values, outputs=True))
```

- Every machine takes joint-level commands: the speed of each work joint and of each track or wheel. `schema.inputs` lists the names and limits. This also holds for a wheel loader; it does not take the 4 `Action` values here.
- By default the machines move in the dynamic motion model (Genesis rigid bodies): their drive forces are limited and the reaction of the soil acts on them. Two dynamic machines that touch push each other.
- `--motion kinematic`, or `motion` of one machine in the file, selects the kinematic motion model. A scene may hold both. A kinematic machine has no collision body, so it and any other machine pass through each other.
- The report lists the pairs that came closer than 0.15 m under `machine_contacts`; keeping them apart is the task of the policy.
- The soil reaction on a wheel loader keeps only the component that opposes its motion. With `wedge` this is the same in every script. With `simple`, only `run_dig.py` and `run_truck_loading.py` also return the component that pushes it back.
- With `wedge` and a dynamic `cad_dozer`, the whole scene uses the elliptic friction cone of Genesis.
- Cameras and the viewer do not change the motion.
- All machines work on the same terrain.
- A dump truck carries what any tool spills over its bed. The load rides and tips with the bed. When the bed tips, the load slides to the rear and pours over the rear edge. It starts to slide at about the friction angle between the material and steel (22 to 28 degrees; a load that reaches the rear edge or a high heap loses a part earlier). What is heaped above a side board falls beside the truck. A dynamic truck carries the mass of the load. Tools pass through the load. `ground_truth()` and the report give the volume of the bed as the payload of the truck.
- `--grains N`, or `grains` in the file, adds rigid grains that all machines share (§6.3). They come out of what the buckets and blades cut, what the buckets spill and what a tipped bed pours, and go back into the terrain, a bucket or a truck bed when they come to rest. The default is 0: with 60 grains, four working machines ran at RTF 0.95 instead of 1.3 (dynamic, no camera, 10 s, mean of two runs, 2026-12-27).
- The bodies and beds of kinematic machines do not stop the grains, only their buckets and blades do. A machine of kind `custom` gives no grains.
- The run stops at the start with a message if a pile or a machine is not completely on the terrain, or if a machine stands on a pile or overlaps another machine.
- Each machine can have LiDARs and a sensor suite (below).
- Not available here: particles and depth images. For ROS 2 use the scene bridge ([ros2.md](ros2.md) §20).

| Option | Default | Description |
|---|---|---|
| `--policy` | `sample` | `sample`, `trench` (digs a trench and loads the dump truck beside it, §6.7), `pit` (drives through a pit, §6.7), `strip` (cuts flat ground in thin layers with a wheel loader, §6.7), `idle` (every machine stands still) |
| `--motion` | `dynamic` | Motion model of the machines that set no `motion` in the file: `dynamic`, `kinematic` |
| `--seconds` | 20 (30 with `--policy idle`, 200 with `--policy trench`, `pit` or `strip`) | Length of the run. `trench`, `pit` and `strip` end earlier, when they are done |
| `--grains` | 0 | Number of rigid grains that all machines share (§6.3) |
| `--cameras` | None | `overview`, `top` (they stand still), `follow_<name>` (behind a machine), `ego_<name>` (fixed to its body, §5.1) |
| `--lidar-hz` | 10 | Scans per second of the LiDARs, at most 10 |
| `--lidar-pattern` | `generic16` | `generic16`, `generic32` |
| `--lidar-fields` | `xyzi` | `xyzi`; `xyzirt` adds ring and time |
| `--lidar-objects` | `off` | What a LiDAR sees besides the terrain: `off`, `scene` (the other machines, loads of truck beds, grains), `all` (also its own machine) |
| `--resistance`, `--relaxation` | `auto`, `isotropic` | As for `run_site.py` (§4.3). `auto` is `wedge` if every dynamic machine with a tool takes it, else `simple`. `--resistance wedge` holds for every machine with a tool; a model that does not take it stops the run with a message |
| `--pile-soil`, `--swell`, `--firm-cohesion`, `--firm-angle` | `loose`, values of the material | Soil of the piles that set no `soil` in the file, and the values of firm soil (§6.6) |
| `--ground-grip` | `fixed` | `soil`: friction of wheels and tracks from the soil under them, less on loose soil (§6.8) |
| `--dig-area`, `--ground-soil` | None, `firm` | Part of the flat ground that can be dug, and its soil (§6.7) |
| `--pit-entry`, `--dig-ramp` | None | The machines go down into the `--dig-area`; with `--dig-ramp RATIO` it starts as a pit with ramps (§6.7) |
| `--track-support` | `surface` | With `--pit-entry`: `firm` lets tracks press through loose soil down to the firm soil (§6.7) |
| `--actuators` | None | Response to the commands, for every machine (§4.6). Per machine: `actuators` in the file |
| `--viewer`, `--realtime` | None | Interactive window; not faster than the wall clock |
| `--render` | `deferred` (`sync` with `--viewer`) | `sync`, `deferred` (§5.3) |
| `--material`, `--cell`, `--field`, `--no-scenery`, `--res`, `--camera-hz`, `--renderer`, `--quality`, `--quality-set`, `--randomize-camera`, `--machine-file`, `--out`, `--tag` | | As above. `--cell` is 0.2 m; `--camera-hz` must divide 20. `--machine` and `--truck` are refused: the machines come from the file |

RTF of 1 to 4 machines (`cad_wl`, `cad_backhoe`, `cad_dozer`, `cad_backhoe`) whose joints and drives all move, with three piles, 20 s, one run each (dynamic 2026-12-27, kinematic 2026-12-26; camera 640x360, `fast`, `deferred`; computer: [rtf_matrix.md](rtf_matrix.md)):

| Machines | Dynamic, without camera | Dynamic, `overview` | Kinematic, without camera | Kinematic, `overview` |
|---|---|---|---|---|
| 1 | 3.55 | 2.07 | 20.6 | 5.0 |
| 2 | 2.42 | 1.56 | 10.3 | 3.1 |
| 3 | 1.96 | 1.29 | 7.5 | 2.7 |
| 4 | 1.57 | 1.10 | 5.0 | 2.1 |

Output goes to `outputs/scene/` (to a folder below it with `--tag`): `scene_<camera>.mp4`, `frame_last_<camera>.png`, `config.toml`, `report.json` (by machine name: start and end pose, distance, load in the tool, feedback; also the volume balance, `machine_contacts`, and under `sensors` the number of frames of each sensor) and `log.csv`.

**Sensors of a machine.** They are set for each machine in the file:

```toml
[[machines]]
name = "loader_1"
model = "cad_wl"
pose = { x = 0.0, y = 0.0 }
lidars = ["roof", "rear"]
sensor_suite = "cad_wl_basic/0.1"   # GNSS, IMU, encoders

[lidar]                             # for all LiDARs of the scene
hz = 10
objects = "scene"
```

In Python the same settings are `MachineEntry(lidars=..., sensor_suite=...)` and `MachineSceneConfig(lidar_hz=..., lidar_objects=...)`. The values arrive in `obs["loader_1"].sensors` as `SensorFrame`s:

```python
obs = scene.step(5)
for f in obs["loader_1"].sensors:
    print(f.name, f.stamp.ns, f.encoding)    # camera_ego, imu_rear, lidar_roof, ...
```

- Every model has the mount `roof`; `cad_wl` also has `rear`. A machine package lists its own mounts under `[lidars.<name>]`.
- An observation holds what the sensors of this machine gave since the previous observation. The next `step` or `observe` no longer has it.
- `stamp` is the time of the measurement. A sensor with a delay, such as GNSS, comes later than its `stamp`.
- With a sensor suite, `Observation.state` of that machine is empty: the policy gets the sensor values and the feedback, not the exact pose.
- For the camera of a machine add `ego_<name>` to the cameras. The observation holds the latest image; `all_images=True` in the configuration gives every image since the previous observation.

### 4.6 Response to commands (`actuators`)

`actuators` puts a delay between a command and the motion: a dead time, a first-order lag and a limit on how fast the command may change, for each work joint and for the travel. It works for every machine and in both motion models. Without it a command acts in the tick in which it arrives (`none`, the default). `configs/actuators/` has a file with published or assumed values for each shipped machine.

```bash
# every joint and the travel: 0.1 s dead time, then a lag with a time constant of 0.1 s
PYTHONPATH=src .venv/bin/python scripts/run_dig.py --actuators 0.1,0.1
# values per joint, from a file
PYTHONPATH=src .venv/bin/python scripts/run_site.py --machine cad_backhoe \
    --actuators configs/actuators/cad_backhoe.toml
```

```toml
# a file of your own (example values)
model = "per_joint"        # may be omitted
[channels]
default = { deadtime_s = 0.1, tau_s = 0.1 }
swing   = { deadtime_s = 0.2, tau_s = 0.1, rate_limit_per_s = 1.0 }
travel  = { deadtime_s = 0.1, tau_s = 0.3 }
```

The files in `configs/actuators/` (dead time + time constant in s, dynamic and kinematic motion model alike):

| File | Work joints | Travel |
|---|---|---|
| `cad_backhoe.toml` | boom, bucket 0.2 + 0.1; arm 0.35 + 0.1; swing 0.3 + 0.05 | 0.2 + 0.2 |
| `cad_backhoe20.toml` | boom, bucket 0.2; arm 0.35; swing 0.3 (dead time only) | 0.2 + 0.2 |
| `cad_dozer.toml` | lift, tilt 0.1 + 0.1 | 0.2 + 0.3 |
| `cad_truck.toml` | vessel 0.2 + 0.1 | 0.2 + 0.3 |
| `cad_wl.toml` | boom, bucket 0.125 + 0.1; steer 0.2 + 0.1 | 0.2 + 0.3 |

- Each file names the source of every value: a publication or an assumption. None was measured on these machines.
- A file is for one machine. In a scene with several machines, write its `channels` into `actuators` of that machine in the configuration file.
- The motions of the shipped demos are not tuned for these values. With them, the backhoes spill more on the way to the dump point and more soil runs over the rim of the truck.

There are three places for the settings. The first one that is given counts:

1. `--actuators`: `none`, `DEADTIME,TAU` in seconds, or a `.toml` file. It counts for every machine of the scene.
2. `actuators` of a machine in the configuration file (§4), with the same keys: `actuators = { channels = { default = { tau_s = 0.1 } } }`.
3. `[actuators]` of a machine package ([machine_package_format.md](extending/machine_package_format.md) §11).

| Key | Meaning |
|---|---|
| `model` | `per_joint` (every channel on its own), `none`, or a class of your own: `package.module:Class` or `file.py:Class` (path relative to the file) |
| `channels` | Values by the name of a joint, its role (`swing`, `boom`, `arm`, `bucket`, `lift`, `tilt`, `vessel`, `steer`), `travel` or `default`. The first of joint name, role and `default` that is given counts. A name that the machine does not have is an error |
| `deadtime_s` | Dead time (s), rounded to physics ticks |
| `tau_s` | Time constant of the lag (s) |
| `rate_limit_per_s` | Largest change of a velocity or torque command per second (rad/s², N m/s). Position commands and the travel do not take it; use `tau_s` of `travel` for a gradual start |
| `params` | Values for a class of your own |

- **Stopping takes the same time.** A command 0 and an expired command go through the response too. A joint that moves at 0.5 rad/s with 0.1 s dead time and 0.1 s time constant goes on for about 0.1 rad. Joints with position or torque commands hold at once when the command expires.
- `applied_inputs` of the feedback is the accepted command, not the delayed one.
- The lever commands of the wheel loader (`control_mode="machine"`, the default of the ROS bridge for `cad_wl`) have their own drive model with a response. `actuators` together with them is an error; values from a machine package are not used there.
- `report.json` and the recordings for LeRobot hold the response that was used.
- A class of your own derives from `JointResponse` in [`joint_response.py`](../src/coaria/core/joint_response.py). Its `step` gets the commands, positions and velocities of all channels in every physics tick and returns the commands that act, so channels can depend on each other (for example joints that share a pump). Steps and a sample: [extending/actuator_models.md](extending/actuator_models.md).

---

## 5. Cameras and rendering

### 5.1 List of cameras

| Scenario | Fixed | Following a machine |
|---|---|---|
| Wheel loader | `side`, `front`, `overview` | `chase` (behind), `closeup` (bucket), `cab` (operator seat), `ego` (fixed to the machine) |
| Truck loading | `truck_side`, `bed` in addition to the above | Same as above |
| `run_site.py` (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck) | `side`, `front`, `overview`, `orbit` | `chase`, `closeup`, `cab`, `ego` |
| Multi-machine | `overview`, `excavator`, `loader`, `aerial`, `top` | `follow_a`, `follow_b` (behind the dump trucks), `ego_excavator`, `ego_loader`, `ego_truck_a`, `ego_truck_b` |

`ego` (`ego_*` in multi-machine) is a forward-facing camera fixed to the machine frame. It corresponds to what a camera mounted on a real machine would see, and is intended as policy input (VLA and so on). `cab` and `chase` are views that follow the work equipment or the machine; they are not cameras fixed to the machine. The mount position and orientation are provisional values and have not been matched to a real machine. Specifying it for a machine without a mount (local models) gives an error. For details, see "Robot front camera" in [algorithms.md](algorithms.md) and "Camera for policies" in [interface_contract.md](interface_contract.md).

Fixed views can be added in the settings with `camera_fixed={"name": ((x, y, z), (lookx, looky, lookz))}` (§8).

![Camera layout](images/cameras_topview.svg)

*Camera layout seen from above (schematic; the text in the figure is in Japanese).*

| Name | Motion | Suited for |
|---|---|---|
| `side` | Fixed | Overall flow of the work |
| `front` | Fixed | Appearance from diagonally in front (a fixed world view, not the ego camera) |
| `chase` | Follows the machine from behind | How the machine is operated. A good choice if you use only one camera |
| `closeup` | Follows the tool | Bucket or blade and the material |
| `overview` | Fixed (high position) | The whole site |
| `cab` | Operator seat | Operator view |
| `orbit` | Orbiting | Demo footage (`run_site.py` only) |
| `ego` | Fixed to the machine | Policy input (above) |

Each camera adds rendering time. For real time, use no camera or one camera (640x360, `fast`); use 4 cameras for recording (offline). Measured values per number of cameras are in [rtf_matrix.md](rtf_matrix.md).

### 5.2 Resolution and rate

- `--res WxH` is the size of the images passed to the policy and of the videos. `--quality camera` (rasterizer) renders internally at twice the resolution and scales down. The output size does not change.
- `--camera-hz` is the rendering rate. In control periods without rendering, the previous frame goes into the Observation as is. The stamp is the time of rendering.

### 5.3 Synchronous and asynchronous rendering

| `--render` | Behavior | Suitable use |
|---|---|---|
| `deferred` (default) | Renders within the `step()` call (the control step, every camera period) and reads the image back at the next camera period. No frames are dropped | Default (RTF first). `run_dig.py`, `run_truck_loading.py`, `run_site.py`, `run_fleet.py`, `run_scene.py` |
| `sync` | Renders within the `step()` call and reads the image immediately | Viewer (default with `--viewer`), debugging |
| `async` | Renders in a separate process (render worker). Waits for the previous frame at the next camera period, so no frames are dropped | Recording training data (lockstep) |
| `async-drop` | Renders in a separate process. If the worker is busy, that camera period is skipped (newest first) | Running in real time |

- With `deferred` and asynchronous rendering, the image arrives one period late and carries its acquisition time (the time rendering was requested).
- `deferred` means deferred readback (the rendered image is read back one camera period later), not deferred shading.
- The ROS bridge has its own `--render-mode`, default `auto` (`async` is a deprecated alias of `auto`; [ros2.md](ros2.md)).
- Only the scripts default to `deferred`. The API `render_mode` (`GenesisWLConfig`, `SiteConfig`, `FleetConfig`) still defaults to `sync`.
- The image post-processing is also done on the worker side.

#### Running in real time

1. Use no camera, or one camera (640x360).
2. Add `--realtime` (it inserts waits when the simulation is faster than the wall clock). For the wheel loader (`run_dig.py`, `run_truck_loading.py`), also add `--render async-drop` (rendering in a separate process, newest first). `run_site.py` and `run_scene.py` accept only `sync` and `deferred`. `run_fleet.py` has no `--realtime`; look at `rtf` in its `report.json`.
3. Check `overrun_fraction` and `max_behind_wall_s` in `report.json` (§9.2; for `run_scene.py`, `rtf_steps` and `step_ms`).

Measured values per number of cameras and resolution are in [rtf_matrix.md](rtf_matrix.md), and the causes of lag in [realtime_performance.md](realtime_performance.md).

### 5.4 Render settings: renderer and quality

Two options set the rendering. `--renderer` is the rendering method: `rasterizer` (default, Genesis rasterizer, real time), `raytracer` (§5.5, offline) or `nyx` (experimental). `--quality` is the look and trades a closer-to-real appearance (camera-like post-processing) against real-time performance: `fast`, `balanced` or `camera`. Only the ray tracer and nyx compute physically based light transport; the rasterizer is not photorealistic with any quality. Physics, terrain, sensor timing and the contract do not change; only the pixels and the rendering time change.

The ray tracer offers only `camera`: `--renderer raytracer` with `--quality fast` or `balanced` is an error, and without `--quality` it uses `camera`. Configs and the bridge use the same pair (`renderer`, `render_quality`). Deprecated aliases (during contract 0.4.x, with a deprecation message): the single-word presets. `--quality photo` is `--quality camera`, `--quality raytrace` is `--renderer raytracer --quality camera` (the settings are unchanged).

For the terms (rasterizer, ray tracer, OptiX, Nyx, post-processing) explained from the beginning, see [rendering_basics.md](rendering_basics.md).

| Renderer / quality | Light | Terrain color | Internal resolution | Image post-processing | Use |
|---|---|---|---|---|---|
| `rasterizer` / `fast` (default) | Genesis default directional light | No detail | 1x | None | Large-scale training, tests, real time |
| `rasterizer` / `balanced` | Sun (elevation 42°, warm) + bluish ambient light | Detail | 1x | Exposure, white balance, vignetting, slight blur, noise | Training data that needs a closer-to-real appearance |
| `rasterizer` / `camera` (deprecated alias `photo`) | Same as above | Detail | 2x (anti-aliasing) | In addition to the above: sky and haze from depth, lens distortion, chromatic aberration, JPEG | Appearance first, evaluation data |
| `raytracer` / `camera` (deprecated alias `raytrace`) | Sun and sky as light sources (ray tracer) | Detail | 1x, `spp` samples per pixel | Same as `rasterizer` / `camera` without the depth-based sky and haze | Offline images (far slower than real time, §5.5) |
| `nyx` / `balanced`, `camera` (experimental) | Sun and sky as light sources (Nyx) | Detail | 1x, 16 or 64 samples per pixel | Same as the rasterizer with that quality, without the depth-based sky and haze | Realistic images near real time; needs a separate venv ([architecture.md §8.5](architecture.md#85-nyx-experimental)) |

"Terrain detail" is the following (display only; physics and the ledger are not changed).

- Uneven shading.
- Slope color.
- Darker hollows.
- Dug and filled places are given a dark, wet color.

The RTF per render setting, number of cameras, resolution and rendering mode is in [rtf_matrix.md](rtf_matrix.md) §4.1 (its tables use the cell names `photo` and `raytrace` for the two `camera` settings). The budget at 20 Hz is 50 ms ([realtime_performance.md](realtime_performance.md) §2); the higher the quality, the fewer the combinations that fit.

![Comparison of the rasterizer qualities](images/render_quality_presets.jpg)

*cad_wl digging soil (`scripts/run_dig.py`, `--motion dynamic`, physics on the CPU, rigid grain pool on), `side` and `chase` cameras, from top to bottom `rasterizer / fast`, `rasterizer / balanced`, `rasterizer / camera`. Made with: `scripts/docs_figures/render_compare.py quality`.*

#### Individual overrides (`--quality-set`)

Comma-separated `key=value` pairs change part of the selected render settings.

| Key | Value | Meaning |
|---|---|---|
| `shadow` | `0` / `1` | Shadows |
| `terrain_detail` | `0` / `1` | Detailed terrain color |
| `supersample` | integer (1, 2, …) | Scale of the internal resolution |
| `sky_haze` | `0` / `1` | Draws sky and haze from depth (adds depth rendering) |
| `haze_distance` | m | Distance at which 63% of the color becomes haze (default 450) |
| `randomize` | `0` / `1` | Same as `--randomize-camera` |
| `camera_model` | `none` / `mild` / `full` | Range of the image post-processing (none / equivalent to balanced / equivalent to camera) |
| `sun` | `none` / `default` | Sunlight (`none` is the Genesis default light) |

Examples:

```bash
# camera appearance, but without 2x rendering (faster)
--quality camera --quality-set supersample=1
# balanced light and terrain, without the image post-processing
--quality balanced --quality-set camera_model=none
# add only the sun to fast
--quality fast --quality-set sun=default,terrain_detail=1
```

#### Image post-processing and randomization

The camera image post-processing (`CameraModel`, `camera_model`) models the imaging and image signal processing of a camera after rendering. It is not a projection model (the intrinsics come from the camera's field of view and resolution). Sky and haze belong to the scene, and JPEG to encoding; they are in the same chain for convenience. The processing order is as follows.

1. Sky and haze (uses depth)
2. Downscaling
3. Lens distortion and chromatic aberration
4. Blur
5. Exposure, white balance, vignetting
6. Noise
7. Contrast and saturation
8. Conversion to 8 bits
9. JPEG

- With `--randomize-camera`, each parameter is drawn from a range per camera (appearance only; the camera pose and field of view do not change). The ranges are `CameraModelRanges.mild()` / `.full()`.
- With the same seed (the `seed` setting), the values are the same. The values are recorded in `camera_model` in `report.json` (`run_dig.py`).
- Depth is used only to draw sky and haze in the image; it is not put into the Observation.
- All values are assumed values and have not been matched to real cameras.

From Python, `coaria.rendering` can be used directly.

```python
from coaria.rendering import render_quality
from coaria.rendering.camera_model import make_camera_models
q = render_quality("balanced", randomize=True)     # renderer="rasterizer" by default
models = make_camera_models(q, ["front"], seed=0)
img = models["front"].process(rgb_uint8)            # (H, W, 3) uint8
# the ray tracer: render_quality("camera", renderer="raytracer")
```

### 5.5 Ray tracer (`--renderer raytracer`)

Renders with the Genesis RayTracer (path tracing with LuisaRender, CUDA + OptiX). It gives soft shadows and indirect light. It is **for offline rendering** and slower than real time.

![Ray tracer comparison](images/raytrace_compare.jpg)

*cad_wl digging soil (`scripts/run_dig.py`, `--motion dynamic`, physics on the CPU, rigid grain pool on), `side` camera: `rasterizer / camera`, `raytracer / camera` with spp 16 / 64 / 256, and `raytracer / camera` spp 64 without denoising. Made with: `scripts/docs_figures/render_compare.py raytrace`.*

```bash
export COARIA_OPTIX_DIR=$THIRD_PARTY/nvidia-linux-<version>/optix   # for WSL2 ("Installation" below)
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --cameras side --seconds 10 --renderer raytracer
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --cameras side --renderer raytracer --quality-set spp=256
```

- The sun is a distant spherical light source, and the sky is an emissive environment sphere. The light intensities are provisional values.
- It uses `spp` (samples per pixel, default 64) and OptiX denoising (`denoise`, enabled by default).
- The quality is `camera` (the only one the ray tracer offers; `--quality fast` / `balanced` are refused). The image post-processing is the same as for the rasterizer's `camera`. However, the sky and haze made from depth are not used. The depth output of the ray tracer is not verified.
- Display meshes such as terrain, payload and background are copied to deformable meshes on the ray tracer side and rendered (`coaria.backends.raytrace_mirror`).
  - Face colors are represented by a palette image of colors rounded to 64 levels per channel.
  - An update replaces only the vertices and uvs; the scene is not rebuilt.
- Settings can be changed like `--quality-set spp=256,denoise=0,sky_intensity=1.2`.

**Time**: the RTF of the ray tracer (cell name `raytrace`) is in [rtf_matrix.md](rtf_matrix.md) §4.1 (c). It is far below real time.

- Compiling the OptiX shaders takes about 3.5 minutes the first time only. From the second time on, the cache is used and it takes about 2 to 3 seconds.

#### Installation (once only, about 1 hour)

LuisaRender cannot be installed with pip; it is built from source. Genesis has deprecated LuisaRender in favour of Nyx ([rendering_basics.md](rendering_basics.md) §6).

```bash
# 0. location (example). Keep it outside the repository
COARIA_REPO=$PWD                 # run from the repository root
THIRD_PARTY=~/third_party        # example. Any location is fine

# 1. get the same commit as the Genesis 1.5.0 submodule, outside the repository (about 1.8 GB)
mkdir -p $THIRD_PARTY && cd $THIRD_PARTY
git clone https://github.com/Alif-01/LuisaRender.git
cd LuisaRender
git checkout ac034080af1f537f4243bfa4914dd27adbca3589
git submodule update --init --recursive

# 2. install the bundled pybind11 locally (the system's old pybind11 does not support Python 3.12)
cmake -S src/compute/src/ext/pybind11 -B ../pybind11-build -D PYBIND11_TEST=OFF \
    -D CMAKE_INSTALL_PREFIX=$THIRD_PARTY/pybind11-2.11
cmake --install ../pybind11-build

# 3. build (CUDA 12.3, Python 3.12 of the venv)
export PATH=/usr/local/cuda-12.3/bin:$PATH CUDACXX=/usr/local/cuda-12.3/bin/nvcc
PY=$COARIA_REPO/.venv/bin/python
cmake -S . -B build -D CMAKE_BUILD_TYPE=Release -D PYTHON_VERSIONS=3.12 \
    -D Python_EXECUTABLE=$PY -D PYTHON_EXECUTABLE=$PY -D PYBIND11_FINDPYTHON=ON \
    -D LUISA_COMPUTE_DOWNLOAD_NVCOMP=ON -D LUISA_COMPUTE_ENABLE_GUI=OFF \
    -D LUISA_RENDER_BUILD_TESTS=OFF -D CMAKE_POLICY_VERSION_MINIMUM=3.5 \
    -D pybind11_DIR=$THIRD_PARTY/pybind11-2.11/share/cmake/pybind11
cmake --build build -j 8

# 4. create a link where Genesis looks for it (genesis/ext/LuisaRender)
ln -s $THIRD_PARTY/LuisaRender $COARIA_REPO/.venv/lib/python3.12/site-packages/genesis/ext/LuisaRender
```

#### OptiX (WSL2 only)

The NVIDIA driver for WSL2 does not include OptiX for Linux (the actual `libnvoptix.so.1`). Therefore, only the required files are extracted from an NVIDIA Linux driver of the same series and kept locally. Nothing is installed, and sudo is not used.

```bash
nvidia-smi | head -3          # "NVIDIA-SMI <version>": version of the user-mode driver
# pick a publicly released Linux version of the same series (if that exact version is not public, a nearby one of the series)
V=<version>; D=$THIRD_PARTY/nvidia-linux-$V   # THIRD_PARTY is the same as in "Installation" above
mkdir -p $D/dl && cd $D
curl -fL -o dl/NVIDIA-Linux-x86_64-$V.run https://download.nvidia.com/XFree86/Linux-x86_64/$V/NVIDIA-Linux-x86_64-$V.run
curl -fsL https://download.nvidia.com/XFree86/Linux-x86_64/$V/NVIDIA-Linux-x86_64-$V.run.sha256sum; sha256sum dl/*.run  # check that they match
sh dl/NVIDIA-Linux-x86_64-$V.run -x --target extracted     # extract only (do not install)
mkdir -p optix && cp extracted/{libnvoptix.so.$V,libnvidia-rtcore.so.$V,libnvidia-gpucomp.so.$V,nvoptix.bin} optix/
ln -s libnvoptix.so.$V optix/libnvoptix.so.1
rm -rf dl extracted                  # only the 4 files in optix/ are used (about 300 MB)
export COARIA_OPTIX_DIR=$D/optix      # put this in ~/.bashrc or similar
```

- When `COARIA_OPTIX_DIR` is set, COARIA loads these files before rendering (`render_setup.preload_optix`). `LD_LIBRARY_PATH` is not needed.
- Without `libnvidia-gpucomp`, OptiX compilation fails with `OPTIX_ERROR_UNKNOWN`.
- After updating the Windows driver, replace the files with the Linux version of the same series. This combination is not a configuration supported by NVIDIA. If rendering looks wrong, suspect this first.
- NVIDIA driver license: use the files only on your own NVIDIA GPU and without modifying them. Do not put them in the repository and do not redistribute them.
- On native Linux, the driver includes `libnvoptix.so.1`, so this is expected to be unnecessary (not verified).

- Requirements:
  - CUDA toolkit 12.x.
  - gcc ≥ 11, CMake ≥ 3.26.
  - Development headers for Vulkan / X11 / UUID / zlib.
- Pass `-D PYTHON_EXECUTABLE=...` and `PYBIND11_FINDPYTHON=ON`. Without them, the system pybind11 finds the system Python 3.10 and the build targets a different version.
- `CMAKE_POLICY_VERSION_MINIMUM=3.5` is for CMake 4, because some submodules have an old `cmake_minimum_required`.
- Check:

  ```bash
  PYTHONPATH=src python -c "from coaria.backends.render_setup import raytracer_available as f; print(f())"
  ```

  It returns `True` only when LuisaRenderPy can be imported and OptiX can be loaded. On WSL2, `COARIA_OPTIX_DIR` is required ("OptiX" above).
- Even when physics runs on the CPU, LuisaRender is started on CUDA (`render_setup._luisa_on_cuda`). Genesis 1.5.0 passes the physics backend name (`cpu`) to LuisaRender as is, but this build has no `cpu` backend.
- License: LuisaRender and LuisaCompute are BSD-3-Clause (the bundled LICENSE). They are not included in the repository; build and use them locally.

### 5.6 Converting a video to GIF

```bash
python scripts/make_gif.py outputs/fleet/fleet_overview.mp4 out.gif \
    --start 0 --end 90 --fps 2 --speed 6 --width 640
```

`--speed` is the playback speed factor, and `--colors` is the number of palette colors (default 128).

---

## 6. Terrain and materials

### 6.1 T0 terrain

- A height field (0.1 m grid by default) and a volume ledger (`coaria.terrain.heightfield`).
- Soil volume is conserved through digging, spillage and loading into the bed (relative error around 1e-15).
- Tool handling:
  - Terrain that intersects the bucket or blade is cut and put into the tool.
  - Overflow is piled in front.
  - Slopes collapse to the angle of repose.
- Only the changed tiles of the display mesh are rebuilt (the scene is not rebuilt every frame).

### 6.2 Materials

| Name | Bulk density (kg/m³) | Angle of repose | Display |
|---|---|---|---|
| `soil` | 1600 | 34° | Height field + rigid soil clods (diameter 6 to 12 cm, with cohesion and viscous damping) |
| `crushed_stone` | 1700 | 40° | Height field + rigid grains (diameter 6 to 10 cm) |
| `coarse_rock` | 1750 | 42° | Height field + rigid rocks (diameter 0.1 to 0.2 m) + display-only stones |

The values are assumed values and are not calibrated.

### 6.3 Rigid grain pool

With the wheel loader (`run_dig.py`, `run_truck_loading.py`), part of the cut and spilled amount is emitted as rigid grains for every material (default).

- Grains are taken from a reused pool of at most `--grains` grains (default 60). `--grains 0` emits none (height field only).
- Grains that have come to rest are returned to the height field (to the bed payload if inside the truck bed) and to the pool.
- Soil clods keep small lumps together through cohesion and viscous damping forces (values chosen by appearance; `--grain-cohesion 0` turns them off).
- Parked grains are not rendered (`--show-parked-grains` renders them).
- `run_site.py` and `run_fleet.py` also use the pool by default (`--grains`, default 60 as above; in `run_fleet.py` the two tools share one pool). When you use `SiteSimulator` directly, `SiteConfig.grain_pool` defaults to 0 (no pool).
- `run_scene.py` uses no grains by default. With `--grains N` all machines share one pool (§4.5). Its report has the counts under `grains`.
- Deprecated aliases (during 0.4.x, with a deprecation warning): `--rocks` / `--show-parked-rocks` and the `rock_*` config fields. The report keys are `grain_pool_size` / `grain_stats`.

### 6.4 Choosing how soil is simulated

The ground is always T0 (§6.1: height field and volume ledger). Two optional layers can be put on top of it: the rigid grain pool (§6.3) and local MPM particles (experimental, GPU only; [granular_entities.md](granular_entities.md)). MPM over the whole pile is not provided. The pool and MPM are not used together: with particles the pool is set to 0 automatically, and an explicit `--grains N` is an error at startup (in `run_fleet.py` whatever the material). `coarse_rock` cannot be combined with MPM.

| Method (options) | What is simulated | Particle / grain size | GPU | Cost | Look | Machines | When to choose |
|---|---|---|---|---|---|---|---|
| T0 only (`--grains 0`) | Height field and ledger only. The tool cuts the terrain, overflow is piled in front, slopes collapse to the angle of repose (§6.1) | No grains. Height-field cell 0.1 m (default) | No | The lowest. The `run_site.py` machines with no camera build no Genesis scene ([rtf_matrix.md](rtf_matrix.md) §4.6) | Terrain surface only, no loose grains | All: `cad_wl` (digging, truck loading), `cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck`, `fleet_cad` | The fastest runs; the baseline of the comparisons |
| Rigid grain pool (default; `--grains N`, auto 60) | T0, plus part of the cut and spilled amount emitted as rigid grains. Grains at rest return to T0 (§6.3) | Per material (§6.2): `soil` 6 to 12 cm, `crushed_stone` 6 to 10 cm, `coarse_rock` 0.1 to 0.2 m | No | Fixed overhead of the parked grains, large in scenes with the kinematic motion model ([rtf_matrix.md](rtf_matrix.md) §4.3). With the defaults, RTF ≥ 1 at `fast` with 1 camera in all measured scenes (same, §1 and §3) | Terrain surface plus grains and clods that fall from the tool and roll | All (same as above) | The default: loose material on camera at RTF ≥ 1. The only layer for `coarse_rock` |
| MPM region (`--granular mpm --device gpu`, `--granular-scene`; `run_dig.py` also `--granular-region`; `run_fleet.py`: `--granular-config configs/granular/fleet_region.yaml`) | All soil in a box (patch) becomes MPM particles (`MPM.Sand`, not calibrated) and goes back to T0 afterwards ([granular_entities.md](granular_entities.md) §1 to §3, §6, §9.2) | 0.05 m (`--granular-psize`) | Yes | MPM puts the whole scene on the GPU. Slower than T0; the `run_site.py` machines were below RTF 1 with 1 camera ([rtf_matrix.md](rtf_matrix.md) §4.6) | The whole patch collapses and flows as particles. In `run_fleet.py` a vertical T0 wall remains at the patch edge after release (granular_entities.md §9.2) | `cad_wl` (`run_dig.py`), `cad_backhoe` (`small_pile`), `cad_dozer` (`small_windrow`), `cad_truck` (`dump`: unloading only), `fleet_cad`. Not `cad_backhoe20`, not `run_truck_loading.py` | A small pile or windrow moving as one granular mass; the dump truck's unloading |
| MPM cut (hybrid; `--granular-config configs/granular/hybrid_dig.yaml --device gpu`, or `--granular mpm --granular-scheme cut`; `cad_dozer`: `dozer_cut.yaml`; `run_fleet.py`: `fleet_loader_cut.yaml`) | The ground stays T0. Only what the tool cuts becomes particles; particles that touch T0 return to it one by one (granular_entities.md §7, §9.1) | 0.05 m | Yes | Fewer particles than region (granular_entities.md §7.1); [rtf_matrix.md](rtf_matrix.md) §4.6 | The ground stays a height field; particles in and spilling from the bucket, or in front of the blade | `cad_wl` (`run_dig.py`), `cad_backhoe`, `cad_dozer`, `fleet_cad` (wheel loader and excavator). Not `cad_truck` (no tool), not `cad_backhoe20` | Particles only where the tool works, with the rest of the pile kept as T0 (the patch box can be larger) |
| MPM coarse (`--granular-config configs/granular/coarse_0.1.yaml --device gpu`; `run_fleet.py`: `fleet_cut_0.1.yaml`; `cad_dozer`: `dozer_cut_0.1.yaml`) | Same as cut, with larger particles (granular_entities.md §8) | 0.1 m (one T0 cell; grid 5 per m, 4096 particles). 0.2 and 0.3 m also exist (`coarse_0.2.yaml`, `coarse_0.3.yaml`), not for `cad_backhoe` | Yes | The fewest particles; as fast as or faster than the other MPM rows in [rtf_matrix.md](rtf_matrix.md) §4.6 | Fewer, larger spheres | `cad_wl`, `cad_backhoe`, `cad_dozer`, `fleet_cad`. The demo cells of `cad_dozer` and `cad_truck` use region at 0.1 m (`--granular-psize 0.1 --granular-grid-density 5`). Not `cad_backhoe20` | The particle look at a lower cost |

What region, cut and coarse mean:

- **region**: all soil in a fixed box becomes particles, at the start (`small_pile`, `small_windrow`), when the tool enters the box (`face`, `run_fleet.py`) or when the bed starts tipping (`cad_truck`), and goes back to T0 when the tool leaves ([granular_entities.md](granular_entities.md) §1 to §3, §6, §9.2). In `run_fleet.py` almost nothing gets into the excavator bucket; use T0 to evaluate its hauled amount (§9.2).
- **cut**: only what the tool cuts becomes particles; the rest stays T0. By default the particles are placed in the bucket (`spawn: bucket`). `spawn: cut` places them where the soil was cut, but they flowed out of the bucket mouth and almost nothing could be hauled (granular_entities.md §7). For `cad_dozer`, a strip in front of the blade becomes particles in place (§9.1).
- **coarse**: cut with 0.1 m particles instead of 0.05 m. The particle limit holds the same volume (about 4.1 m³) (`configs/granular/coarse_0.1.yaml`, granular_entities.md §8).

The soil methods of the demo cells (`[methods.*]` in `configs/demos/manifest.toml`) are these rows: `t0`, `pool`, `mpm_region`, `mpm_cut`, `mpm_coarse`. The truck loading scene has no MPM method (`t0` and `pool` only).

### 6.5 Background field (`--field`)

The background (quarry terrain, work floor, stockpiles, plant) can be chosen from two types (`coaria.backends.scene_assets.field_scenery`). Both are visual only. However, in the multi-machine demo the same height field is also used for collision with the dump trucks (static height field).

| `--field` | Contents |
|---|---|
| `pit` (default) | Mine-type quarry. A work floor with a radius of about 38 m surrounded by benched walls (benches: height 7 m, width 10 m, 6 levels). The walls are gray, the bench tops are ocher with oxidized stripes. Crushing plant |
| `river` | Gravel pit in a former riverbed. A work floor dug down in an elliptical shape (64×50 m) into a flat floodplain (+5 m), with gentle slopes showing layers of sand and gravel. On the +y side a levee, a river (water surface +3 m) and hills on the opposite bank; on the -x side an old excavation pond filled with groundwater. Grassland and trees. The floor is gray rounded riverbed gravel. Stockpiles of sand, fine gravel and cobbles. Washing and screening plant |

- The `river` work floor is large enough to contain the `pit` work floor. Therefore, the paths of the machines and dump trucks are the same in both.
- Example:

  ```bash
  PYTHONPATH=src python scripts/run_fleet.py --field river --cameras overview
  ```

### 6.6 Firm soil (`--pile-soil firm`)

By default every pile is loose soil, as if it had been dug and heaped up. `--pile-soil firm` makes the piles of firm soil, which has not been dug yet:

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/firm_soil.toml
# the same pile of loose soil
PYTHONPATH=src python scripts/simulate.py configs/sim/firm_soil.toml --pile-soil loose
```

| | Loose soil | Firm soil (values of `soil`) | Option |
|---|---|---|---|
| Volume when it is dug | The same | 1.25 times as much | `--swell` |
| Steepest slope | Angle of repose, 34° | 60°; steeper faces break off | `--firm-angle` |
| Cohesion for the digging force | 3 kPa | 6 kPa | `--firm-cohesion` |

- 1.25 is a typical handbook value for earth. The angle and the cohesion are assumed values. None is calibrated.
- Soil that was dug or broke off is loose. It does not become firm again.
- All volumes of the report are loose soil: a firm pile counts 1.25 times its space. Only `firm_soil` in the report is the volume in place.
- The larger cohesion acts only in the digging resistance `wedge`, which is the default where the force acts on the machine. With `simple`, firm soil swells and stands steep, but is not harder to dig.
- Only `soil` has firm soil. The start stops with a message for the other materials, and with particles (§6.4). Rigid grains can be used.
- The flat ground can only be dug where `--dig-area` allows it (§6.7). It is firm soil by default.
- The built-in motions are planned for loose piles. On firm soil `cad_backhoe20` tilts by 6 to 7° (`--material soil --cycles 3`, one run each with and without rigid grains, 2026-12-30). With 10 kPa and more, `cad_backhoe` tilts by up to about 15° as well.
- From Python: `pile_soil="firm"` and `firm_soil={"swell": 1.3}` in the configuration of every simulator, `Pile(..., soil="firm")` for one pile.

### 6.7 Digging into the ground (`--dig-area`)

By default only the soil of the piles can be dug, not the flat ground under them. `--dig-area X Y LENGTH WIDTH DEPTH` makes a rectangle of the ground diggable, and the built-in motion of the excavator digs a trench there instead of a pile:

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/dig_area.toml
# the same without a file
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe --material soil --dig-area 3 0 5 3 2 --cycles 5 --cameras side,front
# the 20 t class excavator reaches further
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe20 --material soil --dig-area 6 0 9 4 3 --cycles 5 --cameras side,front
```

`X`, `Y`: centre of the rectangle, `LENGTH` along x, `WIDTH` along y, `DEPTH`: how deep it can be dug (all m). In `run_site.py` the excavator stands at (0, 0) and looks along +x.

| `--ground-soil` | Walls of the trench | Volume when it is dug |
|---|---|---|
| `firm` (default) | Upright up to about 1.5 m. Higher walls break back to a slope | 1.25 times as much (§6.6) |
| `loose` | Slump to the angle of repose of the material (`soil`: 34°) | The same |

- The 1.5 m is an assumed value and not calibrated.
- `firm` needs `--material soil`. The other materials work with `--ground-soil loose`.
- Only for scenes with excavators and dump trucks, with at least one excavator. With `--pit-entry` (below) `run_scene.py` takes any machine, and `run_site.py` also the bulldozer. Rigid grains and particles cannot be combined with it: automatic grains become 0, and `--grains 60` or `--granular mpm` stops the start with a message.
- Each cycle digs one layer: 0.2 m with `cad_backhoe`, down to 1.0 m; 0.25 m with `cad_backhoe20`, down to 1.5 m. The trench is never deeper than `DEPTH`.
- If the rectangle does not hold this trench, the start stops with a message. With `--policy idle` any rectangle inside the terrain can be used.
- By default machines do not go down into the trench: wheels and tracks stay at the height of the ground. If one of them comes over a pit deeper than 0.1 m, a warning appears and the time is written to `over_pit_s` of the report. The walls are no collision shapes: the tool only feels the digging force.
- `run_site.py`, `run_scene.py` and both ROS bridges ([ros2.md](ros2.md) §12.1 and §20) take the setting. `run_fleet.py` and the scripts of the wheel loader do not.
- In `run_scene.py` the default `cell` is 0.2 m. 0.1 m shows the walls of a trench better.
- From Python: `dig_area=(3, 0, 5, 3, 2)` and `ground_soil="firm"` in `SiteConfig`, `MachineSceneConfig` and `build_scenario(...)`.

**Loading a dump truck from the trench.** In `run_scene.py`, `--policy trench` digs the same trench and drops the soil into a dump truck that is parked beside the excavator:

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/trench_loading.toml
```

- The scene needs exactly one `cad_backhoe20` and one `cad_truck`. Other excavators may stand in it; they do not move.
- The truck stands 5.4 to 6 m to the left or right of the excavator, at most 1 m ahead or behind, and parallel to it. The excavator may stand anywhere and look in any direction, as long as `dig_area` holds the trench in front of it. If something does not fit, the start stops with a message.
- The run ends after 5 cycles. The truck does not drive away.
- The motion uses the places in the file and the joint angles that the excavator reports. It does not read the depth of the trench or the load of the truck.

**Machines that go down into the pit.** With `--pit-entry` the machines drive on what is dug, instead of staying at the height of the ground. `--dig-ramp 4` makes the area a pit of its full depth from the start, with a ramp of 1 m down in 4 m at both ends along x:

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/pit_entry.toml
```

- Works in both motion models: in `run_scene.py` with any machine, in `run_site.py` with the excavators and the bulldozer. The ROS bridges take it too: that of a scene with any machine, that of one machine with an excavator or the bulldozer ([ros2.md](ros2.md) §16.6 and §20.1).
- `--dig-ramp` must be 3 or more, and both ramps must fit the length. `run_site.py` takes it only with `--policy idle`, because its built-in motion has no trench to dig there. The pit is there when the run starts, and `pit_m3` of the report counts it.
- A wall is not an obstacle. A machine that drives against it or over its edge goes over it like over a slope of 24°, an assumed value. A warning appears, and the time is written to `over_wall_s` of the report (instead of `over_pit_s`). A wall beside the machine only tilts it when it comes very near.
- Lift the blade or the bucket before the ramp. With a low bucket the wheel loader digs into the ramp or the wall in front of it and stops there.
- A machine cannot start in the pit: the start stops with a message.
- `--policy pit` of `run_scene.py` is a sample: every machine that starts beside an end of the area and looks along x across it drives through it. It does not steer. The other machines stand still.
- The run is about 8 to 13 % slower near the pit (dynamic motion model, one machine, one camera, RTX 4060 Ti, 2026-12-31).
- From Python: `pit_entry=True` and `dig_ramp=4.0` in `SiteConfig` and `MachineSceneConfig`.

**Cutting the ground with a bulldozer.** With `--pit-entry` and without `--dig-ramp`, the built-in motion of the bulldozer cuts the flat ground of the area in layers of 0.1 m and pushes the soil out at the far end:

```bash
PYTHONPATH=src python scripts/run_site.py --machine cad_dozer --material soil --dig-area 9 0 12 5 1 --pit-entry --track-support firm --cycles 2 --cameras side,front
```

| `--track-support` | What carries tracks |
|---|---|
| `surface` (default) | The surface of the soil, loose or firm. In the dynamic motion model the bulldozer climbs onto the soil that it spills under its own tracks, and can get stuck there |
| `firm` | The firm soil. Tracks press through the loose soil on it, up to 0.3 m deep |

- `firm` is an approximation: the tracks look sunk into the loose soil, and that soil is neither moved nor compacted. The 0.3 m is an assumed value and not calibrated. It needs `--pit-entry` and firm ground, and acts on every machine with tracks, also on loose soil outside the area. Wheels always stand on the surface. With `--ground-grip soil` (§6.8) the grip still counts that loose soil.
- One layer per cycle, at most two. The soil spilled beside and behind the blade stays in the cut, so the second layer is less even than the first.
- When the bulldozer gets stuck, the motion raises the blade by 0.02 m at a time.
- The motion controls the height of the cutting edge from the pose of the machine and the angle of the lift joint. It does not read the soil.
- The area must be at least 3.6 m long for two layers and as wide as the blade around y = 0, and must begin in front of the blade. If it does not fit, the start stops with a message.
- From Python: `track_support="firm"` in `SiteConfig` and `MachineSceneConfig`.

**Cutting the ground with a wheel loader.** In `run_scene.py`, `--policy strip` cuts flat ground in two layers of 0.1 m. For each layer it takes the soil into the bucket, carries it across the area, tips it on the far side and backs up:

```bash
PYTHONPATH=src python scripts/simulate.py configs/sim/loader_cut.toml
```

- It needs `--pit-entry` and does not go with `--dig-ramp`. Works in both motion models.
- Every wheel loader that starts beside an end of the area and looks along x across it (within 1°) cuts, any number of them and from either end. They do not watch out for each other: place them so that their ways do not cross. The other machines stand still.
- One cut is at most 7 m long. Soil that the bucket does not hold stays beside and at the end of the cut.
- The edge goes down only when the whole floor of the bucket is over the area, so about the first 1.4 m of the area is not cut.
- When the wheel loader gets stuck, the motion raises the edge by 0.02 m at a time.
- The motion controls the height of the cutting edge from the pose of the machine (ideal values) and the angles of the arm joints. It does not read the soil.
- For `cad_wl` and two layers the area must be at least 5.4 m long and 2.95 m wide around the way of the machine. The machine starts at least 6.4 m before it, and the terrain must reach 6.5 m past its far end. If something does not fit, the start stops with a message.
- After each layer `cad_wl` backs up to about 8.6 m before the area (reference point of the machine). Keep the space behind it free: this is not checked.

### 6.8 Grip of wheels and tracks (`--ground-grip soil`)

By default a machine has the same grip on every soil. With `--ground-grip soil` the friction of each wheel and each track roller comes from the soil under it. A machine then pushes less hard before its wheels slip, above all on loose soil:

```bash
PYTHONPATH=src python scripts/run_dig.py --material soil --ground-grip soil
PYTHONPATH=src python scripts/run_site.py --machine cad_dozer --material soil --ground-grip soil
```

| Friction (largest pull / weight on the wheel) | Tires, firm ground | Tires, loose soil | Tracks, firm ground | Tracks, loose soil |
|---|---|---|---|---|
| `fixed`, every material | 1.0 | 1.0 | 1.0 | 0.8 (`cad_dozer` 1.0) |
| `soil` | 0.6 | 0.45 | 0.9 | 0.6 |
| `crushed_stone` | 0.6 | 0.35 | 0.9 | 0.35 |

- The values are typical ones from a published table ([references.md](references.md) [18]). The values of `soil` when loose are assumed, between two rows of that table. None is calibrated.
- Loose soil is soil that was dug, spilled or heaped up, more than 3 cm of it. The flat ground and soil that has not been dug yet (§6.6, §6.7) are firm; ground of `--ground-soil loose` is loose. Under a wheel that is partly on loose soil the friction is in between.
- Only the friction changes. Rigid grains keep their own (0.8 for `soil`, 0.9 for `crushed_stone`), also under a wheel. Wheels do not sink in, loose soil does not slow them down, and driving over it does not make it firm.
- It needs a machine in the dynamic motion model and the material `soil` or `crushed_stone`. Otherwise the start stops with a message. In `run_fleet.py` the dump trucks are always simulated, so `--motion kinematic` works too. Machines in the kinematic motion model in the same scene do not change.
- The built-in motions drive almost only on firm ground, so there the difference comes mostly from the firm values. Measured with `--material soil` on 2026-12-31: `cad_wl` picks up about 6% less from a loose pile and about 14% less from a firm one (`--pile-soil firm`; means of 4 runs each, which differ by up to about 7% from their mean). `cad_dozer` needs 75.5 s instead of 68.8 s (one run each).
- From Python: `ground_grip="soil"` in the configuration of every simulator. `grip_report()` of the simulator gives the record of the report. To change the setting, make a new simulator.
- Your own material needs its own values: `grip` in [extending/materials.md](extending/materials.md).

---

## 7. Machine models

> The shipped machine models (the CAD models in `assets/models`, §7.1 to §7.4) are fictional machines made for simulation demos. They do not represent real products. Parameters such as dimensions, mass, inertia and joint ranges are approximate or assumed values ("Machine models" in the [README](../README.md#machine-models)).

### 7.1 Wheel loaders (`coaria.robots.wheel_loader`)

| Name | Size | Tire radius | Source |
|---|---|---|---|
| `cad_wl` | About 20 t | 0.8 m | CAD model in `assets/models` (§7.4) |

Local models (§2.4) are added to the same registry.

- The joints are articulation, boom, bucket and 4 wheels (names are shared across machine types).
- The actuator limits (speed 3 m/s, boom 0.35 rad/s, bucket 0.8 rad/s, articulation 0.5 rad/s, tractive force 200 kN) are assumed values. They can be changed in `GenesisWLConfig`.

### 7.2 Dump truck (`coaria.robots.dump_truck`)

The dimensions of `cad_truck` (§7.4, 10 t class, 3 axles).

- `DumpTruckSpec`: inner bed dimensions, floor height (1.15 m), side gate height, wheel radius (0.525 m), axle positions, track width.
- `truck_urdf(spec, suspension=Suspension())`: URDF of the dynamic model. `suspension=None` returns to rigid wheels.
- `Suspension` (all assumed values):

  | Key | Default | Meaning |
  |---|---|---|
  | `sag_full` | 0.10 m | Sag at the nominal load (10 t) (determines the spring constant) |
  | `ref_payload_fraction` | 0.5 | Fraction of the load that determines the design ride height (spring origin) |
  | `zeta` | 0.4 | Damping ratio |
  | `bump` / `droop` | 0.15 / 0.06 m | Compression and extension stroke |
  | `hub_mass` | 150 kg | Unsprung mass (per wheel, separate from the wheel) |

- `suspension_params(spec, susp)` shows the spring constant, damping and limits per axle.
  - `cad_truck`: front wheels 3.33e5 N/m, rear wheels 3.00e5 N/m.
- The effect over a height step has not been measured with `cad_truck` (command: `scripts/bench_truck_step.py`).

### 7.3 `cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck` in `run_site.py`

- `run_site.py` (the site scene) drives the CAD models of §7.4 `cad_backhoe`, `cad_backhoe20`, `cad_dozer` and `cad_truck`.
- By default they are rigid bodies (dynamic motion model); `--motion kinematic` selects the kinematic motion model (below the table in §4).

### 7.4 Shipped CAD models (`assets/models`)

Self-made models created in CAD for COARIA. The 6 packages (`assets/models/*_description`) are tracked by git and shipped under Apache-2.0 ([NOTICE](../NOTICE)).


| Name | Machine | Usage |
|---|---|---|
| `cad_wl` | Wheel loader (about 20 t) | `run_dig.py --machine cad_wl`, `run_truck_loading.py --machine cad_wl` |
| `cad_backhoe` | Excavator (mini excavator, about 3.9 t) | `run_site.py --machine cad_backhoe` |
| `cad_backhoe20` | Excavator (20 t class, MJCF export converted to URDF) | `run_site.py --machine cad_backhoe20` (no MPM particle scene; cannot be selected in `run_fleet.py`) |
| `cad_dozer` | Bulldozer | `run_site.py --machine cad_dozer` |
| `cad_truck` | Dump truck (3 axles, 10 t class) | `run_truck_loading.py --truck cad_truck`. In `run_site.py --machine cad_truck` it is loaded by the conveyor and unloads |
| `cad_conveyor` | Belt conveyor + hopper | `--plant cad` (equipment beside the floor), supply for the `cad_truck` site demo |

```bash
python scripts/preview_cad_models.py                       # overview image of the poses of the 6 models
python scripts/run_dig.py --machine cad_wl --plant cad --material soil --cameras side,front
python scripts/run_truck_loading.py --machine cad_wl --truck cad_truck --plant cad --cameras truck_side,overview
python scripts/run_site.py --machine cad_backhoe --cameras side,front
python scripts/run_fleet.py --models cad --cameras overview,excavator,loader,follow_b
bash scripts/run_cad_matrix.sh all                                   # demos and comparisons in one go
```

- About `run_cad_matrix.sh`:
  - If `COARIA_OPTIX_DIR` is not set and `COARIA_THIRD_PARTY` is set and `nvidia-linux-<version>/optix` (the version written in the script) exists under it, it sets `COARIA_OPTIX_DIR` to that path. For another location, set `COARIA_OPTIX_DIR` before running it.
  - `SKIP_OK=1 bash scripts/run_cad_matrix.sh all` skips the items marked ok in `matrix.log` (reruns only the failed ones).
  - How the CAD models are normalized is in [algorithms.md §10](algorithms.md#10-cad-model-normalization); the videos go to `outputs/videos/cad_models/`.

- `coaria.robots.cad_models` creates copies for the simulator.
  - Aligns the link frames to the COARIA convention (x forward, z up).
  - Decimates the meshes.
  - Makes the wheel collision shapes cylinders.
  - The results are saved in `outputs/cache/cad_models/`. The original files are not changed.
- The range of motion of the wheel loader bucket is widened to −100° on the dump side (with the exported values, the bucket cannot dump with the boom raised).
- The values (dimensions, mass, range of motion) come from the exports and are provisional.

---

## 8. Using COARIA from Python

### 8.1 Minimal control loop (wheel loader)

```python
from coaria.backends.genesis_wl import GenesisWheelLoaderBackend, GenesisWLConfig
from coaria.policies.wheel_loader_dig import DigParams, WheelLoaderDigPolicy

cfg = GenesisWLConfig(model="cad_wl", material="soil", cameras=("chase",),
                      camera_res=(320, 180), render_quality="balanced")
be = GenesisWheelLoaderBackend(cfg)
be.connect()
try:
    obs = be.reset()
    ticks = cfg.physics_hz // 20                      # 20 Hz control
    pol = WheelLoaderDigPolicy(ticks * be.tick_ns, DigParams(dig_boom=be.spec.dig_boom))
    pol.reset()
    for _ in range(40):                               # 2 seconds
        act = pol.act(obs)
        be.send_action(act)
        obs = be.step(ticks)
    for f in obs.sensors:                             # camera_chase rgb8 (180, 320, 3)
        print(f.name, f.encoding, f.shape, f.stamp.ns / 1e9)
    gt = be.ground_truth()                            # for evaluation only. Not used as policy input
finally:
    be.disconnect()
```

Run with `cad_wl`, this example prints `camera_chase rgb8 (180, 320, 3) 2.0`.

### 8.2 Main fields of `GenesisWLConfig`

| Category | Fields (defaults) |
|---|---|
| Machine and material | `model="cad_wl"`, `material="soil"`, `actuators=None` (response to the commands: `"none"` or an `ActuatorConfig`; `None`: that of the machine package, §4.6) |
| Rates | `physics_hz=100`, `substeps=2`, `terrain_hz=20`, `camera_hz=20` |
| Terrain | `terrain_origin=(-4,-10)`, `terrain_size=(24,20)`, `cell=0.1`, pile shape `pile_center`, `pile_radius`, `pile_height`, `pile_top_radius`, `pile_length`, `resistance="auto"`\|`"simple"`\|`"wedge"` (digging resistance model; `"auto"` is `"wedge"` where its force acts on the machine, else `"simple"`, and `cfg.resistance` of the simulator then names the chosen model; `"wedge"` with `motion="dynamic"` is available for `cad_wl`, `cad_backhoe`, `cad_backhoe20` and `cad_dozer`, ValueError otherwise, at creation and at each reset. Once the scene of a dynamic `cad_backhoe20` or `cad_dozer` is built, a reset with another `resistance` is also a ValueError: make a new simulator. With a dynamic `cad_wl`, `max_terrain_force` limits only the resistance of `"wedge"`, not the payload weight, and `"wedge"` with the particle scheme `region` is a ValueError), `relaxation="isotropic"`\|`"axis"` (how slopes collapse), `pile_soil="loose"`\|`"firm"` and `firm_soil=None` (firm soil and its values, §6.6), `ground_grip="fixed"`\|`"soil"` (friction of wheels and tracks, §6.8) |
| Grains | `grain_pool=None` (auto: 60 / 0), `grain_cohesion=1.0`, `hide_parked_grains=True`, `grain_spawn_rate=60`, `grain_cut_fraction=0.5`, `grain_settle_time=0.8`, `grain_bucket_max=12` |
| Cameras | `cameras=()`, `camera_res=(640,360)`, `camera_fixed={}` |
| Rendering | `render_mode="sync"\|"async"\|"deferred"`, `render_wait=True` (False for async-drop), `shadow=True`, `scenery=True` |
| Quality | `renderer="rasterizer"`, `render_quality="fast"`, `render_randomize=False`, `render_overrides=""` |
| Truck | `truck=None` (passing a `DumpTruckSpec` enables loading into the bed), `truck_pose=(x,y,yaw)` |
| Actuators | `max_speed`, `tractive_force`, `boom_rate`, `bucket_rate`, `steer_rate`, `max_terrain_force` |
| Command layer | `control_mode="action"` (4-value `Action`)\|`"machine"` (`MachineCommand`), `drive_params=None` (drive model values; None means the defaults + the URDF mass) |
| Motion model | `motion="dynamic"`\|`"kinematic"` (kinematic allows only `control_mode="action"`, particles only with MPM (PBD is an error), and `wheel_support` is replaced by False) |
| Other | `device="cpu"`, `wheel_support=True`, `log_contacts=False`, `out_dir="outputs"`, `seed=0` |

For truck loading settings, `coaria.backends.truck_scenario.truck_loading_config(model, material, passes, **kw)` returns `(cfg, LoadingParams)`.

### 8.3 Multi-machine demo

```python
from coaria.backends.genesis_fleet import FleetConfig, FleetSimulator
sim = FleetSimulator(FleetConfig(cameras=("aerial",), render_quality="balanced"))
while not sim.finished() and sim.t < 400.0:   # finished() once both dump trucks have left
    sim.step()                                 # 1 control period (20 Hz)
    img = sim.frames.get("aerial")             # updated only in periods that were rendered
ta, tb = sim.trucks                            # FleetTruck: phase, load.volume, T (pose)
```

`scripts/run_fleet.py` runs 3 extra seconds after the end, then writes the logs and videos.

### 8.4 Guidelines for collecting training data

- Recording (no dropped frames): `render_mode="async"`, `render_wait=True`.
- Closer-to-real appearance: `render_quality="balanced"` or `"camera"` (with `renderer="rasterizer"`, the default). If visual diversity is needed, use `render_randomize=True` and change the seed per episode.
- Use only `obs.state` and `obs.sensors` as policy input (do not include `ground_truth()`).
- The image stamp (acquisition time) and the Observation stamp are different. With asynchronous rendering, the image is one period older.

---

## 9. Output files

### 9.1 Outputs of one run (example for `run_dig.py`: `outputs/dig/<machine>_<material>[_<tag>]/`)

| File | Contents |
|---|---|
| `config.toml` | What was set for this run. `scripts/simulate.py` can start the run again from it (§4) |
| `report.json` | Settings, RTF, time breakdown, loaded amount, volume balance, versions, quality preset, image post-processing values |
| `log.csv` | State, command, target, load, force and time breakdown per control period (column names in the first row) |
| `dig_<view>.mp4`, `dig_grid.mp4` | Video per camera and a tiled video |
| `frame_<phase>.png` | Images at phase transitions (approach, crowd, curl, and so on) |
| `plot_motion.png`, `plot_terrain.png`, `plot_realtime.png` | Plots of motion, terrain and real-time performance (omitted with `--no-plots`) |
| `height_initial.npy`, `height_final.npy` | Terrain height (start and end) |

`run_truck_loading.py` outputs `load_*.mp4`, `plot_truck.png` and `truck_bed_final.npy` (height of the payload in the bed). `run_fleet.py` outputs `fleet_*.mp4` and `frame_<time>s.png`.

### 9.2 Main fields of `report.json`

| Field | Meaning |
|---|---|
| `scene` | Demo scene of the run: `dig` (`run_dig.py`), `truck_loading` (`run_truck_loading.py`), `site` (`run_site.py`), `fleet` (`run_fleet.py`), `free` (`run_scene.py`) |
| `machine` | The machine of the run (`--machine`; `run_dig.py`, `run_truck_loading.py`, `run_site.py`). `run_dig.py` and `run_truck_loading.py` also write `model` with the same value |
| `rtf` | Simulation time ÷ real time (1 or more means faster than real time). Build time is not included. Not in `run_scene.py`, which writes `rtf_steps` (simulation time ÷ time of the control steps) |
| `build_s` | Time to build and compile the scene |
| `step_wall_ms` | `mean` / `p50` / `p99` / `max` of the processing time of one 50 ms control step (`run_dig.py`, `run_truck_loading.py`, `run_site.py`). `run_scene.py` writes `step_ms` (`p50` / `p95` / `max`) |
| `overrun_fraction` | Fraction of control steps that took longer than 50 ms. The closer to 0, the more usable in real time (`run_dig.py`, `run_truck_loading.py`, `run_site.py`) |
| `max_behind_wall_s` | Largest lag behind the wall clock in seconds (`run_dig.py`, `run_truck_loading.py`, `run_site.py`; matters with `--realtime`) |
| `phases` | Start time of each work phase (`run_dig.py`, `run_truck_loading.py`, `run_site.py`). `run_fleet.py` writes `excavator_phases` and `loader_phases` |
| `timing_s` | Time breakdown. `run_dig.py`, `run_truck_loading.py`: physics, terrain, support, grains, granular, vis, render. The items of the other scripts differ: `machine` (`run_fleet.py`: `machines`, `trucks`), and no support |
| `render_stats` | Time, delay and skip count of the asynchronous render worker |
| `quality`, `quality_set`, `randomize_camera`, `camera_model`, `camera_post_s` | Quality preset and image post-processing (`camera_post_s` is the cumulative post-processing time of synchronous rendering) |
| `volume_rel_error` | Relative error of the volume balance. `run_scene.py` writes `volume_error_max_m3` instead (largest error, m³) |
| `motion`, `terrain_reaction_fed_back` | Motion model (`dynamic` or `kinematic`) and whether the terrain reaction force was fed back to the machine. The kinematic genesis_wl also writes `proxy` (tracking error of the bucket proxy, pose jumps) |
| `resistance` | Digging resistance model used (`simple` or `wedge`) |
| `relaxation` | How slopes collapse (`isotropic` or `axis`) |
| `firm_soil` | Firm soil (§6.6), `null` without: `swell`, `cohesion_kPa`, `angle_deg`, volume at the start `start_m3`, and `loosened_m3`: how much of it was dug or broke off (both as volume in place) |
| `ground_grip` | Grip of wheels and tracks (§6.8), `null` with `fixed`: values of the material (`tire`, `track`) and by machine, as means over its wheels or rollers, share of the time on loose soil `on_loose`, distance slid over the ground `slid_m` and distance travelled `travelled_m` |
| `dig_area` | `run_site.py`, `run_scene.py`: ground that can be dug (§6.7), `null` without: `area`, `soil`, height up to which a wall stands upright `wall_m`, depth of the deepest cell `deepest_m`, space below the ground `pit_m3`, seconds a machine was over a pit `over_pit_s`, with `--pit-entry` seconds on a wall `over_wall_s` instead |
| `strip` | `run_scene.py --policy strip` (§6.7), by machine name: `phase` and number of `passes` at the end, start times of the `phases`, `phase_timeouts`, and `stall_retries`: when and how far the edge was raised |
| `trench` | `run_scene.py --policy trench` (§6.7): name of the `excavator`, `phase` and number of `cycles` at the end, start times of the `phases`, `phase_timeouts`, and `clearance`: how often the motion made way for the truck |
| `actuators` | Response of the machine to its commands that was used (§4.6); `run_fleet.py`: by machine name, `run_scene.py`: in the entry of each machine |
| `phase_timeouts` | Phases of the work sequence that ended by timeout (time and phase). Empty means none fired |
| `machine_contacts` | `run_fleet.py`, `run_truck_loading.py`: contact monitor between the machines' work tools and the dump trucks (report only, [contacts.md](contacts.md) §3). Per pair: `contact_ticks`, `max_depth_m` (depth to which points of the work tool collision shape entered the box of a dump truck part), `worst`, `box_overlap_ticks` (conservative box overlap; not contact). The dynamic variant of multi-machine has `physics` (number of ticks with contact forces that the physics engine produced on the excavator work tool collision shape, and the maximum force). `run_scene.py`: the pairs of machines that came close, checked at 10 Hz, with the smallest distance |
| `truck_wall_colliders` | `run_truck_loading.py`: whether the 4 walls of the bed were placed as fixed collision shapes (`GenesisWLConfig.truck_walls`; removed with `--no-truck-walls`). The kinematic loader does not hit the walls (the grains and the dynamic loader do) |
| `timing_s.clash` | Time spent on the contact monitor (one item of the `timing_s` breakdown) |
| `dynamic_summary.excavator.base_drift_max_m` and others | Dynamic excavator in multi-machine and site: maximum drift of the body from the start pose (m, `base_yaw_drift_max_deg`) and physical contacts of the work tool (`work_contacts`) |
| `max_load_kg` (`run_dig.py`), `max_payload_m3` / `max_vessel_m3` (`run_site.py`), `truck_load_m3` and others (`run_truck_loading.py`, §4.2) | Loaded amount (not calibrated) |
| `config` | `file` and `sha256`: the input file (null without one). `particles_sha256`: the particle profile (null without one). `settings`: the content of `config.toml` |
| `versions` | Package versions (`run_dig.py`, `run_truck_loading.py`, `run_site.py`) |

### 9.3 Organizing videos

Videos of the current implementation are in `outputs/videos/current/` (list in `outputs/videos/README.md`).

To browse the videos together, create a gallery page.

```bash
python scripts/make_video_gallery.py            # creates outputs/videos/GALLERY.md
python scripts/make_video_gallery.py --animate all --columns 3
python scripts/make_video_gallery.py --video    # embeds with a <video> player
```

- It makes one section per run directory and lists a summary of report.json (machine type, quality, RTF, payload) with a preview. For `current/` the preview is a fast-forward GIF of the whole video (a still image for `legacy/`, if present). Clicking the preview or "▶ 再生" (play) opens the video itself.
- Open it in the VS Code Markdown preview (`Ctrl+Shift+V`).
- Preview images are cached in `outputs/videos/.thumbs/`. Run it again after adding videos.
- If `outputs/videos/` holds videos of local models, the gallery also includes them. Do not share them outside.

### 9.4 Reading the plots

`plot_motion.png` of the wheel loader (`run_dig.py`; `scripts/plot_dig.py <output folder>` makes it again):

![](images/cad_wl_plot_motion.jpg)

| Row | Left | Right |
|---|---|---|
| 1 | Travel path and pile contours (gray = initial, red = final) | Vehicle speed (command, target, actual) |
| 2 | Articulation angle | Boom angle |
| 3 | Bucket angle | Cutting edge position |
| 4 | Bucket load [kg] | Force from the terrain on the bucket |

The background color shows the work phase (prepare, approach, crowd, curl, reverse, dump_raise, dump, done).

`plot_site.png` of `run_site.py` (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck; 6 panels):

| Position | Contents |
|---|---|
| Top left | Terrain change (blue = cut, red = filled) and the paths of the machine and the tool |
| Top center | Joint angles |
| Top right | Body position, speed, tool height |
| Bottom left | Material amounts: tool load, bed load, conveyor feed |
| Bottom center | Resistance from the terrain (with the kinematic motion model it is computed only and not returned to the machine) |
| Bottom right | Real-time performance: processing time of one control step and the 50 ms budget line |

`plot_truck.png` of truck loading (`run_truck_loading.py`):

![](images/plot_truck_cad_wl.jpg)

### 9.5 Real-time performance plot

`plot_realtime.png` (`run_dig.py`) has 3 rows.

- Top: processing time of one control step. Below the red dashed line (50 ms), that step kept up with real time.
- Middle: RTF per second.
- Bottom: breakdown of the processing time.

| Breakdown | Meaning |
|---|---|
| physics | Genesis physics step |
| terrain | Cutting and relaxation of the T0 terrain |
| support | Wheel support patches |
| grains | Rigid grain pool |
| vis | Update of display meshes |
| render | Camera rendering |
| policy/log/other | Policy, logging and the rest |

### 9.6 Reading `log.csv`

`log.csv` has one row per control period (50 ms): time, phase, position, joint angles, commands, load, forces and the time breakdown. The column names are in the first row. It can be opened in a spreadsheet. pandas is not in the `sim` extra, so this example uses the standard `csv` module.

```python
import csv
rows = list(csv.DictReader(open("outputs/site/cad_backhoe/log.csv")))
print(rows[100]["t"], rows[100]["phase"], rows[100]["q_boom"], rows[100]["payload_m3"])
```

With the digging resistance model `wedge`, `run_dig.py` and `run_site.py` add the parts of the digging force, all of the last physics tick: `R_wedge_kN` (soil wedge), `R_speed_kN` (accelerating the soil), `R_edge_kN` (penetration of the edge or teeth), `R_fill_kN` (soil sliding into the bucket), `R_breakout_kN` (soil sheared off by an edge moving up). The first four act horizontally and `R_breakout_kN` acts down. The digging force is the vector sum of the two times `R_low_speed` (factor near standstill). `R_vertical_kN` is the vertical part of the wedge and is not in the digging force. `R_depth_m`, `R_edge_depth_m`, `R_rake_deg` and `R_failure_deg` are the geometry used. In the dynamic motion model, the force that acts on the machine can differ from these values, because its size and its rate of change are limited. The soil values are uncalibrated.

---

## 10. Measurement and helper scripts

The run times in the table are rough guides on the tested PC.

| Script | Use |
|---|---|
| `bench_realtime.sh`, `bench_summary.py` | Measure and summarize real-time performance per number of cameras and resolution (about 40 minutes) |
| `bench_async_render.sh`, `bench_async_summary.py` | Compare synchronous and asynchronous rendering (about 25 minutes) |
| `bench_render_parallel.sh`, `bench_parallel_summary.py` | 10 Hz rendering and process parallelism (about 45 minutes) |
| `bench_rock_pool.sh`, `bench_rock_vla.sh`, `bench_rock_summary.py` | Grain pool size and cost (about 55 minutes), and 10 Hz rendering and process parallelism with coarse rock and cameras (about 20 minutes) |
| `bench_breakdown_svg.py` | Time breakdown figure |
| `bench_truck_step.py` | Dump truck driving over a height step (comparison of rigid and suspension). `--heights`, `--speed`, `--length`, `--payload`, `--out` |
| `run_matrix.sh` | Runs the wheel loader `cad_wl` × materials in one go (tens of minutes; does not include cad_backhoe, cad_backhoe20, cad_dozer or cad_truck) |
| `plot_dig.py <output folder>` | Recreates the `run_dig.py` plots from `log.csv` and `report.json` |
| `calibrate_dig_boom.py`, `calibrate_bucket_kinematics.py` | Calibration of the boom angle during digging (example: `calibrate_dig_boom.py cad_wl -0.04,0,0.02,0.04`) and of the bucket kinematics |
| `make_gif.py` | GIF from a video (§5.6) |
| `make_gallery.py` | Creates the demo video collection [gallery.md](gallery.md) (`--gifs` cuts out GIFs, `--check` checks whether it is out of date) |
| `make_youtube_reel.py` | A YouTube video that joins the representative clips of gallery.md into one (title, conditions and RTF in the corner), chapters, description, start times in `youtube.toml` (`--dry-run`, `--update-toml`; [demo_videos.md](demo_videos.md#youtube-video)) |
| `measure_machine_response.py` | Step response of machine-level commands (accelerator, brake, boom, bucket, steering). SIM time, flat ground. `--machine`, `--out` |
| `ros2_docker.sh`, `bench_ros2_bridge.py` | Build and test of the ROS 2 image, and delay measurement ([ros2.md](ros2.md)) |
| `benchmarks/bench_numba_*.py`, `benchmarks/bench_camera_postprocess.py`, `benchmarks/bench_kinematics_fk.py` | Time per function for the numba kernels and NumPy (no Genesis; in `benchmarks/`; usage in [benchmarks/README.md](../benchmarks/README.md)) |

Run measurements one at a time (overlapping heavy jobs changes the values). Record the results in `docs/rtf_matrix.md` together with the versions and commands.

---

## 11. Tests

```bash
env -u PYTHONPATH PYTHONPATH=src python -m pytest -q
ruff check src tests scripts
```

Skipped items are those skipped when Genesis, a GPU, ROS 2 (rclpy), OptiX, local descriptions or similar are not available. The table below lists only the main tests, not all of them (see `tests/`).

| Test | Contents |
|---|---|
| `test_contract.py`, `test_cli.py` | Contract, run loop, Mock, CLI |
| `test_terrain_t0.py`, `test_terrain_modes.py` | T0 terrain, tool modes, volume conservation |
| `test_scene_assets.py`, `test_atomic_write.py` | Display meshes, file writing |
| `test_genesis_wl.py` | Wheel loader backend (hiding rocks, the resolution with `--quality camera`, and so on) |
| `test_async_render.py` | Asynchronous rendering |
| `test_truck_loading.py` | Truck loading |
| `test_site_machines.py` | Machines of `run_site.py` (forward and inverse kinematics of cad_backhoe; skipped without assets/models) |
| `test_fleet.py` | Multi-machine demo (CAD set, kinematic motion model) |
| `test_dump_truck_physics.py` | Dump truck rigid body (stops on slopes, load balance, shaking over height steps) |
| `test_rendering.py` | Quality presets, image post-processing, terrain colors, palette for the ray tracer |
| `test_genesis_machine.py` | Driving the Genesis WL with `MachineCommand` (acceleration and stopping, boom holding, expiry, rejection) |
| `test_target_tracking.py` | Tracking of target values (`coaria.control`). Mock, and one test with the Genesis cad_wl |
| `test_ros2_config.py` | ROS 2 domain check, handover framework (runs without ROS) |
| `test_ros2_bridge.py`, `test_ros2_tracking.py` | ROS 2 bridge and tracking nodes. Skipped without rclpy (run inside Docker, [ros2_internals.md](ros2_internals.md) §10) |
| `test_extension_points.py` | Terrain extension points (`terrain/protocol.py`) |
| `test_numba_*.py` | Match between the numba kernels and the NumPy implementations (bit for bit for terrain), fallback to NumPy without numba or with `COARIA_*_KERNEL=numpy` |
| `test_raytracer.py` | Meshes copied to the ray tracer (color, position, update, hiding). Skipped without OptiX. On WSL2 run it with `COARIA_OPTIX_DIR` |
| `test_nyx_mirror.py`, `test_nyx_urdf.py`, `test_nyx_scene.py` | Mesh conversion, triangle budget, the two solvers as one, what reaches Nyx from a scene, and the refused options of `--renderer nyx` (runs without Nyx; the images are not tested automatically) |

---

## 12. Adding policies and backends

### 12.1 Policies

Create a class that satisfies `coaria.core.interfaces.Policy`.

```python
from coaria.core.contracts import Action, Observation

class MyPolicy:
    def __init__(self, period_ns: int) -> None:
        self.period_ns, self.seq = period_ns, 0

    def reset(self) -> None:
        self.seq = 0

    def act(self, obs: Observation) -> Action:
        self.seq += 1
        return Action(stamp=obs.stamp, valid_until_ns=obs.stamp.ns + 2 * self.period_ns,
                      sequence=self.seq, target_vehicle_velocity=1.0)
```

- Use only `obs.state` and `obs.sensors` as input.
- Set `valid_until_ns` with the observation clock.
- Keep trained models (torch and so on) inside the policy, and do not make `core` depend on them.

### 12.2 Backends

- Real machine or another simulator: satisfy `RobotBackend` (`capabilities`, `connect`, `disconnect`, `observe`, `send_action`).
- Simulator: additionally satisfy `SimulationBackend` (`reset`, `step`). Do not require `step` / `reset` from a real machine.
- Examples: `coaria.backends.mock.MockBackend` (minimal), `genesis_wl.GenesisWheelLoaderBackend`.

### 12.3 Adding cameras

- For a fixed view, put the name and `(position, look-at point)` into `camera_fixed` in the settings, and put the name into `cameras`.
- For a view that follows a machine, add it to `wl_visuals.camera_poses` (wheel loader) or `genesis_fleet.FOLLOW_CAMERAS` (multi-machine).

---

## 13. Troubleshooting

| Symptom | Remedy |
|---|---|
| `ModuleNotFoundError: coaria` | Add `PYTHONPATH=src` |
| An error says `tomllib` is missing | You are running with the system Python 3.10. Activate the venv (Python 3.12; `source .venv/bin/activate`) |
| A `.dae` mesh does not appear | `.dae` meshes are read with pycollada, which is in the `sim` extra. Run `uv pip install --python .venv/bin/python -e '.[dev,sim]'` again |
| A local-only model (`--machine <name>`; ROS bridge `--model <name>`) cannot be selected, related tests are skipped | The description is not present locally (§2.4). Use `cad_wl` |
| CUDA is not found with the GPU backend | `export LD_LIBRARY_PATH=/usr/lib/wsl/lib` (WSL) |
| RTF is low, or the video is slow or choppy | Fewer cameras, `--res 320x180`, `--quality fast`, `--render async-drop`, `--camera-hz 10`, `--no-shadow`, `--no-scenery`, fewer `--grains` (`--grains 0` for the height field only) |
| `--quality camera` does not keep up with real time | As expected (§5.4). For data collection, use lockstep with `--render async` |
| `Neutral robot position (qpos0) exceeds joint limits` in the multi-machine demo | A warning from the descriptions of the machines with the kinematic motion model (excavator, wheel loader). It does not affect operation (within the range checked) |
| Video color and brightness differ per camera | Effect of `--randomize-camera`. Remove it to make them uniform |
| A dump truck stops as `blocked` | It hit a slope or similar and could not advance 0.5 m in 3 seconds. Review the route (`TruckRoute`) |

---

## 14. Limitations and unsupported features

- For LeRobot, only recording and conversion to a dataset exist; driving a machine with a trained model is not implemented. The ROS 2 adapter has been checked only inside Docker ([ros2.md](ros2.md), `src/coaria/adapters/README.md`).
- The contract (meaning, sign, normalization and rate of the Action, sensors, time) is provisional until agreement with the real-machine integrator.
- Performance numbers are from one measurement each under the stated conditions. RTF ≥ 1 (including sensors and ROS) is a target, and some conditions do not reach it.
- Soil is T0 (height field) with the rigid grain pool on top by default (local rigid grains; `--grains 0` for T0 only). Local MPM particles (`--granular mpm`, GPU) are experimental ([granular_entities.md](granular_entities.md)). MPM over the whole terrain is not used.
- Rendering:
  - The ray tracer (`--renderer raytracer`) is for offline rendering ([rtf_matrix.md](rtf_matrix.md) §4.1 (c)). On WSL2, the Linux OptiX must be kept locally (§5.5). Batch rendering (Madrona) is not verified.
  - The image post-processing values have not been matched to real cameras.
- Multi-machine demo:
  - With the kinematic motion model (`--motion kinematic`), the excavator and the wheel loader do not collide with the trucks.
  - The rear two axles of the dump truck have independent springs, not a bogie.
- Loaded amounts, forces and material values are not calibrated.

Related: [README](../README.md), [demo_motion.md](demo_motion.md), [rtf_matrix.md](rtf_matrix.md), [realtime_performance.md](realtime_performance.md), [interface_contract.md](interface_contract.md).
