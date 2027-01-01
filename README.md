# COARIA

**Construction Operations Architecture for Robotics Integration and Autonomy**

*Virtual Experience, Real Autonomy.*

English | [日本語](README.ja.md)

[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)
![Python: 3.11+ (core), 3.12 (sim)](https://img.shields.io/badge/python-3.11%2B%20core%20%7C%203.12%20sim-blue.svg)
[![YouTube: demo video](https://img.shields.io/badge/YouTube-demo%20video-red?logo=youtube)](https://www.youtube.com/watch?v=odLvFnK9Bow)

COARIA is a research foundation for automating construction machines with robotics methods. It
combines a fast construction-machine simulator with a framework-independent core that defines the
observation and command contracts. The contracts do not depend on the transport, so they can also
be used to connect other systems (the connecting part is not included in this package).

<p align="center">
  <a href="https://www.youtube.com/watch?v=odLvFnK9Bow"><img src="docs/images/demo_motion/fleet_cad_overview.jpg" width="820" alt="CAD excavator and CAD wheel loader loading two CAD dump trucks"></a><br>
  <em>Multi-machine demo (<code>run_fleet.py --models cad</code>, t = 48 s): the CAD excavator and the CAD wheel loader each load an arriving CAD dump truck. Click the image for the demo video on YouTube.</em>
</p>

## Contents

<!-- toc:start -->
- [What is COARIA](#what-is-coaria)
- [Gallery](#gallery)
- [Features and limitations](#features-and-limitations)
- [Requirements and tested environment](#requirements-and-tested-environment)
- [Quick start](#quick-start)
  - [1. Core and Mock (no GPU)](#1-core-and-mock-no-gpu)
  - [2. Simulator (Genesis)](#2-simulator-genesis)
  - [3. Docker](#3-docker)
  - [4. ROS 2 bridge (Docker, Mock backend)](#4-ros-2-bridge-docker-mock-backend)
- [Architecture](#architecture)
- [Documentation](#documentation)
- [Project status and roadmap](#project-status-and-roadmap)
- [Contributing, security, conduct](#contributing-security-conduct)
- [Citing](#citing)
- [Machine models](#machine-models)
- [License](#license)
<!-- toc:end -->

## What is COARIA

- **Construction-machine simulator on Genesis.** Wheel loader, excavator (backhoe; also a 20 t class excavator,
  `cad_backhoe20`), bulldozer and dump truck from the CAD models shipped in
  `assets/models`, each with a dynamic (Genesis rigid body) and a
  kinematic variant.
- **T0 terrain.** A height field with a volume ledger: digging, spilling and loading conserve
  volume. A small pool of rigid grains shows the moving material. Particle solvers
  (MPM / PBD) are experimental opt-ins.
- **Machine-level commands.** The simulator accepts commands with the same meaning as the operator's controls (pedals, levers, switches), joint-level commands and
  configurable machine I/O profiles.
- **Framework-independent core.** `coaria.core` uses only the Python standard library. Backends
  (Mock, Genesis) and policies are replaceable; ground truth known only to the simulator is kept
  out of policy inputs.
- **Your own machine without code changes.** A machine package (URDF + `coaria_machine.toml`)
  outside the source tree adds an excavator, a bulldozer, a wheel loader or a dump truck with its
  tool contact, sensors and command converter ([tutorial](docs/extending/tutorial_own_machine.md)).
- **ROS 2 SIM bridge.** A ROS 2 adapter (realtime / lockstep) with cameras, depth, LiDAR, IMU,
  GNSS and joint states, and a sample that drives a machine with standard-message topics.

## Gallery

| | |
|---|---|
| <img src="docs/images/extending/cad_models_lineup.jpg" width="400"><br>**CAD models** shipped in `assets/models`: `cad_wl`, `cad_backhoe`, `cad_dozer`, `cad_truck` (the 20 t class excavator `cad_backhoe20` is also shipped; not in this image) | <img src="docs/images/demo_motion/cad_backhoe_strip.jpg" width="400"><br>**Excavator**: penetrate, curl, swing and dump on crushed stone |
| <img src="docs/images/demo_motion/cad_dozer_berm.jpg" width="400"><br>**Bulldozer**: the berm in front of the blade is updated as terrain every step | <img src="docs/images/demo_motion/cad_truck_conveyor.jpg" width="400"><br>**Dump truck**: loading under a conveyor, then tipping |

<p align="center">
  <img src="docs/images/algorithms/ego_demo_views.jpg" width="820" alt="Ego camera views of each demo"><br>
  <em>The <code>ego</code> camera (operator-side front view) in each demo: cad_wl digging and dumping into a truck, cad_backhoe, cad_dozer, cad_truck and the multi-machine excavator.</em>
</p>

More demos, one per scene and machine with a GIF and a YouTube link: [docs/gallery.md](docs/gallery.md).

## Features and limitations

| Feature | What it does | Limitations |
|---|---|---|
| Observation / command contract | Acquisition time, epoch, sequence and expiry on every command and observation. No ground truth in policy inputs ([interface_contract.md](docs/interface_contract.md)) | Provisional |
| Machine-level commands | `MachineCommand` / `MachineFeedback`; wheel loader drive model (engine, hydraulics, traction) in Mock and Genesis. Joint-level commands for `cad_wl`, cad_backhoe, cad_backhoe20, cad_dozer and cad_truck and for machine packages | Parameters are estimates, not calibrated against machine data. No per-machine drive model for the excavator, bulldozer or truck (roadmap item M5) |
| Physics | Genesis rigid bodies. Dynamic and kinematic variants for every CAD machine ([dynamics_scope.md](docs/dynamics_scope.md)). The default is dynamic; `--motion kinematic` selects the kinematic variant | Dynamic variants do not reproduce bit for bit from run to run |
| T0 terrain and grain pool | Height field + volume ledger; rigid grain pool by default in the dig, truck-loading, site and fleet demos (`--grains 0` turns it off) | No internal soil stress; material parameters are not calibrated |
| Multi-machine | One terrain shared by several machines that coordinate through dispatch signals (`run_fleet.py`) | Layout is a demo layout, not site data |
| Cameras | Multiple views, asynchronous rendering and deferred readback (images read back one camera period later; not deferred shading), render settings `--renderer` (`rasterizer` / `raytracer` / experimental `nyx`) × `--quality` (`fast` / `balanced` / `camera`), camera appearance variation, `ego` view; depth images on the ROS 2 bridge (opt-in) | Rendering dominates the cost with several cameras |
| LiDAR | Height-field ray casting, other objects opt-in (machines and trucks as their rendered triangle meshes, numba from `[sim]`), PointCloud2 with optional `ring` / `time`, a second LiDAR mount `rear` | Point layout and timing conventions are provisional |
| IMU, GNSS, encoders | Machine I/O sensor suites: GNSS (with dual-antenna heading and velocity), IMU, joint encoders, wheel / track speed, for `cad_wl`, cad_backhoe, cad_backhoe20, cad_dozer and cad_truck | Mounts, noise, rates and delays are examples, not real-machine data |
| ROS 2 SIM bridge | Realtime / lockstep, Mock or Genesis backend, cameras, joint states, reset, truck loading as a sample. Experimental C++ frontend with shared memory. Optional `/wl` topic remap | Runs in Docker (ROS 2 Jazzy). The bridge-overhead target (≤ 10 %) depends on machine, frontend and sensors; see [ros2.md](docs/ros2.md) |
| Machine packages | Your own excavator, bulldozer, wheel loader or dump truck from a directory outside the source tree: URDF + `coaria_machine.toml` (joints, tool contact, cameras, LiDAR, dynamic values, converter, sensor suites); `COARIA_MACHINE_PATH`, `--machine-file`, Docker mount; check tool `python -m coaria.machines.check` ([tutorial](docs/extending/tutorial_own_machine.md)) | Kinds `excavator`, `dozer`, `wheel_loader`, `dump_truck`; a machine with its own mechanism is `custom` (`format = 2`, [§13](docs/extending/machine_package_format.md#13-kind-custom-a-machine-with-its-own-mechanism-format-2)); not in the multi-machine demo (`run_fleet.py`); the truck-loading demo's layout fits the built-in sizes |
| Ray tracer | `--renderer raytracer` (look `camera`) for offline rendering | Slower than real time; needs a LuisaRender build |
| Nyx (experimental) | `--renderer nyx`: path-traced images near real time for the wheel loader, the backhoes, the bulldozer, the dump truck and the fleet ([architecture.md §8.5](docs/architecture.md#85-nyx-experimental)) | Native Linux with a ray tracing GPU, in a separate venv or Docker image; slower than the rasterizer; no particles or depth images |
| Measurement | RTF, step-time percentiles, overrun fraction and a time breakdown in `report.json` | Measured on one machine only (see [Requirements](#requirements-and-tested-environment)) |
| Not implemented | Driving machines with trained LeRobot / VLA models, Replay | |

Optional extension: an external topic bridge for one external ROS 2 topic set (SIM only; [docs/ext_topics_bridge.md](docs/ext_topics_bridge.md)).

Real-time factors per condition are in [docs/rtf_matrix.md](docs/rtf_matrix.md) and
[docs/realtime_performance.md](docs/realtime_performance.md). In the 221-run sweep (rtf_matrix; one
machine, mostly one run per condition) the wheel loader `cad_wl` reached RTF 3.14 without cameras and
1.25 (sync) / 2.15 (async) with one 640x360 `fast` camera; with the current defaults (grain pool 60,
`--render deferred`) one `fast` camera gave 1.34 to 3.59 across the seven measured scenes. The design targets (physics 100 Hz,
commands / terrain / RGB 20 Hz, LiDAR 10 Hz, IMU 100 Hz, RTF ≥ 1 with sensors and ROS) are targets;
check those documents for what has been measured.

## Requirements and tested environment

| Item | Tested | Notes |
|---|---|---|
| OS | Ubuntu 22.04.5 on WSL2 | Native Linux checked only with the Nyx environment (Ubuntu 24.04, numpy 2.3.5) |
| GPU | NVIDIA RTX 4060 Ti 8 GB | Used for rendering; physics runs on the CPU by default. Not needed for the core and Mock |
| Python | 3.12 (uv venv) for the simulator | Core, Mock and contract tests: Python 3.11 or newer, standard library only |
| Simulator | genesis-world 1.5.0, torch 2.11.0 (cu128) | Pinned in the `sim` extra |
| Docker | Docker with the NVIDIA Container Toolkit | Images are built locally and not distributed |
| ROS 2 | Jazzy, inside Docker | See [docs/ros2.md](docs/ros2.md) |
| Ray tracer | LuisaRender built from source, CUDA, OptiX | [docs/manual.md](docs/manual.md) §5.5 |

Other environments are untested. Verified versions are in [docs/manual.md](docs/manual.md) §2.1.
CI (`.github/workflows/ci.yml`) is configured to run ruff, the core tests on Python 3.11 / 3.12 and
the GPU-free test suite (`.[dev,test]`) on Python 3.12 / 3.13.

## Quick start

### 1. Core and Mock (no GPU)

COARIA is installed from a clone (editable install). It is not published on PyPI, and a wheel alone does not work, because the code reads `configs/` and `assets/` from the repository root.

```bash
git clone https://github.com/tomson784/coaria.git coaria
cd coaria
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[dev]'
coaria --version
coaria run --config configs/mock.toml
python -m pytest -q tests/test_contract.py tests/test_machine_contract.py tests/test_cli.py
```

- With only `[dev]`, tests that need NumPy, trimesh or Genesis are skipped. Add `[test]` for the
  GPU-free suite (Python 3.12+), or use the simulator environment below for everything.
- The Mock is a simple joint-angle model for tests. Its RTF says nothing about Genesis, ROS 2 or
  rendering performance.

### 2. Simulator (Genesis)

```bash
uv venv --python 3.12 .venv
uv pip install --python .venv/bin/python torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128
uv pip install --python .venv/bin/python -e '.[dev,sim]'
source .venv/bin/activate   # the commands below assume the venv is active
export PYTHONPATH=src            # the docs run scripts from the repository root this way
python -m pytest -q    # full test suite (several minutes)

# start from a configuration file (layout, machines, field, material and method; docs/manual.md §4)
python scripts/simulate.py configs/sim/wheel_loader.toml
# one wheel-loader dig cycle (approach, crowd, curl, reverse, dump)
python scripts/run_dig.py --machine cad_wl --material soil
# four camera views (coarse rock)
python scripts/run_dig.py --machine cad_wl --material coarse_rock \
    --cameras side,front,chase,closeup --tag views
# loading a dump truck (two passes)
python scripts/run_truck_loading.py --machine cad_wl --truck cad_truck --cameras truck_side,bed,chase,overview
# backhoe; also cad_backhoe20, cad_dozer, cad_truck (`--motion kinematic` for the kinematic variant)
python scripts/run_site.py --machine cad_backhoe
# the machine just stands in the field (no demo motion; any of the four scripts takes --policy idle)
python scripts/run_site.py --machine cad_backhoe --policy idle --viewer --realtime
# multi-machine demo
python scripts/run_fleet.py --models cad --cameras overview,excavator,loader,follow_b
```

- `[sim]` also installs numba (0.68.1), used by the LiDAR ray casting against the machine
  and truck meshes (when `lidar_objects` is `scene` / `all`; without numba it falls back to
  NumPy with one warning, and the scans are slow)
  and by CPU kernels of the terrain, wheel support, kinematics, camera image post-processing and payload
  heap display (NumPy fallbacks; `COARIA_*_KERNEL=numpy` forces them).
- Results go to `outputs/<demo>/...` (`outputs/dig`, `outputs/truck`, `outputs/site`,
  `outputs/fleet`): `config.toml`, `report.json`, `log.csv`, videos and plots. `outputs/` is not
  tracked and demo videos are not part of the repository.
- Local-only machine descriptions that are not shipped can be registered through a gitignored
  manifest ([assets/README.md](assets/README.md)).

### 3. Docker

```bash
export COARIA_UID=$(id -u) COARIA_GID=$(id -g)
C="docker compose -f docker/compose.yaml -f docker/compose.wsl.yaml"   # WSL2; on Linux use compose.yaml only (untested)
$C build && $C run --rm coaria                                         # pytest
$C run --rm coaria python scripts/run_dig.py --field river --quality fast --cameras side
```

| Image | Purpose |
|---|---|
| `coaria:dev` (`docker/compose.yaml`) | Simulator and tests |
| `coaria:ros2-jazzy` (`scripts/ros2_docker.sh build`) | ROS 2 bridge with the Mock backend |
| `coaria:ros2-genesis` | ROS 2 bridge with Genesis |
| `coaria:ros2-mio` | ROS 2 with machine I/O profiles and sensors |
| `coaria:ros2-ext-topics` | external topic bridge |

The images contain the Python environment only; the source and `assets/models` are mounted at run
time ([docs/manual.md](docs/manual.md) §2.5). Do not distribute the images.

### 4. ROS 2 bridge (Docker, Mock backend)

```bash
scripts/ros2_docker.sh build     # image coaria:ros2-jazzy
scripts/ros2_docker.sh shell     # shell with ROS 2 sourced, inside the container
python3 -m coaria.adapters.ros2.bridge --mode ros2_realtime   # inside the shell
```

Topics, Genesis backends and lockstep: [docs/ros2.md](docs/ros2.md); benchmarks: [docs/ros2_measurements.md](docs/ros2_measurements.md). The bridge
starts only in the simulation ROS domain (`ROS_DOMAIN_ID` 42 by default, discovery `LOCALHOST`).

## Architecture

```mermaid
flowchart LR
  subgraph ROS2["ROS 2 side (planning, rule-based control, tracking)"]
    P["Planner / rule-based"]
  end
  subgraph Policy["Policies (replaceable)"]
    S["Scripted policies<br>dig, load"]
    V["VLA / LeRobot<br>(not implemented)"]
  end
  subgraph Core["COARIA core (no Genesis / ROS / torch)"]
    C["Observation / Action contract<br>MachineCommand / MachineFeedback<br>time, epoch, sequence, expiry"]
    R[Fixed-tick runner]
  end
  subgraph Backends["Backends (replaceable)"]
    G["Genesis<br>wheel loader, backhoe, dozer, truck, fleet"]
    M[Mock]
    RP["Replay<br>(not implemented)"]
  end
  T["TerrainCore<br>T0 height field + ledger"]
  W[Render worker]
  P -. ROS 2 adapter .-> C
  S --> C
  V -.-> C
  C --> R --> G & M
  R -.-> RP
  G --> T
  G -- state snapshot --> W
  W -- images with acquisition time --> G
```

- What is shared is the meaning of observations and commands, and the time and frame contract,
  not the transport.
- Simulation-only `step` / `reset` are not part of the shared contract.
- Terrain defaults to T0; the scene is never rebuilt every frame, only changed tiles are updated.
- Details: [docs/architecture.md](docs/architecture.md), [docs/algorithms.md](docs/algorithms.md).

## Documentation

The documents are in English and Japanese: each English file `foo.md` has a Japanese version
`foo.ja.md` (this file and [README.ja.md](README.ja.md), for example).
Index: [docs/README.md](docs/README.md).

Where to start: [docs/README.md, "Where to start"](docs/README.md#where-to-start) gives a reading
order for running the demos, bringing in your own machine, extending the terrain or backends, and connecting to ROS 2.

| Document | Contents |
|---|---|
| [docs/manual.md](docs/manual.md) | Usage (with screenshots), all options, Python API, outputs, environment setup |
| [docs/architecture.md](docs/architecture.md) | Overall structure |
| [docs/algorithms.md](docs/algorithms.md) | Terrain, drive, policy and camera algorithms |
| [docs/references.md](docs/references.md) | References: algorithm sources (AGX Terrain, OPERA, standard methods) |
| [docs/interface_contract.md](docs/interface_contract.md) | Observation and command contract (provisional) |
| [docs/machine_io.md](docs/machine_io.md) | Machine I/O profiles and sensor suites (provisional) |
| [docs/ros2.md](docs/ros2.md), [docs/ros2_sensors.md](docs/ros2_sensors.md), [docs/ros2_measurements.md](docs/ros2_measurements.md) | ROS 2 adapter; cameras, depth and LiDAR; measurement records |
| [docs/ext_topics_bridge.md](docs/ext_topics_bridge.md) | Extension: external topic bridge (SIM only) |
| [docs/rtf_matrix.md](docs/rtf_matrix.md), [docs/realtime_performance.md](docs/realtime_performance.md) | Real-time factor measurements and conditions |
| [docs/terrain_materials.md](docs/terrain_materials.md) | How soil, crushed stone and rock are simulated: which parts are physics, COARIA's own simple models, or display only (screenshots) |
| [docs/genesis_vs_original.md](docs/genesis_vs_original.md) | What is standard Genesis and what COARIA adds |
| [docs/dynamics_scope.md](docs/dynamics_scope.md) | What the dynamic and kinematic variants simulate, how they differ from a real machine, which to use |
| [docs/contacts.md](docs/contacts.md) | Which bodies collide with which, per variant; excavator truck clearance; contact monitor |
| [docs/demo_motion.md](docs/demo_motion.md) | Where the code that moves the demo machines lives (policies, phases, driving) |
| [docs/granular_entities.md](docs/granular_entities.md) | Experimental MPM / PBD entities (opt-in) |
| [docs/extending/tutorial_own_machine.md](docs/extending/tutorial_own_machine.md) | Tutorial: bring in your own machine (machine package) |
| [docs/extending/README.md](docs/extending/README.md) | Adding machines, materials, policies, backends |

## Project status and roadmap

COARIA is at an early research stage (version 0.1.0, unreleased). The plan (milestones M1–M5) is
in [DEVELOPMENT_ROADMAP.md](DEVELOPMENT_ROADMAP.md). Changes by version are in
[CHANGELOG.md](CHANGELOG.md).

> **Demos and samples** (scripted policies, machine motions, the multi-machine scenario, ROS 2
> samples) exist to check physics and rendering and to introduce COARIA. They are not reference
> implementations; task planners and controllers are meant to be built by users through the ROS 2 or
> Genesis APIs.

COARIA has been developed with AI assistance (Claude Code); commits carry `Co-Authored-By`
trailers.

## Contributing, security, conduct

- [CONTRIBUTING.md](CONTRIBUTING.md): fork and pull request, tests and ruff, design decisions, DCO sign-off.
- [SECURITY.md](SECURITY.md): report vulnerabilities privately.
- [CODE_OF_CONDUCT.md](CODE_OF_CONDUCT.md).

## Citing

See [CITATION.cff](CITATION.cff).

## Machine models

- All machine models shipped with COARIA are **fictional machines made for simulation demos**:
  the CAD models in `assets/models` (including the belt conveyor). They do not represent any
  real product or model and are not associated with any manufacturer.
- Their dimensions, masses, centres of mass, inertias, joint ranges, torque and speed limits, and
  hydraulic, track and wheel parameters are approximate or assumed values.
- What the kinematic and dynamic variants simulate, and how they differ from a real machine, is
  summarised in [docs/dynamics_scope.md](docs/dynamics_scope.md).
- Machine descriptions loaded from a local manifest are not part of COARIA.

## License

COARIA is licensed under the [Apache License 2.0](LICENSE). This covers the code, the
documentation, the images and the machine models in `assets/models` (see [NOTICE](NOTICE)).

- Dependencies (Genesis, PyTorch and others) keep their own licenses and are not redistributed in
  this repository. Docker images are not distributed (some dependencies of Genesis have
  copyleft or restrictive terms).
- A trademark search for the name "COARIA" has not been done.
