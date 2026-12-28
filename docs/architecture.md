# COARIA architecture

English | [日本語](architecture.ja.md)

COARIA (Construction Operations Architecture for Robotics Integration and Autonomy) is a foundation for automating construction machines with robotics methods. This document summarizes how the code is organized and how it runs, for people who will read it or change it. The formulas of the algorithms are in [algorithms.md](algorithms.md).

- Version covered: `coaria` 0.1.0, contract `INTERFACE_VERSION = "0.4.0"` (provisional).
- How this was checked: written by reading the source (`src/coaria/**`, `scripts/run_*.py`, `configs/`, `docker/`). Most numbers are measured values (mostly one run each).
- Terms: "provisional" means a value or convention that has not been agreed with the real-machine integrator, or has not been compared with a real machine.
- The split between standard Genesis features and COARIA's own parts is in [genesis_vs_original.md](genesis_vs_original.md).
- How soil, crushed stone and rock are represented (height field, rigid grains, conveyor, truck bed, display-only parts) is in [terrain_materials.md](terrain_materials.md) (with screenshots).

## Contents

<!-- toc:start -->
- [1. Goals and approach](#1-goals-and-approach)
- [2. Layers and dependency rules](#2-layers-and-dependency-rules)
  - [2.1 Package list](#21-package-list)
  - [2.2 Dependency direction](#22-dependency-direction)
- [3. Contracts](#3-contracts)
  - [3.1 Type list](#31-type-list)
  - [3.2 Commands at two levels](#32-commands-at-two-levels)
  - [3.3 Time, expiry and sequence](#33-time-expiry-and-sequence)
  - [3.4 Separating ground truth](#34-separating-ground-truth)
- [4. Backend](#4-backend)
- [5. Main loop](#5-main-loop)
  - [5.1 Rates](#51-rates)
  - [5.2 One control step of `genesis_wl`](#52-one-control-step-of-genesis_wl)
  - [5.3 `genesis_site` and `genesis_fleet`](#53-genesis_site-and-genesis_fleet)
- [6. Processes and threads](#6-processes-and-threads)
- [7. Data flow](#7-data-flow)
  - [7.1 Digging (`genesis_wl`, sync rendering)](#71-digging-genesis_wl-sync-rendering)
  - [7.2 Volume ledger](#72-volume-ledger)
- [8. Renderers](#8-renderers)
  - [8.1 Versions](#81-versions)
  - [8.2 Rasterizer (default)](#82-rasterizer-default)
  - [8.3 Render settings (`rendering/quality.py`)](#83-render-settings-renderingqualitypy)
  - [8.4 Ray tracer (LuisaRender, `--renderer raytracer`)](#84-ray-tracer-luisarender---renderer-raytracer)
  - [8.5 Nyx (experimental)](#85-nyx-experimental)
  - [8.6 Other](#86-other)
- [9. Configuration and entry points](#9-configuration-and-entry-points)
  - [9.1 Configuration](#91-configuration)
  - [9.2 Entry points](#92-entry-points)
  - [9.3 Docker](#93-docker)
- [10. Output locations](#10-output-locations)
- [11. Machine-level drive and ROS 2](#11-machine-level-drive-and-ros-2)
  - [11.1 Driving the Genesis wheel loader with MachineCommand](#111-driving-the-genesis-wheel-loader-with-machinecommand)
  - [11.2 ROS 2 adapter (`src/coaria/adapters/ros2`)](#112-ros-2-adapter-srccoariaadaptersros2)
  - [11.3 Setpoint tracking (`coaria.control`)](#113-setpoint-tracking-coariacontrol)
- [12. Not verified and limitations](#12-not-verified-and-limitations)
<!-- toc:end -->

## 1. Goals and approach

- The simulation uses a contract (rules for commands, observations and time) of the same form as a real machine. Because the contract is the same, connecting to a real machine is also possible.
- Planners, rule-based algorithms and tracking control toward setpoints are expected to live on the ROS 2 side (DEVELOPMENT_ROADMAP.md).
- The core does not depend on Genesis, ROS 2, LeRobot, torch or numba. The Backend and the Policy can each be replaced.
- Work feasibility, running in real time, and the photorealism and variety of camera images take priority over exact soil physics.

```mermaid
flowchart LR
  subgraph ROS2["ROS 2 side (planner, rule-based, tracking control)"]
    plan[Planner / work procedure] --> track[Tracking control toward setpoints]
  end
  subgraph SIM["COARIA (simulator)"]
    drive[Drive model<br/>engine, hydraulics, traction] --> phys[Physics<br/>Genesis + T0 terrain]
    phys --> fb[MachineFeedback]
  end
  REAL["Real-machine ECU (electronic control unit)<br/>(integrator side, not included)"]
  track -- MachineCommand --> drive
  fb -- quantities available on a real machine --> track
  track -. same MachineCommand .-> REAL
```

## 2. Layers and dependency rules

### 2.1 Package list

| Package | Role | External libraries |
|---|---|---|
| `coaria.core` | Contract types (`Stamp`, `Observation`, `Action`, `MachineSchema` / `MachineCommand` / `MachineFeedback`, `JointDrive` / `JOINT_MODES` of joint commands), machine I/O profiles (`machine_io.py`: `ActuationProfile`), sensor suites (`sensors.py`), renamed names and their deprecated aliases (`naming.py`), protocols (`RobotBackend`, `SimulationBackend`, `CommandSimBackend`, `Policy`), configuration, direct-run loop | Standard library only (no NumPy either) |
| `coaria.machines` | Machine-level drive models (`wheel_loader.py`: engine, hydraulics, traction), machine I/O names (`wheel_loader_io.py`, `site_machine_io.py`), machine packages (`package.py`: `$COARIA_MACHINE_PATH`, kind `custom` included), the machine-package check tool (`check.py`, `check_custom.py`) | Standard library only. Only the check tool (`python -m coaria.machines.check`) uses NumPy |
| `coaria.joint_io` | Conversion into joint-level commands (`ConvertingBackend`; ROS 2 `--joint-converter`) | Standard library only |
| `coaria.machine_io` | Machine I/O: RAW profiles, simulation of sensor suites, `MachineIoBackend` ([machine_io.md](machine_io.md)) | Standard library only (PyYAML lazily imported only by the file loader) |
| `coaria.terrain` | T0 height-field terrain and ledger (`heightfield.py`), payload in the truck bed (`vessel.py`) | NumPy (numba lazily imported; NumPy without it) |
| `coaria.robots` | Machine descriptions (URDF generation and normalization, dimensions, kinematics, suspension) | NumPy (numba lazily imported; trimesh / fast_simplification are lazily imported only when generating CAD models) |
| `coaria.policies` | Scripted policies (digging, truck loading, excavator, bulldozer, dump truck) | NumPy |
| `coaria.rendering` | Render settings (renderer × quality), camera image post-processing, terrain display colors, LiDAR | NumPy (numba lazily imported; NumPy without it. PIL only for JPEG) |
| `coaria.backends` | Mock and Genesis Backends, rendering setup, render worker | NumPy, trimesh. Genesis, numba and the particle patch's torch are lazily imported |
| `coaria.backends.parts` | Parts shared by the Genesis Backends: `util` (small helpers), `unit` (protocols of a machine unit, §4), `tool` (one tool's interaction with the T0 terrain), `grain_pool` (rigid grain pool), `pool_scene` (grain pool and tool proxies in a scene), `grain_sources` (grains from a blade and from a tipped bed), `scene_draw` (display meshes), `wheel_support` (wheel support boxes), `loader_dynamics` / `loader_kinematics` (dynamic / kinematic wheel loader), `truck_body` (dump truck rigid body), `truck_bed` (material into and out of a truck bed), `taps` (what the sensors of a suite measure on a machine) | NumPy, trimesh. Genesis and numba are lazily imported |
| `coaria.control` | Setpoint tracking (`TargetTracker`: the 4 `Action` values → `wheel_loader/0.1` inputs), short rule sequences (`RaiseLowerPolicy`), implement sequences (`FrontSequencer` / `make_sequencer`), path following (`PurePursuit` / `PathFollowerParams`). §11.3 | Standard library only |
| `coaria.adapters` | Connections to the outside. ROS 2 SIM bridge and nodes (`adapters/ros2`, §11.2). Recordings for LeRobot datasets (`adapters/lerobot`) | ROS-free: `config`, `scene_config`, `buffers`, `backend`, `convert`, `camera_encode` / `camera_out`, `topic_map`, `tick_profile`, `shm` / `shm_host`. rclpy and `coaria_msgs`: `mapping` and the nodes (`bridge`, `scene_bridge`, `tracker`, `planner`, `machine_io/`, `samples/`, `ext_topics/`) |
| `scripts/` | Entry points for running, measurement, calibration and video making | Various |

### 2.2 Dependency direction

```mermaid
flowchart TD
  scripts[scripts/run_*.py] --> backends
  scripts --> policies
  cli[coaria.cli] --> backends
  cli --> core
  cli --> policies
  adapters[coaria.adapters.ros2] --> core
  adapters --> control
  adapters -. bridge only .-> ros[(rclpy / coaria_msgs)]
  control[coaria.control] --> core
  control --> machines
  backends --> core
  backends --> machines
  backends --> terrain
  backends --> robots
  backends --> rendering
  backends -. lazy import .-> genesis[(Genesis 1.5.0)]
  policies --> core
  policies --> robots
  policies --> machines
  robots --> terrain
  robots -. lazy import .-> machines
  machines --> core
  terrain --> numpy[(NumPy)]
  rendering --> numpy
```

The figure below is a schematic that draws the same rules as nested layers. An outer layer can import an inner layer, but not the other way around (the exceptions below are not drawn).

![Layers and dependency direction. Inner layers have fewer dependencies](images/architecture/layers.png)

*Schematic. From the inside: "standard library only", "only NumPy at import time (trimesh, PIL and numba are loaded when used)", "Backend (Genesis is lazily imported)", "ROS 2 adapter". torch is lazily imported only by the particle patch (`backends/genesis_granular.py`). LeRobot is not imported. How it is made: `scripts/docs_figures/architecture.py` (`fig_layers`).*

Rules:

- `core`, `machines`, `joint_io`, `machine_io`, `terrain` and `policies` do not import Genesis, ROS, torch or LeRobot. `core`, `machines` (except the check tool), `joint_io` and `machine_io` do not use NumPy either. `terrain`, `robots` and `rendering` use NumPy and optional numba (lazily imported; NumPy without it).
  - `tests/test_machine_contract.py` checks that numpy, genesis, torch, rclpy and lerobot are not loaded after importing `coaria.core.machine`, `coaria.machines.wheel_loader` and `coaria.backends.mock_machine`.
- `coaria.control` uses the standard library only (no NumPy either). `tests/test_target_tracking.py` checks that torch, genesis, rclpy and numpy are not loaded after the import.
- The ROS-free modules of `coaria.adapters.ros2` (table in §2.1) do not import rclpy. They can be tested without ROS.
- Genesis is imported inside the Backend, when it is used. `import coaria` alone does not need Genesis.
- The provisional command and state types of the site scene (`SiteDriveCommand`, `SiteJointCommand`, `SiteState`) are in `coaria.robots.site_commands` (standard library only). `coaria.policies.site_scripts` uses them without importing `backends`. They are different types from the core `MachineCommand`.
- Exception: the machine-package check tool (`coaria.machines.check`, `check_custom`) imports `backends`, `policies`, `adapters.ros2.samples` and others when used. `robots/clearance.py` lazily imports `rendering.lidar_objects` to read meshes. `robots/packaged.py` lazily imports `backends.site_physical` for the crawler parameters of a machine package.
- ROS 2 is an external Adapter. The physics loop does not wait for publish / spin / image conversion (CLAUDE.md).

## 3. Contracts

Details are in [interface_contract.md](interface_contract.md). This section shows only the structure.

### 3.1 Type list

| Type | Location | Contents |
|---|---|---|
| `Stamp(ns, domain, epoch)` | `core/contracts.py` | Integer ns, clock domain (`SIM` / `ROS` / `REPLAY` / `STEADY`), reset identifier |
| `RobotState` | same | Vehicle speed [m/s], articulation angle, boom angle, bucket angle [rad] |
| `SensorFrame` | same | Name, acquisition time, frame_id, encoding, shape, dtype, device, payload (descriptor only; no ownership management) |
| `Observation` | same | `stamp`, `state`, `sensors`, `machine` (`MachineFeedback`, optional) |
| `Action` | same | 4 high-level setpoints (target vehicle speed, target articulation angle, target angular velocities of boom and bucket) and `stamp`, `valid_until_ns`, `sequence` |
| `MachineSchema` / `ChannelSpec` | `core/machine.py` | Per-machine-type input and output channels (name, unit, range, release value, discrete values) and `fallback` |
| `MachineCommand` | same | Machine-level command (pedals, levers, switches; normalized). Values in schema order |
| `MachineFeedback` | same | Quantities available on a real machine, `command_state` (`NO_COMMAND` / `ACTIVE` / `EXPIRED`), last accepted sequence, inputs in effect |
| `Capabilities` | `core/contracts.py` | Backend name, whether it is a simulation, whether step / reset are available, devices (`devices`), sensor names, where the values come from (`state_source`, default `"ideal"`) |

### 3.2 Commands at two levels

| Level | Type | Used where | Status |
|---|---|---|---|
| High-level setpoints | `Action` (4 values) | Scripts in `coaria.policies`, learning | Works with the Genesis WL, Mock and the multi-machine demo |
| Machine level | `MachineCommand` (`wheel_loader/0.1`) | From the ROS 2 side tracking control to the simulator / real machine | Works with `MockMachineBackend` and the Genesis WL (`control_mode="machine"`, §11.1). The RAW profiles of machine I/O (`coaria.machine_io`) use the same type |
| Joint level | `MachineCommand` (`<model>_joints/0.1`; one angular velocity per driven joint) | From ROS 2 `--joint-converter` (`coaria.joint_io`) to the joints, without a drive model | Works with the Genesis WL (`control_mode="joint"`) and the machines of `genesis_site` (`site_joint.SiteJointBackend`) |

The tracking control that turns setpoints into machine-level commands is `coaria.control.TargetTracker` (§11.3). The ROS 2 tracker node and the direct path without ROS use the same one.

### 3.3 Time, expiry and sequence

The receiver checks all of the following (`Action.valid_at`, `core.machine.validate_command`).

- `stamp.domain` and `stamp.epoch` match the receiver's clock.
- `stamp.ns <= now.ns < valid_until_ns` (the expiry is exclusive).
- `sequence` is greater than the previously accepted value.
- At the machine level: the schema ID matches, and values are within range, finite, and in the set of discrete values. Out-of-range values are not clamped; they are rejected with `ValueError`.

The epoch increases by one at every `reset`. Commands and images from the previous epoch are discarded.

On expiry:

| Backend | Behavior |
|---|---|
| `mock`, `genesis_wl` (Action) | Sets the vehicle speed target to 0 and holds the work equipment at its current target |
| `mock_machine`, `genesis_wl` (`control_mode="machine"`) | Uses the schema `fallback` (release values + `service_brake = 1` + `direction = 0`) and returns `EXPIRED` |
| `TargetTracker` (setpoints) | Vehicle speed 0 + brake; articulation and work equipment held at the current angles |

### 3.4 Separating ground truth

- Only `Observation` is passed to the policy. Ground truth that is not available on a real machine (exact soil volume, terrain, true pose) is not included.
- Ground truth is in each Backend's `GroundTruth` (`genesis_wl.GroundTruth`, `site_unit.SiteGroundTruth`) and is read with `ground_truth()`. It is used for logs, evaluation and plots.
- "Known scenario values" used by policies (pile position, truck position, calibrated boom angle for digging, and so on) are passed at construction time as a plan that is known before the work. They are not per-step ground truth.
- The depth used in rendering is used only to draw the sky and haze, and is not put into `Observation`.

## 4. Backend

| Name | Location | Physics | Command | Terrain | Rendering |
|---|---|---|---|---|---|
| `mock` | `backends/mock.py` | None (toy state transitions) | `Action` | None | None |
| `mock_machine` | `backends/mock_machine.py` | None. Drive model (`machines.wheel_loader`) + point-mass velocity + integration of joint angles | `MachineCommand` | None | None |
| `genesis_wl` | `backends/genesis_wl.py`, `backends/wl_scene.py` | One wheel loader, with a parked dump truck if wanted: a `machine_scene` with one machine. The ray tracer and Nyx run in a scene of their own (`backends/wl_own_scene.py`). The default dynamic variant (`motion="dynamic"`): Genesis rigid bodies (wheel loader, wheel support boxes, grain pool, truck box). The kinematic variant (`motion="kinematic"`) sets the body and joint poses directly from the commands. There is also an experimental particle patch (`granular`, [granular_entities.md](granular_entities.md)) | `Action`, `MachineCommand` (`control_mode="machine"`, §11.1), joint commands (`control_mode="joint"`) | T0 | sync / async (worker) / deferred |
| `genesis_site` | `backends/genesis_site.py`, `backends/site_scene.py` | One excavator, dozer or dump truck: a `machine_scene` with one machine. The ray tracer and Nyx run in a scene of their own (`backends/site_own_scene.py`). The default dynamic variant (`motion="dynamic"`): Genesis rigid bodies (`backends/site_physical.py`). No machine physics in the kinematic variant (`motion="kinematic"`; Genesis renders, and steps only for the rigid grain pool or particles) | Provisional `SiteDriveCommand` (`robots/site_commands.py`). Per-joint commands (`SiteJointCommand`) in `backends/site_joint.py` | T0 + rigid grains (default of `run_site.py`; `--grains 0` for T0 only) | sync / deferred / split |
| `genesis_fleet` | `backends/genesis_fleet.py`, `backends/fleet_scene.py` | An excavator, a wheel loader and two dump trucks: a `machine_scene` with four machines, on the ground and between the walls of the quarry. The ray tracer and Nyx run in a scene of their own (`backends/fleet_own_scene.py`). The dump trucks are always Genesis rigid bodies; the excavator and the wheel loader too in the default dynamic variant (`motion="dynamic"`; `backends/site_physical.py`, `backends/fleet_physical.py`), while `motion="kinematic"` moves both kinematically. Rigid grains by default | Excavator: provisional `SiteDriveCommand`. Wheel loader: `Action`. Dump trucks: wheel speeds (`SiteJointCommand`) | T0 (shared) + rigid grains (`--grains 0` for T0 only) | sync / deferred |
| `machine_scene` | `backends/machine_scene.py` | Any number of named machines, each with its own motion model. The machines in the default dynamic motion model are Genesis rigid bodies in a scene for physics only (`backends/scene_physics.py`, on the CPU by default, on the GPU with `device="gpu"`); the pictures come from a scene of their own (`backends/scene_view.py`). Rigid grains are optional and shared by all machines (`backends/scene_grains.py`). Experimental: one machine can turn material into particles, on the GPU (`backends/scene_particles.py`). Each machine can have LiDARs and a sensor suite (`backends/scene_sensors.py`). A belt conveyor is optional (`backends/parts/conveyor.py`). With only kinematic machines and without grains, particles, cameras and viewer, Genesis is not loaded | Joint-level `MachineCommand` for each machine | T0 (shared) | sync / deferred / split |

Notes:

- `genesis_wl` satisfies the `RobotBackend` / `SimulationBackend` protocols (`connect`, `disconnect`, `observe`, `send_action`, `reset`, `step`). `genesis_site` and `genesis_fleet` are demo simulators and do not have the form of these protocols (`SiteSimulator.send/step`, `FleetSimulator.step`).
- Machine units: a unit (`backends/parts/unit.py`) holds one machine: its pose, joints, command targets, tool pose and, in the dynamic variant, its simulated body. The host (`MachineScene`; with a scene of their own `OwnSceneLoader`, `OwnSceneSite`, `OwnSceneFleet`) holds the rest (terrain, grains, particles, bed load, sensors, `scene.step`, clock) and passes the terrain to the unit.
  - `genesis_wl`: the one unit of its `MachineScene`: `KinematicLoader` or `DynamicLoader` (`parts/loader_kinematics.py`, `parts/loader_dynamics.py`).
  - `genesis_site`: the one unit of its `MachineScene`: `KinematicSiteUnit`, `CrawlerUnit` or `TruckUnit`, chosen by `make_site_unit` (`backends/site_unit.py`).
  - `genesis_fleet`: the four units of its `MachineScene`: the excavator and the dump trucks (`TruckUnit`) from `make_site_unit`, the wheel loader as `KinematicLoader` or `PhysicalLoader` (`backends/fleet_physical.py`).
  - `machine_scene` (`MachineScene`): `PhysicalLoader` or `KinematicLoader` for wheel loaders and `make_site_unit` for all others, one `SceneMachine` each.
- Machine types:
  - Wheel loader: `cad_wl` (assets/models). Your own local machine models (models that are not distributed; in Docker the folder is set with `COARIA_LOCAL_ASSETS`) can also be used ([machine_io.md](machine_io.md) §11).
  - Machines of the site scene (`genesis_site`): `cad_backhoe` / `cad_dozer` / `cad_truck`, and the 20 t `cad_backhoe20` (converted from MJCF). Both motion models are described in [algorithms.md §6](algorithms.md#6-excavator-bulldozer-and-dump-truck-kinematic-and-dynamic-motion-models).
  - Dump truck: `cad_truck` (assets/models; dimensions in `robots/dump_truck.py`).
  - Machine packages: a machine from outside the source tree (URDF and `coaria_machine.toml`) is added with `$COARIA_MACHINE_PATH` or the scripts' `--machine-file` (`machines/package.py`). The kinds are excavator, dozer, wheel_loader, dump_truck, and `custom` for a machine with its own mechanism. The format is in [extending/machine_package_format.md](extending/machine_package_format.md), the procedure in [extending/tutorial_own_machine.md](extending/tutorial_own_machine.md).
- Dynamic variant of the `genesis_site` machines: it covers `cad_truck` (wheels, suspension, hinged bed) and `cad_backhoe` / `cad_backhoe20` / `cad_dozer` (crawlers supported by rollers, joints with torque limits), plus machine packages of the crawler kinds (excavator, dozer, custom) and of dump trucks (`site_physical.is_physical_site_machine`). Specifying `dynamic` for other machine types is an error. The T0 tool reaction force is applied to the tool link only as a force that resists the motion. The torque limits and other values are provisional.
- Per-joint commands: `site_joint.SiteJointBackend` receives the angular velocities of the driven joints and of the left and right tracks / wheels. It covers `cad_backhoe` / `cad_backhoe20` / `cad_dozer` / `cad_truck` and machine packages of the kinds that run in `genesis_site`. It is used from the ROS 2 Adapter (`adapters/ros2/backend.py`).
- The CLI (`coaria run`) can use only `mock`. `configs/genesis.example.toml` and `configs/real.example.toml` are design examples; `RunConfig` rejects anything other than `mock`.

## 5. Main loop

### 5.1 Rates

| Item | Default | Setting |
|---|---|---|
| Physics | 100 Hz (`dt = 0.01 s`, Genesis substeps 2) | `physics_hz`, `substeps` |
| Control (policy) | 20 Hz (every 5 physics ticks) | Script `control_hz` |
| Global terrain relaxation, rock integration | 20 Hz | `terrain_hz` |
| Camera | 20 Hz | `camera_hz` / `--camera-hz` |

At construction time, it is checked that the physics rate divides 1e9 (because time is expressed in integer ns), and that the other rates divide the physics rate. The IMU rate exists only in `RunConfig`. LiDAR is fired at `lidar_hz` (default 10 Hz) of the Backends of the Mock (`mock_machine`), the Genesis wheel loader, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages.

The schematic below lists which processing happens how many times within 200 ms. The rate values are read from the `RunConfig` defaults.

![Schematic of the rates. Physics 100 Hz; control, terrain relaxation and camera 20 Hz](images/architecture/rates.png)

*Schematic. Each vertical line is one execution. Control, global terrain relaxation and camera happen together every 5 physics ticks. The gray dashed lines (IMU, LiDAR) are the `RunConfig` defaults, but this loop does not run them: the IMU of the sensor suite uses the rate written in the suite ([machine_io.md](machine_io.md) §5), and LiDAR uses the backends' own `lidar_hz` (above). How it is made: `scripts/docs_figures/architecture.py` (`fig_rates`).*

### 5.2 One control step of `genesis_wl`

`step(ticks)` runs the physics tick `ticks` times. Below is one tick of the default dynamic variant. The kinematic variant sets the body and joint poses directly from the commands and does not apply the terrain reaction:

```mermaid
flowchart TD
  A[Check command expiry<br/>None if expired] --> B[_apply_action<br/>joint position targets, wheel velocity targets]
  B --> C[_terrain_tick<br/>bucket pose → interact → local relaxation<br/>global relaxation on terrain_hz ticks<br/>reaction force to bucket_link]
  C --> D[_update_support<br/>move the support box of each wheel]
  D --> E{terrain_hz tick?}
  E -- yes --> F[GrainPool.update<br/>return rocks to height field / load]
  E -- no --> G
  F --> G[scene.step<br/>Genesis rigid bodies]
  G --> H[tick += 1]
  H --> I{camera period?}
  I -- sync --> J[update display meshes → render → image post-processing]
  I -- async --> K[snapshot to worker<br/>wait / skip]
  I -- no --> L[next tick]
```

After the last tick, in async mode the arrived frame is received (`poll`), and `observe()` is returned.

- Applying the command (`_apply_action`; the work is in the unit, `DynamicLoader.apply_action`):
  - Articulation: moves the target toward the target angle, within `steer_rate` (0.5 rad/s).
  - Boom and bucket: integrates the target angular velocity into a position target. The target does not go more than 0.1 rad beyond the joint (anti-windup).
  - Joints use Genesis position control (PD). Wheels use velocity control, and the target is ramped at 1.5 m/s². The wheel torque limit is `tractive_force / 4 × r`.
  - These values are provisional and are not machine values.
- With `control_mode="machine"`, `_apply_machine` is called instead of `_apply_action` (§11.1). With `"joint"`, it is `_apply_joint`.
- The simulated bodies and the drawn ones are in two Genesis scenes (§5.3, `machine_scene`). The backend runs the command, `_terrain_tick` and `_update_support` itself, and `MachineScene.advance` calls them in the order above. Without simulated bodies, grains, particles, cameras and viewer, Genesis is not loaded.
- With the ray tracer or Nyx (`wl_own_scene.OwnSceneLoader`), physics and pictures use one Genesis scene. The order is the same.
- The coupling between terrain and Genesis is a single external force (wrench). The pile is not a Genesis collider; only the wheels rest on the support boxes.

### 5.3 `genesis_site` and `genesis_fleet`

- `genesis_site` (`SiteSimulator.step`): the physics ticks of a `MachineScene` with one machine (`MachineScene.advance`, below), then the pictures if they are due.
- `genesis_site` with the ray tracer or Nyx (`site_own_scene.OwnSceneSite`): one Genesis scene for the physics and the pictures. Kinematic variant (`_tick_once`): integrate travel and joints → place the body on the height field → tool pose → `interact` → local relaxation → truck bed (dump truck cad_truck) → global relaxation at 20 Hz. With the rigid grain pool (default of `run_site.py`), the tool proxies are then moved and `scene.step` is called; without it, Genesis is not stepped. Rendering is done in the same process at the camera rate.
  - Dynamic variant (`_tick_dynamic`): tool and terrain at the pose of the last step → apply the reaction to the tool, turn the command into wheel / roller and joint targets → truck bed (dump truck) → global relaxation at 20 Hz → move the support boxes / plates → `scene.step` → read the machine's pose and joints.
- `genesis_fleet` (`FleetSimulator.step`, every control period): dispatch signals and policies (`FleetDirector` in `policies/fleet_demo.py`), which give the commands of the four machines → the physics ticks of a `MachineScene` (`MachineScene.advance`, below) → the pictures if there are cameras.
  - With the ray tracer or Nyx (`fleet_own_scene.OwnSceneFleet`): one Genesis scene for the physics and the pictures. The order within a tick depends on the motion model. Kinematic: truck wheel commands → `scene.step` → read truck poses → excavator → wheel loader. Dynamic: truck wheel commands → excavator → wheel loader → `scene.step` → read the state of all four. The truck beds are relaxed every 5 ticks.
- `machine_scene` (`MachineScene._tick`): the commands of all machines → each machine in the order of the configuration: motion, then its tool on the terrain (what it spills over a truck bed goes there) → the conveyor → the loads of the truck beds: pour, relaxation → global relaxation at 20 Hz, which leaves out the cells occupied by any tool → with dynamic machines, grains or particles: the plates under the tracks and the boxes under the wheels, the tool proxies and the cohesion of the grains, `scene.step`, then the poses are read, and at 20 Hz the grains at rest and the settled particles go back → clock → distance between machines at 10 Hz → rendering at the camera rate → sensor suites and LiDARs that are due. `SimClock` and the command rules (`CommandSlot`) are in `coaria.core`; `MachinePort` and `SceneBackend` (`core/interfaces.py`) describe the machine and the scene.

## 6. Processes and threads

- The default is one process. Policy, physics, terrain and rendering run in order on the same thread.
- Other things that run in parallel: real-time LiDAR scans (one worker thread per LiDAR, `backends/lidar_producer.py`), the threads of numba parallel kernels (`COARIA_LIDAR_MESH_THREADS`), and the C++ front-end of the ROS 2 bridge (optional, `--frontend cpp`; a separate process connected over shared memory). The `split` rendering of `genesis_site` only spreads the camera work over physics ticks, on the same thread.
- The async rendering of `genesis_wl` (`render_mode="async"`) adds one render worker process. Threads are not used for rendering.
  - Reasons: thread safety of Genesis / pyrender is not verified. An OpenGL context is bound to the thread that created it. With Python threads, CPU work does not run in parallel because of the GIL.
  - Launch: `python -m coaria.backends.wl_render_worker <fd>` is started with subprocess, and a socketpair is wrapped in a multiprocessing `Connection`. spawn (which re-imports the caller's main) and fork (which carries Genesis / GL state) are not used.
  - The worker has a display-only Genesis scene (the same URDF, rock meshes, background, cameras) and does not run physics. It starts with `gs.init(backend=gs.cpu)`.

```mermaid
sequenceDiagram
  participant P as Physics process
  participant SHM as Shared memory
  participant W as Render worker
  P->>W: settings, shared memory names (at startup)
  W-->>P: ready (after scene build and warm-up)
  loop camera period
    P->>SHM: terrain heights (only when the revision changed)
    P->>W: snapshot (qpos, rock poses, camera poses, stamp, epoch, seq)
    Note over P: physics moves ahead
    W->>SHM: RGB per camera (rendering + image post-processing)
    W-->>P: frame (seq, stamp, epoch, render time)
    P->>P: copy RGB and attach the acquisition-time stamp
  end
```

- At most one frame is in flight at a time. From sending a snapshot until the frame arrives, the shared memory belongs to the worker. Otherwise it belongs to the physics process. They never write at the same time.
- Two modes:

  | Mode | Setting | When the worker is busy at a camera period | Use |
  |---|---|---|---|
  | Wait | `render_wait=True`, `--render async` | Waits for the previous frame, then sends the next (no loss) | Learning, recording (lockstep) |
  | No wait | `render_wait=False`, `--render async-drop` | Skips that period (counted in `skipped`) | Real time (newest first) |

- The image stamp is the snapshot time (acquisition time). Frames arrive one render later, so at 20 Hz the observation is 50 ms old.
- The GPU-to-CPU readback is done inside the worker, and the data is copied through shared memory. It is not zero-copy.
- If the worker terminates abnormally, the next receive raises an exception. There is no automatic restart.
- There is also `--render deferred` (`render_mode="deferred"`; wheel loader, site scene and multi-machine), which only delays the readback in the same process. It is the default of `run_dig.py`, `run_truck_loading.py`, `run_site.py` and `run_fleet.py` (sync with `--viewer`; `run_fleet.py` has no viewer). The configuration objects (`GenesisWLConfig` and others) default to sync. Rendering is done inside the `step()` call (the control step, every camera period), and the readback that waits for the GPU to finish drawing is done at the next camera period (after the physics in between). How frames arrive (one render late, acquisition-time stamp, `flush_render`) is the same as `async`.
- The interactive viewer (`--viewer`) renders inside the physics loop.
- The ROS 2 SIM bridge is a separate process and uses threads (§11.2).

The schematic below compares how the physics process and the render worker spend time in sync rendering and in the two async rendering modes.

![Timelines of sync, wait mode and no-wait mode](images/architecture/async_render_timeline.png)

*Schematic. The horizontal axis is wall-clock time. Bar lengths are chosen for illustration and are not measured values. In wait mode (middle), physics waits for the previous frame (gray), so no frame is lost. In no-wait mode (bottom), camera periods during which the worker is rendering are skipped (×). In both, the image stamp is the time the snapshot was sent. How it is made: `scripts/docs_figures/architecture.py` (`fig_async_timeline`).*

## 7. Data flow

### 7.1 Digging (`genesis_wl`, sync rendering)

```mermaid
flowchart LR
  pol[Policy<br/>WheelLoaderDigPolicy /<br/>TruckLoadingPolicy] -- Action --> be[GenesisWheelLoaderBackend]
  be -- joint and wheel targets --> gs[Genesis rigid bodies]
  gs -- bucket pose --> ter[HeightfieldTerrain<br/>T0 ledger]
  ter -- reaction force, load weight --> gs
  ter -- cut_sink / spill_sink --> rocks["GrainPool<br/>rigid grains T1 (default)"]
  ter -- spill_sink --> vessel[VesselLoad<br/>truck bed]
  rocks -- grain and cohesion external forces --> gs
  gs -- wheel positions --> sup[Wheel support boxes]
  ter -- support surface --> sup
  sup --> gs
  ter -- tiles whose revision changed --> vis[WLVisuals<br/>debug mesh]
  vis --> cam[Camera<br/>rasterizer / ray tracer]
  cam --> cm[CameraModel<br/>image post-processing]
  gs -- joint angles, vehicle speed --> obs[Observation]
  cm -- SensorFrame --> obs
  obs --> pol
  ter -. GroundTruth .-> log[Logs, evaluation]
```

### 7.2 Volume ledger

Material is always recorded somewhere ([algorithms.md §1.1](algorithms.md#11-ledger)). The ledger is a volume balance of bulk (loose) volume in m³, not a mass balance: mass follows only through the material's bulk density.

```mermaid
flowchart LR
  hf[Height field<br/>ground_volume] -- cutting --> pay[Bucket load<br/>payload_volume]
  hf -- pushing --> hf
  pay -- spill, dump --> hf
  hf -- cut_sink --> dyn[Grain pool<br/>dynamic_volume]
  pay -- spill_sink --> dyn
  dyn -- landed, at rest --> hf
  dyn -- stayed in the bucket for a set time / settled --> pay
  pay -- spill_sink --> ves[Truck bed<br/>VesselLoad]
  hf -- outside the grid --> out[outside_volume]
```

## 8. Renderers

Images are drawn by the Genesis 1.5.0 rendering system. COARIA passes display meshes and camera poses to Genesis, and applies the camera image post-processing (not a projection model) to the rendered RGB. Which rendering is used is chosen with the render settings `--renderer` and `--quality` (`coaria.rendering.quality`).

### 8.1 Versions

| Item | Version | Basis |
|---|---|---|
| genesis-world | 1.5.0 | Pinned in `[sim]` of `pyproject.toml` |
| numpy | 2.5.5 | same |
| torch | 2.11.0 (cu128) | same |
| trimesh | 5.2.2 | same |
| numba | 0.68.1 | same (lazily imported; NumPy without it) |
| PyOpenGL | 3.1.10 | Version checked (Genesis dependency; not pinned in `pyproject.toml`) |
| fast_simplification | 0.2.0 | Pinned in `[test]` of `pyproject.toml` (Genesis dependency; decimation of CAD meshes) |
| LuisaRender | Same commit as the Genesis submodule, `ac034080`, built with CUDA 12.3 | Version checked. Outside the repository. Not in the Python dependencies |
| Mesa (WSL2 host) | 23.2.1 | Version checked ([manual.md §2.5](manual.md#25-running-with-docker)) |
| gs-nyx-plugin / gs-nyx | 0.1.12 (experimental, separate venv) | [§8.5](#85-nyx-experimental) |

### 8.2 Rasterizer (default)

- pyrender shipped with Genesis (`genesis/ext/pyrender`) draws with OpenGL. COARIA does not pass `renderer` to `gs.Scene`, so the Genesis default rasterizer is used (`render_setup.scene_kwargs` returns `{}`).
- Headless rendering uses EGL. In Genesis 1.5.0, `ext/pyrender/offscreen.py` uses `egl` on Linux when `PYOPENGL_PLATFORM` is not set (checked in the source).
- On WSL2, the Mesa d3d12 Gallium driver under EGL renders on the GPU.
  - In Docker, `docker/compose.wsl.yaml` passes `/usr/lib/wsl` and `/dev/dxg` and sets `LD_LIBRARY_PATH=/usr/lib/wsl/lib` and `GALLIUM_DRIVER=d3d12`. Without it, llvmpipe (CPU software rendering) is used and rendering is much slower ([realtime_performance.md](realtime_performance.md)).
  - NVIDIA EGL on native Linux is not verified.
- The cameras are Genesis debug cameras (`debug=True`). COARIA's terrain, payload and background are Genesis debug meshes (`scene.draw_debug_mesh`), and appear only in debug cameras.
- On the rendering side, some modules rely on Genesis 1.5.0 internals: `marker_inplace`, `prim_cull`, `context_sync`, `gl_context`, `gl_release`, `deferred_readback`, `split_render`, `render_setup` in `backends/`, and `_disable_marker_xray` (`parts/util.py`) and `EntityVisibility` (`parts/grain_pool.py`). What they rely on and what happens when it does not match is in [genesis_vs_original.md §4.2](genesis_vs_original.md#42-non-public-apis-and-reliance-on-genesis-behavior).

### 8.3 Render settings (`rendering/quality.py`)

| `--renderer` / `--quality` | Rendering | Lighting | Terrain color | Resolution | Image post-processing |
|---|---|---|---|---|---|
| `rasterizer` / `fast` (default) | Rasterizer | Genesis default lighting | No detail | 1x | None |
| `rasterizer` / `balanced` | Rasterizer | Sun (elevation 42°) + bluish ambient light | Detail | 1x | Light (no lens distortion) |
| `rasterizer` / `camera` | Rasterizer | same | Detail | Rendered at 2x and downscaled | Sky and haze from depth, lens distortion, chromatic aberration, JPEG |
| `raytracer` / `camera` | LuisaRender | Sun = distant sphere light, sky = emissive environment sphere | Detail | 1x | Same as rasterizer `camera` (no sky / haze from depth) |

- Choose the method with `--renderer` and the look with `--quality`, and override individual items with `--quality-set "supersample=1,sky_haze=0,camera_model=none"`. The ray tracer has only `camera` (`fast` / `balanced` with it are refused; without `--quality` it is `camera`). The old names `photo` / `raytrace` are deprecated aliases only during contract 0.4.x (`--quality camera`, `--renderer raytracer --quality camera`). `--no-shadow` turns off shadows in every setting.
- The settings change only the pixels and the render time. Physics, ledger, time and the shape of `Observation` do not change.
- `--randomize-camera` draws the image post-processing parameters per camera from ranges (reproducible with the seed; appearance only, not the camera pose or field of view). The ranges are provisional.
- Real-time guide (common scene, 640×360, one camera, one run each): `fast` and `balanced` are faster than real time, rasterizer `camera` is borderline, LuisaRender is slower than real time (rtf_est 0.2 to 0.4). The default stays `fast`.

### 8.4 Ray tracer (LuisaRender, `--renderer raytracer`)

- It is `gs.renderers.RayTracer` of Genesis 1.5.0; inside is LuisaRender's `LuisaRenderPy` (CUDA and OptiX path tracing). It cannot be installed with pip; it is built outside the repository and placed in `genesis/ext/LuisaRender/build/bin` ([manual.md §5.5](manual.md#55-ray-tracer---renderer-raytracer)).
- Even when physics runs on CPU, LuisaRender runs on CUDA (`render_setup._luisa_on_cuda`).
- The cameras are non-debug cameras and take `spp` (default 64) and `denoise` (OptiX denoising).
- The ray tracer draws neither debug meshes nor vertex colors. So `RayTraceMirror` (`backends/raytrace_mirror.py`) mirrors the terrain tiles, payload, truck-bed payload and background as LuisaRender deformable meshes. Colors are expressed as texels of a palette texture with 64 levels × 3 channels. Rigid bodies (URDF, rocks, ground) are drawn by the ray tracer as they are.
- OptiX: the WSL2 driver has no Linux `libnvoptix`. Four files are extracted from an NVIDIA Linux driver of the same series and placed in a local directory, which is specified with the environment variable `COARIA_OPTIX_DIR`. COARIA loads them first with absolute paths and `RTLD_GLOBAL` (`render_setup.preload_optix`). The files are not put in the repository and are not redistributed.
- Where OptiX is not available, `--renderer raytracer` stops with a `RuntimeError` that explains the reason.

### 8.5 Nyx (experimental)

Nyx is a Genesis plugin (`gs-nyx-plugin`), a Vulkan GPU path tracer. The wheel loader (`run_dig.py`, `run_truck_loading.py`), the scenes with one backhoe, bulldozer or dump truck (`run_site.py`: `cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck`) and the fleet (`run_fleet.py`) offer it with `--renderer nyx` (quality `balanced`, the default, or `camera`). The rasterizer stays the default renderer.

- **Environment**: native Linux and a GPU with the Vulkan ray tracing extensions. It cannot be used on WSL2 (the only visible device is llvmpipe, and Mesa dozen has no ray tracing extensions). The plugin needs numpy below 2.4 while COARIA pins 2.5.5, so it goes into a venv of its own. There is also a Docker image ([manual.md §2.6](manual.md#26-nyx-in-docker-experimental)).

  ```bash
  python3 -m venv ../venv-nyx
  ../venv-nyx/bin/pip install torch==2.11.0 --index-url https://download.pytorch.org/whl/cu128
  ../venv-nyx/bin/pip install genesis-world==1.5.0 gs-nyx-plugin==0.1.12 trimesh==5.2.2 networkx==3.7 \
      imageio==2.38.2 imageio-ffmpeg==0.8.2 matplotlib==3.11.2 pycollada==0.9.3 numba==0.68.1
  PYTHONPATH=src ../venv-nyx/bin/python scripts/run_dig.py --machine cad_wl --renderer nyx --cameras ego
  ```

- **Display meshes**: Nyx does not draw debug meshes. `NyxMirror` (`backends/nyx_mirror.py`, same `set` as `RayTraceMirror`) borrows one of the dynamic mesh slots that the plugin uses for fluid surfaces, shared by the terrain tiles, the loads and the scenery. Its number of triangles is fixed at build time; more raises `ValueError`.
- **Machine**: Nyx addresses the parts of a URDF by link name only and draws a link with several visuals incompletely, so every visual is passed as an instance of its own. The physics scene is unchanged (14 s of `cad_wl` digging, and the four machines of `run_site.py` and the fleet with kinematic motion, dynamic motion and the rigid grain pool: every logged column except the wall times, and the final terrain, equal those with the rasterizer). Colours are converted from sRGB to linear values.
- **Machines that are only drawn**: with `--motion dynamic` the display machine of `run_site.py`, and always most machines of the fleet, are in the Kinematic solver, but the plugin reads the rigid solver only. `NyxMirror` shows both as one. Rigid grains not in use are hidden below the floor.
- **Refused** (`ValueError`): particles, the viewer and depth cameras; for the wheel loader also kinematic motion, the rigid grain pool and `async` rendering; for `run_site.py` also `split` rendering.
- **Image time**: images are read at once even with `deferred`, so `frames` holds the image one camera tick newer than `deferred` with the rasterizer (its acquisition stamp is right).
- **Version and license**: it depends on plugin internals, so only 0.1.12 is accepted. No license statement was found in the PyPI packages of `gs-nyx` and `gs-nyx-plugin` 0.1.12. COARIA does not contain them; users install them. Do not distribute the Docker image with Nyx in it.
- **Look**: the sun intensity was set by eye and is provisional. A thin dashed black line can appear at the foot of a pile (presumably a shadow, because the drawn terrain lies 2 cm above the floor; not fixed).
- **Cache**: the plugin writes `__nyx_cache__/` into the working directory (134 MB here, in `.gitignore`). It is made again when deleted.
- **Environment variables**: in a shell that has sourced ROS 2, use `env -u LD_LIBRARY_PATH PYTHONNOUSERSITE=1` (and only `src` in `PYTHONPATH`), so that the ROS Python packages and libraries do not mix with the venv.
- **Not checked**: the ROS 2 bridge, other GPUs and drivers, `--device gpu`.

Measured (2026-12-26, Ubuntu 24.04, RTX 2080 Ti, driver 580.196.07, physics on the CPU, `cad_wl` digging soil, 640x360, `balanced`, `deferred`, one control step = 50 ms, no ROS, 13 s after the first second):

| Renderer | Cameras | LiDAR | RTF | Control step, median | of which render | Steps over 50 ms |
|---|---|---|---|---|---|---|
| nyx (16 spp) | ego | none | 1.10 | 45.3 ms | 13.7 ms | 32 % |
| nyx (16 spp) | ego | roof | 1.08 | 45.9 ms | 14.0 ms | 37 % |
| nyx (16 spp) | ego, chase | none | 0.89 | 55.7 ms | 24.0 ms | 72 % |
| rasterizer | ego | none | 1.16 | 43.2 ms | 8.4 ms | 27 % |
| rasterizer | ego | roof | 1.14 | 43.5 ms | 8.9 ms | 29 % |

RTF of the backhoes, the bulldozer and the dump truck (same PC, `run_site.py`, one ego camera, 60 rigid grains, crushed_stone, 640x360, `balanced`, `deferred`, no ROS or LiDAR, the first 10 s, one run each):

| Machine | kinematic, nyx | kinematic, rasterizer | dynamic, nyx | dynamic, rasterizer |
|---|---|---|---|---|
| `cad_backhoe` | 1.38 | 1.56 | 1.09 | 1.20 |
| `cad_backhoe20` | 1.25 | 1.34 | 0.99 | 1.08 |
| `cad_dozer` | 1.27 | 1.44 | 1.12 | 1.22 |
| `cad_truck` | 1.97 | 2.80 | 1.64 | 2.04 |

The 10 s of the truck are the approach only, before loading.

RTF of the fleet (same PC, `run_fleet.py`, backhoe, wheel loader and two dump trucks, 60 rigid grains, 640x360, `balanced`, `deferred`, no ROS, the first 20 s, one run each). The physics alone takes most of the control period, so neither renderer reaches 1:

| Cameras | kinematic, nyx | kinematic, rasterizer | dynamic, nyx | dynamic, rasterizer |
|---|---|---|---|---|
| 1 (ego_loader) | 0.83 | 0.91 | 0.63 | 0.71 |
| 4 (ego_loader, ego_excavator, ego_truck_a, overview) | 0.54 | 0.74 | 0.46 | 0.59 |

The render time alone is measured by `scripts/bench_render_methods.py` (static terrain) and `scripts/bench_nyx_mirror.py` (the whole mesh updated every frame).

### 8.6 Other

- Batch rendering (Madrona, `gs_madrona`) is not used (not verified).
- The order of rendering processing (display meshes → rendering → image post-processing) is in [algorithms.md §8](algorithms.md#8-rendering-pipeline).

## 9. Configuration and entry points

### 9.1 Configuration

| Configuration | Location | Contents |
|---|---|---|
| `RunConfig` | `core/config.py`, `configs/mock.toml` | Rates, step count and seed for Mock. Accepts only `[run]` |
| `GenesisWLConfig` | `backends/genesis_wl.py` | Machine type, material, rates, terrain and pile, motion model (`motion`), command level (`control_mode`), grain pool (`grain_pool`), cameras, render mode (`render_mode`), quality, LiDAR (`lidars`, `lidar_objects`), particle patch (`granular`, experimental), truck, provisional drive limits |
| `SiteConfig` | `backends/genesis_site.py` | Machine type, pile, conveyor, motion model (`motion`), grain pool (`grain_pool`), cameras, render mode (`render_mode`), LiDAR (`lidars`, `lidar_objects`), particle patch (`granular`, experimental) |
| `FleetConfig` | `backends/genesis_fleet.py` | Layout of the multi-machine demo, machine types (`excavator="cad_backhoe"`, `loader="cad_wl"`, `truck="cad_truck"`, `plant`), motion model (`motion`), grain pool (`grain_pool`), particles (`granular`, experimental), cameras, render mode (`render_mode`) |
| Scenarios | `backends/truck_scenario.py`, `backends/site_scenarios.py` | Layout and camera positions (demo values, not site data) |
| `WheelLoaderDriveParams` | `machines/wheel_loader.py` | Provisional drive model parameters |
| `RenderQuality` | `rendering/quality.py` | Render settings (one per renderer × quality) |
| `LidarPattern`, `LIDAR_MOUNTS` | `rendering/lidar_model.py`, `robots/lidar_mounts.py` | LiDAR presets (`generic16`, `generic32`) and mount (`roof`). Backend settings are `lidars`, `lidar_hz`, `lidar_pattern`, `lidar_objects` |

Script arguments map directly to these configurations.

### 9.2 Entry points

| Entry point | Backend | Contents |
|---|---|---|
| `coaria run` / `coaria benchmark` (`cli.py`) | `mock` | Round-trip check of the contract. Not a physics model |
| `scripts/simulate.py FILE` | Depends on the started script | Reads a configuration file (`configs/sim/`) and starts one of the `run_*.py` scripts below |
| `scripts/run_dig.py` | `genesis_wl` | One dig cycle of a wheel loader |
| `scripts/run_truck_loading.py` | `genesis_wl` | Truck loading (V-shape) |
| `scripts/run_site.py` | `genesis_site` | Excavator, bulldozer, dump truck (loaded by conveyor) |
| `scripts/run_fleet.py` | `genesis_fleet` | An excavator and a wheel loader load two dump trucks |
| `scripts/run_scene.py` | `machine_scene` | Any machines at any place (layout `free` of a configuration file) |
| `python -m coaria.machines.check <package>` | — | Check of a machine package (joint directions, tool, figure; a short motion with `--run`) |
| `scripts/bench_*`, `calibrate_*`, `make_*`, `plot_dig.py` | — | Measurement, calibration, videos, tables and figures |

Usage is in [manual.md](manual.md) §4. Where the policies, phases and driving that decide each demo's motion are located is summarized in [demo_motion.md](demo_motion.md).

### 9.3 Docker

- `docker/Dockerfile` (`coaria:dev`): Ubuntu 24.04, Python 3.12, torch 2.11.0+cu128, `[sim]` and `[dev]` from `pyproject.toml`, Mesa EGL / OSMesa. It installs only the Python environment; the source is mounted at `/workspace` at run time.
- `docker/compose.yaml`: `assets/` read-only, no network, `gpus: all`, only passes `COARIA_OPTIX_DIR` through.
- `docker/compose.wsl.yaml`: additions for OpenGL rendering on the WSL2 GPU (§8.2).
- ROS 2 images: `Dockerfile.ros2` and `Dockerfile.ros2-genesis` (§11.2), and layered on them `Dockerfile.ros2-mio` (`coaria:ros2-mio`, `coaria_io_msgs`), `Dockerfile.ros2-camcomp` (`coaria:ros2-camcomp`, image compression), `Dockerfile.ros2-ext-topics` (`coaria:ros2-ext-topics`, optional extension).
- Compose overlays: `compose.local-models*.yaml` (your own local machine models; folder `COARIA_LOCAL_ASSETS`), `compose.machine-packages.*.yaml` (mounts machine packages read-only at `/machines` and sets `COARIA_MACHINE_PATH`), `compose.ros2-simple-teleop*.yaml` (the standard-message sample and its viewer).
- The NVIDIA driver and LuisaRender are not put in the image.

## 10. Output locations

| Path | Contents | Created by |
|---|---|---|
| `outputs/dig/<machine>_<material>[_tag]/` | `config.toml`, `report.json`, `log.csv`, `dig_<view>.mp4`, `dig_grid.mp4`, `frame_*.png`, plots | `run_dig.py` |
| `outputs/truck/<machine>_<material>[_tag]/` | `config.toml`, `report.json`, `log.csv`, `load_<view>.mp4`, `load_grid.mp4`, `frame_<phase>.png`, `plot_truck.png` | `run_truck_loading.py` |
| `outputs/site/<machine>[_tag]/` | `config.toml`, `report.json`, `log.csv`, `site_<view>.mp4`, `site_grid.mp4`, `frame_<phase>.png`, `plot_site.png` | `run_site.py` |
| `outputs/fleet[/<tag>]/` | `config.toml`, `report.json`, `log.csv`, `fleet_<view>.mp4`, `fleet_grid.mp4`, `frame_<t>s.png`, with `--telemetry` also `telemetry.csv`, `telemetry_meta.json` | `run_fleet.py` |
| `outputs/machine_check/<name>/` | `check.png` (side views and the tool section) | `python -m coaria.machines.check` |
| `outputs/urdf/` | Generated and expanded URDFs (such as `*_susp.urdf` with suspension) | `WheelLoaderSpec.urdf_path` and others |
| `outputs/<machine name>/urdf/`, `outputs/<machine name>/proxy/` | The URDFs and tool proxies of each machine of a scene; `outputs/machine/` for `genesis_site` | `machine_scene`, `genesis_site` |
| `outputs/rocks/` | Rock meshes (OBJ) | `GrainPool` |
| `outputs/render_worker/` | URDFs and rocks for the render worker (kept separate so that writes do not overlap with the physics process) | `wl_render_worker` |
| `outputs/cache/cad_models/` | Normalized and decimated CAD meshes (keyed by the hash of the source file) | `robots/cad_models.py` |
| `outputs/videos/` | Video gallery and demo list (GALLERY.md, DEMOS.md) | `make_video_gallery.py` (from `demos.py`) |

- `outputs/` is not tracked by git.
- So that parallel runs do not break each other, URDF and rock files are written with "do not write if the content is the same; otherwise write a temporary file and replace".

## 11. Machine-level drive and ROS 2

### 11.1 Driving the Genesis wheel loader with MachineCommand

- Selected with `GenesisWLConfig.control_mode`: `"action"` (default), `"machine"`, or `"joint"` (joint level: `<model>_joints/0.1` drives the joints directly, without the drive model; used from the converters of `coaria.joint_io`).
  - While running, switch with `set_control_mode()`. Pending commands are discarded, and the work equipment stops in its current pose.
  - In `"machine"`, commands are received with `send_command(cmd)`. Validation is the same `validate_command` as Mock (schema, clock domain and epoch, expiry, increasing sequence).
  - An entry point that does not match the mode (`send_action` in `"machine"`, `send_command` in `"action"`) raises `RuntimeError`.
  - `Observation.machine` contains `MachineFeedback` only in `"machine"`.
- `_apply_machine` in one physics tick (the drive model, `_apply_wheels` and the joint targets are in the unit, `DynamicLoader.apply_machine`):

```mermaid
flowchart TD
  A{valid command?} -- yes --> B[command inputs<br/>ACTIVE]
  A -- no --> C[schema fallback<br/>EXPIRED]
  B --> D[WheelLoaderDrive.update<br/>vehicle speed = mean wheel rotation × radius<br/>load = previous control force ÷ effort_limit]
  C --> D
  D --> E[_apply_wheels<br/>driven wheels: force mode<br/>braked wheels: held at velocity 0]
  D --> F[articulation, boom, bucket<br/>integrate angular velocity into position target<br/>force limit = effort_limit]
  E --> G[_terrain_tick → scene.step]
  F --> G
```

- The only driven degrees of freedom are the 4 wheels and the 3 of articulation, boom and bucket. Suspension (`*_susp`) and URDF `mimic` joints are not driven.
- The computation is in [algorithms.md §11.1](algorithms.md#111-machine-level-drive-of-the-genesis-wheel-loader). The measured response of `cad_wl` is in the same section (`scripts/measure_machine_response.py`).

### 11.2 ROS 2 adapter (`src/coaria/adapters/ros2`)

| Module | Role | rclpy |
|---|---|---|
| `config.py` | SIM domain check, `BridgeConfig`, `BridgeMode` (`ros2_realtime` / `ros2_lockstep`) | No |
| `buffers.py` | `LatestSlot` (newest first, counts replacements), `CommandFifo` (bounded, rejects when full) | No |
| `backend.py` | `make_backend`: builds the `CommandSimBackend` (`core/interfaces.py`) that the bridge hosts (`mock`, `genesis`; Genesis hosts `cad_wl`, the machines of `SITE_JOINT_MODELS` (joint commands), machine packages and your own local machine models (opt-in); only with a 10 ms step, lazy import) | No |
| `convert.py` | Received command message → `MachineCommand` (shared by the rclpy bridge and the shared-memory host) | No |
| `camera_out.py`, `camera_encode.py` | Hand-over of camera frames and LiDAR clouds from the physics thread to the executor, image compression (`--camera-transport`) | No |
| `sensor_convert.py` | Camera and LiDAR message conversions | No for the layout helpers; messages lazily imported |
| `topic_map.py`, `tick_profile.py` | Topic renaming (`--topic-map`, opt-in), per-tick timing of the realtime loop | No |
| `shm.py`, `shm_host.py` | Shared memory with the C++ front-end (`--frontend cpp`, `ros2/coaria_bridge_cpp`, experimental) and the physics host | No |
| `mapping.py` | Conversion between core types and `coaria_msgs` | Yes |
| `bridge.py` | `SimBridge` node. `python3 -m coaria.adapters.ros2.bridge` | Yes |
| `scene_config.py` | Settings and command line of the scene bridge, `make_scene`: builds the `SceneBackend` that it hosts (`MachineScene` or `MockScene`) | No |
| `scene_bridge.py` | `SceneBridge` node: a scene with several machines, topics by machine name. `python3 -m coaria.adapters.ros2.scene_bridge` | Yes |
| `scene_sensors.py` | `MachineSensorTopics`: camera, LiDAR and suite topics of one machine of that scene | Yes |
| `tracker.py` | `TrackerNode` (setpoints → commands). `python3 -m coaria.adapters.ros2.tracker` | Yes |
| `planner.py` | `PlannerNode` (feedback → rules → setpoints) | Yes |
| `machine_io/`, `machine_io_demo.py`, `machine_io_eval.py` | Algorithm-side nodes of machine I/O, demo and evaluation | Yes |
| `samples/`, `ext_topics/` | Standard-message sample (`simple_teleop`), bridge to an external topic set (optional extension) | Yes (not for the `ext_topics` conversions) |

- The messages are in `ros2/coaria_msgs` (`MachineCommand.msg`, `MachineFeedback.msg`, `Step.srv`, `Reset.srv`, `SceneStep.srv`, `SceneReset.srv`) and `ros2/coaria_io_msgs` (`MachineIoInfo`, `SensorSync`, `SensorFrameInfo`). They carry `schema_id` and arrays of names and values. Time is the integers `stamp_ns`, `clock_domain` and `epoch`.
- Topics (`/<machine>/`): `command`, `feedback`, `joint_states`, `bridge_status` (bridge state), `target` (tracker), `/clock`. Services: `reset`, and `step` in lockstep. With a sensor suite, cameras or LiDAR, also `sensors/...` (GNSS, IMU, joints, wheel speed, `camera/<cam>/image_raw` and `camera_info`, `lidar/<name>`), `machine_io/info`, `machine_io/status`, `machine_io/sensor_sync` (`sensors/sync` without a profile) and `/tf_static`. Ground truth is not published (except the opt-in evaluation topic, which needs both `--publish-eval-gt` and `COARIA_EVAL_GT=1`).
- Joint-level commands are received with `--joint-converter` (`coaria.joint_io`). Rendering: `--render-mode auto|sync|deferred|split` (default `auto`; `async` is a deprecated alias of `auto`). `auto` is the render worker for the wheel loader, and for the machines of `genesis_site` `split` in realtime and `deferred` in lockstep.
- Threads:
  - realtime: the physics thread advances at a wall-clock period. Commands are received in a `LatestSlot`; state is handed to the executor through another `LatestSlot` and a guard condition, and publishing is done by the executor thread. The physics thread does not wait for ROS.
  - lockstep: there is no physics thread. The `step` service applies the queued commands in arrival order, applies the command in the request, and advances. The executor is single by default, and waiting until the specified sequence arrives is done with `await`. `--executor multi` can also be chosen.
- The bridge and each node start only when `ROS_DOMAIN_ID` is the SIM domain (default 42) and the discovery range is `LOCALHOST`. Otherwise they stop with exit code 2.
- Startup order: rclpy starts after the Backend connection (Genesis build) has finished. Nothing appears on ROS until it is ready.
- Failures: `ValueError` / `RuntimeError` while applying a command are counted as rejections. Other exceptions (physics thread, `step`, executor) are logged, set `bridge_status` to ERROR, and stop the physics. It does not stop silently.
- It runs inside Docker.
  - `coaria:ros2-jazzy` (`docker/Dockerfile.ros2`): ROS 2 only. Runs the Mock.
  - `coaria:ros2-genesis` (`docker/Dockerfile.ros2-genesis`): ROS 2 and Genesis (CPU). On the same `ros:jazzy-ros-base`, a venv with NumPy 2.5.5 is layered with `--system-site-packages`. The ROS messages from apt (built with NumPy 1.26) are used as they are. The reason is in [ros2.md §12.2](ros2.md#122-image-coariaros2-genesis).
- Usage and measurements are in [ros2.md](ros2.md).

```mermaid
flowchart LR
  planner[planner<br/>rules] -- target --> tracker[tracker<br/>TargetTracker]
  tracker -- command --> bridge[SimBridge<br/>Backend]
  bridge -- feedback --> tracker
  bridge -- feedback --> planner
  bridge -- joint_states, /clock --> tools[ROS tools]
```

### 11.3 Setpoint tracking (`coaria.control`)

- `TargetTracker` creates `wheel_loader/0.1` inputs from the 4 `Action` values (target vehicle speed, articulation angle, angular velocities of boom and bucket) and `MachineFeedback`. It does not use ground truth.
- It is written with the standard library only. The same one is used by the ROS 2 `tracker` node, a direct connection to Genesis, and the Mock.
- Setpoints use `TARGET_SCHEMA` (`wheel_loader_target/0.1`) and follow the same time, epoch, sequence and expiry rules as commands. On ROS 2 they are carried in the generic `MachineCommand` message.
- The control formulas are in [algorithms.md §11.3](algorithms.md#113-setpoint-tracking). The gains are provisional.

## 12. Not verified and limitations

- The contract (`Action`, `wheel_loader/0.1`, time rules) is provisional. It has not been agreed with the real-machine integrator.
- `SensorFrame` is a descriptor only. Buffer ownership, leases and CUDA events are not implemented. Small sensors (GNSS, IMU, joint encoders, wheel speed) can be output with `coaria.core.sensors` and sensor suites ([machine_io.md](machine_io.md)).
- LiDAR: the terrain is ray casting into the display height field (T0, with the particle proxy height field overlaid when a particle patch exists; [granular_entities.md](granular_entities.md) §3.4) (`terrain/raycast.py`, `rendering/lidar_model.py`). Objects are added with `lidar_objects` (opt-in): machine links and the truck are cast against the same visual meshes the renderer draws (BVH in `rendering/lidar_mesh.py`; numba, NumPy without it), rigid grains are spheres, and bed loads are height fields in the bed frame (`rendering/lidar_objects.py`). In real time the scans run on worker threads (`backends/lidar_producer.py`, `rendering/lidar_worker.py`). Mounts are in `robots/lidar_mounts.py`. Debug meshes are not targets of Genesis rays, so the Genesis `Raycaster` is not used.
- NVIDIA EGL on native Linux and OptiX (expected not to need `COARIA_OPTIX_DIR`) are not verified.
- The ray tracer inside a container is not verified. ROS 2 runs in the Docker images (Jazzy) ([ros2.md](ros2.md) §12).
- For performance (RTF and others), see the measured values in [realtime_performance.md](realtime_performance.md) and [rtf_matrix.md](rtf_matrix.md). Most are from one run each.
