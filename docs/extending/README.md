# Extending COARIA

English | [日本語](README.ja.md)

Audience: people who add their own construction machines, soil and crushed-stone materials, terrain algorithms, policies, or backends to COARIA.

The documents in this directory describe the extension points in the current code. Things that do not exist are marked "not implemented". Many values are provisional and not calibrated.

> **Demos and samples**: The machine work sequences and motions included in COARIA (demo policies, machine motions, the multi-machine demo, ROS 2 samples) exist to check physics behavior and rendering, and to introduce COARIA to users. Actual task planners and control algorithms are built by users through the ROS 2 or Genesis APIs and applied per machine. The demo policies are not reference implementations, and their parameters are provisional demo values. Bring in your own tasks and control through the policy entry point in [policies_and_backends.md](policies_and_backends.md) or through ROS 2 topics ([../ros2.md](../ros2.md)).

## Contents

<!-- toc:start -->
- [1. Document list](#1-document-list)
- [2. Where to make a change](#2-where-to-make-a-change)
  - [2.1 From the command to the motion](#21-from-the-command-to-the-motion)
  - [2.2 Without changing COARIA](#22-without-changing-coaria)
  - [2.3 In the sources of COARIA](#23-in-the-sources-of-coaria)
- [3. Layers and dependency conventions](#3-layers-and-dependency-conventions)
- [4. Common rules](#4-common-rules)
- [5. After you change something](#5-after-you-change-something)
<!-- toc:end -->

---

## 1. Document list

| Document | Contents |
|---|---|
| [tutorial_own_machine.md](tutorial_own_machine.md) | **Start here for your own machine.** A machine package outside the source tree (URDF + `coaria_machine.toml`): how to measure and check each value, tool contact, wheel loader, dump truck, a machine with its own mechanism (kind `custom`: per-joint position / velocity / torque drive, locomotion type), sensors, your command signal, ROS 2. Samples: `examples/machine_package/sample_excavator`, `sample_wheel_loader`, `sample_dump_truck`, `sample_mucking_loader` |
| [machine_package_format.md](machine_package_format.md) | Every key of `coaria_machine.toml`, discovery (`COARIA_MACHINE_PATH`, `--machine-file`, Docker), signs, the kind `custom` (format 2), limits |
| [own_machine_models.md](own_machine_models.md) | Machine models in the source tree (the multi-machine scene, changes to the samples). `cad_*` are samples; replace them or add new names. Per-machine registration, the demo list, dynamic variants, multi-machine, commands, checks, limitations of the current code |
| [machines.md](machines.md) | Adding a new machine (machines with a kinematic variant, CAD model registration, wheel suspension, command schema and drive model, policies, tests, demos, asset rights) |
| [materials.md](materials.md) | Adding soil and crushed-stone materials (`Material` fields, how they affect T0, the grain pool, validation, values to measure) |
| [terrain_algorithms.md](terrain_algorithms.md) | Adding terrain algorithms (terrain functions used by backends, conventions to keep, how to proceed with T1 / T2, swapping and tests) |
| [policies_and_backends.md](policies_and_backends.md) | Adding policies and backends (use only the Observation as input, `RobotBackend` / `SimulationBackend`, contract tests) |
| [control_io.md](control_io.md) | Writing the control input/output for your own machine (the two extension points and how to choose, a joint command converter step by step, the rules to keep) |
| [actuator_models.md](actuator_models.md) | Writing your own hydraulics or actuator model (delays, joints that share a pump): the sample, the rules, how to check it |

The sources also contain short descriptions (in English and Japanese).

- [src/coaria/adapters/README.md](../../src/coaria/adapters/README.md): module list of the ROS 2 adapters (SIM bridge, C++ frontend, machine_io, ext_topics)
- [src/coaria/terrain/README.md](../../src/coaria/terrain/README.md): description of the terrain (T0 height field) modules

Read first:

- `DEVELOPMENT_ROADMAP.md` (M1–M5)
- `docs/interface_contract.md` (Action / Observation, machine-level commands, time)
- Chapter 1 (relations between layers) and chapter 11 (tests) of `docs/manual.md`
- [../architecture.md](../architecture.md) (layers, Backend, processes) and [../algorithms.md](../algorithms.md) (what the computations do)

---

## 2. Where to make a change

### 2.1 From the command to the motion

```mermaid
flowchart LR
  A["1. Your control<br/>(Policy, ROS 2 node)"] --> B["2. Converter<br/>your signals → joint commands"] --> C["3. Response<br/>delay, hydraulics"] --> D["4. Joints and body<br/>rigid bodies or kinematics"]
  D <--> E["5. Soil<br/>digging force, grip"]
  D --> F["6. Sensors<br/>cameras, LiDAR, encoders"]
  E --> F
  F --> A
```

| Step | Where you hook in | Default |
|---|---|---|
| 1. Your control | `Policy`, or a ROS 2 node ([policies_and_backends.md](policies_and_backends.md), [../ros2.md](../ros2.md)) | The built-in motions |
| 2. Converter | `--joint-converter`, or a RAW profile ([control_io.md](control_io.md)) | None: joint commands as they are |
| 3. Response | `--actuators` ([actuator_models.md](actuator_models.md)) | None: commands act at once |
| 4. Joints and body | Machine package: URDF, joint speeds and torques, `[dynamic]` ([machine_package_format.md](machine_package_format.md)) | The values of the machine |
| 5. Soil | Material, digging resistance, `--ground-grip` ([materials.md](materials.md), [terrain_algorithms.md](terrain_algorithms.md)) | `soil` or `crushed_stone` |
| 6. Sensors | `[cameras]` and `[lidars]` of a machine package, sensor suites ([../machine_io.md](../machine_io.md)) | The sensors of the machine |

The lever and pedal commands of `cad_wl` (`control_mode="machine"`) and the signals of a RAW profile go through its own drive model (engine, pump, traction) in place of step 3; `--actuators` cannot be used there ([machines.md](machines.md) chapter 6).

### 2.2 Without changing COARIA

You write files of your own and name them in an option, a settings file or Python.

| What you want to do | What you write | Document |
|---|---|---|
| **Machine** | | |
| Your own excavator, bulldozer, wheel loader, dump truck or a machine with its own mechanism | A machine package: URDF + `coaria_machine.toml`, `COARIA_MACHINE_PATH` | [tutorial_own_machine.md](tutorial_own_machine.md) |
| Add cameras or LiDARs to your machine | `[cameras.<name>]`, `[lidars.<name>]` of the package | [machine_package_format.md](machine_package_format.md) chapter 7 |
| **Commands, hydraulics, sensors** | | |
| Your own command signals | A joint command converter (a Python class), or a RAW profile (YAML) | [control_io.md](control_io.md) |
| Delay of the joints | `actuators`: a TOML file | [../manual.md](../manual.md) §4.6 |
| Your own hydraulics or actuator model, for example a shared pump | A `JointResponse` class and a TOML file | [actuator_models.md](actuator_models.md) |
| Engine, pump and traction values of `cad_wl` with lever commands | `drive_params=WheelLoaderDriveParams(...)` from Python | [machines.md](machines.md) §6.2 |
| Noise, rate and mounting of encoders, IMU and GNSS | A sensor suite (YAML), `--sensor-suite` | [../machine_io.md](../machine_io.md) chapter 5 |
| **Soil and scene** | | |
| A material for an experiment | `register_material` from Python | [materials.md](materials.md) §2.2 |
| Which machines and piles stand where | A configuration file (`configs/sim/`) | [../manual.md](../manual.md) chapter 4 |
| **Control and data** | | |
| A policy (script or trained model) | A class with the shape of `Policy` | [policies_and_backends.md](policies_and_backends.md) chapter 2 |
| Control from ROS 2 | A node of your own on the topics of the bridge | [../ros2.md](../ros2.md) |
| A LeRobot dataset of the built-in dig motion | `scripts/record_dig_episode.py`, `scripts/lerobot_convert.py`. Driving a machine with a trained model through LeRobot is not implemented | [adapter README](../../src/coaria/adapters/README.md) |

### 2.3 In the sources of COARIA

| What you want to do | Where to touch | Document |
|---|---|---|
| New wheel loader in the source tree | `WheelLoaderSpec` in `_cad_specs` in `robots/wheel_loader.py` | machines.md chapter 2 |
| New kind of machine (kinematic motion model) | `robots/site_machines.py` (`SiteMachineSpec`, `ToolSpec`), `policies/site_scripts.py`, `backends/site_scenarios.py` | machines.md chapter 3 |
| Bring in your own machine model (overall flow) | The steps in own_machine_models.md | own_machine_models.md |
| Use a CAD URDF you made yourself | `assets/models/<package>/`, `_models()` in `robots/cad_models.py` (`CadModel`, `Paint`, `Linkage`) | machines.md chapter 4 |
| Wheel springs and damping | `robots/wheel_suspension.py` (`WheelSuspension`) | machines.md chapter 5 |
| Machine-level commands (pedals, levers) | `core/machine.py` (`MachineSchema`, `SCHEMAS`), `machines/<machine type>.py` (drive model) | machines.md chapter 6 |
| Soil and crushed-stone materials | `MATERIALS` in `terrain/heightfield.py`, or `register_material` in `terrain/protocol.py` | materials.md |
| Tools (bucket, blade) and soil handling | `BucketGeometry` in `terrain/heightfield.py` (`mode`, `heap_factor`, `side_spill_cost`) | materials.md chapter 3, terrain_algorithms.md chapter 2 |
| Terrain algorithms (T0 improvements, T1, T2) | `terrain/` (new module), `TerrainModel` in `terrain/protocol.py` | terrain_algorithms.md |
| Digging resistance | `DiggingResistance` and `RESISTANCE_MODELS` in `terrain/resistance.py`, two lists of names in `core/naming.py` | terrain_algorithms.md §5.3 |
| Policies (scripts, trained models) | `policies/`, `Policy` in `core/interfaces.py` | policies_and_backends.md chapter 2 |
| Backends (another simulator, replay of recordings) | `backends/`, `RobotBackend` / `SimulationBackend` in `core/interfaces.py` | policies_and_backends.md chapter 3 |
| ROS 2 connection | `adapters/ros2/` (SIM bridge, tracking and planner nodes), `ros2/coaria_msgs` | [../ros2.md](../ros2.md), policies_and_backends.md §3.3 |
| Setpoint tracking control | `control/target_tracking.py` (`TargetTracker`) | [../algorithms.md](../algorithms.md) §11.3 |

---

## 3. Layers and dependency conventions

| Layer | May depend on | Must not depend on |
|---|---|---|
| `core` | Standard library | NumPy, Genesis, ROS, torch, LeRobot |
| `machines` (drive models, machine packages, check tools) | The drive model (`machines/wheel_loader.py`) and `machines/package.py`: `core` and the standard library only. The check tools (`machines/check.py`, `machines/check_custom.py`) also use NumPy and trimesh | Genesis, ROS, torch; NumPy too in the drive model and `package.py` |
| `terrain` | NumPy | Genesis, ROS, torch |
| `robots` | NumPy, partly trimesh | Genesis, ROS |
| `policies` | `core`, NumPy | Do not import Genesis, ROS or torch directly (keep trained models enclosed inside the policy) |
| `backends` | Genesis (lazy import), all of the above | ROS (ROS belongs on the `adapters` side) |

- `tests/test_machine_contract.py::test_core_and_drive_model_import_no_heavy_frameworks` checks that the core has no heavy dependencies. When you add a new core module, also add it to the import list in this test.
- Policies and backends are connected only through the contracts (`coaria.core.contracts`, `coaria.core.machine`).

---

## 4. Common rules

- **Do not write unmeasured performance or unrun tests as facts.** When you write numbers in documents or comments, add the conditions and command.
- **Do not rebuild the scene every frame.** The display rebuilds only the tiles that changed.
- **Do not put ground truth into policy inputs.** Keep exact soil volumes and true poses separate, for example in `ground_truth()`.
- **Check asset rights.** Use only models you made yourself. Do not commit or publish third-party CAD or non-public models (machines.md chapter 9).
- **The license is Apache-2.0** ([LICENSE](../../LICENSE)). New files are also Apache-2.0. You may add an SPDX header to new source files ([CONTRIBUTING.md](../../CONTRIBUTING.md#license-notices), section "License notices"). Bring in third-party code or assets only after checking their origin and license.

---

## 5. After you change something

1. Add tests. Prefer tests that run with NumPy only (they run without Genesis).
2. Run them.

   ```bash
   PYTHONPATH=src python -m pytest -q
   ruff check src tests scripts
   ```

   In a shell that has sourced the ROS environment, the ROS pytest plugins can get mixed in and cause failures. Set `PYTHONPATH=src` to override the ROS `PYTHONPATH`.
3. Write design decisions into the documents under `docs/`, as the current state (see "Design decisions" in [CONTRIBUTING.md](../../CONTRIBUTING.md#design-decisions)).
4. In the PR description, write the commands you ran, the results, and what is not verified.
