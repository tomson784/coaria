# Extending COARIA

English | [日本語](README.ja.md)

Audience: people who add their own construction machines, soil and crushed-stone materials, terrain algorithms, policies, or backends to COARIA.

The documents in this directory describe the extension points in the current code. Things that do not exist are marked "not implemented". Many values are provisional and not calibrated.

> **Demos and samples**: The machine work sequences and motions included in COARIA (demo policies, machine motions, the multi-machine demo, ROS 2 samples) exist to check physics behavior and rendering, and to introduce COARIA to users. Actual task planners and control algorithms are built by users through the ROS 2 or Genesis APIs and applied per machine. The demo policies are not reference implementations, and their parameters are provisional demo values. Bring in your own tasks and control through the policy entry point in [policies_and_backends.md](policies_and_backends.md) or through ROS 2 topics ([../ros2.md](../ros2.md)).

## Contents

<!-- toc:start -->
- [1. Document list](#1-document-list)
- [2. What to touch when adding what](#2-what-to-touch-when-adding-what)
- [3. Layers and dependency conventions](#3-layers-and-dependency-conventions)
- [4. Common rules](#4-common-rules)
- [5. After you change something](#5-after-you-change-something)
<!-- toc:end -->

---

## 1. Document list

| Document | Contents |
|---|---|
| [tutorial_own_machine.md](tutorial_own_machine.md) | **Start here for your own machine.** A machine package outside the source tree (URDF + `coaria_machine.toml`): how to measure and check each value, tool contact, wheel loader, dump truck, a machine with its own mechanism (kind `custom`: per-joint position / velocity / torque drive, locomotion type), sensors, your command signal, ROS 2. Samples: `examples/machine_package/sample_excavator`, `sample_wheel_loader`, `sample_dump_truck`, `sample_mucking_loader` |
| [machine_package_format.md](machine_package_format.md) | Every key of `coaria_machine.toml`, discovery (`COARIA_MACHINE_PATH`, `--machine-file`, Docker), signs, limits of format 1 |
| [own_machine_models.md](own_machine_models.md) | Machine models in the source tree (the multi-machine scene, changes to the samples). `cad_*` are samples; replace them or add new names. Per-machine registration, the demo list, dynamic variants, multi-machine, commands, checks, limitations of the current code |
| [machines.md](machines.md) | Adding a new machine (URDF generation, machines with a kinematic variant, CAD model registration, wheel suspension, command schema and drive model, policies, tests, demos, asset rights) |
| [materials.md](materials.md) | Adding soil and crushed-stone materials (`Material` fields, how they affect T0, the grain pool, validation, values to measure) |
| [terrain_algorithms.md](terrain_algorithms.md) | Adding terrain algorithms (terrain functions used by backends, conventions to keep, how to proceed with T1 / T2, swapping and tests) |
| [policies_and_backends.md](policies_and_backends.md) | Adding policies and backends (use only the Observation as input, `RobotBackend` / `SimulationBackend`, contract tests) |
| [control_io.md](control_io.md) | Writing the control input/output for your own machine (the two extension points and how to choose, a joint command converter step by step, the rules to keep) |

The sources also contain short descriptions (in English and Japanese).

- [src/coaria/adapters/README.md](../../src/coaria/adapters/README.md): module list of the ROS 2 adapters (SIM bridge, C++ frontend, machine_io, ext_topics)
- [src/coaria/terrain/README.md](../../src/coaria/terrain/README.md): description of the terrain (T0 height field) modules

Read first:

- `DEVELOPMENT_ROADMAP.md` (M1–M5)
- `docs/interface_contract.md` (Action / Observation, machine-level commands, time)
- Chapter 1 (relations between layers) and chapter 11 (tests) of `docs/manual.md`
- [../architecture.md](../architecture.md) (layers, Backend, processes) and [../algorithms.md](../algorithms.md) (what the computations do)

---

## 2. What to touch when adding what

| What you want to do | Where to touch | Document |
|---|---|---|
| Your own excavator, bulldozer, wheel loader, dump truck or a machine with its own mechanism (no code) | A machine package: URDF + `coaria_machine.toml`, `COARIA_MACHINE_PATH` | tutorial_own_machine.md |
| New wheel loader in the source tree | `WheelLoaderSpec` in `_cad_specs` in `robots/wheel_loader.py` | machines.md chapter 2 |
| New kind of machine (kinematic motion model) | `robots/site_machines.py` (`SiteMachineSpec`, `ToolSpec`), `policies/site_scripts.py`, `backends/site_scenarios.py` | machines.md chapter 3 |
| Bring in your own machine model (overall flow) | The steps in own_machine_models.md | own_machine_models.md |
| Use a CAD URDF you made yourself | `assets/models/<package>/`, `_models()` in `robots/cad_models.py` (`CadModel`, `Paint`, `Linkage`) | machines.md chapter 4 |
| Wheel springs and damping | `robots/wheel_suspension.py` (`WheelSuspension`) | machines.md chapter 5 |
| Machine-level commands (pedals, levers) | `core/machine.py` (`MachineSchema`, `SCHEMAS`), `machines/<machine type>.py` (drive model) | machines.md chapter 6 |
| Soil and crushed-stone materials | `MATERIALS` in `terrain/heightfield.py`, or `register_material` in `terrain/protocol.py` | materials.md |
| Tools (bucket, blade) and soil handling | `BucketGeometry` in `terrain/heightfield.py` (`mode`, `heap_factor`, `side_spill_cost`) | materials.md chapter 3, terrain_algorithms.md chapter 2 |
| Terrain algorithms (T0 improvements, T1, T2) | `terrain/` (new module), `TerrainModel` in `terrain/protocol.py` | terrain_algorithms.md |
| Policies (scripts, trained models) | `policies/`, `Policy` in `core/interfaces.py` | policies_and_backends.md chapter 2 |
| Backends (another simulator, replay of recordings) | `backends/`, `RobotBackend` / `SimulationBackend` in `core/interfaces.py` | policies_and_backends.md chapter 3 |
| ROS 2 connection | `adapters/ros2/` (SIM bridge, tracking and planner nodes), `ros2/coaria_msgs` | [../ros2.md](../ros2.md), policies_and_backends.md §3.3 |
| Control input/output of your own machine (your signals → joint commands, RAW profiles, topic mapping) | `joint_io/` (converter, samples), `[control]` of a machine package, `configs/machine_io/` | control_io.md |
| Setpoint tracking control | `control/target_tracking.py` (`TargetTracker`) | [../algorithms.md](../algorithms.md) §11.3 |
| LeRobot connection | Not implemented (roadmap P5) | — |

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
