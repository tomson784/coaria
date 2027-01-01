# Tests

English | [日本語](testing.ja.md)

This document describes the tests of COARIA: what they check, the environments they need, how to run them and what they do not cover. How to write a test and the rules for changes are in [CONTRIBUTING.md](../CONTRIBUTING.md).

## Contents

<!-- toc:start -->
- [1. Overview](#1-overview)
- [2. Environments and how to run](#2-environments-and-how-to-run)
- [3. When a test is skipped](#3-when-a-test-is-skipped)
- [4. What is tested](#4-what-is-tested)
- [5. Kinds of checks](#5-kinds-of-checks)
- [6. Checks besides pytest](#6-checks-besides-pytest)
- [7. Results](#7-results)
- [8. What is not covered](#8-what-is-not-covered)
<!-- toc:end -->

## 1. Overview

- The tests are pytest tests in `tests/`. The number of test items depends on the environment; `pytest --collect-only -q` shows the current one.
- A test that needs something the environment does not have is skipped, not failed (§3). Every test module can be collected in an environment with only the `[dev]` extra.
- Besides pytest, ruff (lint) and a few check commands are run (§6).
- Benchmarks (`scripts/bench_*`, `scripts/rtf_sweep.py`) measure performance. They do not pass or fail and are not part of the tests. Their results are in [rtf_matrix.md](rtf_matrix.md).

The results of a full run are in §7.

## 2. Environments and how to run

| Environment | Install | What runs |
|---|---|---|
| Core | `pip install -e '.[dev]'` (Python 3.11 or later) | The tests that use only the standard library: contract, CLI, Mock, schemas, docs checks. The CI `core` job runs this list |
| Without GPU | `pip install -e '.[dev,test]'` (Python 3.12 or later) | Everything that needs no GPU, Genesis or ROS 2 (NumPy, trimesh and so on). numba is not installed, so the numba tests skip. The CI `test` job |
| Simulator | `[sim]` environment with a GPU ([manual.md](manual.md) §2) | All the tests except the ROS 2 ones: the Genesis backends, rendering, sensors, terrain and grains in the simulator |
| ROS 2 (Docker) | The Docker images ([ros2_internals.md](ros2_internals.md) §10) | The ROS 2 bridge, nodes and E2E tests (the commands below) |

Run in the simulator environment:

```bash
env -u PYTHONPATH PYTHONPATH=src python -m pytest -q
ruff check src tests scripts
```

- `env -u PYTHONPATH` keeps the pytest plugins of a sourced ROS 2 environment out ([CONTRIBUTING.md](../CONTRIBUTING.md#tests-and-lint)).
- `-rs` prints the reason of every skip.
- The ray tracer test needs OptiX. On WSL2 set `COARIA_OPTIX_DIR` ([manual.md §5.5](manual.md#55-ray-tracer---renderer-raytracer)).

The ROS 2 tests run in the containers. Without a test file among the arguments (no arguments, or only options such as `-rs`), each command runs its default files. Test files passed as `tests/…` replace the default files.

| Command | Image | Default files |
|---|---|---|
| `scripts/ros2_docker.sh test` | ROS 2 with Mock | `test_ros2_config.py`, `test_ros2_bridge.py` |
| `scripts/ros2_docker.sh test-genesis` | ROS 2 with Genesis | `test_ros2_config.py`, `test_ros2_genesis.py` |
| `scripts/ros2_machine_io.sh test` | Machine I/O | `test_ros2_machine_io_bridge.py`, `test_ros2_machine_io_nodes.py` |
| `scripts/ros2_machine_io.sh test-genesis` | Machine I/O | `test_ros2_machine_io_genesis.py` |
| `scripts/ros2_ext_topics.sh test` | External topic bridge | `test_ext_topics_mapping.py`, `test_ros2_ext_topics_bridge.py` |
| `scripts/ros2_simple_teleop.sh test` | ROS 2 with Genesis (`coaria:ros2-genesis`) | `test_simple_teleop_mapping.py`, `test_ros2_simple_teleop.py` ([ros2_internals.md](ros2_internals.md) §19.4) |

- The machine I/O image (`coaria:ros2-mio`) has Genesis, `coaria_msgs` and `coaria_io_msgs`. Most ROS 2 tests run there: `scripts/ros2_machine_io.sh test-genesis <files>`. The Genesis image (`coaria:ros2-genesis`) has no `coaria_io_msgs`, so the sensor, LiDAR and machine I/O tests skip in it.
- The camera transport tests need the image `coaria:ros2-camcomp` ([ros2_sensors.md](ros2_sensors.md) §15.8): `docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml run --rm mio python3 -m pytest -q tests/test_ros2_camera_transport.py`.
- (Optional extension) The external topic bridge tests need its message package and run only with `scripts/ros2_ext_topics.sh test`. Do not pass them to the other images: a skip at module level there skips the whole session (see `tests/conftest.py`).

## 3. When a test is skipped

| Condition | How |
|---|---|
| A package is missing (NumPy, trimesh, PyYAML, numba, Genesis, torch, rclpy, PyAV, matplotlib and so on) | `pytest.importorskip` in the test |
| No GPU, no OptiX | `skipif` on the device or `raytracer_available()` |
| A machine description is missing | `skipif` on the model (for example when `assets/models` is not checked out) |
| ROS 2 CLI or image transport plugins are missing | `skipif` in the camera transport tests |
| A message package (`coaria_io_msgs`, or the external topic bridge's) is missing | module-level `skipif` on the failed import (machine I/O and external topic bridge tests) |
| No X11 display (no `/tmp/.X11-unix`, for example inside a container) | `skipif` in `test_simple_teleop_viewer_script.py` |
| Not inside the expected container | `skipif` on the container entry point (`test_ros2_config.py`) and on the environment variables `COARIA_MIO_CONTAINER` (`test_ros2_machine_io_bridge.py`) and `COARIA_EXT_TOPICS_CONTAINER` (`test_ros2_ext_topics_bridge.py`) |

- Local models (not distributed, [machine_io.md](machine_io.md) §11) are not used. A fixture in `tests/conftest.py` removes the opt-in variable `COARIA_ALLOW_PRIVATE_MODELS` before every test. Only the tests of the opt-in itself set it.
- Skips are not failures. A run without a GPU or ROS 2 does not check those parts (§8).

## 4. What is tested

| Area | What is checked | Examples |
|---|---|---|
| Contract and core | Action / Observation contract, run loop, Mock, CLI, deprecated names of contract 0.4.0, timing profile, phase timeouts, file writing, import rules and import paths of the shared backend parts | `test_contract.py`, `test_cli.py`, `test_naming_compat.py` |
| Machines and motion | Table of the built-in machines, drive models, joint commands (expiry, rejection, holding), kinematic and dynamic models of each CAD machine, dump truck, wheel support, suspension, path following, target tracking, truck loading, contacts, the idle policy (`--policy idle`) | `test_machine_contract.py`, `test_genesis_machine.py`, `test_site_dynamic.py`, `test_dump_truck_physics.py` |
| Terrain | T0 height field, volume ledger (conservation), tool modes, fast paths, one tool's step on the terrain, material into and out of a truck bed, truck bed rim, clearance | `test_terrain_t0.py`, `test_terrain_modes.py` |
| Grains and particles | Rigid grain pool, grain pool and tool proxies in a scene, coarse grains, MPM profile, reuse and reset, payload heap, rocks in the bucket | `test_rigid_grain_pool.py`, `test_granular_coarse.py`, `test_payload_heap.py` |
| Sensors | Cameras (frames, intrinsics, encoding), depth, LiDAR (height-field ray casting, mesh ray casting for machines and trucks, labels, worker), IMU, sensor suites | `test_lidar_mesh.py`, `test_depth_camera.py`, `test_sensor_suite.py` |
| Rendering | Render axes (`--renderer`, `--quality`), asynchronous and deferred readback, ray tracer meshes, display meshes, tool plates and outlines, split and reused rendering | `test_render_axes.py`, `test_async_render.py`, `test_raytracer.py` |
| numba kernels | The numba kernels give the same result as the NumPy implementations (bit for bit for terrain), fallback to NumPy, threads, cache | `test_numba_terrain_heightfield.py`, `test_numba_kinematics_fk.py` |
| Machine packages | Package format 1 and 2 (custom kind), the check tool, loading packages, extension points, rules for local models | `test_machine_package.py`, `test_machine_package_custom.py`, `test_private_models_optin.py` |
| Machine I/O | RAW command profiles and schemas, actuators, encoders, calibration, closed loop, CAN encoding | `test_machine_io_profile.py`, `test_machine_io_closed_loop.py`, `test_can_codec.py` |
| ROS 2 | Domain check, bridge, message conversion, sensor buffers, C++ front end, machine I/O nodes, external topic bridge, simple teleop, no ground truth on the policy side | `test_ros2_config.py`, `test_ros2_bridge.py`, `test_gt_isolation.py` |
| Demos and developer tools | Demo manifest and automatic checks, gallery, YouTube reel and series, video coverage, RTF sweep tool, rock benchmark summary, behaviour capture, provenance | `test_demo_manifest.py`, `test_gallery.py`, `test_youtube_series.py` |
| Repository rules | Every user document exists in both languages with the same headings, relative links point to tracked files, tables of contents are up to date, no commit ids in tracked files, texts that describe the current state only, page staging and links of the documentation site | `test_docs_pairing.py`, `test_docs_toc.py`, `test_no_commit_ids.py`, `test_current_state_text.py` |

## 5. Kinds of checks

- **Unit tests**: one function or class with fixed inputs (schemas, conversions, kernels).
- **Same result as a reference**: the numba kernels against NumPy, the C++ front end against the rclpy bridge.
- **Physical plausibility with a tolerance**: a short simulation and a bound, for example the volume ledger is conserved, a machine with no command does not drift, a truck stops on a slope, a held joint stays within the bound after a command expires. The tolerances are for catching breakage. They are not calibrated against a real machine.
- **Design rules**: the core and the drive models import without Genesis, ROS 2, torch or numba; policy-side modules do not read ground truth (`test_gt_isolation.py`, `test_machine_contract.py`).
- **End to end**: a node or bridge runs in a container and its topics are checked (ROS 2 tests, external topic bridge, teleop).
- **Documents and repository**: §4, last row.

## 6. Checks besides pytest

| Check | Command | What it checks |
|---|---|---|
| Lint | `ruff check src tests scripts` | Style and simple errors (the CI `lint` job) |
| Tables of contents | `python scripts/update_doc_toc.py --check` | The tables of contents are up to date (`--check` changes nothing) |
| Gallery | `python scripts/make_gallery.py --check` | The gallery pages match their configuration |
| Machine package | `python -m coaria.machines.check <package> [--run N]` | A package loads, its joints and signs, and with `--run` a short run ([extending/tutorial_own_machine.md](extending/tutorial_own_machine.md)) |
| Behaviour capture (developer tool) | `scripts/dev_golden.py capture --label <name>`, `scripts/dev_golden.py diff <a> <b>` | Before and after a refactor: short scripted runs (CPU, fixed seed), recorded per control step without the LiDAR scans and compared field by field (`diff` exits 1 on a difference) |
| ROS 2 output capture (developer tool) | `scripts/dev_ros2_wire.py capture --label <name>`, `scripts/dev_ros2_wire.py diff <a> <b>` | Before and after a refactor of the ROS 2 bridges: the topics, services, QoS and lockstep messages of short runs, compared (`diff` exits 1 on a difference). In the container with `coaria_io_msgs` ([ros2_sensors.md](ros2_sensors.md) §15.8) |
| Demo run | `scripts/demo_checks.py` (called by `scripts/demos.py`) | A recorded demo: spills, grains through the tool, the volume ledger. Results are NG or 注意 (look at it) |

## 7. Results

- Simulator environment of [manual.md](manual.md) §2.1 (GPU, no OptiX, no ROS 2 on the host), every test file in a process of its own, three at a time (the files that use the render worker process one after the other): 3588 passed, 245 skipped, 0 failed, about 19 minutes. Almost all skips are ROS 2 tests that need rclpy. They run in the Docker images (§2).
- The CI (`.github/workflows/ci.yml`) runs the `lint`, `core` and `test` jobs on every push to `main` and every pull request to `main`. It has no GPU, Genesis or ROS 2.
- ROS 2 tests in the Docker images (WSL2, Docker Desktop; the source mounted). "ROS 2 set" means every `tests/test_ros2_*.py` except the external topic bridge files, and `test_target_tracking.py`, `test_truck_loading.py`, `test_camera_info_pinhole.py`, `test_ego_camera.py`, `test_gt_isolation.py`, `test_machine_contract.py`.

| Command | Files | Result | Time |
|---|---|---|---|
| `scripts/ros2_docker.sh test` (Mock) | `test_ros2_config`, `_bridge`, `_tracking`, `_convert`, `_cpp_frontend`, `test_target_tracking` | 163 passed, 18 skipped | 59 s |
| `scripts/ros2_machine_io.sh test` | default | 35 passed | 29 s |
| `scripts/ros2_machine_io.sh test-genesis` | default | 4 passed | 32 s |
| `scripts/ros2_machine_io.sh test-genesis` | ROS 2 set | 562 passed, 15 skipped, 1 xfailed | 12 min 29 s |
| camcomp image (§2) | `test_ros2_camera_transport.py` | 13 passed | 10 s |
| `scripts/ros2_ext_topics.sh test` | default | 56 passed | 64 s |
| `scripts/ros2_ext_topics.sh test` | `test_ext_topics_mapping`, `test_ros2_ext_topics_bridge`, `_samples`, `_e2e` | 75 passed | 6 min 25 s |
| `scripts/ros2_simple_teleop.sh test` | default | 27 passed | 92 s |
| `scripts/ros2_docker.sh test-genesis` | ROS 2 set | 445 passed, 132 skipped, 1 xfailed | 4 min 24 s |

- The 18 skips in the Mock image: the image has no Genesis (5), no trimesh (2) and no `assets/models` mount (10), and one test is only for a container with local models. The 17 others run in the machine I/O image (ROS 2 set).
- The 15 skips in the machine I/O image: 13 camera transport tests and one test of compressed images (`test_ros2_scene_options.py`), which run in the camcomp image, and one test only for a container with local models (not run). The xfailed test is expected to fail: the untuned truck loading sample misses the bed (`test_ros2_truck_loading_genesis.py`).
- The 132 skips in the Genesis image are mostly for the missing `coaria_io_msgs`.

## 8. What is not covered

- The CI does not run the Genesis backends, rendering on a GPU or the ROS 2 bridge. They are run locally and in the Docker images (§7).
- The full suite has been run only on the environment in [manual.md](manual.md) §2.1.
- Performance is measured with the benchmarks, not checked by the tests.
- No test connects to a real machine.
- Some cases are not tested, for example the Genesis viewer on native Linux X11 and lockstep with the viewer ([ros2.md](ros2.md) §19.5).
