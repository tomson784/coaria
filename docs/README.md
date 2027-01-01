# Documentation index

English | [日本語](README.ja.md)

The COARIA documentation is available in English and Japanese: each English file `foo.md` has a Japanese version `foo.ja.md`, and every document in this index exists in both languages. The English overview is in the repository [README.md](../README.md). The Japanese introduction is in [README.ja.md](../README.ja.md).

Most figures in the documents can be remade with the scripts in `scripts/docs_figures/` (the list and how to run them are in [scripts/docs_figures/README.md](../scripts/docs_figures/README.md)).

Other files at the top of the repository: [CHANGELOG.md](../CHANGELOG.md) (changes by version), [SECURITY.md](../SECURITY.md) (reporting vulnerabilities), [CODE_OF_CONDUCT.md](../CODE_OF_CONDUCT.md), and [assets/README.md](../assets/README.md) (the shipped machine models in `assets/models`).

## Contents

<!-- toc:start -->
- [Where to start](#where-to-start)
- [Usage](#usage)
- [Design](#design)
- [Extending](#extending)
- [Records (measurements)](#records-measurements)
- [References](#references)
<!-- toc:end -->

## Where to start

Recommended reading order for each goal.

- **Run the demos**: Quick start in [../README.md](../README.md#quick-start) → §2 (environment and installation), §4 (scenarios and scripts), §5 (cameras and rendering) and §9 (output files and how to read them) of [manual.md](manual.md) → [demo_videos.md](demo_videos.md) → [terrain_materials.md](terrain_materials.md)
- **Decide between the kinematic variant and the dynamic variant**: [dynamics_scope.md](dynamics_scope.md) → [contacts.md](contacts.md)
- **Extend the terrain or backends**: [architecture.md](architecture.md) → [interface_contract.md](interface_contract.md) → [algorithms.md](algorithms.md) → [extending/README.md](extending/README.md)
- **Connect over ROS 2**: [interface_contract.md](interface_contract.md) → [machine_io.md](machine_io.md) → [ros2.md](ros2.md) (start with its quick start, then read §1–§3, and §6 for realtime / lockstep; §12 and later are per-feature descriptions; §19 drives a machine with standard-message topics); for images, depth and LiDAR, [ros2_sensors.md](ros2_sensors.md)
- **Bring in your own machine**: [extending/tutorial_own_machine.md](extending/tutorial_own_machine.md) (machine packages with the samples in `examples/machine_package`) → [extending/machine_package_format.md](extending/machine_package_format.md)
- **Write the control I/O for your own machine**: [interface_contract.md](interface_contract.md) → [extending/control_io.md](extending/control_io.md) → §16 of [ros2.md](ros2.md) → [machine_io.md](machine_io.md)

## Usage

| Document | Content |
|---|---|
| [manual.md](manual.md) | Manual. How to run the demos and read the results (with screenshots), environment setup, all options, Python API, output, installing the ray tracer |
| [ros2.md](ros2.md) | How to use the ROS 2 adapter |
| [ros2_sensors.md](ros2_sensors.md) | How to publish camera images, depth images and LiDAR point clouds over ROS 2 |
| [ros2_internals.md](ros2_internals.md) | Internals of the ROS 2 bridge, the C++ frontend and what the tests cover (for people who change or debug it) |
| [ext_topics_bridge.md](ext_topics_bridge.md) | Optional extension: external topic bridge for one external topic set (SIM only), samples, E2E results |
| [machine_io.md](machine_io.md) | Machine I/O contract (RAW commands and sensor suites, low-level controllers, samples, provisional) |
| [lidar_viz.md](lidar_viz.md) | LiDAR point cloud visualization (colored by hit object, single machine and loading, observations such as occlusion by the own machine, how the meshes are hit and the scan time) |
| [granular_entities.md](granular_entities.md) | Experimental: entity version of Genesis MPM / PBD (opt-in, local patch) |
| [gallery.md](gallery.md) | Demo video gallery. Representative GIFs per scene and machine, and links to YouTube (made by `scripts/make_gallery.py`) |
| [testing.md](testing.md) | Tests: what they check, environments, how to run them, what is not covered |

## Design

| Document | Content |
|---|---|
| [architecture.md](architecture.md) | Code structure and how it works |
| [rendering_basics.md](rendering_basics.md) | Rendering basics for readers without a graphics background: rasterizer, ray tracer, path tracing, OptiX / Vulkan / Nyx, camera-like post-processing, and how they map to the COARIA render settings (`--renderer`, `--quality`) (with references) |
| [genesis_vs_original.md](genesis_vs_original.md) | Which parts are standard Genesis features and which are original to COARIA |
| [algorithms.md](algorithms.md) | Algorithms for terrain, drive models, policies and more |
| [terrain_materials.md](terrain_materials.md) | How soil, crushed stone and rock are simulated (height field, rigid grains, conveyor, truck bed, display-only parts, with screenshots) |
| [dynamics_scope.md](dynamics_scope.md) | Scope of the kinematic and dynamic variants (what is simulated in each scene), differences from a real machine (limitations), which to use |
| [contacts.md](contacts.md) | What contacts what (contact tables per kinematic / dynamic variant), excavator truck clearance, contact monitor (`machine_contacts`) |
| [demo_motion.md](demo_motion.md) | Where the code that makes the demo motions is (policies, phases, driving) |
| [interface_contract.md](interface_contract.md) | Observation and command contract (provisional), and the [glossary](interface_contract.md#glossary) of names and terms |
| [../DEVELOPMENT_ROADMAP.md](../DEVELOPMENT_ROADMAP.md) | Plan (M1–M5), and the future approach toward joint work with humanoids and small robots and distributed computing ([approach only](../DEVELOPMENT_ROADMAP.md#future-humanoids-small-robots-and-distributed-computing-approach-only)) |

## Extending

| Document | Content |
|---|---|
| [extending/README.md](extending/README.md) | Entry point for extending. Adding machines, materials, terrain algorithms, policies and backends |
| [extending/tutorial_own_machine.md](extending/tutorial_own_machine.md) | Tutorial: bring in your own machine as a machine package |
| [extending/machine_package_format.md](extending/machine_package_format.md) | Machine package format (`coaria_machine.toml`) |
| [extending/own_machine_models.md](extending/own_machine_models.md) | Machine models in the source tree (CAD URDF) |
| [extending/machines.md](extending/machines.md) | Adding a new machine |
| [extending/materials.md](extending/materials.md) | Adding soil and crushed-stone materials |
| [extending/terrain_algorithms.md](extending/terrain_algorithms.md) | Adding terrain algorithms |
| [extending/policies_and_backends.md](extending/policies_and_backends.md) | Adding policies and backends |
| [extending/control_io.md](extending/control_io.md) | Writing the control input/output for your own machine |
| [extending/actuator_models.md](extending/actuator_models.md) | Writing your own hydraulics or actuator model |
| [../src/coaria/adapters/README.md](../src/coaria/adapters/README.md), [../src/coaria/terrain/README.md](../src/coaria/terrain/README.md) | Module lists of the adapters and the terrain package |
| [../CONTRIBUTING.md](../CONTRIBUTING.md) | How to contribute (tests, ruff, design decisions, rules to follow) |

## Records (measurements)

| Document | Content |
|---|---|
| [realtime_performance.md](realtime_performance.md) | Approach to real-time performance: criteria, how to measure, rendering modes, settings by use (no numbers) |
| [rtf_matrix.md](rtf_matrix.md) | RTF list per combination of conditions (camera, resolution, sync / async, rendering quality, scene) and methods (motion model, pool, soil type, cell, MPM, backend, numba), and the current values of the ROS 2 bridge (§9) |
| [ros2_measurements.md](ros2_measurements.md) | Measurement records of the latency and RTF of the ROS 2 bridge (conditions, commands, tables). Shares its section numbers with ros2.md, ros2_sensors.md and ros2_internals.md |
| [demo_videos.md](demo_videos.md) | Recording plan for the demo videos (manifest). What to record and when to re-record (videos are not tracked in git) |
| [bench/](bench/) | Raw benchmark tables (CSV). The measurement approach is in [../benchmarks/README.md](../benchmarks/README.md) |
| [media/gallery/README.md](media/gallery/README.md) | The GIFs used by the gallery |
| [../scripts/docs_figures/README.md](../scripts/docs_figures/README.md) | Scripts that make the documentation figures |

## References

| Document | Content |
|---|---|
| [references.md](references.md) | References (AGX Terrain, OPERA, standard methods). The algorithm documents cite them by number `[n]`. How each source is used is in [algorithms.md §12](algorithms.md#12-references) |
