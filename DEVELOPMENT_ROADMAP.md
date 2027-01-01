# COARIA development roadmap

English | [日本語](DEVELOPMENT_ROADMAP.ja.md)

This document summarizes the current priorities. The performance, rates and shapes given here are provisional targets, not measured values.

## Contents

<!-- toc:start -->
- [Approach](#approach)
- [Goal](#goal)
- [Phases and completion criteria](#phases-and-completion-criteria)
- [P0 details](#p0-details)
- [TerrainCore](#terraincore)
- [ROS 2 and learning execution modes](#ros-2-and-learning-execution-modes)
- [Performance gates (provisional)](#performance-gates-provisional)
- [Research](#research)
- [Future direction](#future-direction)
- [Future: humanoids, small robots and distributed computing (approach only)](#future-humanoids-small-robots-and-distributed-computing-approach-only)
- [References](#references)
<!-- toc:end -->

## Approach

COARIA is to be a simulation for trying things before a real machine, and a foundation for rule-based algorithms. The roles are divided as follows.

- **Simulator (COARIA)**: a place to try things before a real machine. It receives machine-level commands (accelerator, brake, forward/reverse, steering, work-equipment levers = the same meaning as what the ECU (electronic control unit) receives). It moves travel and the work equipment through drivetrain and hydraulic models. It returns the quantities available on a real machine (joint angles, vehicle speed, engine speed, hydraulic estimates and so on).
- **ROS 2 side**: holds planning, rule-based algorithms and tracking control to setpoints. It sends commands to the simulator on the topics of the command contract. The same contract is designed so that a real machine can also be connected.
- The 4-value `Action` (target vehicle speed, steering angle, boom/bucket angular velocity) is used as a high-level setpoint. It is used for learning and scripts. It is a separate layer from the machine-level commands.

**Priorities** (start from the top)

| # | Content | Completion criteria | Status |
|---|---|---|---|
| M1 | Machine-level command contract (`MachineCommand` / `MachineFeedback`) | Core types and validation, contract tests, round trip on Mock. Provisional until agreed with the real-machine integrator | Done (still provisional; not agreed with the real-machine integrator) |
| M2 | Wheel loader drive model (engine, hydraulic flow sharing, relief, traction force, brake) | A standalone model and tests that do not depend on Genesis. Switch the Genesis WL to drive with torque and force limits. Measure the response | The standalone model and tests are done. The Genesis WL can be driven with `control_mode="machine"`. The step response of cad_wl was measured in SIM time ([docs/algorithms.md §11.1](docs/algorithms.md#111-machine-level-drive-of-the-genesis-wheel-loader)). Remaining: simultaneous lever operation, slopes and payload, effect on RTF, calibration with real-machine data (P8) |
| M3 | ROS 2 adapter (separate process, async and newest first, also lockstep) | Command and state topics, time, epoch and expiry, transport performance (B05–B10 of P0-07) | The SIM bridge (realtime / lockstep) runs in Docker (Jazzy). It carries Mock and Genesis (wheel loader; cad_backhoe, cad_backhoe20, cad_dozer, cad_truck). Camera and reset, LiDAR and joint states, depth image (opt-in), GNSS heading and velocity, machine I/O profiles and sensor suites, remap to the `/wl` topic names (opt-in, provisional). A teleop sample that drives every CAD machine with standard messages (`Twist` / `JointState`), and the Genesis viewer while driving (docs/ros2.md §19). Experimental C++ frontend and shared memory (also for cad_backhoe, cad_backhoe20, cad_dozer and cad_truck; the default is rclpy). The bridge overhead varies with machine type, frontend and sensors, and the target of 10% or less was met only under some conditions (docs/ros2.md §12–§17). Remaining: B10 (Zenoh), the cause of the poor results with Fast DDS and multi, the cost of lockstep with cameras on cad_backhoe, cad_backhoe20, cad_dozer and cad_truck, matching the real machine's topic names, types and QoS |
| M4 | Move rule-based algorithms to the ROS 2 side (dig and loading procedures, setpoint tracking) | The same work as the existing `coaria.policies` can be completed over ROS 2 | Setpoint tracking (`coaria.control.TargetTracker`) and the planner / tracker nodes exist. On Mock (no terrain), all phases of the dig procedure proceed over ROS 2 (in lockstep, commands are bit for bit the same as the direct path). Digging over ROS 2 also proceeds with Genesis cad_wl (in lockstep, commands bit for bit the same as the direct path; `tests/test_ros2_genesis.py`). The truck loading procedure reaches done over ROS 2 with Genesis cad_wl and cad_truck (sample; in machine mode a lot spills beside the truck bed). Remaining: loading accuracy in machine mode, tracking with payload and on slopes, multiple loadings. Joint-level commands for cad_backhoe, cad_backhoe20, cad_dozer and cad_truck are also received over ROS 2 |
| M5 | Dynamics for other machines (excavator, also called backhoe; bulldozer; dump truck) | Per-machine command contracts and drive models, starting from the machine types that need them | Partly: a dynamic variant for every CAD machine type (Genesis rigid body), joint-level commands for cad_backhoe, cad_backhoe20, cad_dozer and cad_truck and sensor suites. Machine packages for bringing your own machine and machines with original mechanisms (joints driven directly by position, velocity or torque). Per-machine command contracts and drive models (engine, hydraulics) are not started |

- Further rendering work (P7, Nyx evaluation: [docs/rendering_basics.md §6.4](docs/rendering_basics.md#64-nyx-and-madrona)) and LeRobot / VLA (P5, P6) come after M1–M3.
- The parameters of the M2 drive model are to take a form that can be fitted with real-machine data (P8). Do not fix the real machine's response by estimate.
- Future (timing not decided, not started): joint work of construction machines with humanoids and small robots (wheeled, quadruped), and the distributed computing it needs. This is an approach only and is not implemented (simulation only). The draft rules are in [Future: humanoids, small robots and distributed computing](#future-humanoids-small-robots-and-distributed-computing-approach-only) (recommendations).
- Future features (joint work with humanoids and small robots, distributed computing for load balancing, terrain model compression, …) are listed in [Future direction](#future-direction).

## Goal

Make repeated work of construction machines (wheel loader, excavator, bulldozer, dump truck), such as digging, carrying, dumping and grading, work in simulation. Emphasize real-time operation, a design where the same command contract can also connect a real machine, photorealistic observations, and framework independence. Exactness of internal soil stress and of individual crushed-stone contacts is out of scope. Mass conservation and consistency between observation and physics are required.

## Phases and completion criteria

| Phase | Task | Completion criteria |
|---|---|---|
| P0 | Environment, technical spikes, transport performance | Candidate GPU/software versions to pin, the verification results below, the alternatives considered, provisional approval of the common contract |
| P1 | Core contract, Mock, survey of the existing real-machine ROS specification | Contract tests, agreement on frames/units/time/Action, I/O verification with recorded data |
| P2 | Minimal Genesis machine, Terrain T0 standalone | Closed-chain/steering tests, mass conservation in dig/load/dump, no negative volume |
| P3 | Integrating Terrain with the machine/rendering/sensors | Consistency of RGB, LiDAR and contact with dynamic terrain, work cycle, RTF measurement |
| P4 | ROS 2 bridge, async buffers, replay | Standard message compatibility, clock/epoch/TF, queue limits, B01–B13 |
| P5 | LeRobot/Gymnasium adapter | Observation/command round trip with the real-machine integrator's pinned version, dataset write/read without a real machine, keep the dependency-free core |
| P6 | Scripted expert, imitation learning/VLA | Sync of observations and actions, separated evaluation seeds, closed-loop task success rate, inference deadline/starvation tests |
| P7 | Photorealism, performance, local particles | PBR/HDRI and camera settings, verifying whether T1/T2 are needed, comparison of speed and image quality |
| P8 | Real-machine data identification, HIL/SIL | Response calibration with measured data |
| P9 | Reproducibility, research results | Pinned environment, performance tables, comparison tests, a summary of limitations and failure cases |

## P0 details

- P0-01: Read-only survey of the OS, GPU/VRAM, driver, CUDA, Python, ROS 2 and existing assets. Changes only after approval.
- P0-02: Minimal scene with a candidate Genesis version, GPU/CPU, fixed tick, warm-up, measurement.
- P0-03: Verify display, collision and LiDAR of a dynamic height field independently. If that is not possible, try fixed terrain + an independent height field, a simple reaction force and an explicit ray/mesh path. Full scene rebuilds are prohibited.
- P0-04: External force on the bucket/machine body, point of application/frame, release, limits. Also check the stability of closed chains.
- P0-05: Particle pool reuse, internal state reset, limits/overflow, computational load while inactive.
- P0-06: RGB 640x480 with Raster/Nyx, one machine → multiple machines, dynamic meshes, VRAM. High quality offline if needed.
- P0-07: Bring forward the transport mini-benchmarks among ROS 2 B01–B13. Compare rclpy sync/async, C++/SHM, Fast DDS/CycloneDDS/Zenoh. Decide on adopting rclcpp from measurements.
- P0-08: Agreement with the real-machine integrator on the LeRobot version, data and Action. Eden/Gymnasium are optional. Try a minimal dataset round trip.
- P0-09: Pin versions, record what was and was not done, and decide Go/No-Go for the following phases.

## TerrainCore

T0: the height field is the only ledger of deposited volume, and the bucket sweep volume is subtracted from it. The removed mass is moved to the payload, and capacity limits, spills, dump destinations, angle-of-repose relaxation and a simple reaction force are handled. State the volume/density conversion explicitly and do not double count. T1: introduce a fixed-length local particle pool. Display-only particles do not double count the ledger's mass. T2: local MPM and similar are decided by speed and validity. The detailed rules are in [docs/algorithms.md](docs/algorithms.md) §1 and [docs/extending/terrain_algorithms.md](docs/extending/terrain_algorithms.md) §3–§4.

## ROS 2 and learning execution modes

Distinguish HEADLESS (physics only), LEARNING (direct API), ROS2_REALTIME (async, newest first), ROS2_LOCKSTEP (explicit sync) and RECORDING (no loss, waits as needed). ROS2_REALTIME and ROS2_LOCKSTEP are implemented in the ROS 2 bridge for both Mock and Genesis. High-volume sensors are generated only when needed. A separate-process C++ frontend with shared memory is implemented as an experiment; the default is rclpy. Ordinary Python tensor references are not shared between processes. Define ownership, synchronization and release on exit for SHM/CUDA IPC. The LeRobot Robot Adapter and the Gymnasium environment are separate responsibilities. A real machine does not provide step/reset.

## Performance gates (provisional)

100 Hz physics, 20 Hz operation, Terrain and RGB, 10 Hz LiDAR, 100 Hz IMU, 5 Hz GNSS. Initial target Ubuntu 24.04, ROS 2 Jazzy, RTX 4060 Ti 8GB (on the host, only WSL2 with Ubuntu 22.04.5 was checked; Ubuntu 24.04 only inside the Docker images (`docker/Dockerfile`, the ROS 2 images)). RTF>=1 including sensors and ROS, RTF>=5 without rendering (stretch goal), RTF drop <=10% when the bridge is added at the same sensor load. P99 of in-bridge processing/command delivery within 5 ms is a provisional target. Measure with the speed limit removed; overruns of the period in real-time operation are measured separately. For each processing stage, record GPU sync, copies, serialization, drops, queues and VRAM. If it is slow, profile first, and do not silently disable default features.

B01 Genesis, B02 +Terrain, B03 +LiDAR, B04 +RGB, B05 sync rclpy, B06 async rclpy, B07 C++/SHM, B08 Fast DDS, B09 CycloneDDS, B10 Zenoh, B11 RViz, B12 MCAP, B13 direct policy. Comparisons use the same scene, commands, resolution, frequency and GPU conditions.

## Research

Real-machine dimensions, dynamic characteristics and sensor noise are calibrated with measurements; soil uncertainty is randomized within a plausible range. Comparison metrics are success rate, loaded amount, work time, trajectory, mass conservation, RTF and observation consistency.

## Future direction

Some parts exist already. Each is decided after measuring its need and its speed. The T0 ledger (mass conservation) and the RTF ≥ 1 target stay.

- **Simulation of joint work with humanoids and small robots**: run construction machines, humanoids, small robots (wheeled, quadruped) and simulated people as agents of the same form in one world. The rules are in [Future: humanoids, small robots and distributed computing](#future-humanoids-small-robots-and-distributed-computing-approach-only) ([2][3]).
- **Distributed computing for load balancing**: split the simulation work over several processes and computers. Keep one authority for physics and the ledger in one process, and move rendering and sensors, ROS 2 I/O and the policies to other processes. Distribute terrain changes with revisions. Inside a process, run independent work in parallel. Spatial partitioning is the last resort. Choose the transport after measuring ([1][4][5][6][11]).
- **Terrain model compression and paging**: split the terrain into tiles and keep fine grids only for the tiles around the machines. Store distant tiles compressed and load them when a machine comes near. Store and send changes as deltas against a revision. Compress the ledger (bulk volume) only losslessly; lossy (quantized) compression is only for the display and LiDAR copies ([1]).
- **Loading site terrain**: build height fields from survey point clouds or DEMs (GeoTIFF) and load them in tiles ([1][9]).
- **Soil model**: calibration of the digging resistance (the soil wedge exists, its soil values are not calibrated), compaction, dynamic soil that turns cut soil into particles and back into the terrain, several soil types, a material calibration procedure, 3D soil (overhangs, collapse) ([1][11]).
- **Driving on the terrain**: sinkage, ruts and slip under wheels and tracks; steering mechanisms, track tension, direction-dependent friction, suspension of tracked machines ([1][11]).
- **Machine power**: engine, torque converter, gearbox, differential, brakes; hydraulic circuits (pumps, valves, cylinders); tires ([1][11]).
- **Wider machine packages**: put machine-package machines into the multi-machine demo (`run_fleet.py`); support articulated machines with physical steered wheels and prismatic joints in the dynamic motion model; load convention-following URDF directly ([10]).
- **Sensor variety**: camera appearance in rain, fog, dust, at night and against the light, and LiDAR dropouts and false points in rain, fog and dust ([7][8]).
- **Keeping the speed**: contact reduction and recycling, merging bodies that do not move, simpler models ([1]).
- **Saving and replaying state**: save the state, terrain included, and restart from the same state; replay recorded runs ([1]).

For each item, fix the gap to what exists now ([docs/dynamics_scope.md](docs/dynamics_scope.md), [docs/terrain_materials.md](docs/terrain_materials.md)), the completion criteria and how to measure before building. Core does not depend on Genesis, ROS 2 and the like, and the distribution and compression formats must be expressible in Core types (standard library only).

## Future: humanoids, small robots and distributed computing (approach only)

Not implemented; simulation only.

- Principles: every agent (construction machine, humanoid, small robot such as a wheeled or quadruped robot, simulated person) is handled the same way: an `agent_id`, capabilities, commands and observations as a `schema_id` with named channels, and its own rate. `RobotState` is not extended. Each world has one authority (simulated time, epoch, T0 ledger and revision, physics scene). Other processes hold replicas and write only by sending commands to the authority. I/O and the policy leave the physics process first; spatial splitting is the last resort. The transport is chosen after measuring.
- Recommended now, for new code:
  1. No new single-machine-only APIs: name the agent in arguments and names.
  2. New messages and records carry the agent (or namespace), time domain, epoch and sequence.
  3. Do not mix wall clock and simulated time.
  4. New commands and observations use `schema_id` and named channels, not `RobotState`.
  5. Keep terrain changes exportable with a revision; no per-frame scene rebuild.
  6. Keep I/O (publish, conversion, disk, network) out of the physics loop; wait only explicitly in lockstep.
  7. Settings per agent (rate, schema, sensors, expiry); no new global constants.
  8. Bounded queues, with the overflow rule (newest first or reject) and its count recorded.
  9. Ground truth only in `ground_truth()` and evaluation topics.
  10. Do not loosen the domain guards or `network_mode: none`.
  11. New Core types use only the standard library (flat, serializable).

## References

**[1]** Algoryx Simulation AB, *AGX Dynamics User Manual*, AGX Dynamics 2.50.0.0. https://www.algoryx.se/documentation/complete/agx/tags/latest/doc/UserManual/source/index.html

**[2]** X. Gu, Y.-J. Wang, J. Chen, "Humanoid-Gym: Reinforcement Learning for Humanoid Robot with Zero-Shot Sim2Real Transfer", ICRA 2024 Workshop on Agile Robotics, arXiv:2404.05695. https://arxiv.org/abs/2404.05695

**[3]** K. Zakka et al., "MuJoCo Playground", arXiv:2502.08844, 2025. https://arxiv.org/abs/2502.08844

**[4]** P. Moritz et al., "Ray: A Distributed Framework for Emerging AI Applications", 13th USENIX Symposium on Operating Systems Design and Implementation (OSDI), 2018, arXiv:1712.05889. https://arxiv.org/abs/1712.05889

**[5]** Eclipse Foundation, Zenoh (pub/sub/query protocol). https://zenoh.io

**[6]** Modelica Association, Functional Mock-up Interface (FMI) 3.0.2. https://fmi-standard.org/docs/3.0.2/

**[7]** A. Dosovitskiy, G. Ros, F. Codevilla, A. López, V. Koltun, "CARLA: An Open Urban Driving Simulator", Proceedings of the 1st Annual Conference on Robot Learning (CoRL), PMLR 78:1–16, 2017, arXiv:1711.03938. https://arxiv.org/abs/1711.03938

**[8]** M. Hahner, C. Sakaridis, D. Dai, L. Van Gool, "Fog Simulation on Real LiDAR Point Clouds for 3D Object Detection in Adverse Weather", ICCV 2021, arXiv:2108.05249. https://arxiv.org/abs/2108.05249

**[9]** Open Geospatial Consortium, *OGC GeoTIFF Standard*, version 1.1, OGC 19-008r4. https://docs.ogc.org/is/19-008r4/19-008r4.html

**[10]** ROS, URDF XML specification. https://wiki.ros.org/urdf/XML

**[11]** A. Tasora, R. Serban, H. Mazhar, A. Pazouki, D. Melanz, J. Fleischmann, M. Taylor, H. Sugiyama, D. Negrut, "Chrono: An Open Source Multi-physics Dynamics Engine", High Performance Computing in Science and Engineering (HPCSE 2015), LNCS 9611, Springer, 2016, pp. 19–49, doi:10.1007/978-3-319-40361-8_2. https://projectchrono.org
