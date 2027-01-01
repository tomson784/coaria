# Motion model: scope of the kinematic and dynamic motion models, and differences from a real machine

English | [日本語](dynamics_scope.ja.md)

The **motion model** of a machine is chosen with `--motion kinematic|dynamic` (deprecated alias during 0.4.x: `--dynamics kinematic|physical`, `physical` = `dynamic`): kinematic motion model = the pose is set directly from the command, dynamic motion model = Genesis solves the machine as rigid bodies under forces and torques. This document summarizes, for each demo scene, what the kinematic motion model (`kinematic`) and the dynamic motion model (`dynamic`) simulate and what they do not. It also describes the limitations compared with a real machine. The content was compiled by reading the code and documents. No new measurements were made for this document.

Where the numbers come from:

- **Configured values** (speed and torque limits, gains, force limits and so on) are values in the code. All are provisional.
- **Measured values** (RTF, payload, tilt, slip and so on) are values recorded in the documents given in parentheses. Unless otherwise noted, they are from one run. They were measured with the digging resistance `simple` and the relaxation `axis` (the defaults are `auto` and `isotropic`).
- The environment and conditions of the RTF measurements are in [rtf_matrix.md](rtf_matrix.md) §2. Unless otherwise noted, physics is computed on the CPU and rendering is done on the GPU. The list of RTF per condition is [rtf_matrix.md](rtf_matrix.md).

All machine models are fictional machines made for simulation demos. Dimensions, masses, torques and so on are assumed values, not values of real products.

## Contents

<!-- toc:start -->
- [What is not realistic in either motion model](#what-is-not-realistic-in-either-motion-model)
- [Terms](#terms)
- [1. Summary](#1-summary)
- [2. Details per scene](#2-details-per-scene)
  - [2.1 Digging and truck loading (cad_wl, `genesis_wl.py`)](#21-digging-and-truck-loading-cad_wl-genesis_wlpy)
  - [2.2 cad_backhoe, cad_backhoe20, cad_dozer and cad_truck (`run_site.py`, `genesis_site.py` and `site_physical.py`)](#22-cad_backhoe-cad_backhoe20-cad_dozer-and-cad_truck-run_sitepy-genesis_sitepy-and-site_physicalpy)
  - [2.3 Multi-machine (`run_fleet.py`, `genesis_fleet.py` and `fleet_physical.py`)](#23-multi-machine-run_fleetpy-genesis_fleetpy-and-fleet_physicalpy)
- [3. Differences from a real machine (limitations)](#3-differences-from-a-real-machine-limitations)
  - [3.1 Machine parameters](#31-machine-parameters)
  - [3.2 Hydraulics and engine](#32-hydraulics-and-engine)
  - [3.3 Travel (tires and tracks)](#33-travel-tires-and-tracks)
  - [3.4 Soil (T0)](#34-soil-t0)
  - [3.5 Contact](#35-contact)
  - [3.6 Sensors](#36-sensors)
  - [3.7 Time and real time](#37-time-and-real-time)
  - [3.8 Command loss, people and obstacles](#38-command-loss-people-and-obstacles)
  - [3.9 Calibration](#39-calibration)
- [4. Which to use](#4-which-to-use)
- [5. What has not been checked](#5-what-has-not-been-checked)
- [6. Related documents](#6-related-documents)
<!-- toc:end -->

## What is not realistic in either motion model

Whichever motion model is chosen, the following do not behave as on a real machine. Details are in §3.

- There are no hydraulic cylinders, pump flow or relief. The exception is the wheel loader's control_mode "machine", which has a first-order-lag drive model (§3.2).
- There is no tire/track–soil model (sinkage, shear, ruts). Friction is only Genesis's isotropic contact friction (§3.3); its value can follow the soil (`--ground-grip soil`).
- The soil reaction force is computed with uncalibrated analytical formulas (§3.4).
- The state the policy receives is the simulation's ideal value. There is no noise and no delay (§3.6).
- Machine parameters are assumed values of fictional machines. They are not tuned against real machines (§3.1).
- Errors in sensor mount positions, encoder zero points and time calibration are not included by default (§3.9).
- Weather, lighting changes, people and site clutter are not handled. Images and point clouds have not been compared with real sensors (§3.6).
- No value has been compared with a real machine (§5).

## Terms

- **Dynamic motion model**: the machine moves as Genesis rigid bodies. Joints, wheels and rollers move by control with torque limits.
- **Kinematic motion model**: the pose is computed from commands and written directly. No Genesis forces act on the machine.
- **T0**: COARIA's height-field terrain (soil volume ledger). The cutting reaction force is computed with analytical formulas ([algorithms.md](algorithms.md)).
- **Feeding back the reaction force**: applying the T0 reaction force to the link of the tool (bucket and so on) as an external force (wrench). When fed back, it affects the machine's motion; when not, it is only logged.
- **Feeding back only the resisting direction**: a way of feeding back that applies only the component in the direction that opposes the tool's motion. It can stop the tool, but never pushes it back (`site_physical.tool_reaction`).
- **tick**: one physics step (10 ms, 100 Hz; one step is computed with 2 Genesis substeps). The control and camera rate (20 Hz) is every 5 ticks.
- **RTF**: simulation time ÷ wall-clock time. 1 or more means faster than real time.
- **W**: the machine's weight (mass × gravitational acceleration). 1.25·W is a force of 1.25 times the weight.
- **m·v/dt**: the magnitude of force that brings the tool velocity v to 0 in one tick (m is the machine mass, dt is one tick). The limit of the reaction force fed back only in the resisting direction.
- **control_mode**: the kind of wheel loader command ([interface_contract.md](interface_contract.md), [machine_io.md](machine_io.md)). "action" is the 4-value `Action` (vehicle speed, articulation angle, boom and bucket angular velocities). "machine" is machine-level input and goes through the drive model. "joint" is joint commands.
- **Rigid grains, grain pool**: small Genesis rigid-body stones (up to 60 by default). Most of the soil is handled by the T0 ledger, and grains represent part of it. With `--grains 0` there are no grains, only T0.
- **MPM**: Genesis's particle-solver soil. Opt-in, requires a GPU.
- **Proxy (MeshSet)**: a tool shape used only to push grains and particles. It is placed to match the machine's pose. Forces on the proxy do not reach the machine.
- **Support plates, support boxes**: the T0 pile is not a Genesis collision shape, so fixed plates and boxes are placed under the rollers and wheels instead. They are moved every tick to match the T0 height.
- **sphere_pair**: a setting that makes the roller collision shape two spheres instead of a cylinder. Used on the multi-machine quarry height field.
- **Render modes**: `sync` renders within the step and waits for the image. `deferred` (deferred readback, not deferred shading) delays reading back the image until the next camera period (images arrive one render late). `async` renders from a state snapshot in a separate process (digging and truck loading only). The script default is `deferred`, the API default is `sync`.
- **Render settings**: `--quality fast` (no post-processing), `balanced`, `camera`, and the ray tracer (`--renderer raytracer`) ([manual.md](manual.md) §5).
- **Camera names**: `ego` (fixed to the machine), `side`, `truck_side`, `ego_excavator` and so on. The list is in [manual.md](manual.md) §5.1.
- **Cell**: the grid size (m) of the T0 height field. The multi-machine default is 0.2 m.
- **crowd**: the phase in which the wheel loader pushes into the pile while raising the boom and bucket ([demo_motion.md](demo_motion.md)).
- **Passive earth pressure**: the force with which soil pushes back when a tool pushes it. One of the terms of the T0 reaction force ([algorithms.md](algorithms.md)).
- **coarse_rock**: one of the materials (large rocks). The others are soil and crushed_stone ([terrain_materials.md](terrain_materials.md)).
- **`stall_retry`**: the rule by which the dozer retries when it stalls while pushing.
- **Sensor suite, taps (`sensor_taps`)**: the models of sensors such as GNSS, IMU and encoders in the machine I/O, and the simulation values they are based on ([machine_io.md](machine_io.md)).
- **realtime, lockstep**: ways of running the ROS 2 bridge. realtime advances in step with the wall clock. lockstep advances by waiting for each exchange of commands and sensor data ([ros2.md](ros2.md)).
- The detailed table per contact pair is in [contacts.md](contacts.md). This document gives only the summary.

## 1. Summary

| Scene (script) | Machine | Dynamic motion model | Kinematic motion model |
|---|---|---|---|
| Digging (`run_dig.py`) | cad_wl | **Default**. Rigid body, wheel velocity control, sprung wheels, T0 reaction force fed back to the machine | Pose is placed by computation. Reaction force is computed but not fed back. No slip or stall |
| Truck loading (`run_truck_loading.py`) | cad_wl + fixed dump truck (displayed as cad_truck) | **Default**. Same as digging. Rigid contact with the dump truck | Same as digging. No contact with the dump truck (monitoring only) |
| Site scene, one machine (`run_site.py`) | cad_backhoe, cad_backhoe20, cad_dozer | **Default**. Rigid body, driven by rollers, work equipment under position control with torque limits, reaction force fed back only in the resisting direction | Pose integrated with speed limits. Reaction force not fed back |
| Site scene, one machine (`run_site.py`) | cad_truck (tips the bed) | **Default**. Rigid 6 wheels, the bed moves as a Genesis revolute joint (hinge), payload mass put on the bed | Pose is placed by computation |
| Multi-machine (`run_fleet.py --models cad`) | cad_backhoe, cad_wl, 2 dump trucks | **Default**. Excavator and loader are rigid bodies. Rigid contact between machines and between machines and dump trucks | Excavator and loader are moved kinematically. Dump trucks are rigid in both motion models |
| Any layout (`run_scene.py`) | Any machines, any number | **Default**. Every machine is a rigid body. The reaction force is returned only against the motion. Rigid contact between machines | The pose is computed. The reaction force is not returned. Machines pass through each other |

How to choose: every script selects with `--motion dynamic|kinematic` (`run_dig.py`, `run_truck_loading.py`, `run_site.py`, `run_fleet.py`, `run_scene.py`). The default of every script is the dynamic motion model. The exception is a machine package (excavator, bulldozer, kind `custom`) without a `[dynamic]` table, which uses the kinematic one.

What is the same in both motion models:

- The T0 terrain computation (cutting, carrying, collapse) and the reaction-force computation itself.
- Cameras (only the source of the pose differs).
- The policy and the command format. Rates are physics 100 Hz, control 20 Hz, camera 20 Hz.

## 2. Details per scene

### 2.1 Digging and truck loading (cad_wl, `genesis_wl.py`)

Both scripts drive the machine with the 4-value `Action` (control_mode "action"). The policy runs at 20 Hz. The dump truck in truck loading does not move. It is displayed as cad_truck. Its collision is fixed boxes (chassis, cab, and the 4 walls of the bed).

| Item | Dynamic motion model (default) | Kinematic motion model |
|---|---|---|
| Motion | Free-base rigid body (URDF). Joints (articulation, boom, bucket) use stiff position PD (force range ±1e7 N·m). Articulation approaches the angle target at 0.5 rad/s. Boom and bucket integrate the target with speed limits (0.35, 0.8 rad/s), clamped to at most 0.1 rad ahead of the joint. Therefore the static force is at most about kp × 0.1 (boom 2e6, bucket 5e5 N·m; computed from the code, not measured). Wheels are velocity-controlled, and the target ramps up at 1.5 m/s² to at most 3 m/s. The torque limit per wheel is 200 kN / 4 × radius | `KinematicLoader` integrates the same `Action` (acceleration 1.5 m/s², the same speed limits, yaw rate from the articulation formula). No slip, traction limit or stall on the pile (docstring of `KinematicLoader` in `parts/loader_kinematics.py`) |
| Ground support | The ground plane (z = 0) and a fixed box per wheel (2.0 × 0.8 × 1.0 m). Every tick, each box is moved so that its top matches the T0 line under the wheel (effective where the ground is 3 cm or more above the reference). The T0 pile itself is not a collision shape | No contact. The front and rear axles are placed at the highest T0 point under the tires. Pitch only, no roll |
| Sinking, tilting, slipping | Does not sink (wheels do not deform T0; only the suspension compresses). As a rigid body, rollover and side slip can occur, but have not been measured (not verified) | Does not sink, roll over or slip. The pose jumps at T0 cell steps (about 1° per tick, 5 to 10 cm at the bucket) |
| Reaction force (`simple`) | The T0 reaction force is capped at 250 kN and fed back to the bucket link as an external force (wrench). The pushing-back component is also applied. The cutting force acts at the cutting edge, the payload weight at the mean position of the outline points. The payload is an external force only; the link mass and inertia are unchanged. Interacts with T0 using the pose of the previous step, and the reaction force takes effect in the next step (1-tick delay; docstring of `_terrain_part`) | Computed and logged (`terrain_force_N`) but not fed back to the machine. The payload does not affect motion |
| Grains (rigid grain pool) | Hit the hollow bucket plates and the whole URDF including wheels and body | Hit only the bucket-shaped proxy (MeshSet). Wheels and body pass through |
| MPM (opt-in, GPU) | The machine couples with particles (`coup_friction=0.5`) | Particles only hit the proxy, and their reaction force does not reach the machine |
| Dump truck | Rigid contact (chassis, cab and the 4 walls of the bed) + monitoring | No contact. Monitoring only |
| Sensors | Cameras, LiDAR (when configured), machine I/O sensor suite (`sensor_taps`: GNSS, IMU, articulation encoder, wheel speed) | Cameras, LiDAR. `sensor_taps` and `camera_extrinsics` are not available (NotImplementedError) |
| Commands not available | — | control_mode "machine" and "joint", PBD particles, `set_control_mode` |

Cost (RTF, recorded values; cameras at 640×360, 20 Hz):

| Condition | Dynamic motion model | Kinematic motion model |
|---|---|---|
| Digging, no cameras, grain pool | 3.14 (rtf_matrix.md §4.3, 15 s) | 3.21 (same) |
| Digging, no cameras, T0 only | 4.56 (`--grains 0`, rtf_matrix.md §4.3) | 19.84 (same) |
| Digging, 1 camera side (fast) | `sync` 1.25 (median of 3 runs 1.39), `deferred` 1.72, `async` 2.15 (rtf_matrix.md §4.1 and §4.2) | `sync` 1.18 (reference value; rtf_matrix.md §4.3) |
| Digging, ego and side (fast) | `deferred` 1.32 | Not measured |
| Truck loading, no cameras, grain pool | 3.64 (rtf_matrix.md §4.3, crushed_stone, 30 s) | 4.00 (same) |
| Truck loading, `--cameras truck_side` (fast) | 1.76 (with walls), 2.21 with `--grains 0` (contacts.md §4) | 1.85 (contacts.md §4) |

Recorded differences in behavior (one run each): the maximum payload in digging is 6971 kg in the dynamic motion model and 7667 kg in the kinematic motion model. The dump truck payload is 10735 kg (dynamic) and 14210 kg (kinematic). The kinematic motion model does not stall, so it loads more.

ROS 2: on the bridge of one machine, the wheel loader uses the default control_mode "machine" and is in the dynamic motion model only (`adapters/ros2/backend.py` does not pass `motion`). On the bridge for several machines ([ros2.md](ros2.md) §20) it takes joint-level commands in both motion models. With the external topic bridge, an optional extension ([ext_topics_bridge.md](ext_topics_bridge.md)), the wheel loader is also in machine mode of the Genesis dynamic motion model. The model is cad_wl (`ext_topics/machines.py`, same document §1).

### 2.2 cad_backhoe, cad_backhoe20, cad_dozer and cad_truck (`run_site.py`, `genesis_site.py` and `site_physical.py`)

A scene with only one machine. The default is the dynamic motion model. The dynamic motion model exists for cad_truck, cad_backhoe, cad_backhoe20 and cad_dozer (`site_physical.py`). The `SiteState` the policy receives is the simulation's ideal value in both motion models.

| Item | Dynamic motion model (default) | Kinematic motion model |
|---|---|---|
| Motion (crawler) | A rigid body built from the CAD URDF keeping only the actuated joints (display links are merged into the links that carry them). Travel uses velocity control of the left and right rollers (with torque limits). No sprockets or tracks. A yaw-rate PI is added for turning (without it, only 0.07 to 0.26 of the command is achieved) | Travel commands are limited by the maximum speed and maximum yaw rate, ramped at 0.8 m/s² and 0.6 rad/s², and integrated. Joints are integrated with per-role speed limits and clamped to the URDF range |
| Work equipment | Genesis position PD (ω 20 rad/s). The target is at most 0.1 rad ahead of the joint. Torque limits (cad_backhoe: swing 42, boom 20, arm 33, bucket 12.5 kN·m, provisional). Feedforward supporting gravity and reaction force is added (in place of cylinders holding the load) | Speed limits only (hydraulic-like speed limits; no force model) |
| Motion (cad_truck) | The same rigid 6 wheels as the multi-machine dump trucks (sprung, turns by left–right speed difference, no steering linkage). The bed is a Genesis revolute joint (hinge) tilted by position PD (torque limit 2.6e5 N·m, provisional) | Pose is placed by computation. When the bed tips, the payload slides and falls from the rear edge (computed) |
| Ground support | Rollers and wheels stand on the plane (z = 0). cad_backhoe and cad_backhoe20 have a support plate per track (appears where T0 is 0.15 m or more above the reference; rises at most 0.5 cm per tick). cad_truck has a support box per wheel. cad_dozer has no support plates and ignores the soil under its tracks. With `--pit-entry` it has them too, but only in the pit, where plates and boxes are all that carries a machine ([algorithms.md](algorithms.md) §1.13) | A least-squares plane is fitted to the points under both tracks and raised to the highest point. The plane gradient is clamped to ±0.6 (about ±31° in pitch and roll; `site_unit.py`) |
| Sinking, tilting, slipping | Rollover, slip and roll can occur. The top of a support plate rises by at most 0.5 cm per tick (`plate_rise`), so a plate does not throw the machine up when it appears. cad_backhoe20 on coarse_rock (resistance `simple`): pitch 0.44°, slip 0.39 m. On spills smaller than 0.15 m, the tracks pass along the ground (z = 0) and look sunken. No soil sinkage or track shear | Does not sink, roll over or slip |
| Reaction force (`simple`) | Fed back only in the resisting direction. The cutting and passive earth pressure forces act at the cutting edge, opposite to the cutting-edge velocity (0.1 s low-pass), up to m·v/dt. No pushing back. The total is capped at 1.25·W. Computed with the tool pose of the previous step and takes effect in the next step (1-tick delay). Inside the patch of the MPM `region`, T0 is stopped, so there is no resistance (with `cut`, the T0 reaction force is fed back) | Computed and logged but not fed back (`terrain_reaction_fed_back` in report.json is False) |
| Payload | The payload in the excavator bucket is an external force (weight) only. cad_truck puts the bed payload into the mass, center of mass and inertia of the `payload` link (at every change of 50 kg, or of 5 cm of the center of mass) | Does not affect motion |
| Grains, MPM | Grains hit the work tool proxy (grain forces do not reach the machine). The reaction force of MPM particles does not reach it either | Grains hit the proxy, and the body passes through |
| Contact | The work tool has CAD collision shapes, but in a single-machine scene there is nothing to hit ([contacts.md](contacts.md) §1.1) | None |
| Sensors | Cameras. LiDAR and the sensor suite (GNSS, IMU, encoders, track and wheel speeds) go through `SiteJointBackend` and the ROS 2 bridge (not in `run_site.py`). Taps read the Genesis body velocity and the actual roller velocities | The same sensors are available. Body velocity is the pose difference (including the steps of the plane fit), travel speed is the no-slip value |

In the dynamic motion model the dozer slows to 0.15 to 0.3 m/s while pushing (1.1 m/s in the kinematic motion model). The dozer stall rule (`stall_retry`) is active only in the dynamic motion model.

Cost (RTF, recorded values):

| Condition | Dynamic motion model | Kinematic motion model |
|---|---|---|
| cad_truck, no cameras, grain pool / T0 (rtf_matrix.md §4.3, 20 s) | 4.52 / 7.00 | 8.20 / 64.82 |
| cad_backhoe, same as above | 2.67 (median of 3 runs 2.78) / 4.06 | 4.61 (median 4.52) / 23.16 |
| cad_dozer, same as above | 2.61 / 3.77 (reference value) | 3.79 / 17.98 |
| cad_backhoe20, same as above | 2.61 / 3.99 | 4.14 / 19.32 |
| 1 camera side (fast, `sync`, grain pool): cad_backhoe / cad_backhoe20 / cad_dozer / cad_truck (rtf_matrix.md §4.3) | 1.32 / 1.19 / 1.36 / 1.84 | 1.80 / 1.48 / 1.60 / 2.75 |
| MPM, GPU, ego and side (`sync` rendering, reference values) | 0.50–0.80 | — |

RTF of the kinematic motion model with MPM (GPU) is in rtf_matrix.md §4.6.

ROS 2 bridge (cad_backhoe, cad_dozer, cad_truck, [ros2_measurements.md](ros2_measurements.md) §16.7): realtime advances in step with the wall clock, so RTF 1.000 means "keeps up without falling behind" and is the upper bound of speed (1.000 in all conditions). The bridge overhead in lockstep is 34 to 43% in the kinematic motion model, and 9 to 12% for cad_backhoe and cad_dozer in the dynamic motion model (cad_truck in the dynamic motion model is a separate measurement, ros2_measurements.md §16.7.1). Only cad_backhoe in the dynamic motion model meets the target of 10% or less.

### 2.3 Multi-machine (`run_fleet.py`, `genesis_fleet.py` and `fleet_physical.py`)

A scene with cad_backhoe (excavator), cad_wl (wheel loader) and 2 dump trucks. The default is the dynamic motion model. The dynamic motion model requires `--models cad`. cad_backhoe20 is not in the multi-machine scene. The ground is the quarry collision height field (`gs.morphs.Terrain`), and the work areas are flat surfaces at z = 0.

| Item | Dynamic motion model (default) | Kinematic motion model |
|---|---|---|
| Excavator | Same as the crawler of §2.2 in the dynamic motion model. On the quarry height field, the rollers use "sphere_pair" | Same as the kinematic motion model of §2.2 |
| Wheel loader | The same action-mode machine as the digging machine in the dynamic motion model (docstring of `fleet_physical.py`). Torque limits: articulation 140 kN·m, boom 1.5 MN·m, bucket 550 kN·m (provisional). Unlike digging, the reaction force uses the same resisting-direction-only formula as the excavator, up to 1.25·W (252 kN) | `KinematicLoader` (§2.1) |
| Dump trucks | Rigid 6 wheels in both motion models (sprung, turns by left–right speed difference, torque ±1.6e4 N·m, friction 1.0). The bed does not tilt (no dumping). The payload goes into mass, center of mass and inertia | Same |
| Ground support | Excavator: rollers stand on the height field, with a support plate per track. Loader: a support box per wheel. Dump trucks: a support box per wheel, so they drive over spilled T0 piles | Excavator and loader are placed on T0 by computation. Dump trucks are the same as in the dynamic motion model |
| Sinking, tilting, slipping | The excavator shifts from the swing reaction (up to 0.21 m and 1.7°, contacts.md §4). The loader pitches 21 to 24° when climbing the pile | Excavator and loader do not sink, roll over or slip. The loader's tool pose jumps at pitch steps |
| Reaction force | Both excavator and loader feed back only in the resisting direction. The loader is stopped by this force during crowd and loads less than in the kinematic motion model. Dump truck B payload with cell 0.2, `--grains 0` and 2 cameras: 5.90 m³ (dynamic) and 8.35 m³ (kinematic) (contacts.md §4). The dynamic motion model does not reproduce bit for bit between runs | Computed but not fed back |
| Contact | Work tool ↔ dump truck, loader ↔ dump truck B, excavator work tool ↔ loader are rigid contacts (the excavator and loader work areas are 24 m apart, and it has never happened; contacts.md §1). Planner avoidance and monitoring are also used | Machines and dump trucks pass through each other. The excavator avoids by planning, and the monitor reports the depth |
| Grains | The excavator uses the proxy. The loader hits with its own bucket, wheels and body | Both use the proxy |
| Sensors | Cameras only (fixed, following, ego). No LiDAR, no sensor suite such as IMU, no ROS 2 bridge | Same |

Cost (RTF, recorded values):

| Condition | Dynamic motion model | Kinematic motion model |
|---|---|---|
| `--grains 0 --quality fast --cameras excavator,ego_excavator` (contacts.md §4) | 1.29 | 1.72 |
| No cameras, cell 0.2, grain pool / T0 (rtf_matrix.md §4.3, 20 s) | 1.39 (median of 3 runs 1.38) / 1.75 (reference value) | 2.02 / 3.54 |
| No cameras, cell 0.1, grain pool / T0 (same) | — | 1.81 / 3.07 |
| 1 camera overview (fast, `sync`, cell 0.2, rtf_matrix.md §4.3) | 0.56 | 0.74 (`deferred` 1.34, §4.2) |
| 4 cameras 640×360 fast | 0.53 (`deferred`, 8 s, cell 0.1) | 0.90–0.92 (`deferred`, 30 s, cell 0.2, 2 runs). 0.77 with `sync` and cell 0.1 (rtf_matrix.md §4.1) |

The 4-camera row differs in length and cell between the dynamic and kinematic motion models, so the values cannot be compared directly.

## 3. Differences from a real machine (limitations)

Neither motion model predicts the behavior of a real machine. The differences are listed item by item.

### 3.1 Machine parameters

- All models are fictional, self-made models. Dimensions, masses and inertias are exported values or assumed values. The masses of the upper parts of cad_backhoe20 are also assumed values.
- Joint speeds, travel speeds, torque limits, gains, friction and roller sizes are all provisional and have not been compared with real machines. The torque limits of the loader and crawlers were set to match the uncalibrated T0 reaction force.
- The effort (1000) in the cad_wl URDF is an assumed value, and `genesis_wl` overrides it (±1e7 in action mode, the drive model limits in machine mode).

### 3.2 Hydraulics and engine

- Every machine, both motion models: a delay between command and motion (dead time, first-order lag, limit on the change) can be set with `actuators` ([manual.md](manual.md) §4.6). It is off by default. `configs/actuators/` has files with published or assumed values, none measured on these machines. Joints do not influence each other through it (no shared pump).
- Kinematic motion model: speed limits only.
- Dynamic motion model, digging and truck loading (action mode): no hydraulics and no engine. Stiff position PD. Whether joints stall under digging resistance has not been measured in this motion model (not verified). We think they rarely stall because the PD is stiff, but this is an estimate from the code.
- Dynamic motion model, wheel loader control_mode "machine" (the ROS 2 default): there is a first-order-lag drive model (engine lag and speed drop, one pump, spool dead band and lag, steering priority, pressure estimate, torque-converter-like traction, brakes). No cylinders, linkage dynamics, transmission or differential. All values are provisional. In the measurement with cad_wl (CPU, one run per case; angular velocity commands of `wl_joint_rate_example`, `scripts/measure_dig_stall.py`, [algorithms.md §7.6](algorithms.md)), the joints do not stall under T0 resistance; only the travel speed drops (1.5 → 0.99 m/s on a high pile).
- Dynamic motion model, cad_backhoe, cad_backhoe20, cad_dozer and cad_truck: position PD with torque limits and load-holding feedforward. Pumps, flow distribution, relief and cylinder geometry are not part of the dynamics. Cylinders are display links (`site_physical.py`). There is no travel motor model either.
- No motion model has joint friction, backlash or hysteresis, a swing brake matched to the swing inertia, or competition for flow and engine power between travel and work equipment. The exceptions are the drive model of the wheel loader in machine mode (one pump, steering priority) and the actuator backlash and dead time added to RAW commands by machine I/O profiles (machine_io.md §4.3; example values).

### 3.3 Travel (tires and tracks)

- Tires: rigid cylindrical wheels with only Genesis's isotropic contact friction. No tire model, transmission, differential or slip model. Slip arises only from contact friction. The wheel loader's springs lump together tire and axle compliance. Real wheel loaders have no axle springs.
- By default the friction is 1.0 for wheels, and for tracks 1.0 on the flat ground and 0.8 on the plates over soil (`cad_dozer` has no plates). Genesis takes the larger value of the two bodies in contact: the flat ground, the boxes under the wheels, `cad_wl` and `cad_truck` have 1.0, the crawlers and their plates 0.8.
- Tracks: rollers with isotropic friction. No sprockets, tracks, track–soil shear or sinkage. The roller contact forces show spikes of 12 to 214 times the static share, but the cause has not been investigated.
- By default the friction does not change with the ground material. With `--ground-grip soil` it follows the soil under each wheel or roller, for `soil` and `crushed_stone` ([manual.md](manual.md) §6.8). The values are typical ones and not calibrated.
- Dump trucks: rigid cylindrical wheels, turning by left–right speed difference, no steering linkage or bogies.
- The dead-reckoning factor 0.94 (loader in the dynamic motion model) is a value specific to this simulator (algorithms.md).
- Tire and track wear, ground bearing capacity and slope failure are not handled.

### 3.4 Soil (T0)

- The terrain is a height field, with collapse by the angle of repose and uncalibrated analytical resistance (cutting, passive earth pressure, payload weight). The model `simple` has no shear failure wedge, compaction or T0 cohesion. The model `wedge` computes a failure wedge with cohesion, larger in firm soil (`--pile-soil firm`, [algorithms.md](algorithms.md) §1.12). The default `auto` is `wedge` where its force acts on the machine, else `simple`. In the kinematic motion model the force is only logged. In the dynamic motion model it is available for `cad_wl`, `cad_backhoe`, `cad_backhoe20` and `cad_dozer`, and acts on the machine. Soil values are uncalibrated. The cohesion value of soil grains was chosen by appearance.
- No moisture content and no compaction by machines. Soil differs by place only as firm or loose. No rocks larger than the grain pool grains.
- The T0 pile is not a vehicle collision shape. Wheels and rollers are supported by support boxes and plates. Wheels do not deform T0, and there are no ruts or sinkage.
- With `wedge` the reaction force is fed back in the same way in every scene: the resistance acts only against the motion, the limit holds for the resistance alone, and the payload weight acts whole.
- With `simple` how the reaction force is fed back differs by scene. The loader in digging and truck loading feeds back the force capped at 250 kN as is. The dynamic motion model in the site and multi-machine scenes use the resisting-direction-only formula that does not push back (up to 1.25·W).
- Rigid grains are representative; most of the payload comes from the ledger. Grains do not collide with the T0 pile, and return to the height field when they touch it.

### 3.5 Contact

- See the table in [contacts.md](contacts.md) for what contacts what.
- In the kinematic motion model, the machine body hits nothing (dump trucks, other machines, grains). Only the tool proxy hits grains and MPM particles (contacts.md §1.2). Avoiding dump trucks and other machines is the job of the policy and planner.
- In the dynamic motion model, on collision, the machine side with torque limits moves (cad_backhoe test; contacts.md §4). Not tested with the wheel loader.
- Scenery, plant and conveyors are display only and do not collide.
- Rewriting the work tool mask is not a public Genesis API (contacts.md §5).

### 3.6 Sensors

- The state the policy receives (`Observation.state`, `SiteState`, joint feedback) is the simulation's ideal value in both motion models. There is no noise and no delay. It includes values not available on a real machine.
- Noise, delay and quantization exist only when the machine I/O sensor suite is used. The values are examples (machine_io.md). The mount positions are not real-machine mounts either. The wheel loader sensor suite is dynamic motion model only on the bridge of one machine. In `run_scene.py` and on the bridge for several machines it works in both motion models. `run_fleet.py` has no sensor suite.
- IMU acceleration is the difference of the mount-point velocity. In Genesis, landing after a reset and hard braking produce large spikes (machine_io.md). The kinematic motion model's IMU is a pose difference; whether it spikes at cell steps is not verified.
- LiDAR is COARIA's ray casting. The terrain is ray cast against the T0 height field (with the particle proxy height field overlaid when a particle patch exists; [granular_entities.md](granular_entities.md) §3.4). By default it sees only the terrain. Machines and trucks added with `lidar_objects` are ray cast against their visual meshes (numba BVH; NumPy when numba is missing). Range noise is 0 by default, and there is no motion distortion (skew) (`lidar_model.py`). `run_fleet.py` has no LiDAR.
- The ranges of the camera image post-processing (exposure, white balance, distortion, noise, JPEG) are provisional and not matched to real cameras. The default `fast` has no post-processing. The time is the render time and does not include post-processing time (algorithms.md).
- Images and point clouds have not been compared with real sensor data. Scenes and appearance were made for demos. Rain, fog, dust, night, backlight, people and site clutter, and lens dirt are not handled (no processing for them is found in `src/`; the camera model has post-processing such as sky and distance haze, lens distortion and exposure; `rendering/camera_model.py`). This gap is the same whichever motion model is chosen.
- There is no payload weighing sensor (load estimation). The reported payload is a simulation value.
- There is no communication delay or loss of the machine bus (CAN and so on), other than command expiry and the sensor delay and dropout settings (machine_io.md §6).

### 3.7 Time and real time

- Rates: physics 100 Hz (substeps 2), control 20 Hz, camera 20 Hz, T0 interaction every tick, collapse 20 Hz, LiDAR 10 Hz. Each sensor of a sensor suite samples at the rate written in the suite (example suite: IMU 100 Hz, GNSS 10 Hz, articulation encoder 100 Hz, wheel speed 50 Hz; machine_io.md §5). These are not agreed with real-machine rates.
- With deferred readback, images arrive one render late. Images carry the acquisition time.
- Machines in the dynamic motion model (site and multi-machine crawlers; digging, truck loading and multi-machine wheel loaders) interact with T0 using the pose of the previous step, and the reaction force takes effect in the next step (1-tick delay; `_terrain_part` in `genesis_wl.py`).
- Joint commands act without an actuator delay by default. One can be set for every machine with `actuators` (§3.2).
- RTF values are recorded values, mostly from one run. With cameras, some conditions fall below 1 (example: multi-machine with 4 cameras, kinematic motion model 0.77 to 0.92, dynamic motion model 0.53; §2.3).
- The RTF drop due to lockstep in the ROS 2 bridge exceeds the 10% target in many conditions (§2.2).

### 3.8 Command loss, people and obstacles

- When no command (`Action`) arrives or it expires, the Mock sets the travel speed to 0 and holds the joint angles (`mock.py`). The wheel loader of `genesis_wl.py` also stops the wheels and holds the work equipment.
- People, obstacles, ROPS (rollover protective structure) and rollover margin are not handled.

### 3.9 Calibration

The same in both motion models.

- The sensor mount position and orientation (extrinsics) written in the suite are taken as the exact true values. There is no setting to add mount errors (`SensorSpec` and `Noise` in `core/sensors.py`). Camera and LiDAR mounts are likewise exactly as configured.
- Joint encoders have only noise and quantization. There is no setting to add a zero-point offset (`JointEncoderModel` in `machine_io/sensors/models.py`).
- The bias random walk of IMU and GNSS is 0 unless written. The example suite writes gyro 1e-5 and accel 1e-4 for the IMU (GNSS 0). Wheel and track speeds can have a scale error (`scale_error`, default 0) (machine_io.md §5, `Noise` in `core/sensors.py`).
- Machine dimensions such as link lengths are taken as the exact model values. There are no dimension errors.
- Time: all sensors use the same simulation time. There is no per-sensor clock offset or drift. The configurable delay (`latency_s`) is rounded to ticks (`machine_io/sensors/sampler.py`).

## 4. Which to use

A rough guide. Whichever is chosen, the limitations of §3 remain.

| Use | Guide | Reason |
|---|---|---|
| Collect perception data (camera images, LiDAR) | The kinematic motion model is often enough. Use the dynamic motion model if tilt or stall on the pile is needed | Cameras and LiDAR are the same in both motion models. Without cameras, the kinematic motion model has a higher RTF (example: digging T0 only, 19.84 / 4.56, rtf_matrix.md §4.3). With the grain pool or cameras the difference is small (digging with grain pool: 3.21 / 3.14). However, in the kinematic motion model the pose jumps at steps and there is no roll (loader). In both motion models, images and point clouds have not been compared with real sensors, and there are no environmental factors such as weather, lighting or people. The default LiDAR sees only terrain (§3.6) |
| Run many policy training runs and trials | Check the approach with the kinematic motion model, then re-check with the dynamic motion model | The kinematic motion model does not stall and the reaction force has no effect, so results differ, for example it loads more than the dynamic motion model (§2.1) |
| Look at the effects of reaction force, stall, slip and payload | Dynamic motion model | The kinematic motion model does not feed back the reaction force. However, the dynamic motion model's reaction force is not calibrated either |
| Check contact between machines and dump trucks, or between machines | Dynamic motion model (rigid contact) + monitoring. The kinematic motion model has monitor reports only | [contacts.md](contacts.md) |
| Use a sensor suite (IMU, GNSS, encoders) | Wheel loader on the bridge of one machine: dynamic motion model. Other machines, and every built-in machine in `run_scene.py` and on the bridge for several machines: both motion models | The backend of the single wheel loader (`GenesisWheelLoaderBackend`) has no `sensor_taps` in the kinematic motion model |
| Run with ROS 2 | Bridge of one machine: the wheel loader in the dynamic motion model only; cad_backhoe, cad_backhoe20, cad_dozer, cad_truck selected with `--motion` (`BridgeConfig.motion`). Several machines: the scene bridge (ros2.md §20), both motion models for every built-in machine (a machine package: those it supports); the scene of `run_fleet.py` is not available. With the external topic bridge, an optional extension ([ext_topics_bridge.md](ext_topics_bridge.md)), the excavator is in the kinematic motion model only (no reaction force, hydraulics or slip), the wheel loader is in the Genesis dynamic motion model (cad_wl, §2.1), and `--motion` is not used | `adapters/ros2/backend.py`, ros2.md, `ext_topics/machines.py` |
| Prioritize RTF (real time, many cameras) | Kinematic motion model, `--grains 0`, `fast`, deferred | The RTF tables in §2. The dynamic motion model lowers RTF |
| Estimate work time and work amount | Use neither | Work time and amount are scenario outputs, not predictions |

## 5. What has not been checked

- The rollover and side-slip margins of the wheel loader (dynamic motion model).
- The impact when support plates and boxes appear has not been measured with the current settings (plate appearance height 0.15 m).
- Whether the wheel loader (action mode) joints stall under digging resistance (the measurement in algorithms.md §7.6 is in machine mode).
- Whether applying the loader payload weight at the mean position of the outline points biases the pitch.
- Behavior of the depth camera in the kinematic motion model and of `lidar_objects="all"` (for the latter, there is only one CPU test with cad_wl in the kinematic motion model).
- The wheel loader in the kinematic motion model on GPU: only the combination with MPM was run, once each. Running on GPU with the grain pool or T0 only is not verified.
- Whether the IMU tap of the kinematic motion model produces large spikes at T0 cell steps (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck).
- Whether grains hit the body and rollers of the crawler in the dynamic motion model (an estimate from the mask table; documents and tests cover only dump trucks).
- Whether the weight of grains resting in the bucket of the crawler in the dynamic motion model enters the external force through the T0 payload (an estimate from the code).
- Whether rigid contact between the loader and dump truck B occurs in the multi-machine scene in the dynamic motion model. The behavior of excavator–loader contact (it has never happened).
- The cause of excavator shift in the multi-machine dynamic motion model (0.21 m and 1.7°) and of the vertical acceleration spikes.
- The variation and reproducibility of RTF in the dynamic motion model, and RTF with GPU, ROS 2, `--render async`, quality balanced or higher, and `--telemetry`. Many RTF values are from one run, and some are reference values from concurrent runs.
- Comparison with a real machine for any value. The repository has no real-machine comparison.

## 6. Related documents

- [contacts.md](contacts.md): contact table, excavator truck clearance, contact monitor
- [algorithms.md](algorithms.md): T0 reaction-force formulas, support boxes, drive model, camera image post-processing
- [algorithms.md §6](algorithms.md#6-excavator-bulldozer-and-dump-truck-kinematic-and-dynamic-motion-models): kinematic and dynamic motion models of the excavator, bulldozer and dump truck (`run_site.py`)
- [algorithms.md §4](algorithms.md#4-wheel-suspension), [§11.1](algorithms.md#111-machine-level-drive-of-the-genesis-wheel-loader): wheel loader suspension and drive model
- [algorithms.md §10](algorithms.md#10-cad-model-normalization), [manual.md §7.4](manual.md#74-shipped-cad-models-assetsmodels): machine models
- [terrain_materials.md §4](terrain_materials.md#4-rigid-grain-pool-t1-default-for-all-materials): rigid grain pool
- [interface_contract.md](interface_contract.md#where-observation-values-come-from-provisional): where observation values come from (ideal or measured)
- [machine_io.md](machine_io.md): sensor suites and the machine I/O contract
- [ext_topics_bridge.md](ext_topics_bridge.md): external topic bridge
- [lidar_viz.md](lidar_viz.md), [ros2_sensors.md §17](ros2_sensors.md#17-lidar-and-the-sensors-of-cad_backhoe-cad_dozer-cad_truck): LiDAR
- [rtf_matrix.md](rtf_matrix.md): RTF per condition
