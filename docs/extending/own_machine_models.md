# Bringing in your own machine models

English | [日本語](own_machine_models.ja.md)

Audience: developers who want to load their own (or their company's) machine models (URDF and meshes exported from CAD) into COARIA and drive them from the demos or from ROS 2.

> **Your own machine: use a machine package.** Write the URDF and a `coaria_machine.toml` outside the source tree and point COARIA at it (`COARIA_MACHINE_PATH` or `--machine-file`). No code changes. Start with [tutorial_own_machine.md](tutorial_own_machine.md); keys in [machine_package_format.md](machine_package_format.md). Excavators, bulldozers, wheel loaders, dump trucks and machines with their own mechanism (kind `custom`, format 2) all work as packages. This page covers registration in the source tree: the multi-machine scene, and changes to the samples.

> **`cad_*` are samples.** `cad_wl`, `cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck`, `cad_conveyor` (`assets/models`) are examples that show how COARIA works. Their dimensions, masses, ranges of motion, and force limits are all provisional values, not product data. For actual use, each developer replaces them with models of their own machines.

This document is ordered as follows: the flow of bringing in a model (chapters 1–2), preparing files (chapter 3), registration (chapters 4–6), dynamic variants and multi-machine (chapters 7–8), commands (chapter 9), checks (chapter 10), and limitations of the current code (chapter 11). The meaning of individual fields is also described in [machines.md](machines.md).

## Contents

<!-- toc:start -->
- [1. What to decide first](#1-what-to-decide-first)
- [2. Ways to bring a model in](#2-ways-to-bring-a-model-in)
  - [A. Replace a sample (fewer code changes)](#a-replace-a-sample-fewer-code-changes)
  - [B. Add it under a new name (recommended)](#b-add-it-under-a-new-name-recommended)
  - [C. Machine package](#c-machine-package)
- [3. What to prepare](#3-what-to-prepare)
  - [3.1 description package (ROS format)](#31-description-package-ros-format)
  - [3.2 What COARIA does when it creates the copy (`coaria.robots.cad_models`)](#32-what-coaria-does-when-it-creates-the-copy-coariarobotscad_models)
  - [3.3 Location and rights](#33-location-and-rights)
- [4. Registering the model (`robots/cad_models.py`)](#4-registering-the-model-robotscad_modelspy)
  - [4.1 Add a `CadModel`](#41-add-a-cadmodel)
  - [4.2 COARIA sign convention](#42-coaria-sign-convention)
  - [4.3 Values tied to the name (review them for both A and B)](#43-values-tied-to-the-name-review-them-for-both-a-and-b)
  - [4.4 Coloring the cab and other parts (`Paint`)](#44-coloring-the-cab-and-other-parts-paint)
  - [4.5 Checking the pose in images](#45-checking-the-pose-in-images)
- [5. Registration per machine type](#5-registration-per-machine-type)
  - [5.1 Wheel loader (`robots/wheel_loader.py`)](#51-wheel-loader-robotswheel_loaderpy)
  - [5.2 Excavator, bulldozer, dump truck (`robots/site_machines.py`)](#52-excavator-bulldozer-dump-truck-robotssite_machinespy)
  - [5.3 Site scene (`backends/site_scenarios.py`, `scripts/run_site.py`)](#53-site-scene-backendssite_scenariospy-scriptsrun_sitepy)
  - [5.4 Ego camera (`robots/camera_mounts.py`)](#54-ego-camera-robotscamera_mountspy)
- [6. Adding it to the demo list (manifest)](#6-adding-it-to-the-demo-list-manifest)
- [7. Dynamic variant](#7-dynamic-variant)
- [8. Multi-machine scene (`backends/genesis_fleet.py`)](#8-multi-machine-scene-backendsgenesis_fleetpy)
- [9. How to give commands (ROS 2, real-machine signals)](#9-how-to-give-commands-ros-2-real-machine-signals)
- [10. What to check](#10-what-to-check)
- [11. Limitations of the current code](#11-limitations-of-the-current-code)
<!-- toc:end -->

---

## 1. What to decide first

| What to decide | Options | In this document |
|---|---|---|
| Machine type | Wheel loader / hydraulic excavator (backhoe) / bulldozer / dump truck / machine with its own mechanism (`custom`, machine package only) | Chapters 5 and 6 |
| How to bring it in | A. Replace the contents of a sample (`cad_*`) / B. Add it under a new name / C. Machine package (any of the five kinds) | Chapter 2 |
| Motion model | Kinematic variant only / dynamic variant as well | Chapter 7 |
| Where it is used | Single-machine demos (digging, loading, site) / multi-machine / ROS 2 | Chapters 6, 8, and 9 |
| Handling of the model | May be published / confidential (local only) | §3.3 |

---

## 2. Ways to bring a model in

### A. Replace a sample (fewer code changes)

Replace the URDF and meshes in `assets/models/<package>/` with your own. The name stays as is, for example `cad_backhoe`.

- Advantage: scenes, cameras, the demo list (manifest), multi-machine, and dynamic variants stay linked by name and can be used as they are.
- Caution: values tied to the name (cutting-edge position, color boxes for the cab, camera mount position, travel dimensions, size of the dig script, physical force limits) are fitted to the shape of the sample. **They must be adjusted to the new model** (table in §4.3). If you do not adjust them, things like the following happen: the run stops with an error because the cab coloring is not found, the cutting edge does not reach the ground, the camera ends up inside the body.
- Caution: `assets/models/` is committed in the local repository. Replacing its contents shows up in the git diff. **Do not commit with a confidential model in place** (§3.3).

Suited to trying a model out, or showing it in place of a sample.

### B. Add it under a new name (recommended)

Give it a new name such as `my_backhoe` and register it alongside the samples. The samples stay as they are.

- Advantage: you can compare it with the samples. The name makes it clear that it is your machine.
- Caution: the current code has places where machine names are hard-coded. To use the model in scenes, dynamic variants, and multi-machine, add the name in those places (list in chapter 11).

Suited to long-term use and to placing several machines side by side. The steps below assume B; where A differs, notes say so.

### C. Machine package

A directory outside the source tree with the URDF, meshes and `coaria_machine.toml` (joints, tool, mounts, dynamic values, demo size, converter, sensor suites). COARIA finds it through `COARIA_MACHINE_PATH` or `--machine-file` and builds the same objects as for B. Steps: [tutorial_own_machine.md](tutorial_own_machine.md). Several machines at once work in `run_scene.py` and on the ROS 2 bridge for several machines. Not covered: the multi-machine demo `run_fleet.py` and the demo list (use B for those).

---

## 3. What to prepare

### 3.1 description package (ROS format)

```
<package>/
  urdf/<robot>.urdf
  meshes/*.stl
```

| Item | Requirement |
|---|---|
| URDF | One file (expand any xacro beforehand). The links form a single tree (one root link) |
| Mesh references | `package://<ros_package>/meshes/<file>.stl`. `<ros_package>` must be the same name as `ros_package` in §4.1. `scale` can be used |
| Units | m, kg, rad |
| Mass, inertia | `<inertial>` on each link. **Required for the dynamic variant**, where the values are used as they are. For the kinematic variant only, they are for display |
| Joints | Joints that move are `revolute` / `continuous` / `prismatic`, with axis and range (`<limit>`). Ranges can be overridden with `limits` in §4.1 |
| Frames | As exported is fine. When COARIA creates the copy, it aligns each link frame with the world axes at the zero pose (x forward, y left, z up) (§3.2) |
| Wheels | One link and one revolute joint per wheel. The collision shape is replaced by a cylinder (`wheels` in §4.1) |
| Hydraulic cylinders | May be display-only links. Link them with `mimic`, or solve them from the driven links with `Linkage` (§4.1) |
| Face count | Many faces are fine (they are decimated). However, rendering cost grows with the face count |
| Tool | Make the bucket or blade a single link (interaction with the terrain is computed from the cross-section of this link; chapter 5) |

### 3.2 What COARIA does when it creates the copy (`coaria.robots.cad_models`)

The original files are not changed. A copy for the simulator is created once in `outputs/cache/cad_models/<name>_<hash>/`.

- Each link frame is aligned with the world axes at the zero pose, keeping its origin (joint position). Only for wheels, z is the axle (+y) (rolling forward is positive).
- Joint axes, ranges, and `mimic` coefficients are rewritten to match.
- Joints listed in `flip` have their sign inverted (to match the COARIA convention; §4.2).
- The origin of the root link is moved to `root_origin`.
- Meshes are baked into the new frames and decimated (display: 12%, 1,500 to 40,000 faces per mesh; collision: 1,500 faces).
- A hash is taken of the original file contents and the `CadModel` values, so changing either rebuilds the copy.

### 3.3 Location and rights

- **Use only models you have the right to use.** Do not commit or publish third-party CAD or files whose rights you have not checked.
- The location is `assets/models/<package>/` (hard-coded in `cad_models.MODELS_DIR`; chapter 11).
- **A new package folder is tracked by git as it is** (it is not in `.gitignore`). For a confidential model you can keep the actual files outside the repository and make `assets/models/<package>` a symbolic link to them.
- For a confidential model, wherever the files are, add `assets/models/<package>` to `.git/info/exclude` (this affects only this repository and is not committed).
- Generated output (`outputs/cache/cad_models/`, demo videos) is under `outputs/` and not tracked by git. Before releasing images or videos that show a confidential model, check the rights and your company's rules.
- For wheel loaders there is a mechanism for local models that are registered in the local manifest and "loaded only when explicitly requested" ([../machine_io.md](../machine_io.md) §11). There is no such mechanism for the other machine types (chapter 11).

---

## 4. Registering the model (`robots/cad_models.py`)

### 4.1 Add a `CadModel`

Add a `CadModel` inside `_models()` and put it into the returned dictionary.

```python
mb = CadModel(
    "my_backhoe",                 # COARIA name
    "my_backhoe_description",     # assets/models/<package>
    "urdf/my_backhoe.urdf",       # URDF inside the package
    "my_backhoe_description",     # name for package://
    "excavator",                  # wheel_loader | excavator | dozer | dump_truck | plant
    flip=("bucket_joint",),       # joints inverted to match COARIA signs
    no_collision=("boom_cyl_barrel_link", "boom_cyl_rod_link"),  # display-only links
    linkages=(Linkage("boom_cyl_base_joint", "boom_cyl_tip_joint"),),
    note="my company's backhoe (provisional values)")
return {m.name: m for m in (wl, bh, bh20, dz, dt, bc, mb)}
```

| Field | Meaning | How to decide |
|---|---|---|
| `root_origin` | Origin of the new root (export frame) | Wheel loader: center of the rear axle; dump truck: ground directly below the center of the bed. For excavators and bulldozers, the export frame often works as is |
| `wheels` | Wheel link → (radius, width) | Measure from the mesh |
| `flip` | Joints whose sign is inverted | Those that run opposite to the convention in §4.2 |
| `limits` | Overrides of joint ranges (in COARIA signs) | When the exported range does not allow the work (the sample wheel loader widened the dump side to −100°) |
| `no_collision` | Links without collision | Display-only parts such as cylinders, rods, windows |
| `linkages` | Display of cylinders not linked with `mimic` | `Linkage(cylinder base joint, rod joint[, link the rod tip attaches to])` |
| `paint` | Gives parts within one link a different color | §4.4. Omit if not needed |
| `visual_faces`, `collision_faces` | Decimation ratio and face count | Start with the defaults; reduce if rendering is heavy |

> For A (replacement): adjust `package`, `urdf`, and `ros_package` of the existing `CadModel` (`wl`, `bh`, `bh20`, `dz`, `dt`) to your package, and review the values in the table above. The sample `paint` entries point to the boxes of the sample parts. **Unless you delete or rewrite them, the parts are not found and the run stops with an error.**

### 4.2 COARIA sign convention

| Machine type | Joint | Positive direction |
|---|---|---|
| Wheel loader | Articulation (`steer_joint`) | Left |
| | Boom | Raise |
| | Bucket | Curl (tilt back) |
| Excavator | Swing, arm | Same direction as the sample `cad_backhoe` (compare in the preview of §4.5) |
| | Boom | Raise |
| | Bucket | Curl |
| Bulldozer | Blade lift | Lower |
| Dump truck | Bed | Rises with negative values |

Frames follow REP-103 (x forward, y left, z up). Check that the model moves in the same direction as the sample from the same pose (preview in §4.5).

### 4.3 Values tied to the name (review them for both A and B)

| Value | Location | Machine type |
|---|---|---|
| Cutting-edge and top-rim points, bucket width | `_cad_specs` in `robots/wheel_loader.py`, `_cad_specs` in `robots/site_machines.py` | All |
| Dig boom angle `dig_boom`, cutting-edge position `edge_x0` | `_cad_specs` in `robots/wheel_loader.py` | Wheel loader |
| Ground-contact length and spacing, speed limits, joint speed limits | `_cad_specs` in `robots/site_machines.py` | Excavator, bulldozer, dump truck |
| Bed box and dimensions | `robots/site_machines.py` (`vessel_box`, `vessel_lip`), `robots/dump_truck.py` (`DumpTruckSpec`) | Dump truck |
| Ego camera mount position | `EGO_MOUNTS` in `robots/camera_mounts.py` | All |
| Scene (pile, work size, initial pose, fixed cameras) | `build_scenario` in `backends/site_scenarios.py` | cad_backhoe, cad_backhoe20, cad_dozer and cad_truck |
| Physical force limits and the like | `crawler_params` and `PhysicalTruckParams` in `backends/site_physical.py`, `PhysicalLoaderParams` in `backends/fleet_physical.py` | Dynamic variant |
| Multi-machine placement | `EXCAVATOR_GROUPS` in `backends/genesis_fleet.py` | Excavator in multi-machine |

### 4.4 Coloring the cab and other parts (`Paint`)

- CAD exports often have only one color per link. If the cab is part of the body link, it is drawn in the body color.
- Inside the STL, the CAD parts remain as unconnected clusters of faces. `Paint(link, rgba, bodies, label)` colors the clusters whose outline box matches one of `bodies` within 0.01 m (in the normalized link frame).
- How to find the boxes: load the copied mesh (`outputs/cache/cad_models/<name>_*/<link>_visual.stl`) with `trimesh`, `split(only_watertight=False)` it, and look at the `bounds` of each cluster.
- If parts are not found for every box you wrote, the run stops with an error (so that you notice when the export has changed).

### 4.5 Checking the pose in images

Add your model's poses (joint name → angle) to `POSES` in `scripts/preview_cad_models.py` and create a contact sheet.

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/preview_cad_models.py --models my_backhoe
# Output: outputs/experiments/cad_models/
```

What to look at: whether it stands correctly on the ground, whether the joints move in the directions of §4.2, whether the cylinders keep pointing at the pins, whether the coloring matches.

---

## 5. Registration per machine type

First add the name and the kind to `BUILTIN_MACHINES` in `robots/registry.py`. Without it the scenes and the ROS 2 bridges refuse the name as unknown.

### 5.1 Wheel loader (`robots/wheel_loader.py`)

Add `WheelLoaderSpec(cad="<name>")` to `_cad_specs()`. Copying how the sample `cad_wl` is written is the quickest way. A machine package (way C) replaces this section; its chapter in the tutorial is §10.

| Field | Meaning |
|---|---|
| `steer_joint`, `boom_joint`, `bucket_joint`, `wheel_joints` | URDF joint names (articulation, boom, bucket, four wheels) |
| `bucket_link`, `base_link` | Bucket link, body (rear body) link |
| `wheel_radius`, `spawn_height` | Tire radius, body height at spawn |
| `bucket` | `BucketGeometry`. Use the convex hull of the side view of the bucket mesh as the cross-section, and set the cutting-edge and top-rim points by hand (`cad_wl` uses `convex_hull_2d` and `tool_inner_outline`) |
| `dig_boom`, `edge_x0` | Calibration values of the dig pose (measure with the command below) |
| `suspension` | Wheel springs ([machines.md](machines.md) chapter 5). `None` means none |

Once it is in `MODELS`, it automatically appears among the choices of `run_dig.py --machine` and `run_truck_loading.py --machine`.

```bash
# Measure the dig boom angle (the lowest angle at which the load rests on the front wheels and the bucket is off the ground)
env -u PYTHONPATH PYTHONPATH=src python scripts/calibrate_dig_boom.py my_wl -0.02,0,0.02,0.04,0.06
# Run it (dynamic variant by default; kinematic variant with --motion kinematic)
env -u PYTHONPATH PYTHONPATH=src python scripts/run_dig.py --machine my_wl --cameras ego,side
env -u PYTHONPATH PYTHONPATH=src python scripts/run_truck_loading.py --machine my_wl
```

- For wheel loaders, the dynamic variant can be used as it is (Genesis joint drives and force limits). Mass and inertia are the URDF values.
- The physical force limits and drive force (`GenesisWLConfig.tractive_force` and so on) are provisional values. Review them for machines of a different size.

### 5.2 Excavator, bulldozer, dump truck (`robots/site_machines.py`)

A machine package replaces §5.2 to §5.4 and chapter 7 (way C). The steps below are for B.

Add `SiteMachineSpec(cad="<name>")` to `_cad_specs()` and add the name to `CAD_SITE_MACHINES` (without it, `site_machine()` cannot find it).

| Field | Meaning |
|---|---|
| `kind` | `"excavator"`, `"dozer"`, `"dump_truck"` (holds a bed payload; the deprecated alias `"carrier"` is also accepted) |
| `joints` | Role → URDF joint name. Excavator `swing`, `boom`, `arm`, `bucket`; bulldozer `lift`, `tilt`; dump truck `vessel` |
| `joint_speed` | Role → angular-velocity limit (rad/s, provisional) |
| `track_length`, `track_gauge` | Ground-contact length and left-right spacing (fitting to the terrain; for the dump truck, the wheelbase) |
| `max_speed`, `max_yaw_rate` | Travel limits (provisional) |
| `tool` | `ToolSpec(link, tool_from_mesh(mesh, edge_xz, lip_xz, mode=...))`. `mode` is `"drive"` for the excavator and `"push"` for the bulldozer (`side_spill_cost=10.0`) |
| `extra` | Excavator `body_link` (upper structure); dump truck `vessel_link`, `vessel_box`, `vessel_lip` |

Set the cutting edge `edge_xz` and top rim `lip_xz` by hand while looking at the copied mesh (in the tool link frame).

### 5.3 Site scene (`backends/site_scenarios.py`, `scripts/run_site.py`)

1. Add a branch for your machine to `build_scenario`. It decides the pile, the work size (for the excavator, `size`, `dig_r0`, `dump_r` and so on of `ExcavatorScenario`), the initial joint angles, and the fixed cameras. Copying a sample branch and adjusting it to the machine size is the quickest way.
2. If you use the rigid grain pool or particle mode, also add it to `SITE_POOL_MACHINES`, `SITE_GRANULAR_SCENES`, and `SITE_PARTICLE_BUDGET` in `backends/site_config.py`.

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/run_site.py --machine my_backhoe --cameras ego,side
```

- The demo work sequences (`policies/site_scripts.py`) are showcases for checking physics and rendering. Build your own work with your own policy or ROS 2 nodes ("Demos and samples" in [README.md](README.md)).

### 5.4 Ego camera (`robots/camera_mounts.py`)

Add `CameraMount(parent link, position, orientation (deg), vertical field of view, note)` to `EGO_MOUNTS`. Place it slightly in front of the cab window and check it in images. If the camera mount position of the real machine is known, use that value (it can also be overridden at run time with `ego_mount(model, override)`).

---

## 6. Adding it to the demo list (manifest)

If you manage demo videos as a list, add the machine to `configs/demos/manifest.toml`.

1. Add one line to `[machines]`.

   ```toml
   my_backhoe = { script = "site", label = "バックホウ my_backhoe", granular_scene = "small_pile" }
   ```

   - Write only the machine name in `label`. The motion model (dynamic variant, kinematic variant) is shown in a table column, so do not add parentheses.
2. Add it to the matching groups in `[groups]`, such as `site` and `cad_site` (this changes which demo cells are created).
3. Check it.

   ```bash
   env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py status | grep my_backhoe
   env -u PYTHONPATH PYTHONPATH=src python scripts/demos.py record --ids <cell id> --dry-run
   ```

Details of the format are in [../demo_videos.md](../demo_videos.md).

---

## 7. Dynamic variant

| Machine type | Dynamic variant | What is needed |
|---|---|---|
| Wheel loader | Usable as is | URDF mass and inertia. Review of force limits and drive force |
| Excavator, bulldozer | Add the name | Name in `PHYSICAL_SITE_MACHINES` and `PHYSICAL_CRAWLERS` in `backends/site_physical.py`, a branch in `crawler_params()` |
| Dump truck | A name in `TRUCKS`, or a machine package | The dump truck in `site_physical` uses `truck_spec()` in `robots/dump_truck.py` (a `DumpTruckSpec` of `TRUCKS`, or the `[bed]` of a dump-truck machine package; chapter 11) |

Values of `crawler_params()` (`CrawlerParams`):

- Force limit per joint (N m). For the samples, they were set by rounding "1.5 times the maximum seen when running without limits". Measure them the same way.
- Dimensions of the track rollers and support plates, and the handling of terrain reaction forces.
- All values are provisional. If you have real-machine data (relief pressure, cylinder diameter, pump flow), fit the values to it.

```bash
env -u PYTHONPATH PYTHONPATH=src python scripts/run_site.py --machine my_backhoe --motion dynamic
```

What to look at: whether joints stay stuck at their force limits (the ticks that hit the limit in report.json), vertical acceleration of the body, phase timeouts (`phase_timeouts`), and the error of the volume ledger.

---

## 8. Multi-machine scene (`backends/genesis_fleet.py`)

The multi-machine scene is a set of one excavator, one wheel loader, two dump trucks, and a plant. Pass names to `excavator`, `loader`, `truck`, and `plant` of `FleetConfig`.

```python
from coaria.backends.genesis_fleet import FleetConfig
cfg = FleetConfig(excavator="my_backhoe", loader="my_wl", truck="cad_truck", plant="cad")
```

- For the excavator, add to `EXCAVATOR_GROUPS` the pile, the stopping position of dump truck A, the loading radius and height, the work size, and the initial pose. The pile is written twice: `pile` sets the particle region, and `pile_center` and the other `pile_*` values in `sc` set the digging motion. The pile on the terrain is `EXC_PILE`; change it too if your machine needs another one.
- A wheel loader can be used if it is in `MODELS`.
- `scripts/run_fleet.py --models cad` is hard-coded to the set of four sample machine types. To select your own set from the command line, add a choice to `run_fleet.py` (chapter 11).
- The excavator in the dynamic variant (`--motion dynamic`) uses `crawler_params()` from chapter 7.

---

## 9. How to give commands (ROS 2, real-machine signals)

The current demos drive every machine by giving "setpoints" (speeds, angular velocities) directly. They do not pass through the final signals of a real machine's embedded system (lever stroke, joystick axis, CAN values).

| Path | Machines that can use it | Document |
|---|---|---|
| Setpoint `Action` (core contract) | Wheel loader | [policies_and_backends.md](policies_and_backends.md) |
| Provisional command `SiteDriveCommand` of `genesis_site` (speed, yaw rate, joint angular velocities) | Excavator, bulldozer, dump truck | [machines.md](machines.md) chapter 3 |
| Machine-level command and RAW profile | Wheel loader (`cad_wl` in Genesis and over the ROS 2 bridge) | [../machine_io.md](../machine_io.md) |
| Joint-level command (angular velocity per joint, including wheels) and conversion from developers' signals | Wheel loader (Genesis dynamic variant), cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages (dynamic and kinematic variants; built-in names are listed in `site_joint.JOINT_SITE_MACHINES` and `drive_layout`), `--joint-converter` of the ROS 2 bridge (`package` for a package's converter) | [../ros2.md](../ros2.md) §16, §16.6 |

- To receive your machine's final signals (lever stroke, CAN values, digital values) over ROS 2 and turn them into commands for Genesis joints (including wheels), write a joint-level command conversion ([../ros2.md](../ros2.md) §16, `coaria.joint_io`). The sample `sample_wl_drive` converts vehicle speed into wheel angular velocities. For your own model, the joint command schema is built from the URDF joint names (`<model>_joints/0.1`; kind `custom`: 0.2).
- Write your machine's RAW format (channels, units, ranges, neutral values, values when commands stop arriving, CAN layout) into a profile following the steps in [../machine_io.md](../machine_io.md) §9. There are no lever and pedal schemas for machine types other than the wheel loader ([machines.md](machines.md) chapter 6, roadmap M5).
- For connecting a driver and separating ROS domains, read [../machine_io.md](../machine_io.md) §10.

---

## 10. What to check

| What to check | How |
|---|---|
| The copied shape matches the original at the zero pose | Add a test of the same form as `tests/test_cad_models.py::test_zero_pose_keeps_the_cad_geometry` for your model |
| Frames are aligned and wheels roll forward | Same form as `test_link_frames_are_world_aligned_and_wheels_roll_forward` |
| Joint signs | In the preview of §4.5, the joints move in the directions of §4.2 |
| Coloring | Same form as `test_cabs_are_painted` |
| Site work runs to the end without rendering and conserves volume | Same form as `test_site_cycles_complete_headless` |
| Rendering and RTF | `rtf` in report.json of `run_dig.py` / `run_site.py`, ego camera images |
| Dynamic variant | "What to look at" in chapter 7 |

- Branch on `CadModel.available()` so that tests end with a skip in environments without the model (other people's machines, CI).
- Tests: `env -u PYTHONPATH PYTHONPATH=src python -m pytest -q tests/test_cad_models.py`

---

## 11. Limitations of the current code

- **Location**: machine packages can be anywhere (`COARIA_MACHINE_PATH`). Models registered in code (A, B) are read only from under `assets/models/` (`cad_models.MODELS_DIR`; use a symbolic link for another folder, §3.3).
- **Registration**: a machine package is registered by its manifest. Ways A and B register in code such as `cad_models._models()`.
- **Hard-coded names**: places where names must be added when adding with B. A machine package needs none of them: each lookup falls back to the packages for a name that is not built in.

  | Location | Contents |
  |---|---|
  | `robots/cad_models.py` `_models()` | Model registration |
  | `robots/registry.py` `BUILTIN_MACHINES` | Name and kind of the built-in machines (also read by the scenes and the ROS 2 bridges) |
  | `robots/wheel_loader.py` `_cad_specs()` | Wheel-loader specification (looks up `CAD_MODELS["cad_wl"]` by name) |
  | `robots/site_machines.py` `_cad_specs()`, `CAD_SITE_MACHINES` | Specifications of cad_backhoe, cad_backhoe20, cad_dozer, cad_truck |
  | `robots/camera_mounts.py` `EGO_MOUNTS` | Ego camera |
  | `backends/site_scenarios.py` `build_scenario` | Site scene |
  | `backends/site_config.py` `SITE_POOL_MACHINES`, `SITE_GRANULAR_SCENES`, `SITE_PARTICLE_BUDGET` | Grains, particles |
  | `backends/site_physical.py` `PHYSICAL_SITE_MACHINES`, `PHYSICAL_CRAWLERS`, `crawler_params()` | Dynamic variant |
  | `backends/genesis_fleet.py` `EXCAVATOR_GROUPS` | Excavator in multi-machine |
  | `scripts/run_fleet.py` `--models` | Choice of the machine set of the multi-machine scene |
  | `configs/demos/manifest.toml` `[machines]`, `[groups]` | Demo list |
  | `backends/site_joint.py` `JOINT_SITE_MACHINES`, `drive_layout()` | Joint-level commands of cad_backhoe, cad_backhoe20, cad_dozer, cad_truck (names and radii of the travel drives) |
  | `adapters/ros2/ext_topics/machines.py` `EXCAVATOR_MODELS` | External topic bridge (the model lists of the SIM bridge follow from `BUILTIN_MACHINES`) |

- **Dump truck dimensions**: the dump truck in the dynamic variant and the multi-machine dump trucks use `DumpTruckSpec` in `robots/dump_truck.py` (rigid bodies of boxes and cylinders, displayed with meshes). A dump-truck machine package builds it from `[bed]`. The `cad_truck` display is selected by name (`backends/scene_assets.py`, `backends/genesis_fleet.py`). To add a different dump truck in the source tree, add a `DumpTruckSpec` to `TRUCKS` and also fix the display branches.
- **Confidential models**: a machine package outside the repository is never part of its git diff. For models registered in code (A, B) there is no opt-in like the one of the local wheel-loader models ("load only when enabled with an environment variable").
- **Machine-level commands are for the wheel loader only**. Joint-level commands are for the wheel loader, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages (chapter 9).
- **Machine packages cover five kinds of machine** (the four of format 1 and `custom` of format 2). The multi-machine demo `run_fleet.py` and the demo list need B.
