# Adding a new machine

English | [日本語](machines.ja.md)

Audience: people who add their own construction machines (wheel loaders, excavators, bulldozers, dump trucks, and so on) to COARIA.

## Contents

<!-- toc:start -->
- [1. Choose a method](#1-choose-a-method)
- [2. Wheel loader (`robots/wheel_loader.py`)](#2-wheel-loader-robotswheel_loaderpy)
  - [2.1 Steps](#21-steps)
  - [2.2 Rules to keep](#22-rules-to-keep)
  - [2.3 Main fields of `WheelLoaderSpec`](#23-main-fields-of-wheelloaderspec)
- [3. Machines with a kinematic variant (`robots/site_machines.py`)](#3-machines-with-a-kinematic-variant-robotssite_machinespy)
  - [3.1 Steps](#31-steps)
  - [3.2 Tool cross-section (`BucketGeometry`)](#32-tool-cross-section-bucketgeometry)
- [4. Registering your own CAD model (`robots/cad_models.py`)](#4-registering-your-own-cad-model-robotscad_modelspy)
  - [4.1 Steps](#41-steps)
  - [4.2 `Paint` (cab color and so on)](#42-paint-cab-color-and-so-on)
  - [4.3 Tests](#43-tests)
- [5. Wheel suspension (`robots/wheel_suspension.py`)](#5-wheel-suspension-robotswheel_suspensionpy)
- [6. Machine-level commands and drive models](#6-machine-level-commands-and-drive-models)
  - [6.1 Create a schema (`core/machine.py`)](#61-create-a-schema-coremachinepy)
  - [6.2 Create a drive model (`machines/<machine type>.py`)](#62-create-a-drive-model-machinesmachine-typepy)
  - [6.3 Round trip with the Mock](#63-round-trip-with-the-mock)
- [7. Tests](#7-tests)
- [8. Demo scripts](#8-demo-scripts)
- [9. Asset rights](#9-asset-rights)
<!-- toc:end -->

---

## 1. Choose a method

For any machine (excavator, bulldozer, wheel loader, dump truck), the shortest way is a machine package outside the source tree: the URDF and a `coaria_machine.toml`, no code changes ([tutorial_own_machine.md](tutorial_own_machine.md), [machine_package_format.md](machine_package_format.md)). It builds the same objects as method B below.

In the source tree there are four ways to add a machine. Those higher in the list take less effort; those lower in the list give more freedom.

| Method | Suited to | Physics | Example |
|---|---|---|---|
| A. Wheel loader (chapter 2) | A wheel loader driven in Genesis (articulation, wheels) | Genesis rigid bodies (wheels, joint drives) | `cad_wl` |
| B. Machine with a kinematic variant (chapter 3) | Crawler machines, when you want to see the work-tool motion | Genesis rigid bodies in the dynamic variant (default). None in the kinematic variant (`motion="kinematic"`, `--motion kinematic`; joint and body positions are set directly) | `cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck` |
| C. Your own CAD URDF (chapter 4) | When you want a detailed appearance | Combined with A or B | `cad_wl`, `cad_dozer` |
| D. Your own backend (policies_and_backends.md) | Fits none of the above | Free | — |

The following applies to every method.

- Frames follow REP-103 (x forward, y left, z up). Align joint signs with the COARIA convention (boom raise is positive, bucket curl is positive, articulation to the left is positive).
- Label dimensions, masses, and speed limits as "assumed values". Do not copy product values (chapter 9).
- Interaction with the terrain is computed by the T0 terrain through the tool cross-section `BucketGeometry` (§3.2).

---

## 2. Wheel loader (`robots/wheel_loader.py`)

A wheel loader is a `WheelLoaderSpec` in `MODELS`. The shipped `cad_wl` is built in `_cad_specs()` from its CAD package (chapter 4); local-only models come from the local manifest (`_local_specs()`); a wheel-loader machine package is looked up for any other name.

### 2.1 Steps

1. Register the description as a CAD model (chapter 4).
2. Add a `WheelLoaderSpec` with `cad="<name>"` in `_cad_specs()` in `robots/wheel_loader.py` (`cad_wl` is the example).
   - Pass the joint and link names (`steer_joint`, `boom_joint`, `bucket_joint`, `wheel_joints`, `bucket_link`, `base_link`).
   - Build the bucket cross-section `BucketGeometry` from the bucket mesh (`bucket_from_mesh` or the convex hull as for `cad_wl`) and give the cutting edge `edge_xz` and the top rim `lip_xz`.
   - Start `dig_boom` and `edge_x0` with assumed values (example `0.04`, `6.0`) and replace them with the values measured in the next step.
3. Calibrate the dig pose.

   ```bash
   PYTHONPATH=src python scripts/calibrate_dig_boom.py <name> -0.02,0,0.02,0.04
   ```

   - `dig_boom`: the lowest boom angle at which the load rests on the front wheels and the bucket is off the ground.
   - `edge_x0`: x of the cutting edge in that pose.
4. Run it to check.

   ```bash
   PYTHONPATH=src python scripts/run_dig.py --machine <name> --material soil --cameras side
   ```

### 2.2 Rules to keep

- Joint signs follow the COARIA convention (chapter 1). The default joint and link names are `rear2front`, `front2boom`, `boom2bucket`, the four wheel joints, `bucket_link` and `rear_body_link`; other names are passed through `WheelLoaderSpec`.
- The bucket cross-section `profile_xz` is a counterclockwise (x-z) convex polygon.
- `tests/test_terrain_t0.py::test_bucket_profiles_are_ccw_convex_and_sized` checks that the bucket capacity of every `MODELS` entry is within 2.5 to 6.0 m³. When you add a machine that differs greatly, revisit the range in this test.

### 2.3 Main fields of `WheelLoaderSpec`

| Field | Meaning |
|---|---|
| `wheel_radius`, `spawn_height` | Tire radius, base height at spawn |
| `bucket` | `BucketGeometry` (the cross-section used by the terrain) |
| `cad` / `local` | Source of the URDF (`cad_models` name, local manifest name) |
| `dig_boom`, `edge_x0` | Calibration values from §2.1 |
| `suspension` | `WheelSuspension` (chapter 5). `None` fixes the wheels to the body |

- `MODELS` is built at import time. The asynchronous rendering worker is a separate process and looks up `MODELS[cfg.model]` again. Models added to the dictionary at run time are not visible to the worker. Register new models in module code.

---

## 3. Machines with a kinematic variant (`robots/site_machines.py`)

Excavators, bulldozers, and dump trucks are driven in the dynamic variant by default. This chapter builds the kinematic variant; a machine without a dynamic variant runs in it.

- Body: the commanded speed and yaw rate are integrated with speed and acceleration limits. The body is placed by fitting a plane onto the height field.
- Joints: angular-velocity commands are integrated and stopped at the URDF ranges.
- Tool and soil: the T0 terrain's `interact` computes cutting, loading, pushing, and spillage. The reaction force is only recorded and is not returned to the machine.

### 3.1 Steps

A machine package does steps 1 to 4 from its manifest (excavator, bulldozer, dump truck). The steps below are for a machine in the source tree.

1. Create a `SiteMachineSpec(cad=...)`, add it to `_cad_specs()` (URDF in `assets/models`, chapter 4), and add the name to `CAD_SITE_MACHINES`.

   | Field | Meaning |
   |---|---|
   | `kind` | `"excavator"`, `"dozer"`, `"dump_truck"`. `"dump_truck"` creates a bed payload (`VesselLoad`). The deprecated alias `"carrier"` is also accepted |
   | `joints` | Role → URDF joint name (example `{"boom": "boom_joint"}`) |
   | `joint_speed` | Role → angular-velocity limit (rad/s, assumed) |
   | `track_length`, `track_gauge` | Ground-contact length and left-right spacing (used for fitting to the terrain) |
   | `max_speed`, `max_yaw_rate` | Travel limits (assumed) |
   | `tool` | `ToolSpec(link, BucketGeometry)`. `None` for machines without a tool |
   | `extra` | Per-machine-type additions (bed box `vessel_box`, discharge lip `vessel_lip`, and so on) |
   | `cad` | Name in `cad_models` (chapter 4) |

2. Create the tool cross-section (§3.2).
3. Write a policy (`policies/site_scripts.py`). Use only `SiteState` (time, body position and pitch, velocity, joint angles) as input.
4. Add a scenario (`build_scenario` in `backends/site_scenarios.py`). It decides the pile, cameras, and initial pose.
5. Add tests (chapter 7). `scripts/run_site.py --machine` checks the name with `is_site_machine` (`CAD_SITE_MACHINES` and machine packages), so the script needs no change.

Note: The command used by the policies of `run_site.py`, `coaria.robots.site_commands.SiteDriveCommand` (speed, yaw rate, joint angular velocities), is provisional. It is a different thing from `coaria.core.machine.MachineCommand` (machine-level command). `MachineCommand`, `JointCommand` and `MachineState` of `coaria.backends.genesis_site` are deprecated aliases of `SiteDriveCommand`, `SiteJointCommand` and `SiteState`. From the ROS 2 side, you can drive these machines with joint-level commands (`site_joint.JOINT_SITE_MACHINES` and machine packages; schema from `joint_rate_schema`; the bridge's `--joint-converter`). See [control_io.md](control_io.md) and [../ros2.md §16](../ros2.md#16-joint-level-commands-and-conversion-from-received-signals). The lever and pedal schema of chapter 6 is optional.

### 3.2 Tool cross-section (`BucketGeometry`)

The terrain treats a tool as "a convex polygon in the link's x-z plane, extruded in the y direction".

| Field | Meaning |
|---|---|
| `profile_xz` | Cross-section. A counterclockwise convex polygon (link frame) |
| `edge_xz` | Cutting edge |
| `lip_xz` | Top rim of the opening. The opening runs from the cutting edge to the top rim |
| `width` | Width |
| `heap_factor` | Scale factor for the size of the heaped load |
| `side_spill_cost` | How hard it is for material to escape sideways (1 = same as forward; the blade uses 10) |
| `mode` | `"attitude"` (wheel loader), `"drive"` (excavator pull-in), `"push"` (blade, holds nothing) |

- To create one from a mesh, use `tool_from_mesh(path, edge_xz, lip_xz, ...)`. The convex hull of the mesh's side view becomes the cross-section.
- The cutting edge and top rim are set by hand while looking at the mesh (the images from `scripts/preview_cad_models.py` help).
- Details of the tool modes are in [algorithms.md §1.5](../algorithms.md#15-tool-modes).

---

## 4. Registering your own CAD model (`robots/cad_models.py`)

> The overall flow for bringing in a model (replacing the samples, the list of places where names are added, dynamic variants, multi-machine, the demo list) is summarized in [own_machine_models.md](own_machine_models.md).

ROS-format packages exported from CAD (`<package>/urdf/*.urdf`, `<package>/meshes/*.stl`) can be used as they are. The original files are not changed; a copy for the simulator is created in `outputs/cache/cad_models/`.

### 4.1 Steps

1. Place the package in `assets/models/<package>/`. **Only what you made yourself** (chapter 9).
2. Add a `CadModel` to `_models()`.

   | Field | Meaning |
   |---|---|
   | `package`, `urdf`, `ros_package` | Package directory, relative path of the URDF, name for `package://` |
   | `kind` | `"wheel_loader"`, `"excavator"`, `"dozer"`, `"dump_truck"`, `"plant"` |
   | `root_origin` | Origin of the new base (CAD frame). For a wheel loader, the center of the rear axle |
   | `wheels` | Wheel link → (radius, width). The collision shape becomes a cylinder |
   | `flip` | Joints whose sign is inverted (to match the COARIA convention) |
   | `limits` | Overrides of joint ranges (in COARIA signs) |
   | `no_collision` | Links without collision (display-only parts such as cylinders) |
   | `linkages` | Display of hydraulic cylinders not described with `mimic` (`Linkage`) |
   | `paint` | Coloring (`Paint`, §4.2) |
   | `visual_faces`, `collision_faces` | Mesh decimation ratio and face count |

3. Depending on the use, register it in chapter 2 (`WheelLoaderSpec(cad=...)`, `_cad_specs` in `robots/wheel_loader.py`) or chapter 3 (`SiteMachineSpec(cad=...)`).
4. Check the pose in images.

   ```bash
   python scripts/preview_cad_models.py
   ```

5. If you change the copy format, increase the number in `cad_models.FORMAT` (to rebuild the cache).

![Initial poses of the four public CAD models, normalized and loaded into Genesis](../images/extending/cad_models_lineup.jpg)

Figure: The four public CAD models (cad_wl / cad_backhoe / cad_dozer / cad_truck) loaded into Genesis with the normalized URDF, initial poses seen diagonally from the front. Cropped from the contact sheet of `scripts/preview_cad_models.py` in step 4 (`scripts/docs_figures/genesis_shots.py cad_lineup`).

### 4.2 `Paint` (cab color and so on)

- In the export, one link has only one color.
- Inside the STL, the CAD bodies remain as separate connected components.
- `Paint(link, rgba, bodies)` colors the connected components whose bounding box matches one of `bodies` within 0.01 m (in the normalized link frame).
- For a link, the first `Paint` that matches is used.
- Find the body bounding boxes by `split()`-ing the mesh with `trimesh`.

### 4.3 Tests

`tests/test_cad_models.py` checks that the shape does not change at the zero pose, the linkage display, and so on. It skips when the package is missing. When you add a new model, add a test of the same form.

---

## 5. Wheel suspension (`robots/wheel_suspension.py`)

A vertical spring and damper are inserted between the wheel and the body.

- `add_wheel_suspension(urdf, wheel_joints, WheelSuspension(...))` adds, per wheel, a prismatic joint `<wheel joint>_susp` and a hub link.
- The spring constant is derived from the load (total URDF mass divided by the number of wheels) and `sag` (static sinkage) (`spring()`). Damping comes from `zeta`.
- The spring constants are set after the build with `set_dofs_stiffness` (`bind_loader` in `backends/parts/loader_dynamics.py`). A new backend needs to do the same.

| Field | Default | Meaning |
|---|---|---|
| `sag` | 0.04 m | Static sinkage |
| `zeta` | 0.3 | Damping ratio |
| `bump` / `droop` | 0.10 / 0.03 m | Stroke on the compression and extension sides |
| `hub_mass` | 60 kg | Mass of the hub (unsprung) |

- The values are assumed. They represent the combined deflection of tires and axles.
- For wheel loaders, specify it with `WheelLoaderSpec.suspension`. `None` means no suspension.
- Changing the suspension can change the dig pose. Redo the calibration in §2.1.
- It has no effect on machines in the kinematic variant (chapter 3).

---

## 6. Machine-level commands and drive models

In the [roadmap](../../DEVELOPMENT_ROADMAP.md), the simulator receives inputs with the same meaning as a real machine's ECU (electronic control unit) (pedals, levers). Every machine has a joint-level command schema (`<model>_joints/0.1`; `/0.2` for machine packages of kind `custom`). Only the wheel loader (`wheel_loader/0.1`) has a lever and pedal schema. The other machine types are M5 work.

### 6.1 Create a schema (`core/machine.py`)

```python
from coaria.core.machine import ChannelSpec, MachineSchema

EXCAVATOR_SCHEMA = MachineSchema(
    machine="excavator", version="0.1",
    inputs=(
        ChannelSpec("swing_lever", "1", -1.0, 1.0, doc="left swing positive"),
        ChannelSpec("boom_lever", "1", -1.0, 1.0, doc="raise positive"),
        # ...
        ChannelSpec("travel_lock", "bool", 0.0, 1.0, discrete=(0.0, 1.0)),
    ),
    outputs=(
        ChannelSpec("swing_angle", "rad", -3.2, 3.2),
        # ...
    ),
    fallback=(("travel_lock", 1.0),),  # applied on expiry (simulation convention only)
)
```

- The example above only illustrates how to write it. The list of inputs, ranges, and signs are provisional until agreed with the real-machine integrator.
- `ChannelSpec`: name, unit, range, release value (`neutral`), discrete values (`discrete`).
- Out-of-range, non-finite, and non-discrete values are rejected with `ValueError` (they are not clamped).
- `fallback`: values that override the release values on expiry (a simulation convention).
- `SCHEMAS` (a `SchemaRegistry`) cannot be changed. Build a new registry with `SCHEMAS.with_(EXCAVATOR_SCHEMA)`, or add the schema to the `SchemaRegistry(...)` call in `core/machine.py`. Either way it can be looked up by `"<machine>/<version>"`.
- `core` is written with the standard library only (not even NumPy).

### 6.2 Create a drive model (`machines/<machine type>.py`)

`WheelLoaderDrive` in `machines/wheel_loader.py` is the model to follow.

- Inputs: values in schema order, `dt`, vehicle speed, load per channel (0 to 1).
- Outputs (`DriveOutput`): drive force, brake force, joint angular-velocity requests and force limits, engine speed, estimated pump pressure.
- Internals: engine delay, sharing of pump flow (steering first), spool dead band, relief, travel drive force.
- Write it in pure Python (no dependency on Genesis or NumPy), because it is used both from the Mock and from the physics backends.
- Collect the parameters in a `dataclass(frozen=True)` and label them "assumed values". Keep them in a form that can be fitted with real-machine data (P8).

### 6.3 Round trip with the Mock

`MockMachineBackend` in `backends/mock_machine.py` is the model to follow.

- `send_command` passes the command through `validate_command` (schema, clock and epoch, expiry, sequence).
- `step` uses the values of a valid command if there is one, and `fallback_inputs()` otherwise. It sets `command_state` to `ACTIVE` / `EXPIRED`.
- `observe` puts a `MachineFeedback` into `Observation.machine`.

The Genesis wheel loader accepts `send_command` with `GenesisWLConfig(control_mode="machine")`. The wheels are force-controlled; the work tool moves with position targets obtained by integrating the angular velocity, and with force limits (`effort_limit`). The details are in §11.1 of [../algorithms.md](../algorithms.md). The other machine types have no machine-level drive model: their joints are driven directly, in the kinematic and in the dynamic variant.

---

## 7. Tests

| What you add | Example tests |
|---|---|
| Wheel loader | The bucket cross-section is counterclockwise and convex, and the capacity is plausible (`test_terrain_t0.py`). The URDF can be written |
| Machine of chapter 3 | Forward kinematics matches the URDF joint origins. Running the scenario without rendering conserves volume (`test_site_machines.py`, `test_cad_models.py::test_site_cycles_complete_headless`) |
| CAD model | The shape does not change at the zero pose, the coloring matches (`test_cad_models.py`) |
| Suspension | Each wheel has a spring joint, the wheel positions do not change at the zero pose, it is not added twice (`test_wheel_suspension.py`) |
| Schema, drive model | Rejects out-of-range values, `fallback` on expiry, dead band, flow sharing (`test_machine_contract.py`) |

- Make the tests end with a skip in environments without the assets (under `assets/`) (`pytest.mark.skipif`).
- Add `pytest.importorskip("genesis")` to tests that need Genesis.
- Volume conservation can be checked with `coaria.terrain.protocol.ledger_errors` (terrain_algorithms.md chapter 6).

---

## 8. Demo scripts

- Adding a machine type to an existing script is the easiest way.
  - Wheel loader: `scripts/run_dig.py --machine`, `scripts/run_truck_loading.py --machine` (selectable automatically from `MODELS`).
  - Machine of chapter 3: `scripts/run_site.py --machine` (accepts the names in `CAD_SITE_MACHINES` and machine packages).
  - Multi-machine: `scripts/run_fleet.py` (`backends/genesis_fleet.py`).
- The names and kinds of the built-in machines are in one table, `coaria.robots.registry.BUILTIN_MACHINES` (`list_machines(kind)`, `machine_kind(name)`; machine packages on `COARIA_MACHINE_PATH` come after the built-in machines). A new built-in machine goes into this table too. `tests/test_machine_registry.py` checks it against `MODELS` and `CAD_SITE_MACHINES`.
- Output goes to `outputs/` (not tracked by git). Before putting videos or images into the repository, check chapter 9.

---

## 9. Asset rights

- **Use only models you made yourself.** Use dimensions, masses, and shapes that you decided yourself. Do not copy product catalog values or drawings.
- **Do not commit third-party CAD or non-public CAD.** Keep anything whose rights cannot be confirmed locally (in a location under `assets/` that is not tracked by git, or in an external directory).
- **Do not commit or publish local models (registered in the local manifest).** Do not use them in images, videos, or document figures either. Do not put results of runs that use them into public materials.
- Everything in `assets/` except `assets/models/` is in `.gitignore`. Write the locations of local-only descriptions in the local manifest ([../machine_io.md](../machine_io.md) §11).
- The CAD models in `assets/models/` are COARIA originals and are published under Apache-2.0 ([NOTICE](../../NOTICE), `assets/README.md`).
- The license is Apache-2.0 ([LICENSE](../../LICENSE)). Files for new machines are also Apache-2.0. Do not add meshes or CAD that cannot be redistributed under Apache-2.0. How to add SPDX headers is described in [CONTRIBUTING.md](../../CONTRIBUTING.md).
