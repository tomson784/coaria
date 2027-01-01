# Machine package format (`coaria_machine.toml`)

English | [日本語](machine_package_format.ja.md)

Audience: developers who write a machine package for their own machine. The step-by-step guide is [tutorial_own_machine.md](tutorial_own_machine.md); this page lists every key.

## Contents

<!-- toc:start -->
- [1. Package layout](#1-package-layout)
- [2. Where COARIA finds packages](#2-where-coaria-finds-packages)
- [3. Top level](#3-top-level)
- [4. `[model]`: preparing the URDF](#4-model-preparing-the-urdf)
- [5. `[joints]`, `[joint_speed]`, `[travel]`](#5-joints-joint_speed-travel)
- [6. `[tool]`: tool contact](#6-tool-tool-contact)
- [7. `[cameras.<name>]`, `[lidars.<name>]`](#7-camerasname-lidarsname)
- [8. `[dynamic]`: `--motion dynamic`](#8-dynamic---motion-dynamic)
  - [8.1 Excavator and dozer](#81-excavator-and-dozer)
  - [8.2 Wheel loader](#82-wheel-loader)
- [9. `[bed]`: dump truck](#9-bed-dump-truck)
- [10. `[demo]`, `[granular]`](#10-demo-granular)
- [11. `[control]`, `[actuators]`](#11-control-actuators)
- [12. Signs and frames](#12-signs-and-frames)
- [13. Kind `custom`: a machine with its own mechanism (format 2)](#13-kind-custom-a-machine-with-its-own-mechanism-format-2)
  - [13.1 `[joints.<role>]`](#131-jointsrole)
  - [13.2 `[locomotion]`](#132-locomotion)
  - [13.3 `[dynamic]` and `[demo]` of a custom machine](#133-dynamic-and-demo-of-a-custom-machine)
  - [13.4 Joint command `<name>_joints/0.2`](#134-joint-command-name_joints02)
- [14. Limits](#14-limits)
<!-- toc:end -->

---

## 1. Package layout

A machine package is one directory. Only `coaria_machine.toml` has a fixed name; the other paths are given in it, relative to the package directory.

```
<package>/
  coaria_machine.toml          # manifest (this page)
  urdf/<robot>.urdf            # the machine (one file, xacro expanded)
  meshes/*.stl                 # meshes the URDF refers to (optional: primitives work too)
  control/<converter>.py       # optional: joint converter ([control] converter)
  control/<suite>.yaml         # optional: sensor suites ([control] suites)
```

COARIA never writes into the package. The prepared URDF and meshes go to `outputs/cache/cad_models/<name>_<hash>/` (rebuilt when `[model]`, the URDF or a mesh changes).

---

## 2. Where COARIA finds packages

| Way | Effect |
|---|---|
| `COARIA_MACHINE_PATH=<entry>[:<entry>...]` | Each entry is a package directory, a directory whose sub-directories are packages, or a `coaria_machine.toml` |
| `--machine-file <path>` | `scripts/run_site.py`, `run_dig.py`, `run_truck_loading.py`, `run_scene.py`, `calibrate_dig_boom.py`, `calibrate_bucket_kinematics.py` and the ROS 2 bridges (`python -m coaria.adapters.ros2.bridge` and `.scene_bridge`; in a configuration file the key `machine_files`): puts one package in front of `COARIA_MACHINE_PATH`, in this process and in the processes it starts (render worker) |
| Docker | `COARIA_MACHINE_DIR=<dir>` with `scripts/ros2_simple_teleop.sh` / `scripts/ros2_docker.sh`: mounted read-only at `/machines`, `COARIA_MACHINE_PATH=/machines` in the containers |

Rules:

- Names: lower-case letters, digits and `_`, starting with a letter. Names starting with `cad_` (built-in models) or `local_` (local models) and a name used by two packages are errors.
- A broken package is an error when a name that is not built in is looked up (the message names the file and the key). The scripts and ROS 2 bridges that take `--machine-file`, and every start from a configuration file, check all packages on the path at the start, also for a built-in machine. In Python, looking up a built-in name does not read the path, but creating its simulation does.

---

## 3. Top level

| Key | Type | Required | Meaning |
|---|---|---|---|
| `format` | integer | yes | `1` or `2` (`2` is needed for kind `custom`, §13) |
| `name` | string | yes | Model name for `--machine` (run scripts), `--model` (ROS bridge) and `--truck` |
| `kind` | string | yes | `excavator`, `dozer`, `wheel_loader`, `dump_truck` or `custom` (a machine with its own mechanism, §13) |
| `urdf` | path | yes | The URDF, relative to the package |
| `note` | string | no | Free text (shown in reports) |

---

## 4. `[model]`: preparing the URDF

COARIA makes a simulator copy of the URDF. Each link frame keeps its origin (the joint) and is turned to the machine axes at the zero pose (x forward, y left, z up; REP-103). Joint axes, limits and `mimic` factors follow. Meshes are baked into the new frames and decimated. Links drawn with `<box>`, `<cylinder>` or `<sphere>` visuals get one mesh of them (all primitive visuals of the link; the first visual's colour, URDF material references resolved). A link has either mesh visuals (the first one is used) or primitive visuals.

| Key | Type | Default | Meaning |
|---|---|---|---|
| `root_origin` | [x, y, z] m | [0, 0, 0] | New origin of the root link, in URDF coordinates. Excavator / dozer: on the ground under the machine centre. Wheel loader: the rear axle centre (axle height). Dump truck: on the ground; `[bed]` is given in this frame |
| `flip` | [joint, ...] | [] | Joints whose sign is reversed, so that §12 holds |
| `limits` | {joint = [lower, upper]} | URDF | Joint limits after `flip` (rad or m) |
| `no_collision` | [link, ...] | [] | Display-only links (cylinders, rods, glass) |
| `wheels` | {link = [radius, width]} m | {} | Wheel links: frame z along the axle, collision cylinder. Wheel loader: required for the four wheel links, radius = `[travel] wheel_radius` |
| `colors` | {link = "r g b a"} | URDF | Colour of a link's visual |
| `visual_faces` | [fraction, min, max] | [0.12, 1500, 40000] | Decimation of visual meshes |
| `collision_faces` | integer | 1500 | Faces per collision mesh |
| `[[model.linkages]]` | table array | — | Display cylinders: `barrel` (joint), `rod` (joint), optional `attach_link`, `tip` [x, y, z] |
| `[[model.paint]]` | table array | — | Colour for some bodies of one link mesh: `link`, `rgba`, `bodies` = [[[lo x, y, z], [hi x, y, z]], ...] (bounding boxes in the prepared link frame, 0.01 m tolerance), `label` |

---

## 5. `[joints]`, `[joint_speed]`, `[travel]`

`[joints]`: role -> URDF joint name (revolute, continuous or prismatic). `[joint_speed]`: role -> largest |rate| (rad/s), the joint command limit. The roles depend on the kind (kind `custom` declares its own roles and travel instead: §13):

| Kind | Roles | `wheels` in `[joints]` |
|---|---|---|
| `excavator` | `swing`, `boom`, `arm`, `bucket` | — |
| `dozer` | `lift`, `tilt` | — |
| `wheel_loader` | `steer` (articulation), `boom`, `bucket` | Required: 4 joints, rear left, rear right, front left, front right |
| `dump_truck` | `vessel` (bed hinge) | Required: 2 per axle of `[bed] axles_x`, axle by axle in that order, left then right |

Wheel joints are `continuous` (or `revolute`); forward roll is positive (check it with the check tool).

`[travel]`, excavator and dozer:

| Key | Unit | Meaning |
|---|---|---|
| `track_length` | m | Ground contact length of one track (terrain following) |
| `track_gauge` | m | Distance between the track centre lines |
| `max_speed` | m/s | Travel speed limit |
| `max_yaw_rate` | rad/s | Turn rate limit |
| `body_link` | link | Excavator only (required): the upper structure link that swings |

`[travel]`, wheel loader:

| Key | Unit | Meaning |
|---|---|---|
| `max_speed` | m/s | Travel speed limit (wheel rate limit = `max_speed / wheel_radius`) |
| `wheel_radius` | m | Tyre radius (the same as `[model.wheels]`) |
| `spawn_height` | m | Root link height at the start. Axle height plus a small drop (0 to 0.05 m) |
| `base_link` | link | Optional: the rear frame (default: the URDF root link) |

`[travel]`, dump truck:

| Key | Unit | Meaning |
|---|---|---|
| `max_speed` | m/s | Travel speed limit |
| `max_yaw_rate` | rad/s | Turn rate limit |
| `track_length` | m | Optional: default the distance between the front and rear axle of `[bed] axles_x` |
| `track_gauge` | m | Optional: default `[bed] track` |

The joint command of a package machine is `<name>_joints/0.1`:

| Kind | Inputs, in this order |
|---|---|
| excavator, dozer | One rate per role ([joints] order), then `track_left`, `track_right` (track roller speed, rad/s; radius `[dynamic] roller_radius`, 0.2 m without `[dynamic]`) |
| wheel loader | `steer`, `boom`, `bucket` rates (URDF joint names), then the four wheel rates (rad/s) |
| dump truck | `vessel` rate, then the rates of `wheel_<axle>_<left\|right>` (one pair per axle of `[bed]`, front axle first; rad/s, skid steer: left and right sides) |

---

## 6. `[tool]`: tool contact

Excavator, dozer, wheel loader and custom machine (a dump truck has no `[tool]`; its bed is `[bed]`, §9). The tool outline comes from the tool link's visual mesh in the prepared link frame (x forward, z up at the zero pose, origin at the tool joint). Points are [x, z] in m.

| Key | Default | Meaning |
|---|---|---|
| `link` | required | The bucket / blade link |
| `edge_xz` | required | Cutting edge. Must lie on the outline (the convex hull of the mesh side view, within 0.02 m) |
| `lip_xz` | required | Top edge of the opening (bucket) / top of the blade. On the outline as well |
| `mode` | excavator and custom `drive`, dozer `push`, wheel loader `attitude` | `drive`: the payload rides in the bucket. `attitude`: the payload is what the bucket holds in its attitude. `push`: the blade carries nothing, the cut moves ahead of it |
| `heap_factor` | 1.0 | Height of the heap above the struck level (0 to 3) |
| `side_spill_cost` | 1.0 (dozer 10.0) | Cost of spilling past the tool ends |
| `width_margin` | 0.0 m | Taken off each side of the mesh width (side plates) |
| `shell_abs_y` | none | Shell outline from the vertices with abs(y) above it (side plates without the pin bosses between them) |
| `mouth_lip_xz` | none | Bucket: the MPM collision plates follow the inner outline, with the opening from the edge to this point |
| `teeth` | false | Bucket with a row of teeth at `edge_xz` (needs `mouth_lip_xz`): floor plate from the base edge, one plate per tooth |
| `side_pour` | false | Bucket that pours over a side plate when it rolls (side-dump bucket): the struck capacity's overflow level goes down by (width / 2) sin(roll), the heap goes linearly between 0 and 0.1 rad of roll, the spill lands along the lower side plate. Not with `push` |
| `edge_thickness` | none | Thickness of the cutting edge or the teeth (m, above 0, up to 0.5). None: the default of the model. This key and the next two are used by `--resistance wedge` only |
| `rake_deg` | none | Angle of the floor plate (blade: its face) to the horizontal at zero joint rotation, positive when the plate rises away from the edge (degrees). At most 45 degrees from the angle of the outline, which `python -m coaria.machines.check` prints beside it. None: from the outline |
| `edge_width` | none | Width of the cutting edge, or of all teeth together (m, not wider than the tool). None: the teeth, or the tool width |
| `extra_xz` | none | Extra outline points (e.g. the load wedge in front of a blade) |
| `work_links` | [link] | Links with colliders against trucks / clearance checks (default: the tool link) |

What uses it: the T0 height field (cut, payload ledger, reaction), the rigid grain pool (grains held in the outline) and the MPM particle plates (`--granular mpm`). Check the result with `python -m coaria.machines.check` (tool section figure).

---

## 7. `[cameras.<name>]`, `[lidars.<name>]`

Mounts in a frame of the machine (`parent`: `base` or a link name). The camera named `ego` is the `--cameras ego` view; LiDARs are the bridge's `--lidars <name>`.

| Key | Unit | Meaning |
|---|---|---|
| `parent` | — | `base` (default) or a link |
| `xyz` | m | Position in the parent frame (required) |
| `rpy_deg` | deg | Roll, pitch (positive looks down), yaw (default [0, 0, 0]) |
| `vfov_deg` | deg | Camera only: vertical field of view (1 to 170, default 60) |
| `note` | — | Free text |

---

## 8. `[dynamic]`: `--motion dynamic`

### 8.1 Excavator and dozer

The dynamic machine is the roller crawler of the built-in excavators and dozer (`coaria.backends.site_physical.CrawlerParams`). Without this section `--motion dynamic` is an error.

| Key | Unit | Required | Meaning |
|---|---|---|---|
| `roller_radius` | m | yes | Track roller radius |
| `roller_mass` | kg | yes | Per roller (taken from the chassis mass) |
| `track_width` | m | yes | Track width |
| `body` | [x, y, z] m | yes | Chassis collision box above the rollers |
| `[dynamic.joint_torque]` | N m | yes | Torque limit per role (both directions) |
| `n_rollers` | — | no | Rollers per side (default 5) |
| `drawbar`, `friction`, `omega`, `joint_lead`, `slip_rad`, `yaw_kp`, `yaw_ki`, `yaw_i_max`, `yaw_boost`, `plates`, `plate_thick`, `plate_threshold`, `plate_rise`, `reaction_clamp_w`, `reaction_tau`, `reaction_rise_w`, `tool_reaction_mass`, `roller_shape` | | no | As `CrawlerParams` (defaults there) |
| `[dynamic.rate_accel]` | rad/s² | no | Slew of the rate command per role |

The URDF masses and inertias are used as they are.

### 8.2 Wheel loader

The dynamic wheel loader is the built-in one (Genesis rigid bodies, wheel torque, tyre springs). The section is optional: without it the built-in values apply.

| Key | Unit | Default | Meaning |
|---|---|---|---|
| `tractive_force` | N | 200000 | Largest traction at all wheels together (wheel torque = force / 4 x radius) |
| `max_terrain_force` | N | 250000 | Clamp of the terrain reaction on the bucket |
| `[dynamic.suspension]` | | on | Tyre compliance per wheel: `sag` (m, static compression under the weight, default 0.04), `zeta` (damping ratio, 0.3), `bump` (m, 0.10), `droop` (m, 0.03), `hub_mass` (kg, 60); `enabled = false` turns it off |

`[travel] max_speed`, `[joint_speed]` and these two forces are used when the run does not set them (a value given on the command line or in code wins).

A dump truck has no `[dynamic]`: its values are `[bed] empty_mass` and `bed_torque` (§9).

---

## 9. `[bed]`: dump truck

Required for `kind = "dump_truck"`. Positions are in the truck frame at the zero pose (the prepared root link: on the ground, x forward towards the cab, z up), in m. COARIA uses the floor box as the load ledger's vessel and for the bucket and particle colliders; the drawn bed is the URDF's bed link.

| Key | Required | Meaning |
|---|---|---|
| `link` | yes | The bed link (child of the `vessel` joint) |
| `floor_x`, `floor_y` | yes | Inner floor, [low, high] |
| `floor_z` | yes | Floor top: the floor of the load ledger |
| `side_height` | yes | Side boards and tailgate above the floor (rim = `floor_z + side_height`) |
| `wall` | yes | Wall thickness |
| `guard_height` | yes | Front guard above the floor |
| `cab_x`, `cab_z` | yes | Cab box, [low, high]: a collider for a loader's bucket |
| `cab_width` | yes | Cab box width |
| `wheel_radius` | yes | Tyre radius (drive) |
| `axles_x` | yes | Axle x positions, at least 2, front axle first; `[joints] wheels` follows this order |
| `track` | yes | Distance between the left and right wheels |
| `floor_top_z` | no | Top of the drawn floor when it is above `floor_z` (the physics floor plate is raised to it) |
| `nominal_payload_kg` | no | Rated load (default 10000), reported with the payload |
| `empty_mass` | no | `--motion dynamic`: mass of the generated truck body (kg; default the built-in truck's) |
| `bed_torque` | no | `--motion dynamic`: hoist torque limit (N m, both directions; default the built-in truck's) |

COARIA turns the floor box into the bed link frame through the hinge (the `vessel` joint origin), so the box tips with the drawn bed. The check tool compares the box with the bed mesh ([tutorial](tutorial_own_machine.md), dump truck chapter).

---

## 10. `[demo]`, `[granular]`

`[demo]` sets up the built-in demo of the kind (excavator: dig and dump; dozer: push passes; dump truck: loaded under the conveyor, driven off and tipped; wheel loader: the dig demo of `run_dig.py`) for `run_site.py --policy demo`, `run_dig.py` and the bridge's scene. The demo is a smoke check, not a controller.

| Key | Meaning |
|---|---|
| `scale` | Lengths of the reference demo times this (1.0: a machine of about 3.9 t with a 3.9 m reach for the excavator, about 12 t for the dozer) |
| `[demo.init_joints]` | Start pose per role (rad) |
| `[demo.scenario]` | Fields of `ExcavatorScenario` / `DozerScenario` / `DumpTruckScenario` (`coaria.policies.site_scripts`), checked when the scene is built |

Wheel loader `[demo]`:

| Key | Meaning |
|---|---|
| `dig_boom` | Boom angle (rad) of the dig approach. Measure it with `scripts/calibrate_dig_boom.py` (front wheels loaded, bucket clear of the ground) |
| `edge_x0` | Optional: cutting-edge x (m, base at x = 0) at the approach pose; default computed from the URDF at `dig_boom` |

`[granular]` `particles = false` turns off the MPM particle scene for this machine (default true: the kind's scene, scaled; the dump truck's particle scene is the tip at the dump spot).

---

## 11. `[control]`, `[actuators]`

| Key | Meaning |
|---|---|
| `converter` | `"<file>.py:<factory>"`: joint converter; the bridge loads it with `--joint-converter package` |
| `suites` | [`<file>.yaml`, ...]: sensor suites; their id (file name) works with `--sensor-suite <id>/<version>`. `suite.machine` in the file is the package name |

`[actuators]` gives the response of the machine to its commands ([../manual.md](../manual.md) §4.6). It is the default of this machine; `--actuators` and `actuators` in a configuration file override it.

```toml
[actuators]
model = "per_joint"        # may be omitted; a class of your own: "<file>.py:<Class>"
[actuators.channels]       # by role, joint name, "travel" or "default"
default = { deadtime_s = 0.1, tau_s = 0.1 }
boom = { deadtime_s = 0.2, tau_s = 0.1 }
```

Write next to the values where they come from (measurement, literature, assumption). With `[actuators]`, the roles of a custom machine (§13) cannot be named `default` or `travel`. The lever commands of a wheel loader do not use the section.

---

## 12. Signs and frames

| Kind | Role | Positive value |
|---|---|---|
| excavator | `swing` | Turns the upper structure left (counter-clockwise seen from above) |
| | `boom` | Raises the boom |
| | `arm` | Swings the arm out, away from the machine |
| | `bucket` | Curls the bucket (closes it) |
| dozer | `lift` | Lowers the blade |
| | `tilt` | Rolls the blade about the forward axis (left end up) |
| wheel loader | `steer` | Turns the front frame left (seen from above) |
| | `boom` | Raises the boom |
| | `bucket` | Curls the bucket (tilts it back) |
| | wheels | Roll forward |
| dump truck | `vessel` | Lowers the bed: negative values tip it up (the front rises) |
| | wheels | Roll forward |
| custom | your roles | The `positive` text of each `[joints.<role>]` (§13.1); drives roll forward |

Frames: x forward, y left, z up. Use `flip` when your URDF runs the other way; the check tool prints the axis and limits after `flip`.

---

## 13. Kind `custom`: a machine with its own mechanism (format 2)

`kind = "custom"` needs `format = 2`. A format 1 package also loads with `format = 2` and gives the same machine. Walk-through: [tutorial_own_machine.md](tutorial_own_machine.md) §12, sample [sample_mucking_loader](../../examples/machine_package/sample_mucking_loader).

Sections of a custom package: the top level (§3), `[model]` (§4), `[joints.<role>]` and `[locomotion]` (below), `[tool]` (§6, required), `[cameras.<name>]` / `[lidars.<name>]` (§7), `[dynamic]` and `[demo]` (below), `[control]` and `[actuators]` (§11). `[joint_speed]`, `[travel]` and `[bed]` are errors; `[granular] particles` can only be false (no particle scene).

### 13.1 `[joints.<role>]`

One table per driven joint; the role is a name of yours (a-z, 0-9, `_`, starting with a letter; `wheels` is reserved). Two roles cannot name the same URDF joint.

| Key | Unit | Default | Meaning |
|---|---|---|---|
| `joint` | — | required | URDF joint (revolute or continuous; prismatic in the kinematic variant only) |
| `mode` | — | `velocity` | `position`, `velocity` or `torque`: what the joint command carries for this joint |
| `speed` | rad/s (m/s) | required | Rate limit: velocity range, the largest approach rate of a position target, the reported velocity range of a torque joint |
| `effort` | N m (N) | required | Actuator limit in the dynamic variant (both directions); the command range of a torque joint |
| `positive` | — | "" | What a positive value does, in your words (printed by the check tool; there is no fixed sign table for custom roles) |

On expiry of the command a position or torque joint holds the position it has when the hold begins (with `effort`), a velocity joint gets rate 0 and the drives stop. This is how the simulator handles an expired command. Torque joints need the dynamic variant: the kinematic variant refuses them.

### 13.2 `[locomotion]`

| Key | Unit | Types | Meaning |
|---|---|---|---|
| `type` | — | all | `tracks`, `wheels` (skid-steered), `articulated` (all wheels driven, steered by an articulation joint) or `none` |
| `max_speed`, `max_yaw_rate` | m/s, rad/s | all but `none` | Travel limits |
| `gauge` | m | all | Distance between the left and right track / wheel centre lines |
| `contact_length` | m | `tracks`, `none` | Ground contact length (terrain following) |
| `wheel_radius` | m | `wheels`, `articulated` | Tyre radius (also the roller radius of the dynamic variant) |
| `wheelbase` | m | `wheels` | Front to rear axle |
| `steer` | role | `articulated` | Role of the articulation joint (mode `position` or `velocity`) |
| `front_length`, `rear_length` | m | `articulated` | Hinge to the front / rear axle; make them equal (different values are an error) |

Root link: on the ground, at the articulation hinge for `articulated`, under the middle of the ground contact for the other types. Kinematic yaw rate of `articulated`: v sin(γ) / (front_length cos(γ) + rear_length), γ the articulation angle. Wheel links are `fixed` joints in the URDF (drawn, colliding, not spinning).

### 13.3 `[dynamic]` and `[demo]` of a custom machine

`[dynamic]` is §8.1 without `[dynamic.joint_torque]` (the limits are the `effort` of each joint). Differences:

| Key | Default for a custom machine |
|---|---|
| `roller_radius` | `[locomotion] wheel_radius` when there is one (required for `tracks` and `none`) |
| `n_rollers` | 2 per side for `wheels` and `articulated` (one per axle), 5 otherwise |
| `plates` | false for `wheels` and `articulated` |
| `[dynamic.rate_accel]` | Per role (rad/s²): ramps the rate; a position joint then approaches its target at most at sqrt(2 x accel x error) |

The rollers stand in for the wheels (no tyre springs, no single-wheel steering); the articulated yaw follows the kinematic formula through a yaw-rate feedback. Display linkages are frozen bodies in the dynamic variant.

`[demo]` of a custom machine is the check scene, not a demo motion:

| Key | Default | Meaning |
|---|---|---|
| `terrain_size` | [20, 12] m | Flat ground, x and y size |
| `piles` | [] | [[x, y, radius, height], ...] in m |
| `[demo.init_joints]` | 0 | Start value per role (rad / m) |

### 13.4 Joint command `<name>_joints/0.2`

Inputs, in this order: one per `[joints.<role>]` (URDF joint names) in the unit of its mode, then the drives of the locomotion type:

| Mode | Unit | Range | Fallback |
|---|---|---|---|
| `position` | rad (m) | Joint limits | The value nearest 0 |
| `velocity` | rad/s (m/s) | +-`speed` | 0 |
| `torque` | N m (N) | +-`effort` | 0 |

| Locomotion | Drive inputs (rad/s, forward positive) |
|---|---|
| `tracks` | `track_left`, `track_right` (roller speed) |
| `wheels` | `drive_left`, `drive_right` |
| `articulated` | `drive` (all wheels) |
| `none` | — |

Outputs: `<joint>_position` and `<joint>_velocity` of every driven joint, then `<drive>_velocity` (as `<name>_joints/0.1`). A converter reads the modes from `info.joint_modes`; its fallback must convert to the fallback values above.

---

## 14. Limits

- A custom machine (§13) has no built-in demo motion, no grain pool and no MPM particles (T0 only), and needs a `[tool]`. Its articulation has equal front and rear lengths; a prismatic driven joint works in the kinematic variant only; it is not in the multi-machine demo `run_fleet.py`.
- A wheel loader has four wheels and one articulation. A dump truck has one rear-hinged bed and skid-steered wheels.
- The truck-loading demo (`run_truck_loading.py`) places the machines for the built-in `cad_wl` and `cad_truck`; another size may need its own layout.
- One mesh visual per link (or primitives).
- No four-bar display linkages (`FourBar`).
- The multi-machine demo (`run_fleet.py`) and the demo list (`configs/demos/manifest.toml`) do not take packages. `run_scene.py` and the ROS 2 bridge for several machines do.
