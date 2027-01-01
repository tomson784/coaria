# Tutorial: bring in your own machine

English | [日本語](tutorial_own_machine.ja.md)

Audience: developers who want to run their own machine (URDF and meshes) in COARIA, drive it with their own command signal, and set up how its bucket, blade or bed works.

The built-in `cad_*` models are samples. Your machine does not go into the COARIA source tree: you write a **machine package** (a directory with the URDF and a manifest) and point COARIA at it. Every key of the manifest is listed in [machine_package_format.md](machine_package_format.md). Four sample packages show the work; they are original machines built from boxes and cylinders, and their numbers are round values, not data of a real machine:

| Sample | Kind | Chapters |
|---|---|---|
| [sample_excavator](../../examples/machine_package/sample_excavator) | `excavator` | §3 to §9 (a dozer works the same way; differences are noted) |
| [sample_wheel_loader](../../examples/machine_package/sample_wheel_loader) | `wheel_loader` | §10 |
| [sample_dump_truck](../../examples/machine_package/sample_dump_truck) | `dump_truck` | §11 |
| [sample_mucking_loader](../../examples/machine_package/sample_mucking_loader) | `custom` (its own mechanism) | §12 |

Commands are run from the repository root. `PY` stands for the Python of your environment with `src` on the path:

```bash
PY="env -u PYTHONPATH PYTHONPATH=src python"
```

## Contents

<!-- toc:start -->
- [1. What you get](#1-what-you-get)
- [2. How to work](#2-how-to-work)
- [3. Package layout](#3-package-layout)
- [4. Write the URDF](#4-write-the-urdf)
- [5. Write the manifest](#5-write-the-manifest)
- [6. Check the package](#6-check-the-package)
- [7. Joint directions and limits](#7-joint-directions-and-limits)
- [8. Set up the tool contact](#8-set-up-the-tool-contact)
- [9. Run it and set the dynamic values](#9-run-it-and-set-the-dynamic-values)
- [10. Wheel loader](#10-wheel-loader)
  - [10.1 URDF and frames](#101-urdf-and-frames)
  - [10.2 Manifest](#102-manifest)
  - [10.3 Check output](#103-check-output)
  - [10.4 Dig boom: measure the front wheel and bucket loads](#104-dig-boom-measure-the-front-wheel-and-bucket-loads)
  - [10.5 Dynamic values](#105-dynamic-values)
  - [10.6 Run it](#106-run-it)
  - [10.7 Loading a truck](#107-loading-a-truck)
- [11. Dump truck](#11-dump-truck)
  - [11.1 URDF and frames](#111-urdf-and-frames)
  - [11.2 Manifest and `[bed]`](#112-manifest-and-bed)
  - [11.3 Check output](#113-check-output)
  - [11.4 Dynamic values: empty mass and bed torque](#114-dynamic-values-empty-mass-and-bed-torque)
  - [11.5 Run it](#115-run-it)
- [12. A machine with its own mechanism](#12-a-machine-with-its-own-mechanism)
  - [12.1 URDF: driven joints and display linkages](#121-urdf-driven-joints-and-display-linkages)
  - [12.2 Declare the joints](#122-declare-the-joints)
  - [12.3 Choose the drive mode](#123-choose-the-drive-mode)
  - [12.4 Effort limits: get them, check them](#124-effort-limits-get-them-check-them)
  - [12.5 Locomotion](#125-locomotion)
  - [12.6 The tool](#126-the-tool)
  - [12.7 Check output](#127-check-output)
  - [12.8 The converter](#128-the-converter)
  - [12.9 Verify it with `--run`](#129-verify-it-with---run)
  - [12.10 Run it](#1210-run-it)
- [13. Sensors](#13-sensors)
- [14. Control I/O: your command signal](#14-control-io-your-command-signal)
- [15. ROS 2](#15-ros-2)
- [16. Tests and limits](#16-tests-and-limits)
<!-- toc:end -->

---

## 1. What you get

| You write | COARIA gives you |
|---|---|
| URDF (+ meshes) | Display, collision, kinematics, the dynamic machine of the kind (Genesis) |
| `coaria_machine.toml` | Joint roles and limits, tool contact (T0, grain pool, MPM plates) or the bed, cameras, LiDAR, the demo scene |
| Converter `.py` (optional) | Your command signal on the ROS 2 topic, converted to joint commands |
| Sensor suite `.yaml` (optional) | GNSS / IMU / encoders published by the bridge as your machine has them |

The machine reuses the machine model of its **kind**: `excavator`, `dozer`, `wheel_loader` or `dump_truck`. Motion models (`--motion kinematic|dynamic`), tool handling and drives are those of the kind. A machine with a mechanism of its own (other joints, a side-dump bucket, its own drive) is kind `custom`: you declare its joints, how each one is commanded and how it travels (§12).

---

## 2. How to work

The goal is a package whose values match your machine. A smooth demo run is not the goal: the built-in demos are scripted showcases, and making the machine do good work is your controller's job. Treat a demo run as a smoke check (the package loads, the joints move the right way, nothing explodes), not as proof that the values are right.

For every value in the package, follow the same loop:

1. **Get it from your data.** Drawings, CAD, spec sheet, a measurement on the machine. Write down where each value came from.
2. **Write it** in the URDF or the manifest.
3. **Check it statically** with the check tool (§6): signs, frames, outlines, heights. It prints numbers and draws a figure; compare them with your data.
4. **Measure it in the simulator** with the measuring script of the chapter (calibration scripts, `report.json` fields). Each chapter says which number to read and what range is right.
5. **Diagnose** when a number is off: each chapter lists the usual causes.

Change one value at a time and keep the check output of each step. If a value is a guess, say so in a comment in the manifest.

---

## 3. Package layout

```
examples/machine_package/
  sample_excavator/                     # one package = one directory
    coaria_machine.toml                 # manifest (fixed name)
    urdf/sample_excavator.urdf          # the machine
    meshes/bucket.stl                   # the bucket (the other links are primitives)
    tools/make_bucket_stl.py            # how the sample made its bucket mesh
    control/sample_converter.py         # your command signal -> joint commands
    control/sample_excavator_basic.yaml # sensor suite
  sample_wheel_loader/                  # §10 (same layout, control/converter.py)
  sample_dump_truck/                    # §11 (no meshes: the bed is drawn with boxes)
  sample_mucking_loader/                # §12 (kind custom: control/converter.py, meshes/bucket.stl)
```

Put your package anywhere (your own repository, a shared drive). COARIA only reads it; the prepared copy goes to `outputs/cache/cad_models/`.

---

## 4. Write the URDF

Rules (details: [machine_package_format.md](machine_package_format.md) §4, §12):

1. One file, xacro expanded, one root link. Units m, kg, rad.
2. Frames: x forward, y left, z up (REP-103). Where the root link goes depends on the kind: excavator and dozer on the ground under the machine centre, wheel loader at the rear axle centre, dump truck on the ground (or move it with `[model] root_origin`).
3. Moving joints are `revolute` / `continuous` / `prismatic` with `<limit>`. Positive values must do what COARIA expects (§7). If your URDF runs the other way, list the joint in `[model] flip` instead of editing it.
4. Give every link an `<inertial>` with the real mass and centre of mass. The dynamic machine uses them as they are, so wrong masses show up as wrong loads (§9, §10.4, §11.4).
5. Visuals: meshes (`package://<any name>/meshes/x.stl` or a path relative to the URDF) or `<box>` / `<cylinder>` / `<sphere>`. One mesh visual per link, or any number of primitives.
6. The tool (bucket, blade) is one link. Its visual is the tool's shape: COARIA takes the outline from it.

How to check: the check tool (§6) prints every joint after preparation and draws the machine at the zero pose. Compare the drawing with a side view of your machine: wheel and track positions, boom pivot, overall length and height. If a part sits in the wrong place, the joint `<origin>` is wrong; if it is turned, the link frame differs from the machine axes and COARIA turned it (see the axis column of the joint table).

The sample keeps every link frame parallel to the machine axes at the zero pose, so COARIA's preparation changes nothing but the root. Its bucket is a closed shell between two side plates, written by [tools/make_bucket_stl.py](../../examples/machine_package/sample_excavator/tools/make_bucket_stl.py); the opening faces back toward the machine, the cutting edge is at (x, z) = (-0.25, -0.62) m and the lip at (-0.10, 0.02) m in the bucket frame.

---

## 5. Write the manifest

The sample's [coaria_machine.toml](../../examples/machine_package/sample_excavator/coaria_machine.toml), first part:

```toml
format = 1
name = "sample_excavator"           # the model name for --machine (run scripts) / --model (ROS bridge)
kind = "excavator"
urdf = "urdf/sample_excavator.urdf"

[joints]                            # role -> URDF joint
swing = "swing_joint"
boom = "boom_joint"
arm = "arm_joint"
bucket = "bucket_joint"

[joint_speed]                       # rad/s, the joint command limits
swing = 0.7
boom = 0.4
arm = 0.5
bucket = 0.8

[travel]
track_length = 1.8                  # m
track_gauge = 1.2                   # m
max_speed = 1.0                     # m/s
max_yaw_rate = 0.4                  # rad/s
body_link = "swing_link"            # the upper structure (swings)
```

Where the values come from:

| Value | How to get it | How to check |
|---|---|---|
| `[joint_speed]` | Full stroke time of each joint at full lever (spec sheet or a stopwatch on the machine): rate = joint range / time | The check tool prints `rate <=` per joint; a run clips every joint command to it |
| `track_length`, `track_gauge` | Drawing: ground contact length of one track, distance between the track centre lines | The check figure (§6) shows the machine; the terrain follows the track footprint |
| `max_speed`, `max_yaw_rate` | Spec sheet (travel speed, low range if you work in it) | `log.csv` of a run: speed never above it |

`[tool]` is §8, the mounts §13, `[dynamic]` §9, `[control]` §14. `[demo]` scales the built-in demo to your machine's size (`scale = 1.0` fits a machine of about 3.9 t; a machine twice as long: 2.0) and sets its start pose. The demo only needs to run; do not tune your machine's values to make the demo look better.

---

## 6. Check the package

```bash
$PY -m coaria.machines.check examples/machine_package/sample_excavator --run 20
```

It validates every key (an error names the file and the key), prints the joints after preparation, builds the machine, loads the converter and the suites, and with `--run <s>` runs that many seconds of the kinematic demo on the CPU. Output of the sample (shortened):

```
[2] joints after COARIA's preparation (normalised frames, flip applied)
  swing   swing_joint   revolute  axis [0.0, 0.0, 1.0]   limits [-3.142, +3.142] rad  rate <= 0.70 rad/s  + turns the upper structure left ...
  boom    boom_joint    revolute  axis [0.0, -1.0, 0.0]  limits [-0.700, +0.610] rad  rate <= 0.40 rad/s  + raises the boom
  ...
[6] kinematic demo, 20 s (CPU)
  max payload 0.121 m3, volume error 1.5e-16, wall 0.9 s
OK
```

How to read it:

| Block | What to compare |
|---|---|
| `[2]` joints | Axis and limits after `flip`. The text after `+` is what a positive value **must** do (§7); it is the rule, not a measurement. Compare the limits with your machine's joint range |
| `[3]` kind block | Kind-specific numbers: tool outline (excavator, dozer), wheels and edge heights (§10.3), bed and hinge (§11.3) |
| `[4]` figure | `outputs/machine_check/<name>/check.png`: zero pose, demo pose, tool or bed section |
| `[6]` demo | `volume error` must stay near 1e-15 (the volume ledger balances). The payload is only a smoke number |

---

## 7. Joint directions and limits

| Kind | Role | Positive value |
|---|---|---|
| excavator | `swing`, `boom`, `arm`, `bucket` | Swing left, boom up, arm out, bucket curl |
| dozer | `lift`, `tilt` | Blade down, left end up |
| wheel loader | `steer`, `boom`, `bucket` | Front frame left, boom up, bucket curl (tilt back) |
| dump truck | `vessel` | Bed down (negative tips it up) |

Wheels roll forward for a positive rate.

How to check: in `check.png` the demo pose (middle panel) uses the demo's start joints (for example boom +0.4 rad on the sample excavator). A boom that is lower there than at the zero pose runs the wrong way. For a dump truck the check tool measures it (§11.3). Fix a wrong sign with `[model] flip = ["<joint>"]`, not by editing the URDF, and run the check again: the axis column changes sign.

Limits: take them from the cylinder strokes (or the joint stops) of your machine. If your URDF has no usable limits, set them with `[model] limits` (values after `flip`). Wrong limits show up as a machine that reaches poses the real one cannot, or a demo that stops in a phase (`phase_timeouts` in `report.json`).

---

## 8. Set up the tool contact

```toml
[tool]
link = "bucket_link"
mode = "drive"                      # the payload rides with the bucket
edge_xz = [-0.25, -0.62]            # cutting edge (bucket link frame, m)
lip_xz = [-0.10, 0.02]              # top edge of the opening
mouth_lip_xz = [-0.10, 0.0]         # MPM plates: opening from the edge to here
width_margin = 0.02                 # side plate thickness
work_links = ["bucket_link", "arm_link", "boom_link"]
```

COARIA builds three things from the tool link's mesh:

| Layer | Built from | Used by |
|---|---|---|
| T0 outline (envelope) | Convex hull of the mesh side view, `edge_xz`, `lip_xz`, width | Cutting the height field, the payload ledger (m³), the reaction force |
| Inner outline | Mesh sections between the side plates | Drawing the payload inside the bucket |
| Collision plates | Inner outline + opening (`mouth_lip_xz`, `teeth`) | Rigid grain pool (`--grains`) and MPM particles (`--granular mpm`) |

How to get the values: open the tool mesh in its link frame (the joint is the origin, x forward, z up at the zero pose) and read the cutting edge and the top of the opening from a side view at y = 0. `width_margin` is the side plate thickness.

How to check: the right panel of `check.png` draws all layers over the mesh cut at y = 0:

![check.png of the sample excavator](../images/extending/sample_excavator_check.png)

- The blue T0 outline follows the outer skin and passes through both markers.
- The dashed inner outline stays inside the plates.
- The orange plates close the bucket except the opening.
- If `edge_xz` or `lip_xz` is more than 0.02 m off the outline, the build stops with an error that lists the outline's corners: pick points on it.

Then compare the payload with your data. The struck volume of the outline should match your bucket's rated struck capacity; `max_payload_m3` in `report.json` (or `max payload` of the check run) is the heaped load the demo got. A payload far above the rated capacity usually means `width_margin` is 0 on a bucket with thick side plates, or `lip_xz` is placed above the real opening.

A blade (`kind = "dozer"`) uses `mode = "push"`, its cutting edge and the top of the blade; the figure then shows the blade face the particle proxy uses. Check that the edge marker sits on the lowest point of the blade face. A blade that does not cut in the demo usually has its edge above the ground at the start pose: look at `[demo.init_joints] lift` and the sign of `lift` (§7).

Particles (GPU): `--granular mpm` uses the kind's particle scene, scaled by `[demo] scale`:

```bash
$PY scripts/run_site.py --machine sample_excavator --device gpu --granular mpm --cameras ego,side
```

---

## 9. Run it and set the dynamic values

```bash
export COARIA_MACHINE_PATH=$PWD/examples/machine_package     # or: --machine-file <package>
$PY scripts/run_site.py --machine sample_excavator --motion kinematic       # kinematic, CPU
$PY scripts/run_site.py --machine sample_excavator --motion dynamic         # Genesis crawler, CPU
$PY scripts/run_site.py --machine sample_excavator --device gpu --cameras side,ego,chase
```

Outputs: `outputs/site/sample_excavator/` (report.json, log.csv, plot_site.png, videos with `--cameras`). What to read: the volume per pass (about 0.12 m³ for the sample); in the dynamic variant, an empty `phase_timeouts` and a small roll (below 0.1 deg for the sample). The `rtf` in report.json depends on the machine and the number of cameras.

`--motion dynamic` needs `[dynamic]`: roller size, chassis box and a torque limit per joint.

| Value | How to get it | How to check (`dynamic_summary` in report.json) |
|---|---|---|
| `[dynamic.joint_torque]` | Cylinder force (relief pressure x area) times its moment arm about the joint, at the pose where the arm is shortest. Without data: g x sum of (link mass x horizontal distance from the joint to its centre of mass) at full reach with a full bucket, times 1.5 | `joint_saturated_ticks`: ticks a joint was held at its limit. A joint that saturates for many ticks cannot hold the load: the torque is too low or a mass is too high |
| `roller_radius`, `track_width`, `n_rollers` | Drawing of the undercarriage | `roll_max_deg`, `pitch_max_deg`: a few degrees while digging; a machine that rocks hard has the chassis box (`body`) too small or the masses too high up |
| `body` | Box around the lower frame above the rollers | Same as above |

The sample took the values of the built-in `cad_backhoe` (a machine of the same size). Check also `phase_timeouts`: a phase that times out in the dynamic run but not in the kinematic run points to a dynamic value (torque, traction), not to the geometry.

---

## 10. Wheel loader

The sample [sample_wheel_loader](../../examples/machine_package/sample_wheel_loader) is a loader of about 9 t: rear frame, articulation, front frame with the boom, bucket, four wheels.

### 10.1 URDF and frames

- Root link: the rear frame, origin at the rear axle centre at axle height (x forward). `spawn_height` is the root height at the start.
- Joints: articulation (vertical axis), boom, bucket, and four `continuous` wheel joints.
- Wheels: each wheel link has its frame z along the axle; list it in `[model.wheels]` with `[radius, width]`. COARIA gives it a collision cylinder.

### 10.2 Manifest

```toml
kind = "wheel_loader"

[model.wheels]                      # wheel link -> [radius, width]
wheel_rl = [0.6, 0.45]
# ... the other three

[joints]
steer = "articulation_joint"        # + turns the front frame left
boom = "boom_joint"                 # + raises the boom
bucket = "bucket_joint"             # + curls (tilts back) the bucket
wheels = ["wheel_rl_joint", "wheel_rr_joint", "wheel_fl_joint", "wheel_fr_joint"]  # rear L, rear R, front L, front R

[travel]
max_speed = 3.0                     # m/s
wheel_radius = 0.6                  # m (the [model.wheels] radius)
spawn_height = 0.62                 # m: axle height + 0.02 m drop

[tool]
link = "bucket_link"
mode = "attitude"                   # the payload is what the bucket holds in its attitude
edge_xz = [0.95, -0.20]
lip_xz = [0.60, 0.70]
width_margin = 0.025
```

| Value | How to get it | How to check |
|---|---|---|
| `wheel_radius` | Loaded tyre radius (spec sheet: static loaded radius) | Equal to `[model.wheels]`; the check tool refuses a mismatch |
| `spawn_height` | Axle height above the ground (= the loaded radius) + 0 to 0.05 m | §10.3: wheel bottoms 0 to +0.05 m above the ground |
| `[joint_speed]` | Boom raise time, bucket dump / curl time, articulation lock to lock time | `rate <=` in the check output |
| `[tool]` | As §8, in the bucket link frame (origin at the bucket pin) | The tool section of `check.png` |

### 10.3 Check output

```bash
$PY -m coaria.machines.check examples/machine_package/sample_wheel_loader
```

```
[3] wheel loader
  tool bucket_link: mode attitude, width 2.150 m, envelope 8 points, inner outline yes, MPM plate outline no (envelope / shell)
  spawn height 0.620 m (root link), wheel radius 0.600 m
  wheel_rl_joint         centre x +0.000 z 0.620 m, bottom +0.020 m above the ground at spawn
  ...
  wheel_fl_joint         centre x +2.600 z 0.620 m, bottom +0.020 m above the ground at spawn
  (bottom should be 0 .. +0.05 m: below 0 the machine starts in the ground, more drops it)
  cutting edge at the dig approach pose (bucket floor 0.06 rad down), kinematic, no tyre sag:
    boom -0.10 rad: edge x  4.97 m, z -0.179 m
    boom -0.05 rad: edge x  5.06 m, z -0.085 m
    boom +0.00 rad: edge x  5.14 m, z +0.013 m
    boom +0.05 rad: edge x  5.21 m, z +0.115 m
    ...
  [demo] dig_boom +0.030: edge z +0.074 m, edge_x0 5.18 m (computed)
```

![check.png of the sample wheel loader](../images/extending/sample_wheel_loader_check.png)

What to look at:

- **Wheel bottoms**: all four 0 to +0.05 m. A negative value means the machine starts inside the ground (it jumps at the start); a larger value drops it. Fix `spawn_height`, or the wheel joint origins if the wheels differ from each other.
- **Wheelbase**: the front wheel centre x (2.60 m here) is your wheelbase. If it is not, the articulation or front axle origin is wrong.
- **Edge table**: the cutting edge height at the dig approach pose for a few boom angles. Near z = 0 the bucket floor skims the ground. This table has no tyre sag; §10.4 measures the real value.
- **Figure**: zero pose and the dig approach pose; the edge marker should sit at the ground in the middle panel.

### 10.4 Dig boom: measure the front wheel and bucket loads

The dig demo holds the boom at `[demo] dig_boom` while it approaches the pile. If the boom is too low, the stiff boom servo pushes the bucket into the ground and lifts the front wheels: the machine drives on its rear wheels and drags the bucket. Measure it in Genesis:

```bash
$PY scripts/calibrate_dig_boom.py sample_wheel_loader -0.03,0,0.03,0.06 \
    --machine-file examples/machine_package/sample_wheel_loader
```

```
sample_wheel_loader: weight 90.6 kN, wheel radius 0.6 m, spawn height 0.62 m
   boom  front kN  rear kN  bucket kN  front z  edge x  edge z
 -0.030       0.0     71.9       18.7    0.608    5.10  -0.000
 +0.000      27.0     58.6        5.1    0.600    5.14  -0.000
 +0.030      37.3     53.3        0.0    0.600    5.18   0.044
 +0.060      37.5     53.1        0.0    0.600    5.23   0.106
suggested: dig_boom = 0.030  edge_x0 = 5.18  (lowest angle with bucket < 1 % and front wheels > 20 % of the weight)
```

How to read it:

| Column | Right | Wrong and why |
|---|---|---|
| `weight` | The URDF total mass x g (9.2 t here) | Different from your machine: a link mass is wrong |
| `front kN` + `rear kN` + `bucket kN` | Sum = weight | — |
| `front kN` | Your machine's front axle load with an empty bucket (from the spec sheet) | 0: the bucket lifts the front (boom too low). Far from the spec: centre of mass of a link is wrong |
| `bucket kN` | 0 at `dig_boom` | Above 0: the bucket rests on the ground |
| `edge z` | A few cm above the ground | Below 0: the edge is in the ground |

Write the suggested value into `[demo] dig_boom`. `edge_x0` is computed from it; set `[demo] edge_x0` only if you need the measured value. The kinematic table of §10.3 said +0.074 m at 0.03 rad; Genesis measured +0.044 m because the tyres sag under the load.

### 10.5 Dynamic values

```toml
[dynamic]                           # optional; without it the built-in values apply
tractive_force = 80000.0            # N at all wheels together
max_terrain_force = 110000.0        # N: clamp of the terrain reaction on the bucket
[dynamic.suspension]
sag = 0.03                          # m, static compression under the machine weight
```

| Value | How to get it | How to check |
|---|---|---|
| `tractive_force` | Rated tractive force (drawbar pull) of your machine; it cannot exceed what the tyres transmit, about 0.6 to 0.8 x weight on soil | A machine that spins its wheels without pushing into the pile has too little; a machine that climbs the pile without slowing has too much |
| `max_terrain_force` | Breakout force from the spec sheet, plus margin | The bucket stops in the pile and the machine does not slow down: too high. The bucket cannot enter the pile at full traction: too low |
| `sag` | Tyre static deflection: unloaded radius minus static loaded radius | `front z` in §10.4 sits at about `spawn_height - drop - sag`; the machine bounces after the start: raise `zeta` |

`[travel] max_speed`, `[joint_speed]` and these forces are used when the run does not set them; a value given on the command line wins.

### 10.6 Run it

```bash
export COARIA_MACHINE_PATH=$PWD/examples/machine_package
$PY scripts/run_dig.py --machine sample_wheel_loader --motion kinematic         # CPU
$PY scripts/run_dig.py --machine sample_wheel_loader                            # dynamic (default), CPU
$PY scripts/run_dig.py --machine sample_wheel_loader --device gpu --cameras side,ego --seconds 25
```

Outputs: `outputs/dig/sample_wheel_loader_soil/` (report.json, log.csv, frames, videos with `--cameras`). Read `max_load_kg` against your bucket's rated capacity x material density (about 2900 kg for the sample), `volume_rel_error` (near 0) and `phase_timeouts` (empty).

`scripts/calibrate_bucket_kinematics.py sample_wheel_loader --machine-file ...` prints the edge position per boom angle and the T0 capacity of the curled bucket (`curled 0.6 capacity 1.47` m³ on the sample): compare it with your bucket's rated heaped capacity.

### 10.7 Loading a truck

```bash
$PY scripts/run_truck_loading.py --machine sample_wheel_loader --truck cad_truck --motion kinematic
```

The truck-loading demo places the loader, the pile and the truck for the built-in `cad_wl` and `cad_truck`. The sample loader is smaller than `cad_wl`; with it the demo ran but timed out twice in `to_truck` and loaded nothing. That is a layout limit of the demo, not a fault of the package. Write your own loading sequence (your controller) for your machine; the demo stays a smoke check.

---

## 11. Dump truck

The sample [sample_dump_truck](../../examples/machine_package/sample_dump_truck) is a two-axle truck of about 4.5 t empty with a rear-hinged bed.

### 11.1 URDF and frames

- Root link: the chassis, on the ground (x forward towards the cab).
- Joints: the bed hinge (`revolute`, axis along y) and one `continuous` joint per wheel.
- The bed link's origin is the hinge. Its visual is the bed you see; COARIA's load ledger uses the `[bed]` floor box (§11.2).

### 11.2 Manifest and `[bed]`

```toml
kind = "dump_truck"

[joints]
vessel = "bed_joint"                # negative tips the bed up (front rises)
wheels = ["wheel_front_left_joint", "wheel_front_right_joint",   # axle by axle as bed.axles_x,
          "wheel_rear_left_joint", "wheel_rear_right_joint"]     # left then right

[bed]                               # truck frame (root link), m
link = "bed_link"
floor_x = [-1.80, 1.60]             # inner floor
floor_y = [-0.95, 0.95]
floor_z = 1.05                      # floor top (the load ledger's floor)
side_height = 0.50
wall = 0.06
guard_height = 0.90
cab_x = [2.00, 3.60]                # cab box (a collider for the loader's bucket)
cab_width = 2.00
cab_z = [0.70, 2.60]
wheel_radius = 0.45
axles_x = [2.40, -0.90]             # front axle first
track = 1.70
nominal_payload_kg = 4000.0
empty_mass = 4500.0                 # --motion dynamic
bed_torque = 300000.0               # --motion dynamic: hoist torque limit (N m)
```

| Value | How to get it | How to check |
|---|---|---|
| `floor_x`, `floor_y`, `floor_z` | Inner dimensions of the bed floor from the drawing, in the truck frame at the zero pose | §11.3: the box matches the bed mesh |
| `side_height`, `guard_height`, `wall` | Drawing | Heaped volume: `floor area x side_height` is the struck volume of the bed |
| `cab_x`, `cab_z`, `cab_width` | Box around the cab | The left panel of `check.png` (orange) covers the cab |
| `axles_x`, `track`, `wheel_radius` | Drawing | Green circles in `check.png` sit on the wheels |
| `nominal_payload_kg` | Rated load | Shown next to the payload in reports |

`[travel] track_length` and `track_gauge` default to the axle spread and `track`.

### 11.3 Check output

```bash
$PY -m coaria.machines.check examples/machine_package/sample_dump_truck
```

```
[2] joints after COARIA's preparation (normalised frames, flip applied)
  vessel  bed_joint        revolute   axis [0.0, 1.0, 0.0]    limits [-0.900, +0.000] rad  rate <= 0.25 rad/s  + lowers the bed (negative tips it up: the front rises)

[3] dump truck
  drives (...): radius 0.45 m, track 1.7 m, limit 3.99 rad/s
  vessel joint bed_joint: limits [-0.900, +0.000] rad; at -0.900 the bed front is +2.74 m higher (OK: negative tips it up)
  hinge at x -1.950 z 0.950 m (truck frame); floor box in the bed frame x [0.150, 3.550], floor 0.100 m above the hinge
  bed mesh x [0.090, 3.610] (floor box with walls [0.090, 3.610]), y [-1.010, 1.010] (floor_y (-0.95, 0.95) + walls)
  mesh floor top under the bed centre 0.100 m (floor_z in the bed frame 0.100: OK)
```

![check.png of the sample dump truck](../images/extending/sample_dump_truck_check.png)

What to look at:

- **Vessel sign**: this one is measured. `WRONG` means the bed tips the wrong way; the check exits with code 1. Add the joint to `[model] flip`.
- **Hinge**: the vessel joint origin in the truck frame. Compare with the drawing.
- **Bed mesh vs floor box**: the mesh extents should equal the floor box plus the walls, and the mesh floor top should equal `floor_z`. A difference means `[bed]` and the URDF disagree: the payload is then counted in a box that is not where the bed is drawn.
- **Figure**: left, the zero pose with the `[bed]` boxes over the URDF; middle, the tip pose; right, the bed section in the bed frame with the floor box and the pour lip.

### 11.4 Dynamic values: empty mass and bed torque

`--motion dynamic` builds the truck body from `[bed] empty_mass` and drives the bed with a torque-limited servo of `bed_torque`.

Estimate the torque first: tau = g x (bed mass x d_bed + load mass x d_load), with d the horizontal distance from the hinge to each centre of mass when the bed starts to rise. Set `bed_torque` to about 1.5 x that, then measure:

```bash
$PY scripts/run_site.py --machine sample_dump_truck --motion dynamic
```

Read `dynamic_summary` in `report.json`:

| Field | Right | Wrong and why |
|---|---|---|
| `bed_torque_max_Nm` | Below `bed_torque_limit_Nm` | Equal to it: the hoist is at its limit |
| `bed_torque_saturated_ticks` | 0, or a few ticks | Many ticks and the bed does not reach the tip angle: torque too low (or bed / load mass too high) |
| `mass_kg` | Your truck's empty mass | Different: `empty_mass` or the URDF masses |

How to read it, with the sample: with `bed_torque = 100000` the hoist saturates for 1763 ticks and the bed never tips; with 200000 the peak is 194 kN m and it tips; with 300000 (the manifest value) the peak is 185.5 kN m, 0 saturated ticks.

### 11.5 Run it

```bash
export COARIA_MACHINE_PATH=$PWD/examples/machine_package
$PY scripts/run_site.py --machine sample_dump_truck --motion kinematic          # kinematic, CPU
$PY scripts/run_site.py --machine sample_dump_truck --device gpu --cameras side,ego
$PY scripts/run_site.py --machine sample_dump_truck --device gpu --granular mpm --cameras side   # the tip with particles
$PY scripts/run_truck_loading.py --machine cad_wl --truck sample_dump_truck --motion kinematic
```

The site demo loads the truck under the belt conveyor, drives it off and tips it. What to read: every phase is done (empty `phase_timeouts`); the load in the bed (about 3.8 m³ for the sample; the conveyor drops 4.0 m³ and the rest falls over the boards: `rim_overflow_m3`). With MPM particles the load pours out behind the bed at the dump spot. In the truck-loading run with `cad_wl` the demo's dump point is set for `cad_truck`, so a bed of another shape spills over the side (2.52 m³ in the bed and 3.48 m³ over the side for the sample). Read `max_vessel_m3` against `floor area x side_height` plus the heap.

---

## 12. A machine with its own mechanism

A machine that is none of the four kinds (a mucking loader with a side-dump bucket, a tunnel machine, a carrier with a manipulator) is `kind = "custom"` (format 2). You name the driven joints and their roles yourself, choose per joint how it is commanded (position, velocity or torque) and pick the locomotion type. COARIA gives such a machine the T0 terrain contact of its tool, the kinematic and the dynamic motion model, cameras, LiDAR, the joint command and the check tool. It has no built-in demo motion: its scene is flat ground with piles, and moving the machine is your controller's job.

The joints are driven directly at the joint. Hydraulic cylinders are drawn (display linkages) but carry no force: the joint's effort limit stands for what the cylinder can push.

The sample [sample_mucking_loader](../../examples/machine_package/sample_mucking_loader) is a low loader of about 12 t for tunnel mucking: rear frame with the cab, articulation, front frame with the boom, bucket and a side-dump joint between the bucket carrier and the bucket, four wheels.

### 12.1 URDF: driven joints and display linkages

Same rules as §4, with three points for a machine of its own:

1. **Root link.** Put the root on the ground. For `articulated` locomotion it sits at the articulation hinge (the hinge axis through the root origin); for `tracks`, `wheels` and `none` under the middle of the ground contact. Move it with `[model] root_origin` if your URDF differs.
2. **Driven joints** are the joints you command: `revolute` or `continuous` (a `prismatic` joint works in the kinematic variant only). Every other moving part is either `fixed` or a display linkage.
3. **Display linkages.** A hydraulic cylinder is two links (barrel, rod) on two revolute joints. List each pair in `[[model.linkages]]`: COARIA poses them from the driven joints every frame (barrel aimed at the rod's pin, rod sliding along it). Put the cylinder links in `[model] no_collision`. They have no force and no mass effect beyond their `<inertial>`; in the dynamic variant they are frozen bodies.

The wheels of a custom machine are `fixed` joints in the URDF: the motion model moves the machine body (kinematic) or puts rollers under it (dynamic, §12.5), so the wheel links are drawn and collide but do not spin.

How to check: the check figure (§12.7) draws the machine at the zero pose and in a raised pose. Each cylinder must follow its joint: the barrel and the rod stay on one line, the rod end stays on its pin.

### 12.2 Declare the joints

Each driven joint is one `[joints.<role>]` table. The role name is yours (a-z, 0-9, `_`; it starts with a letter):

```toml
format = 2
name = "sample_mucking_loader"
kind = "custom"
urdf = "urdf/sample_mucking_loader.urdf"

[joints.steer]
joint = "articulation_joint"
mode = "position"                   # the command is the articulation angle (rad)
speed = 0.5                         # rad/s: how fast the target is approached
effort = 40000.0                    # N m: actuator limit (dynamic variant)
positive = "turns the front frame left"

[joints.boom]
joint = "boom_joint"
mode = "velocity"                   # the command is the boom rate (rad/s)
speed = 0.4
effort = 170000.0
positive = "raises the boom"

[joints.side_dump]
joint = "side_dump_joint"
mode = "torque"                     # the command is the joint torque (N m), clamped to effort
speed = 1.5                         # rad/s: range of the reported velocity only
effort = 20000.0
positive = "lifts the bucket's left end (pours to the right)"
```

`positive` is the sign rule of the role, in your words. There is no fixed sign table for a custom machine (§7): you write the rule, the check tool prints it next to the joint, and you check it in the figure. Fix a wrong sign with `[model] flip`, as for the other kinds.

`[joint_speed]` and `[travel]` are not used: the rate limit is `speed` and the travel is `[locomotion]` (§12.5).

### 12.3 Choose the drive mode

| Mode | The command is | Use it when | On expiry |
|---|---|---|---|
| `velocity` (default) | Joint rate (rad/s), within `speed` | Your controller gives rates or levers (the hydraulic valve opens the rate). Like every joint of the other kinds | Rate 0: the joint holds |
| `position` | Target joint value (rad), within the joint limits | Your controller gives angles (a steering angle, a servo). The joint moves toward the target at most at `speed` | The joint holds where it is |
| `torque` | Joint torque (N m), within `effort` | Your controller closes its own loop on the torque (impedance, force control) | The joint holds where it is (with `effort`) |

Notes:

- In torque mode nothing keeps the joint up but your command. A boom in torque mode needs at least its holding torque (§12.4) on every tick, or it falls. There is no gravity feed-forward.
- Torque mode needs the dynamic variant (`--motion dynamic`). The kinematic variant has no forces and refuses a torque joint with an error that names it.
- The articulation joint of `articulated` locomotion takes `position` or `velocity` (the travel reads its angle), not `torque`.
- "Holds where it is" on expiry is how the simulator handles an expired command (the joint keeps the position it had when the hold began, with the effort limit; wheels stop).

### 12.4 Effort limits: get them, check them

`effort` is the largest torque the joint actuator can give (both directions). It limits the dynamic variant; in torque mode it is also the command range.

How to get it: for a cylinder-driven joint, relief pressure x piston area (rod side for the retracting direction) x the moment arm about the joint, at the pose where the arm is shortest. For an electric or hydraulic motor, the rated torque at the joint (after the gear). Without data, start from 1.5 x the full-bucket holding torque that the check tool prints, and write in a comment that it is a guess.

How to check it statically: the check tool's block `[3]` prints, per joint, the largest holding torque over a 5-value grid of every joint, empty and with a full bucket (1800 kg/m³), and marks a joint `LOW` when the effort is below 1.5 x the full holding torque:

```
    steer      position speed 0.50  effort 40000 N m  hold empty 0 / full 0 N m  OK
    boom       velocity speed 0.40  effort 170000 N m  hold empty 38181 / full 109739 N m  OK
    bucket     velocity speed 0.80  effort 40000 N m  hold empty 4761 / full 17137 N m  OK
    side_dump  torque   speed 1.50  effort 20000 N m  hold empty 1218 / full 4030 N m  OK; your controller must send at least the holding torque ...
```

The sample's boom first had 150000 N m, which is below 1.5 x 109739: the check said `LOW`, and the value was raised to 170000. A holding torque far from what your machine needs points to wrong masses or centres of mass in the URDF (`<inertial>`), not to the effort.

How to measure it in the simulator: the `dynamic:` line of `--run` (§12.9) and `dynamic_summary` in the `report.json` of `run_site.py` (§12.10):

| Field | What it means | Right range |
|---|---|---|
| `joint_saturated_ticks` | Ticks a joint was held at its effort limit | A few ticks at a start or a stop. Many ticks: the effort is too low for the load |
| `torque_clamped_ticks` | Torque-mode ticks whose command was above `effort` | 0 when your controller respects the range |
| `hold_ticks` | Ticks the joint was holding on an expired command (`joint_mode`: the mode of each role) | Only after your controller stopped sending |

A position joint that overshoots its target with many saturated ticks moves faster than its effort can stop. Give it a ramp: `[dynamic.rate_accel] <role> = <rad/s²>`. The joint then approaches the target at most at sqrt(2 x accel x error). Without `rate_accel` the sample's steer overshoots 0.115 rad with 711 saturated ticks; with `rate_accel steer = 0.5` it reaches the target with error 0.0000 rad.

### 12.5 Locomotion

```toml
[locomotion]
type = "articulated"                # all wheels driven together, steered by the articulation
steer = "steer"                     # role of the articulation joint
wheel_radius = 0.6
front_length = 1.6                  # m: hinge -> front axle
rear_length = 1.6                   # m: hinge -> rear axle
gauge = 1.9                         # m between the left and right wheel centre lines
max_speed = 2.5                     # m/s
max_yaw_rate = 0.4                  # rad/s
```

| `type` | Drive inputs | Kinematic model | Dynamic model |
|---|---|---|---|
| `tracks` | `track_left`, `track_right` (roller rad/s) | Skid steer | The roller crawler of the excavators |
| `wheels` | `drive_left`, `drive_right` (wheel rad/s) | Skid steer | Two rollers per side under the axles |
| `articulated` | `drive` (all wheels, rad/s) | Yaw rate v sin(γ) / (L_f cos(γ) + L_r) from the articulation angle γ | Two rollers per side under the axles; the yaw follows the same formula through a yaw-rate feedback |
| `none` | none | Stands still | Stands on its chassis box |

How to get the values: drawing (wheel radius, hinge to axle lengths, gauge), spec sheet (speed in the gear you work in). The rollers of the dynamic variant have the wheel radius and stand under the axles; they stand in for the tyres (no tyre springs, no steering of single wheels). `front_length` and `rear_length` must be equal (different values are an error).

How to check: the check tool prints the locomotion and the yaw-rate formula with your numbers. In `--run` (§12.9) the machine drives 2 s and turns at a fixed articulation: compare the distance with speed x time and the yaw rate with the kinematics line.

### 12.6 The tool

`[tool]` is the same as §8. Two points for a custom machine:

- `mode` can be `drive`, `attitude` or `push` (a blade on a custom machine).
- `side_pour = true` (bucket only) lets the load pour over a side plate when the bucket rolls (side-dump bucket). The struck capacity's overflow level goes down by (width / 2) x sin(roll), the heap goes linearly between 0 and 0.1 rad of roll, and the spill lands along the lower side plate. Without it the roll is taken as small (as for the built-in buckets).

How to check: the check tool prints the free capacity at the zero pose and with each joint at its limits:

```
  tool bucket_link: struck capacity 1.716 m3, edge at x 3.80 z +0.25 m at the zero pose, side_pour yes
    free capacity (T0) at the zero pose 0.451 m3; each joint at its limits (others 0):
      steer      -0.70: 0.451, +0.70: 0.451 m3
      boom       -0.30: 0.000, +1.00: 2.089 m3
      bucket     -1.20: 0.000, +0.90: 2.050 m3
      side_dump  -0.05: 0.226, +0.80: 0.000 m3
```

A side-dump joint at its dump limit must give 0 (the bucket is empty); a curled bucket must hold about its rated heaped capacity. A side-dump limit that still holds a load means the roll is too small or `side_pour` is missing.

### 12.7 Check output

```bash
$PY -m coaria.machines.check examples/machine_package/sample_mucking_loader
```

Block `[2]` lists each joint with its mode and your `positive` rule; block `[3]` has the locomotion, the masses, the effort table (§12.4) and the tool capacities (§12.6). The figure:

![check.png of the sample mucking loader](../images/extending/sample_mucking_loader_check.png)

| Panel | What to compare |
|---|---|
| Side view, zero pose | Wheels on the ground, hinge at x = 0, overall length and height against your drawing |
| Side view, raised | Every joint that turns about the lateral axis at half its upper limit: compare with your `positive` rules (boom up, bucket curled). A part that moved the other way has the wrong sign |
| Front view, raised and tilted | Every joint that turns about the forward axis at 80 % of its upper limit (the side dump in the sample: the bucket's left end up) |
| Tool section | T0 outline through the edge and lip markers (§8) |

### 12.8 The converter

The joint command of a custom machine is `<name>_joints/0.2`: one input per driven joint in its mode's unit (position rad or m, velocity rad/s or m/s, torque N m or N), then the drive inputs of §12.5. Its fallback is 0 for rates and torques and the value nearest 0 for positions.

The sample's [control/converter.py](../../examples/machine_package/sample_mucking_loader/control/converter.py) takes:

| Channel | Unit | Meaning |
|---|---|---|
| `travel_speed` | m/s | All wheels: `drive` = speed / wheel radius |
| `articulation` | rad | Target articulation angle (position joint) |
| `boom_lever`, `bucket_lever` | percent | Rate: 100 % = the joint's speed |
| `side_dump_lever` | percent | Torque: 100 % = the side dump's effort (N m) |

What is different from §14: the converter reads the mode of each joint from `info.joint_modes` (`info.mode_of(<joint>)`), and its fallback must convert to the joint schema's fallback values (all 0 for the sample). The check tool loads the converter and checks the fallback in block `[5]`.

### 12.9 Verify it with `--run`

```bash
$PY -m coaria.machines.check examples/machine_package/sample_mucking_loader --run 40
```

For a custom machine `--run` is a joint-level procedure through the joint command at 20 Hz with a 0.2 s expiry (dynamic variant when a joint is in torque mode, otherwise kinematic; `--motion` chooses). Output of the sample:

```
[6] joint-level step procedure, dynamic, up to 40 s (CPU)
  no command, 1.0 s: largest joint drift 0.0000 rad (held)
  steer      position target +0.350 rad from -0.000 (speed 0.5 rad/s, 2.2 s): reached +0.350, error +0.0000 rad
  boom       velocity +0.200 rad/s for 1.0 s: moved +0.2015 rad (expected +0.200 less the start-up)
  bucket     velocity -0.400 rad/s for 1.0 s: moved -0.4030 rad (expected -0.400 less the start-up)
  side_dump  torque +2000 N m for 0.5 s: moved +0.4915 rad; expired, held: after 1.0 s at +0.7408 rad, then -0.0000 rad in the next 0.5 s
  drive ('drive',) -1.25 rad/s (reverse) for 2.0 s: travelled 1.47 m (no slip: 1.50 m less the ramp), yaw -0.01 deg
  articulated turn at steer +0.300 rad: yaw rate -0.056 rad/s (kinematics -0.071)
  dynamic: torque max {'steer': 40000.0, 'boom': 91935.7, ...} N m, saturated ticks {'steer': 1, 'boom': 0, 'bucket': 0, 'side_dump': 4}, ...
  simulated 18.9 s, wall 11.9 s
```

How to read it, line by line:

| Line | Right | Usual causes when it is off |
|---|---|---|
| No command | Drift near 0: every joint holds | A torque joint without a hold; an effort below the holding torque |
| Position | Error near 0 within the time | Overshoot: add `rate_accel` (§12.4). Does not reach: effort too low or the target outside the limits |
| Velocity | Moved close to rate x time | Less: effort too low (saturated ticks), a joint limit in the way |
| Torque | Moves in the positive direction, then holds after the expiry (last number near 0) | Moves the wrong way: sign (`flip`). Does not hold: effort below the holding torque |
| Drive | Distance close to the no-slip value | Much less: the rollers slip (`drawbar`, `roller_mass`), the tool drags on the ground |
| Articulated turn | Yaw rate of the same sign and size as the kinematics | Opposite sign: the articulation sign. Much smaller: the rollers slip in the turn (`drawbar`) or the tool pushes into a pile |

The sample's turn runs in reverse, away from the pile; driving forward, the bucket pushes into the pile and the yaw rate is lower. The dynamic yaw rate stays below the kinematic one because the stand-in rollers slip a little in the turn.

### 12.10 Run it

```bash
export COARIA_MACHINE_PATH=$PWD/examples/machine_package
$PY scripts/run_site.py --machine sample_mucking_loader --motion kinematic --seconds 5    # kinematic, CPU
$PY scripts/run_site.py --machine sample_mucking_loader --motion dynamic --device gpu --cameras side,ego --seconds 8
```

The scene is `[demo]`: flat ground of `terrain_size` with the `piles` ([x, y, radius, height] in m), and the machine standing still (no built-in demo motion). In the dynamic variant, check that roll and pitch stay small (below 0.1 deg for the sample).

To drive it from your controller, start the bridge with the package's converter (§14, §15). A machine with a torque joint needs the bridge's `--motion dynamic` (dynamic variant; the kinematic variant refuses it):

```bash
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh up sample_mucking_loader --motion dynamic
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 60 \
  /sample_mucking_loader/joint_cmd sensor_msgs/msg/JointState \
  "{name: [travel_speed, articulation, side_dump_lever], velocity: [-1.0, 0.3, 10.0]}"
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh shell   # ros2 topic echo /sample_mucking_loader/joint_states
scripts/ros2_simple_teleop.sh down
```

A JointState name is a channel of the converter (§12.8); a channel left out of a message is at its neutral value, so a position joint goes back to its neutral target and a torque joint gets 0 N m (it sinks under its own weight). During the command above `joint_states` shows articulation near 0.300 rad and the side dump near its limit 0.80 rad (2000 N m is well above the 1218 N m it needs to hold an empty bucket).

---

## 13. Sensors

Cameras and LiDARs are mounts in a machine frame:

```toml
[cameras.ego]                       # --cameras ego
parent = "swing_link"
xyz = [0.75, 0.30, 1.35]
rpy_deg = [0.0, 22.0, 0.0]          # positive pitch looks down
vfov_deg = 72.0

[lidars.roof]                       # bridge --lidars roof
parent = "swing_link"
xyz = [0.30, 0.30, 1.43]
```

How to get the values: the mount position on your machine (drawing or a tape measure from the link origin), the camera's vertical field of view from its data sheet. How to check: look at the first frames of `site_ego.mp4` (or `dig_ego.mp4`): the view should match a photo from the real camera. If the machine's own parts fill the view, the mount is inside the body or pitched too far down.

GNSS, IMU, encoders and track speeds are a sensor suite: copy [control/sample_excavator_basic.yaml](../../examples/machine_package/sample_excavator/control/sample_excavator_basic.yaml), set `suite.id` to the file name and `suite.machine` to your package name, and change the mounts (links and joints are your URDF's). List it in `[control] suites`. The bridge publishes it with `--sensor-suite <id>/<version>` (the suite topics need the `coaria:ros2-mio` image; [../machine_io.md](../machine_io.md) §4.8).

---

## 14. Control I/O: your command signal

The bridge takes one joint command per tick (`<name>_joints/0.1`, [machine_package_format.md](machine_package_format.md) §5; a custom machine: `<name>_joints/0.2`, §12.8). Your controller probably speaks something else (levers, travel speed and turn rate, ...). A **joint converter** sits in between; the sample excavator's [control/sample_converter.py](../../examples/machine_package/sample_excavator/control/sample_converter.py) takes:

| Channel | Unit | Meaning |
|---|---|---|
| `vehicle_speed` | m/s | Travel speed, forward positive |
| `yaw_rate` | rad/s | Turn rate, left positive |
| `swing_lever`, `boom_lever`, `arm_lever`, `bucket_lever` | -1..1 | Lever; rate = lever x the joint's limit, dead band 0.05 |

The wheel loader and dump truck samples wrap the built-in drive samples: `vehicle_speed`, `articulation_rate`, `boom_rate`, `bucket_rate` (wheel loader) and `vehicle_speed`, `yaw_rate`, `bed_joint_rate` (dump truck).

A converter is a factory `make_converter(info)` that returns an object with `schema` (your signal: channels, units, ranges), `joint_schema` (`info.joint_schema`) and `convert(values) -> joint values`. Rules: the fallback (all channels at their fallback value) must convert to the joint schema's fallback values (all 0 for the four kinds; §12.8); outputs outside the joint limits are refused, so limit them yourself; `schema.outputs` = `joint_schema.outputs` (the encoder feedback is passed through). The check tool loads it and checks the fallback (`[5] control I/O`). Details and the other extension points: [control_io.md](control_io.md).

Name it in the manifest:

```toml
[control]
converter = "control/sample_converter.py:make_converter"
suites = ["control/sample_excavator_basic.yaml"]
```

and start the bridge with `--joint-converter package`. A converter in an installed Python module works too: `--joint-converter mypkg.module:make_converter`.

---

## 15. ROS 2

In Docker (image `coaria:ros2-genesis`, no network, SIM domain 42), with the standard-message teleop sample ([../ros2.md](../ros2.md) §19):

```bash
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh up sample_excavator
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 30 \
  /sample_excavator/joint_cmd sensor_msgs/msg/JointState "{name: [swing_lever, arm_lever], velocity: [0.5, 1.0]}"
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 30 \
  /sample_excavator/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.8}, angular: {z: 0.2}}"
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh shell   # ros2 topic echo /sample_excavator/joint_states
scripts/ros2_simple_teleop.sh down
```

The other samples, the same way:

```bash
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh up sample_dump_truck
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 40 \
  /sample_dump_truck/joint_cmd sensor_msgs/msg/JointState "{name: [bed_joint_rate], velocity: [-0.25]}"

COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh up sample_wheel_loader
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 30 \
  /sample_wheel_loader/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.3}}"
COARIA_MACHINE_DIR=examples/machine_package scripts/ros2_simple_teleop.sh pub -r 10 --times 30 \
  /sample_wheel_loader/joint_cmd sensor_msgs/msg/JointState "{name: [boom_rate, bucket_rate], velocity: [0.3, 0.5]}"
```

`COARIA_MACHINE_DIR` is mounted read-only at `/machines` and `COARIA_MACHINE_PATH=/machines` is set in the containers (`docker/compose.machine-packages.*.yaml`). The topic namespace is the package name; the relay uses the package's converter, and a JointState name is a channel name of it. For a wheel loader `angular.z` is the articulation rate. What to read (samples): the excavator swing turns about 1.2 rad in 3 s at lever 0.5 (0.35 rad/s) and the arm reaches its limit; the truck bed reaches its limit -0.90 rad; the wheel loader's `joint_states` shows articulation 0.70 rad (limit), boom about 1.0 rad and bucket 0.90 rad (limit). `scripts/ros2_docker.sh` takes `COARIA_MACHINE_DIR` the same way for its Genesis commands.

The bridge directly (any ROS 2 environment with COARIA and Genesis):

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --model sample_excavator --machine sample_excavator \
  --joint-converter package --machine-file examples/machine_package/sample_excavator
```

A wheel loader package goes to `--model` as well; a dump truck package can also be the bridge's `--truck`.

---

## 16. Tests and limits

Tests to run after a change:

```bash
$PY -m coaria.machines.check <your package> --run 30
$PY -m pytest -q tests/test_machine_package.py tests/test_machine_package_wl_truck.py tests/test_machine_package_custom.py   # format, registry, the samples
scripts/ros2_simple_teleop.sh test tests/test_ros2_machine_package.py                  # bridge (Docker)
```

For your own package, copy the pattern of these tests: set `COARIA_MACHINE_PATH` with `monkeypatch`, build the machine, assert the numbers you measured in this tutorial (wheel bottoms, front axle load, bed torque peak, payload), and run a few seconds of the demo with a volume ledger check. Then a change to the package that moves a measured number fails a test.

Limits:

- A custom machine (§12) has no built-in demo motion, no grain pool or MPM particles (T0 only), and needs a `[tool]`. Its articulation has equal front and rear lengths; a prismatic driven joint works in the kinematic variant only.
- The truck-loading demo's layout fits the built-in `cad_wl` and `cad_truck` (§10.7, §11.5).
- The multi-machine demo (`run_fleet.py`) and the demo list do not take packages. `run_scene.py` and the ROS 2 bridge for several machines do.
- All values of the samples are round demo values, not data of a real machine.
