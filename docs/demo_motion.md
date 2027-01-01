# Where the code for the demo motions lives

English | [日本語](demo_motion.ja.md)

This document lists the files that contain the code driving the demo machines. It is the entry point when you want to change or add motions.

- Source covered: `scripts/run_*.py`, `scripts/run_*.sh`, `src/coaria/policies/`, `src/coaria/control/`, `src/coaria/backends/`, `src/coaria/adapters/ros2/` (for how machine types and the motion model are chosen, see [dynamics_scope.md](dynamics_scope.md)).
- The formulas are in [algorithms.md](algorithms.md) §9. This document describes "where things are" and "what makes a phase stop and what makes it move on".
- All parameter values are provisional values for the demos. They are not values for a real machine or site.

> **Demos and samples**: the work procedures and motions of construction machines included in COARIA (demo policies, machine motions, the multi-machine demo, ROS 2 samples) are provided to check physics behavior and rendering state, and to introduce COARIA to users. Actual task planners and control algorithms are built by users through the ROS 2 or Genesis API and applied per machine. The demo policies are not reference implementations, and their parameters are provisional values for the demos.

## Contents

<!-- toc:start -->
- [1. List](#1-list)
- [2. Control flow](#2-control-flow)
- [3. Wheel loader digging (run_dig.py)](#3-wheel-loader-digging-run_digpy)
- [4. Truck loading (run_truck_loading.py)](#4-truck-loading-run_truck_loadingpy)
- [5. Excavator, bulldozer and dump truck (run_site.py)](#5-excavator-bulldozer-and-dump-truck-run_sitepy)
  - [5.1 Excavator (`ExcavatorDigPolicy`)](#51-excavator-excavatordigpolicy)
  - [5.2 Bulldozer (`DozerPushPolicy`)](#52-bulldozer-dozerpushpolicy)
  - [5.3 Dump truck and conveyor (`DumpTruckLoadPolicy`)](#53-dump-truck-and-conveyor-dumptruckloadpolicy)
- [6. Multi-machine demo (run_fleet.py)](#6-multi-machine-demo-run_fleetpy)
  - [6.1 Video with physical quantities overlaid (telemetry)](#61-video-with-physical-quantities-overlaid-telemetry)
- [7. Rules on top of ROS 2 (planner / tracker)](#7-rules-on-top-of-ros-2-planner--tracker)
- [8. How the machines travel](#8-how-the-machines-travel)
- [9. Changing or adding motions](#9-changing-or-adding-motions)
<!-- toc:end -->

## 1. List

Every motion is a rule-based procedure that steps through phases in order. None is a learned policy. Within a phase, the machine is driven by simple feedback such as proportional control toward a setpoint. Each phase also moves on after `phase_timeout` (30 s; 60 s for the site policies) even if its condition to move on is not met.

| Demo | Script to launch | Layout and settings | Code that decides the motion (policy) | Side that executes the commands | How it moves |
|---|---|---|---|---|---|
| Wheel loader digging | [scripts/run_dig.py](../scripts/run_dig.py) | `GenesisWLConfig` (pile position). Part of `DigParams` is set by the script | [`WheelLoaderDigPolicy`](../src/coaria/policies/wheel_loader_dig.py) (`DigParams`) | [`GenesisWheelLoaderBackend`](../src/coaria/backends/genesis_wl.py) (`_apply_action`) | Dynamic motion model (default): Genesis rigid body. Travels by friction between the wheels and the ground. Kinematic motion model with `--motion kinematic` |
| Truck loading | [scripts/run_truck_loading.py](../scripts/run_truck_loading.py) | [`truck_scenario.py`](../src/coaria/backends/truck_scenario.py) (`truck_loading_config`, `make_policy`) | [`TruckLoadingPolicy`](../src/coaria/policies/truck_loading.py) (`LoadingParams`, `LoaderGeometry`) | `GenesisWheelLoaderBackend` (`_apply_action`) | The loader is the same as above. The truck is a box that does not move |
| Excavator (backhoe; `cad_backhoe`, 20 t class `cad_backhoe20`) | [scripts/run_site.py](../scripts/run_site.py) `--machine` | [`site_scenarios.py`](../src/coaria/backends/site_scenarios.py) (`build_scenario`) | [`ExcavatorDigPolicy`](../src/coaria/policies/site_scripts.py) (`ExcavatorScenario`) | [`SiteSimulator`](../src/coaria/backends/genesis_site.py) (`step`) | Dynamic motion model (default, CAD machine types only): a Genesis rigid-body crawler ([`site_physical.py`](../src/coaria/backends/site_physical.py)). Kinematic motion model with `--motion kinematic` |
| Bulldozer (`cad_dozer`) | Same as above | Same as above | `DozerPushPolicy` (`DozerScenario`). Cutting the ground: `DozerCutPolicy` (§5.2) | Same as above | Dynamic motion model (default, `cad_dozer` only): a rigid-body crawler. Kinematic motion model with `--motion kinematic` |
| Dump truck + conveyor (`cad_truck`) | Same as above | Same as above | `DumpTruckLoadPolicy` (`DumpTruckScenario`) | Same as above | Dynamic motion model (default, `cad_truck` only): a rigid-body dump truck. Kinematic motion model with `--motion kinematic` |
| Multi-machine demo (excavator + wheel loader + two dump trucks) | [scripts/run_fleet.py](../scripts/run_fleet.py) | [`genesis_fleet.py`](../src/coaria/backends/genesis_fleet.py) (`FleetConfig`, `EXCAVATOR_GROUPS`, `FleetSimulator`) | `ExcavatorDigPolicy`, `TruckLoadingPolicy`, `RouteDriver` for the dump trucks ([`truck_route.py`](../src/coaria/policies/truck_route.py)). Dispatch signals in `FleetDirector` ([`fleet_demo.py`](../src/coaria/policies/fleet_demo.py)) | `CrawlerUnit` / `KinematicSiteUnit` and `TruckUnit` (`site_unit.py`), `PhysicalLoader` (`fleet_physical.py`) / `KinematicLoader` (`parts/loader_kinematics.py`) | Dynamic motion model (default): all four machines are Genesis rigid bodies (excavator and dump trucks: [`site_physical.py`](../src/coaria/backends/site_physical.py), wheel loader: [`fleet_physical.py`](../src/coaria/backends/fleet_physical.py)). With `--motion kinematic` only the dump trucks are rigid bodies |
| ROS 2 digging and `raise_lower` | `python3 -m coaria.adapters.ros2.planner` / `tracker` / `bridge` ([ros2.md](ros2.md) §7) | The bridge's `--backend`, `--scenario` | `WheelLoaderDigPolicy`, [`RaiseLowerPolicy`](../src/coaria/control/rule_sequence.py). Tracking of the setpoints is [`TargetTracker`](../src/coaria/control/target_tracking.py) | The bridge's backend (`mock` = `MockMachineBackend`, `genesis` = `_apply_machine` of `GenesisWheelLoaderBackend`) | Rigid body with Genesis. The wheels are turned by the drive model's torque |

Other scripts:

- [scripts/run_matrix.sh](../scripts/run_matrix.sh), [scripts/run_cad_matrix.sh](../scripts/run_cad_matrix.sh): they only call the `run_*.py` scripts above in turn, varying machine type, material, camera and quality. They contain no motion code.
- `coaria run` ([src/coaria/cli.py](../src/coaria/cli.py), `configs/mock.toml`): connects [`ScriptedPolicy`](../src/coaria/policies/scripted.py) (a toy that always outputs the same constant Action) to the `mock` backend, to check the contract round trip. It is not a demo motion.
- `scripts/simulate.py`: reads a TOML file of `configs/sim/` and starts one of the `run_*.py` scripts above ([manual.md](manual.md) §4). It contains no motion code. The files set the machine, the scene and the method. The only motion parameter in them is the number of cycles or passes.
- `configs/mock.toml` is for `coaria run`. It does not contain demo motion parameters.

## 2. Control flow

The `run_*.py` demos and the multi-machine demo repeat the following at a control rate of 20 Hz (every 5 ticks of the 100 Hz physics) (the ROS 2 `PlannerNode` defaults to `period_ns=20_000_000`, 50 Hz).

```mermaid
flowchart LR
  A[run_*.py loop] --> B["policy.act(observation)"]
  B -->|"Action (4 values)"| C1["GenesisWheelLoaderBackend<br/>send_action → step"]
  B -->|SiteDriveCommand| C2["SiteSimulator<br/>send → step"]
  C1 --> D1["_apply_action<br/>joints: position control (PD)<br/>wheels: velocity control"]
  D1 --> E1["scene.step<br/>Genesis rigid bodies"]
  C2 -->|"dynamic (default)"| D3["CrawlerUnit / TruckUnit<br/>joints: position control (PD)<br/>tracks, wheels: velocity control"]
  D3 --> E1
  C2 -->|kinematic| D2["KinematicSiteUnit.tick<br/>integrate speed and angular velocity<br/>place on the terrain"]
  E1 --> F["observe()<br/>Observation / SiteState"]
  D2 --> F
  F --> A
```

- Wheel loader (`run_dig.py`, `run_truck_loading.py`): `pol.act(obs)` → `be.send_action(act)` → `be.step(ticks)`. The command is the contract's `Action` (target vehicle speed, target articulation angle, target angular velocities of the boom and bucket).
- cad_backhoe, cad_backhoe20, cad_dozer, cad_truck (`run_site.py`): `policy.act(st)` → `sim.send(cmd)` → `sim.step(ticks)`. The command is the provisional `SiteDriveCommand` (`v`, `yaw_rate`, `joint_rates`, `conveyor_on` in `robots/site_commands.py`), not the contract's `Action`. It is a different type from the machine-level `MachineCommand` (`core/machine.py`).
- Multi-machine (`run_fleet.py`): the loop only calls `sim.step()`. The policies are called inside `FleetSimulator.step`, through `FleetDirector` (§6).
- Policy inputs are only values that are also available on a real machine.
  - Wheel loader: `Observation.state` (vehicle speed, articulation angle, boom angle, bucket angle) and time.
  - `run_site.py`: `SiteState` (time, body position, height, heading and pitch (GNSS and IMU equivalent), vehicle speed, joint angles).
  - To these, scenario values known before the work are added (positions of the pile, truck and conveyor, machine dimensions).
  - Ground truth of terrain and load (`ground_truth()`) is used only for logging and evaluation.

## 3. Wheel loader digging (run_dig.py)

```bash
PYTHONPATH=src python scripts/run_dig.py --machine cad_wl --material soil
PYTHONPATH=src python scripts/run_dig.py --material coarse_rock --cameras side,front,chase,closeup
```

- Policy: [`WheelLoaderDigPolicy`](../src/coaria/policies/wheel_loader_dig.py). Parameters are in `DigParams`.
- Parameters set by `run_dig.py`:
  - `dig_boom`: calibration value per machine type (`MODELS[model].dig_boom`).
  - `approach_distance`: foot of the pile + 3 m of penetration (`PENETRATION`) − cutting edge position at start (`edge_x0`).
  - `dump`: with `--no-dump`, no dumping.
- Observations used: boom angle, bucket angle, vehicle speed, time.
  - The distance traveled is dead reckoning that integrates vehicle speed (`odom`). It is reset to 0 at every phase change.
  - The angle of the bucket floor to the ground is approximated by `boom angle + bucket angle` (`rel`).
- Boom and bucket commands are angular velocities proportional to the difference from the target angle (`_p`, with a limit).

| Phase | What it does | Condition to move on |
|---|---|---|
| `prepare` | Boom to `dig_boom`. Lower the cutting edge by `attack` | Boom error < 0.02 rad, and `rel` error < 0.03 rad |
| `approach` | Forward at `approach_speed` (1.5 m/s) | `odom` ≥ `approach_distance`, or stall (vehicle speed < `stall_speed` for `stall_time` after traveling 1 m) |
| `crowd` | Forward at 0.8 m/s while raising the boom and bucket at constant angular velocity | `rel` ≥ 0.7 × `curl_rel`, or `crowd_max_time` (4 s) |
| `curl` | Boom to `carry_boom`, `rel` to `curl_rel` | `rel` ≥ `curl_rel` − 0.03, and boom > `carry_boom` − 0.1 |
| `reverse` | Reverse at −1.5 m/s. Articulation `reverse_steer` | Reversed distance ≥ `reverse_distance` (4 m). With `dump=False`, go to `done` |
| `dump_raise` | Boom to `dump_boom` | Boom > `dump_boom` − 0.05 |
| `dump` | Tip the bucket back (`rel` to `dump_bucket_rel`) | `dump_time` (4 s) elapsed |
| `done` | Hold in carry pose | — |

- End: 1.5 s after entering `done`, or `--seconds` (default 40 s).
- Phase log: `"phases"` in `report.json` (a list of `[time, phase]`) and the `phase` column in `log.csv`. The first `prepare` is not logged (only transitions are logged).

The same policy was run on the Mock machine to plot how the phases switch. There is no pile, so `approach` ends by distance traveled (4 m).

![Digging phases, vehicle speed, boom angle and rel on the Mock](images/demo_motion/dig_phases_mock.png)

*One run on the Mock (`WheelLoaderDigPolicy` → `TargetTracker` → `MockMachineBackend`, control at 20 Hz, no terrain). The dotted lines are the thresholds in the table (`crowd` moves to `curl` when rel exceeds 0.7 × `curl_rel`). On the Mock the lower limit of the bucket angle is −1.0 rad, so in `dump` rel does not go down to `dump_bucket_rel`. The figure of digging a pile in Genesis is in [algorithms.md](algorithms.md) §9. How it was made: `scripts/docs_figures/demo_motion.py dig`.*

## 4. Truck loading (run_truck_loading.py)

```bash
PYTHONPATH=src python scripts/run_truck_loading.py
PYTHONPATH=src python scripts/run_truck_loading.py --cameras truck_side,bed,chase,overview
```

- Policy: [`TruckLoadingPolicy`](../src/coaria/policies/truck_loading.py). Parameters are in `LoadingParams`; machine dimensions come from `LoaderGeometry.from_spec` (from the URDF).
- Layout: [`truck_scenario.py`](../src/coaria/backends/truck_scenario.py).
  - `truck_loading_config`: truck position `TRUCK_POSE`, terrain extent, and bed targets (`bed_x_targets`) from `--passes`.
  - `make_policy`: shifts the start position to the rear axle position and creates the policy.
- Observations used: vehicle speed, articulation angle, boom angle, bucket angle, time.
  - The machine's own position (rear axle x, y, heading) is computed from vehicle speed and articulation angle with the articulated-vehicle formula (`_odometry`, dead reckoning). Neither GNSS nor ground truth is used.
  - The truck position uses the value known before the work (`LoadingParams.truck_pose`).
- Line following (`_follow`): the articulation angle command is set from the lateral offset of the front axle and the heading error.

| Phase | What it does | Condition to move on |
|---|---|---|
| `prepare` | Take the digging pose (same as digging) | Same as digging |
| `approach` | Forward along the dig line (0.6 m/s if the boom is not down) | Estimated x ≥ `dig_end_x`, or stall |
| `crowd` | Same as digging | Same as digging |
| `curl` | To the carry pose | Same as digging |
| `reverse_turn` | Reverse. Straight for the first `breakout` (1 m), then articulate with `turn_steer` | Heading ≤ `turn_heading` (−50°), or 9 m reversed |
| `to_truck` | Along the `dump_goal` line to the side of the truck. Boom to `dump_boom` | Remaining distance ≤ 0.03 m. Stops and waits if the boom is not up with 3 m remaining, or if `truck_ready` is False with 6 m remaining |
| `dump` | Tip the bucket | `dump_time` (3 s) elapsed |
| `back_off` | Reverse at 0.8 m/s. Keep the boom up until the cutting edge is clear of the truck side | Reversed the required distance. `park` if it was the last pass, otherwise `return_turn` |
| `return_turn` | Reverse with the opposite articulation | Heading ≥ `return_heading` (−15°), or 9 m reversed |
| `prepare_dig` | Still in the carry pose, align with the next dig line (`dig_line_ys`) | Aligned with the line, or x ≥ `dig_end_x` − 3 m. Back to `approach` |
| `park` | Lower the boom and bucket | 3 s elapsed |
| `done` | Hold | — |

- End: `done`, or `--seconds` (default 160 s).
- Phase log: `"phases"` in `report.json` (`[time, phase]`), the `phase` and `pass` columns in `log.csv`. The dead-reckoning error at each dump is in `"dumps"`.

The path seen from above when loading two passes. It shows the V-shaped reverse, the drive to the side of the truck, and the return to align with the next dig line.

![Loading path (from above) and phase durations](images/demo_motion/truck_loading_path.png)

*One run with a loader in the kinematic motion model that does not use Genesis (`KinematicLoader` in `backends/parts/loader_kinematics.py`, no slip, `yaw_rate_scale=1`), with the same layout as `truck_scenario.truck_loading_config` (cad_wl, two passes). The truck is only drawn as an outline and is not simulated. ★ is the `dump_goal` of each pass (rear axle stop point); the dashed line is the reach from there to the bucket's cutting edge. The red lines are where 0.15 m or more was cut. The result in Genesis (cad_wl and cad_truck) is [images/plot_truck_cad_wl.jpg](images/plot_truck_cad_wl.jpg). How it was made: `scripts/docs_figures/demo_motion.py truck`.*

![Payload in the truck bed seen by the bed camera, and the side of the second-pass dump](images/algorithms/truck_bed_passes.jpg)

*The truck bed in Genesis (same setup as `run_truck_loading.py`). Top row: the bed after the first and second passes (3.7 m³, 6.9 m³). Bottom row: the second-pass dump (t ≈ 67 s). One run with cad_wl, crushed_stone, cad_truck, the CAD plant and two passes. Same image as algorithms.md §1.11. How it was made: `scripts/docs_figures/genesis_shots.py truck_bed`.*

## 5. Excavator, bulldozer and dump truck (run_site.py)

```bash
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe
PYTHONPATH=src python scripts/run_site.py --machine cad_dozer --cameras side,chase,closeup,overview
PYTHONPATH=src python scripts/run_site.py --machine cad_truck --cameras side,front,chase,overview
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe20 --motion kinematic
```

- The combination of machine type and policy is set in [`build_scenario`](../src/coaria/backends/site_scenarios.py). The positions of the pile and conveyor, the initial joint angles, and the camera positions are also set here.
- All policies are in [`site_scripts.py`](../src/coaria/policies/site_scripts.py). The shared phase handling is `_Phased` (`_goto`, `_tick`).
- Commands are travel speed, swing angular velocity and joint angular velocities. In the kinematic motion model, `KinematicSiteUnit.tick` ([`site_unit.py`](../src/coaria/backends/site_unit.py)) applies limits and integrates them (§8).
- End: 1.5 s after entering `done`, or `--seconds` (default 180 s; 90 s with `--motion kinematic`).
- Phase log: `"phases"` in `report.json`. **The order is `[phase, time]`**, the reverse of the wheel loader. It is also in the `phase` column of `log.csv`.

| `--machine` | Policy | Scenario parameters |
|---|---|---|
| `cad_backhoe` | `ExcavatorDigPolicy` | `ExcavatorScenario(...)` (values fitted to a small machine, `size=0.55`) |
| `cad_backhoe20` | `ExcavatorDigPolicy` | `ExcavatorScenario(...)` (the layout lengths of `cad_backhoe` multiplied by 2.2 and rounded, `size=0.55 × 2.2`; digging depth, drag speed and the curl angle are set separately) |
| `cad_dozer` | `DozerPushPolicy` | `DozerScenario()` |
| `cad_truck` | `DumpTruckLoadPolicy` | `DumpTruckScenario(load_x, dump_x, creep=1.2, tip=-0.85)`. `load_x` is computed from the conveyor drop point and the bed position |

### 5.1 Excavator (`ExcavatorDigPolicy`)

- The path of the bucket pin (radius r, height z) is defined and turned into target boom and arm angles with `ExcavatorIK.solve`. The bucket target angle is set directly.
- Tracking: `_track` turns `gain × (target angle − current angle)` into the angular velocity command (gain 2.5; 4.0 in `dig`, 3.0 in `dump`). Swing is the same. The limit is the machine's `joint_speed`, applied by `tick` in `site_unit.py`.
- The surface height of the pile is computed from the known shape of a truncated cone (`_surface`). Ground-truth terrain is not read.
- The digging depth increases by `depth_step` each cycle.

| Phase | What it does | Condition to move on |
|---|---|---|
| `to_dig` | Swing to the digging direction and hold the bucket above the pile | Difference from target angle < 0.05 rad |
| `penetrate` | Penetrate | Difference from target angle < 0.05 rad, or 4 s |
| `dig` | Pull in (move the pin toward the machine at `dig_speed`, curl the bucket) | The pull-in distance is completed |
| `curl` | Curl and lift | (Difference from target angle < 0.06 rad, or 4 s) and `dump_ready` |
| `swing_dump` | Swing to the dump direction | Difference from target angle < 0.06 rad |
| `dump` | Open the bucket | 3 s. `to_dig` if `cycles` has not been reached, `home` if it has |
| `home` | To the final pose | Difference from target angle < 0.05 rad |
| `done` | Do nothing | — |

With `--dig-area` ([manual.md](manual.md) §6.7), `build_scenario` returns `ExcavatorTrenchPolicy` (`TrenchScenario`) for both excavators. It has the same phases and digs a trench straight ahead:

- The path is that of the lowest point of the bucket. The pitch of the bucket is given (`attitudes`), so its back does not cut deeper than its edge.
- `dig` drags the edge from the radius `reach[0]` to `reach[1]` at one depth. Each cycle digs `layer` deeper, down to `depth`.
- `curl` curls on the floor of the trench and then lifts straight up, out of the trench, before the swing.
- With a dump truck beside the trench (`run_scene.py --policy trench`, `TrenchLoading`) the bucket opens above the bed, at another place along the bed in each cycle, and keeps clear of the truck ([contacts.md](contacts.md) §2).

`run_scene.py --policy pit` (`PitDrive`) is a sample for the dynamic and the kinematic motion model: it lifts the blade or the loader arm, drives at 1 m/s to the middle of the `--dig-area`, waits 3 s and drives on until 5 m beyond its end. It counts the distance from the reported wheel or track speeds and does not steer.

`run_scene.py --policy strip` ([`LoaderCutPolicy`](../src/coaria/policies/loader_cut.py)) is a sample in which a wheel loader cuts flat ground in thin layers. Each layer goes through `cut` → `curl` → `carry` → `raise` → `dump` → `reverse`.

- `line(x)` is the target height of the edge: down with a slope of 0.2, along the depth of the layer, up again.
- `arm(...)` finds the boom and bucket angles that put the edge at that height, from the height and pitch of the body. The floor of the bucket stays nearly level (−0.06 rad). With the boom at its lower stop the bucket tilts further.
- Position and pose come from `SiteState` (`SceneMachine.state()`, ideal values).

`dump_ready` is the dispatch signal of the multi-machine demo. In `run_site.py` it is always True.

Phases, joint angles and soil volume in the bucket when `cad_backhoe` digs for three cycles.

![Excavator phases, joint angles and targets, bucket soil volume](images/demo_motion/backhoe_phases.png)

*One run of `SiteSimulator(build_scenario("cad_backhoe"))` without cameras (no Genesis scene is built) (kinematic motion model). The dashed lines are the target angles the policy passed to `_track`; the solid lines are the actual angles. Because of the joint speed limits, the angles reach the targets with a lag. The soil volume is ground truth for logging (`ground_truth().payload_volume`); the policy does not read it. How it was made: `scripts/docs_figures/demo_motion.py backhoe`.*

One cycle rendered in Genesis.

![One cycle of cad_backhoe (penetrate, curl, swing_dump, dump)](images/demo_motion/cad_backhoe_strip.jpg)

*One cycle of cad_backhoe in four frames: penetrate (2.6 s) → curl (6.8 s) → swing_dump (8.7 s) → dump (11.1 s). Crops from the side camera. The dump is on the far side, so the dropped soil is not visible. One run with cycles=1 in `build_scenario`. How it was made: `scripts/docs_figures/genesis_shots.py backhoe_strip`.*

### 5.2 Bulldozer (`DozerPushPolicy`)

- Blade raise and lower is an angular velocity proportional to the difference from the target angle (gain 2.0).
- Course keeping (`_heading`): the swing angular velocity is set from the heading error and lateral offset (up to ±0.3 rad/s).
- The pushing segments are `DozerScenario.passes` (start and end of x).

| Phase | What it does | Condition to move on |
|---|---|---|
| `lower` | Blade to `blade_down` (moves at 0.5 m/s if before the start point) | Error < 0.01 rad |
| `push` | Push at `push_speed` (1.1 m/s). In the dynamic motion model, stall retry (`stall_retry`): from 2 s after the push starts, when the speed stays below 0.1 m/s for 1.5 s, the blade target is raised by 0.05 rad and the push goes on (at most 0.2 rad in one segment) | x ≥ end of the segment |
| `raise` | Stop and blade to `blade_up` | Error < 0.02 rad |
| `reverse` | Reverse at `return_speed` (−1.4 m/s) | x ≤ start of the segment − 1 m. `lower` if segments remain, otherwise `done` |

Position, blade angle, and the terrain change after the run when `cad_dozer` pushes twice.

![Bulldozer position, blade angle and change in terrain height](images/demo_motion/dozer_push.png)

*One run of `SiteSimulator(build_scenario("cad_dozer"))` without cameras (kinematic motion model). The bottom plot is the height after the run minus the initial height. Red (cut) is the initial soil row; blue (filled) is the pile pushed ahead and the soil spilled at both ends of the blade. How it was made: `scripts/docs_figures/demo_motion.py dozer`.*

![chase camera and closeup camera images while cad_dozer is pushing](images/demo_motion/cad_dozer_berm.jpg)

*In Genesis, cad_dozer while pushing (t ≈ 8 s), taken at the same time with the chase camera (top) and the closeup camera (bottom). Note the crescent-shaped berm in front of the blade and the soil rows left on both sides. One run. How it was made: `scripts/docs_figures/genesis_shots.py dozer_berm`.*

**Cutting the ground (`DozerCutPolicy`).** With `--dig-area` and `--pit-entry` ([manual.md](manual.md) §6.7) this motion replaces the one above. Each pass goes through `cut` → `raise` → `reverse`.

- `line(x)` gives the height of the cutting edge: down into the ground at a slope of 0.25, level at the depth of the pass (0.1 m more each time), and up again before the end of the area.
- `edge(...)` computes the height of the edge from `SiteState` (height and pitch of the body, lift angle). The lift rate is proportional to the difference (gain 3.0, up to ±0.25 rad/s).
- Stall retry: from 3 s after the start of `cut`, when the speed stays below 0.15 m/s for 1 s, the line of this pass goes up by 0.02 m.
- Course keeping turns only from 0.06 rad/s on. A bulldozer that pushes hard does not follow smaller turns, and the yaw control would then turn its tracks against each other.
- It is a starting point to copy. The values are in `DozerCutScenario`.

### 5.3 Dump truck and conveyor (`DumpTruckLoadPolicy`)

- Position tracking (`_goto_x`): `0.8 × (target x − current x)` is the speed command (with a limit).
- Heading: the swing angular velocity is set from the heading error and lateral offset to keep the truck in its lane.
- The conveyor runs only while `load` outputs `conveyor_on=True`.

| Phase | What it does | Condition to move on |
|---|---|---|
| `approach` | To below the conveyor (`load_x`) | Position error < 0.05 m, and speed < 0.05 m/s |
| `load` | Run the conveyor and move back and forth by `creep` to spread the load | `load_time` (16 s) elapsed |
| `settle` | Wait for crushed stone that is still falling | 1.5 s |
| `haul` | Haul to `dump_x` | Position error < 0.05 m, and speed < 0.05 m/s |
| `tip` | Tilt the bed to `tip` | 9 s |
| `lower` | Return the bed | Angle < 0.01 rad |
| `drive_off` | Drive 4 m ahead | Position error < 0.05 m, and speed < 0.05 m/s |

![cad_truck loading under the belt conveyor, and unloading](images/demo_motion/cad_truck_conveyor.jpg)

*cad_truck in Genesis. Top: loading under the belt conveyor (`load`, t ≈ 26 s, 2.5 m³ in the bed); note the stream of falling material and the heap in the bed. It was taken with a fixed camera closer than the scenario's side camera, added by this script. Bottom: unloading seen by the chase camera (`tip`, t ≈ 51 s). One run. How it was made: `scripts/docs_figures/genesis_shots.py truck_conveyor`.*

## 6. Multi-machine demo (run_fleet.py)

```bash
PYTHONPATH=src python scripts/run_fleet.py
PYTHONPATH=src python scripts/run_fleet.py --cameras overview,excavator,loader,follow_b
PYTHONPATH=src python scripts/run_fleet.py --models cad   # machines from assets/models
PYTHONPATH=src python scripts/run_fleet.py --models cad --grains 0   # no rigid grains (T0 only)
```

Part of the cutting and spillage of the two tools becomes rigid grains (60 shared by default, material from `--material`, default crushed_stone) ([terrain_materials.md §4](terrain_materials.md#4-rigid-grain-pool-t1-default-for-all-materials)). The figures below (the top view and the phase bars) and the telemetry images in §6.1 were taken with the pool enabled. The RTF of the multi-machine demo is in [rtf_matrix.md](rtf_matrix.md) (§3, §4.1 (d), §6).

The layout and the simulator are in [`genesis_fleet.py`](../src/coaria/backends/genesis_fleet.py), its scene of four machines in [`fleet_scene.py`](../src/coaria/backends/fleet_scene.py). `KinematicSiteUnit`, `CrawlerUnit` and `TruckUnit` are in [`site_unit.py`](../src/coaria/backends/site_unit.py), `KinematicLoader` is in [`parts/loader_kinematics.py`](../src/coaria/backends/parts/loader_kinematics.py), and `TruckRoute` and `RouteDriver` are in [`truck_route.py`](../src/coaria/policies/truck_route.py). `FleetDirector` in [`fleet_demo.py`](../src/coaria/policies/fleet_demo.py) gives the dispatch signals and calls the policies; it uses no Genesis.

| Machine | Code that decides the motion | Side that executes | Layout |
|---|---|---|---|
| Excavator | `ExcavatorDigPolicy` (§5.1) | `CrawlerUnit` with the body `site_physical.PhysicalSiteCrawler` in the dynamic motion model (default); `KinematicSiteUnit` in the kinematic motion model. Shared terrain in both | `EXCAVATOR_GROUPS` (pile per machine type, parking position of truck A, `ExcavatorScenario` values) |
| Wheel loader | `TruckLoadingPolicy` (§4; `yaw_rate_scale` 0.94 in the dynamic motion model, 1.0 in the kinematic motion model) | `fleet_physical.PhysicalLoader` in the dynamic motion model (default); `KinematicLoader` in the kinematic motion model | `LoadingParams`, `LOADER_Y`, `LOADER_PILE` in `genesis_fleet.py` |
| Dump trucks A and B | `RouteDriver` (route following), then `wheel_command` (wheel speeds) | `TruckUnit` with the body `site_physical.PhysicalSiteTruck` (Genesis rigid body) in both motion models | `TruckRoute` (parking position `park`, heading, `approach` and `leave` distances, speed and acceleration/deceleration) |

Order within one control period (`FleetSimulator.step`):

1. Pass the dispatch signals.
   - `exc_policy.dump_ready = dump truck A is parked`. The excavator waits in `curl` holding the scooped soil.
   - `loader_policy.truck_ready = dump truck B is parked`. The wheel loader stops and waits 6 m before the dump stop point (`dump_goal`).
   - When the excavator reaches `home` / `done` and the wheel loader reaches `park` / `done`, the respective dump truck is told to depart (`depart`).
2. Call the excavator and wheel loader policies and the route drivers of the dump trucks (20 Hz).
3. For each physics tick, in both motion models: excavator → wheel loader → dump trucks (motion command, tool on the terrain) → loads of the truck beds and slopes of the terrain (20 Hz) → `scene.step` → read the poses (`MachineScene.advance`; [architecture.md §5.3](architecture.md#53-genesis_site-and-genesis_fleet)).

Dump truck phases (`RouteDriver`):

| Phase | What it does | Condition to move on |
|---|---|---|
| `approach` | To the parking position. Slows to a speed at which it can stop in the remaining distance | Within 0.05 m of the parking position |
| `parked` | Parked | `depart()` is called |
| `leave` | Drive away at `max_speed` | Traveled the `leave` distance, or could not advance 0.5 m in 3 s (`blocked` is also logged) |
| `gone` | Stop | — |

- Heading keeping: the swing angular velocity is set from the heading error and lateral offset and turned into a speed difference between the left and right wheels (skid steer; there is no steering mechanism).
- End: 3 s after both dump trucks are `gone`, or `--seconds` (default 150 s).
- Phase log: `"excavator_phases"` (`[phase, time]`), `"loader_phases"` (`[time, phase]`), `"log"` of `"truck_a"` / `"truck_b"` (`[time, phase]`), and dispatch events `"events"` in `report.json`. The `exc_phase`, `wl_phase`, `truck_a`, `truck_b` columns in `log.csv`.
- In the dynamic motion model (default), all four machines are rigid bodies in the same scene and push each other if they touch. In the kinematic motion model, the excavator and wheel loader do not collide with each other or with the trucks. In both, interference is avoided by the routes and layout.

One run with the public CAD models (same settings as `--models cad`).

![Multi-machine demo with the public CAD models seen from above](images/demo_motion/fleet_cad_overview.jpg)

*Taken with the overview camera at a time when both trucks are parked and being loaded (t ≈ 48 s) (rigid grain pool enabled). Left: the excavator and truck A; right: the wheel loader and truck B. The excavator and wheel loader are in the kinematic motion model; only the trucks are Genesis rigid bodies. How it was made: `scripts/docs_figures/genesis_shots.py fleet`.*

![Phase bars of the multi-machine demo and bed volume of the two trucks](images/demo_motion/fleet_gantt.png)

*From the same run as the image above: the phases of each machine (four colors: digging/scooping, dumping, parked/waiting, moving/turning), and in the bottom row the bed volume of the two trucks. The dashed lines are the times the trucks departed (`events` in `report.json` records only departures, so there are no marks for `dump_ready` / `truck_ready`). In this run (rigid grain pool enabled, one run), 8.48 m³ remained in the bed of truck B (wheel loader) (about 9.5 m³ right after the second pass; what went over the rim fell outside the bed), and truck A (cad_backhoe) received only 0.47 m³ in six cycles. How it was made: `scripts/docs_figures/genesis_shots.py fleet` followed by `scripts/docs_figures/genesis_shots.py fleet_gantt` (reads `outputs/docs_shots/fleet/report.json`).*

### 6.1 Video with physical quantities overlaid (telemetry)

You can make a video that overlays, next to the camera images, plots and values of each machine's joint angles, bucket reaction force, loaded amount, dump truck speed and tire contact force, and the time breakdown of one step (real-time behavior). It is for looking at the state of physics and rendering, not for tuning the demo motions.

```bash
# 1. Record telemetry.csv while running (1 control period = 1 row, 20 Hz). --stream-video writes frames without keeping them in memory
PYTHONPATH=src python scripts/run_fleet.py --models cad --motion kinematic \
    --cameras overview,excavator,loader,follow_b --res 1280x720 --stream-video --telemetry \
    --out outputs/videos/cad_models --tag fleet_telemetry
# 2. Assemble the video afterward (1920x1080, 20 fps. --view excavator | loader | truck_b | overview)
PYTHONPATH=src python scripts/make_fleet_telemetry_video.py \
    outputs/videos/cad_models/fleet_telemetry --view excavator   # --window 30 for a window of the last 30 s
```

- Recording: `FleetTelemetry` in [`fleet_telemetry.py`](../src/coaria/backends/fleet_telemetry.py) (takes the max bucket force per physics tick in `FleetSimulator.on_tick`, one row per control period). The unit and source of each column are written in `telemetry_meta.json`. Without `--telemetry`, nothing changes.
- **The bucket reaction force is a value computed by the COARIA T0 terrain model** (`HeightfieldTerrain._reaction`: the vector sum of the digging resistance cut, the passive earth pressure passive when a full bucket is pushed in, and the payload weight weight; the coefficients are assumed values and not calibrated). In the kinematic motion model, **this force is not applied to the excavator and wheel loader** (in the dynamic motion model it is applied to the tool only in the direction that opposes motion). It is neither a measured value nor a result of machine dynamics. With `wedge`, the default model in the dynamic motion model, the whole digging force is in `*_F_cut_kN`, `*_F_passive_kN` is 0, and the columns `exc_R_*` / `wl_R_*` give its parts.
  - In the kinematic motion model, its magnitude is what the model outputs for the commanded kinematic motion. The machine does not slow down due to this force, so passive grows when the machine keeps pushing into the pile (in the run below, up to 498 kN for the loader). It is not a breakout force.
  - cut / passive / weight are magnitudes of vectors with different directions, so their sum is not |F| (example: at 42 s, 314 + 175 + 67 kN against |F| 488 kN).
- Signs of the joint angles (URDFs of cad_backhoe / cad_wl; `fleet_telemetry.JOINT_SIGN`): backhoe swing + = swing left (counterclockwise seen from above), boom + = up, arm + = out (cutting edge moves away from the machine), bucket + = curl (cutting edge moves toward the machine). Wheel loader artic + = front frame to the left, lift + = up, tilt + = tilt back (cutting edge goes up), − = dump.
- Dump truck speed, pose, tire contact force, drive torque and suspension compression are Genesis rigid-body values (values from the contact solution, not validated). Joint angles are in the URDF joint coordinates and differ from manufacturers' angle definitions.
- Real-time behavior: `RTF` is "simulation time ÷ sum of the real time of `sim.step()`". It includes the rendering of all cameras in the loop and does not include video writing (the writing time is the `encode_s` column). The video is assembled afterward, so it does not affect the displayed RTF. The first step includes warm-up. The values shown are from that one run; measured RTF values are in [rtf_matrix.md](rtf_matrix.md).
- Amount that went over the bed walls (`spill_over_rim` in §1.11): `truck_rim_overflow_m3` (total of the two trucks) and `truck_<a|b>_rim_overflow_m3`. They appear in the tables and plots of truck_b and overview. The soil is only placed on the T0 terrain outside the walls; the body of the dump truck passes through it, but its wheels drive over it on their support boxes.
- Screen layout: top left is the camera (time, RTF and phase in its top left), bottom left is a table of current values, right is four plots (the part after the cursor is shown faded; the background color is the phase). In overview, the force and volume plots use a logarithmic (symlog) axis; in truck_b, the mass of the payload link is a dashed line. The text in the videos is in English.

![Telemetry video (excavator)](images/demo_motion/fleet_telemetry_excavator.jpg)

![Telemetry video (wheel loader)](images/demo_motion/fleet_telemetry_loader.jpg)

![Telemetry video (truck B)](images/demo_motion/fleet_telemetry_truck_b.jpg)

*The three images above are `telemetry_<view>_preview.jpg` from the same single run (Genesis CPU, 1280x720, 4 cameras, fast, rigid grain pool enabled (default 60 grains, crushed_stone)) (48 s, 26 s, 60 s). With 4 cameras at 1280x720 the run is far slower than real time; rendering takes most of each step. The RTF and time breakdown of the multi-machine demo are in [rtf_matrix.md](rtf_matrix.md) §4.1 (d) and §6. Truck B 8.48 m³ + 2.34 m³ over the walls, truck A 0.47 m³.*

## 7. Rules on top of ROS 2 (planner / tracker)

This is the path that runs the layering of [interface_contract.md](interface_contract.md) (rules → setpoints → tracking control → machine commands) on top of ROS 2. The video demos (§3 to §6) do not use this path. How to launch it is in [ros2.md](ros2.md) §7.

| Role | Code | Content |
|---|---|---|
| Rules (planner) | [`adapters/ros2/planner.py`](../src/coaria/adapters/ros2/planner.py) (`PlannerNode`), `--policy dig` / `raise_lower` / `truck_loading` | Builds an Observation from feedback with `observation_from_feedback`, runs the policy and publishes to `/<machine>/target` |
| Policy `dig` | `WheelLoaderDigPolicy` (§3) | Same as digging |
| Policy `truck_loading` | [`policies/truck_loading_site.py`](../src/coaria/policies/truck_loading_site.py) | The sample loading cycle for the bridge scenario "truck_loading" |
| Policy `raise_lower` | [`control/rule_sequence.py`](../src/coaria/control/rule_sequence.py) (`RaiseLowerPolicy`, `RaiseLowerParams`) | `approach` (3 m forward) → `stop` (vehicle speed < 0.05 m/s) → `raise` (boom up to 0.6 rad) → `lower` (down to 0 rad) → `reverse` (2 m reverse) → `done` |
| Tracking (tracker) | [`adapters/ros2/tracker.py`](../src/coaria/adapters/ros2/tracker.py) (`TrackerNode`), implemented in [`control/target_tracking.py`](../src/coaria/control/target_tracking.py) (`TargetTracker`, `TrackerParams`) | From the setpoint `Action` and `MachineFeedback`, builds the `wheel_loader/0.1` inputs (accelerator, brake, forward/reverse, levers). Vehicle speed is PI, articulation is proportional. With `--source dig`, the policy runs inside the tracker |
| Execution | Bridge `--backend mock` (`MockMachineBackend`) or `genesis` (`GenesisWheelLoaderBackend`, `control_mode="machine"`) | In Genesis, `_apply_machine` applies the drive model's forces to the wheels and joints (§8) |

`make_policy` (`tracker.py`) creates a policy from its name. To use a new rule with ROS 2, add it here and to `POLICIES`.

## 8. How the machines travel

| Machine / demo | Driving | Does it move by tire-ground friction? | Code | Details |
|---|---|---|---|---|
| Wheel loader (digging, loading) | Genesis rigid body | **Yes**. The wheel joints are turned by velocity control and the machine moves by contact and friction with the ground. There is no drivetrain model; the target vehicle speed is only ramped up and down at 1.5 m/s². The wheel torque limit is `tractive_force / 4 × r`. The friction coefficient is not set (Genesis default) | `GenesisWheelLoaderBackend._apply_action`, `DynamicLoader.configure` (`parts/loader_dynamics.py`) | [algorithms.md §3](algorithms.md#3-wheel-support) |
| Wheel loader (machine-level commands) | Genesis rigid body | **Yes**. The forces of the drive model (engine, torque-converter-like tractive force, brake) are applied as wheel torque | `GenesisWheelLoaderBackend._apply_machine`, `DynamicLoader.apply_machine`, `_apply_wheels` | [algorithms.md §11.1](algorithms.md#111-machine-level-drive-of-the-genesis-wheel-loader) |
| Wheel loader (multi-machine, `--motion kinematic`) | Kinematic motion model | No. The position is advanced with the articulated-vehicle formula and placed at the ground height under the front and rear axles (no slip, no traction limit) | `KinematicLoader.tick`, `place` | [algorithms.md §9.4](algorithms.md#94-multi-machine-coordination-backendsgenesis_fleetpy) |
| Wheel loader (multi-machine, `--motion dynamic`) | Dynamic motion model (Genesis rigid body) | **Yes**. The same action-mode machine as digging in the dynamic motion model. The tool reaction force is returned only in the direction that opposes motion | `fleet_physical.PhysicalLoader` | [algorithms.md §9.4](algorithms.md#94-multi-machine-coordination-backendsgenesis_fleetpy), [dynamics_scope.md](dynamics_scope.md) §2.3 |
| Dump truck (multi-machine) | Genesis rigid body | **Yes**. It turns by the speed difference between the left and right wheels. The truck's friction coefficient is 1.0. The ground is a Genesis height field (with scenery; a plane with `--no-scenery`) plus a support box per wheel that follows T0. With suspension | `site_physical.PhysicalSiteTruck` (friction 1.0), `RouteDriver.drive`, `wheel_command`, `add_quarry_collision` | [algorithms.md §5](algorithms.md#5-dump-truck-physics), [§4](algorithms.md#4-wheel-suspension) |
| Dump truck (loading demo) | Does not move | —. An invisible fixed box (for collision) + the 4 walls of the bed (`truck_walls`) | `backends/wl_scene.py::truck_boxes` (`truck.collision_boxes()`) | [algorithms.md §9.2](algorithms.md#92-truck-loading-policiestruck_loadingpy) |
| Excavator, bulldozer, `cad_truck` (`run_site.py --motion kinematic`, excavator in the multi-machine demo) | Kinematic motion model | No. Speed and swing angular velocity are integrated with limits and acceleration limits, and the machine is placed by fitting a plane to the ground under the tracks (no slip, sinkage or traction limit). The tool reaction force is computed but not returned to the machine. Genesis physics is not run | `KinematicSiteUnit.tick`, `place_base` | [algorithms.md §6](algorithms.md#6-excavator-bulldozer-and-dump-truck-kinematic-and-dynamic-motion-models) |
| Excavator, bulldozer, `cad_truck` (`run_site.py --motion dynamic`, excavator in the multi-machine demo; cad_backhoe20 too) | Dynamic motion model (Genesis rigid body) | **Yes**. Crawlers use velocity control of the left and right rollers (with torque limits); `cad_truck` has 6 wheels. The ground is the plane plus support plates and boxes that follow T0. The tool reaction force is returned only in the direction that opposes motion | `site_physical.PhysicalSiteCrawler`, `PhysicalSiteTruck` | [algorithms.md §6](algorithms.md#6-excavator-bulldozer-and-dump-truck-kinematic-and-dynamic-motion-models), [dynamics_scope.md](dynamics_scope.md) §2.2 |

Notes:

- **The wheel loader cannot drive over the pile with physics alone.** The pile (T0 height field) is not a Genesis collider. Every tick, support boxes are moved under the wheels that are above raised terrain, and their top faces are set to the terrain height under the wheels. The boxes for the other wheels are moved out of reach (`_update_support`). The floor is a Genesis plane.
- **The joints (articulation, boom, bucket) use Genesis position control (PD).** For the boom and bucket, `_apply_action` integrates the target angular velocity into a position target. This target does not run more than 0.1 rad ahead of the joint (anti-windup). Articulation is commanded by target angle, and the position target approaches the target angle at no more than `steer_rate` (0.5 rad/s). The 0.1 rad limit is not applied to articulation.
- **The demo videos are recorded through the `Action` path (`control_mode="action"`, default).** The machine-level command path is used by the ROS 2 bridge (`--backend genesis`), `scripts/measure_machine_response.py`, and tests (`tests/test_genesis_machine.py` and others).
- **The default motion model of every script is the dynamic one.** The masses are those of the URDFs exported from CAD. `--motion kinematic` costs less. The costs and differences are in [dynamics_scope.md](dynamics_scope.md).

## 9. Changing or adding motions

| What you want to do | Where to change |
|---|---|
| Change speeds, angles, times, distances | The policy parameter dataclasses (`DigParams`, `LoadingParams`, `ExcavatorScenario`, `DozerScenario`, `DumpTruckScenario`, `RaiseLowerParams`). Some values are overridden by scripts or scenarios (`run_dig.py`, `truck_scenario.py`, `site_scenarios.py`, `EXCAVATOR_GROUPS`) |
| Change the positions of the pile, truck and conveyor | `GenesisWLConfig` (`pile_center` and others), `truck_scenario.TRUCK_POSE`, `build_scenario`, `EXC_PILE`, `LOADER_PILE`, `EXCAVATOR_GROUPS` (`park` of truck A), `TRUCK_B_PARK` in `genesis_fleet.py` |
| Add phases or change their order | The branches in the policy's `act` and `_goto`. For classes that have `PHASES` (`WheelLoaderDigPolicy`, `RaiseLowerPolicy`), update that as well. The order of the digging phases is also checked by `DIG_PHASES` in `tests/test_ros2_tracking.py` and `tests/test_ros2_genesis.py`. The names of the phases for which still images (`frame_<phase>.png`) are made are written in `run_dig.py` and `run_truck_loading.py` |
| Change the machine speed limits | Wheel loader: `GenesisWLConfig` (`max_speed`, `boom_rate` and others). cad_backhoe, cad_backhoe20, cad_dozer, cad_truck: `SiteMachineSpec` (`max_speed`, `max_yaw_rate`, `joint_speed`, [`robots/site_machines.py`](../src/coaria/robots/site_machines.py)) |
| Create a new policy | [extending/policies_and_backends.md](extending/policies_and_backends.md) §2 |
| Add a new machine, or add a machine type to the demos | [extending/machines.md](extending/machines.md) (§8 demo scripts) |
| Look up the formulas | [algorithms.md](algorithms.md) §9 (policies), §5 (dump truck), §6 (kinematic and dynamic motion models of the `run_site.py` machines), §7 and §11 (drive model and tracking) |

Rules to follow:

- Do not put ground truth that is not available on a real machine (`ground_truth()`) into policy inputs.
- After changing parameters, run the related tests in `tests/`.
