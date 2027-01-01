# External topic bridge (SIM only)

English | [日本語](ext_topics_bridge.ja.md)

ROS 2 Jazzy (Docker, `coaria:ros2-ext-topics`). This bridge runs the excavator in the kinematic site simulator and the wheel loader in Genesis. It does not use the SIM bridge's joint-level commands for cad_backhoe, cad_dozer and cad_truck ([ros2.md](ros2.md) §16.6).

This bridge is an optional extension. The main paths of COARIA are the SIM bridge of [ros2.md](ros2.md) and the machine I/O of [machine_io.md](machine_io.md); they do not use this bridge (or `com3_msgs`).

> It starts only in the ROS domain for SIM.
> Topic names, signs, zero points and units are **provisional**. They are not agreed with the external stack.
> The topic names follow the form that the external stack's code uses. They are not a common standard.

## Contents

<!-- toc:start -->
- [1. Overview](#1-overview)
  - [1.1 Form of the external stack's topics](#11-form-of-the-external-stacks-topics)
- [2. Topics](#2-topics)
  - [2.1 Inputs (QoS: RELIABLE, VOLATILE, KEEP_LAST 10)](#21-inputs-qos-reliable-volatile-keep_last-10)
  - [2.2 Command expiry](#22-command-expiry)
  - [2.3 Outputs](#23-outputs)
- [3. Joint mapping table (provisional)](#3-joint-mapping-table-provisional)
- [4. Travel](#4-travel)
- [5. Separating odometry and GNSS](#5-separating-odometry-and-gnss)
- [6. How to run](#6-how-to-run)
- [7. License](#7-license)
- [8. Not supported / not verified](#8-not-supported--not-verified)
- [9. Container isolation and short measurements](#9-container-isolation-and-short-measurements)
- [10. Samples (using only the external stack's topics)](#10-samples-using-only-the-external-stacks-topics)
- [11. Results of connecting the bridge and the samples (E2E)](#11-results-of-connecting-the-bridge-and-the-samples-e2e)
<!-- toc:end -->

---

## 1. Overview

- The COARIA simulator is driven by the ROS 2 topics that the samples and autonomy code of an external ROS 2 stack (below, the "external stack") use.
- The implementation is in `src/coaria/adapters/ros2/ext_topics/`.
  - `mapping.py`: conversion, command expiry, odometry. No ROS.
  - `machines.py`: simulator adapters. No ROS.
  - `bridge.py`: the rclpy node.
- Two machines are available.
  - Hydraulic excavator (the main target of the external stack): the COARIA kinematic site simulator. The model is `cad_backhoe` in `assets/models`.
  - Wheel loader (a COARIA extension; the external stack has no definition for it): Genesis `cad_wl` (the public CAD model in `assets/models`), machine mode.
- The rough-terrain hauler (crawler dump, `rot_dump_cmd`) is not available (§8).
- Samples that use only the external stack's topics (path following, work-tool sequence, drive then dig) are in §10. The results of connecting the bridge and the samples are in §11.

### 1.1 Form of the external stack's topics

- The target is an external ROS 2 stack for the autonomy of construction machines (Humble). It uses topics of the same form for each machine.
- Key points of the form (what the external stack's code actually uses, from the public documents and code at a pinned commit):
  - Commands: the work-tool joints use `front_cmd` (joint names and arrays of positions and velocities). Travel uses `cmd_vel` (Twist) or `track_cmd`. Emergency stop handling uses `emg_stop_cmd` (Bool).
  - State: `joint_states`, `odom_pose` (dead reckoning), `global_pose` (position from GNSS or similar).
  - Commands have no stamp. Rate, QoS and expiry are not defined either.
- The implementation here follows the form that the external stack's code uses. There is no basis for treating the topic names themselves as a common standard, and it cannot be said to conform to a standard.

## 2. Topics

The default namespace `/<m>` is `backhoe` for the excavator and `wheel_loader` for the wheel loader (change it with `--name`).

The diagram shows how the topics connect. Commands flow from top to bottom; the green arrows are the state flow.

![Connections between the external stack's topics and the bridge (schematic)](images/ext_topics/topics.png)

*Schematic. The arrows on the left are commands, the green arrows are state. [ ] gives QoS and rate. These are not measured values. Created with `env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/ext_topics.py fig_topics` (graphviz).*

### 2.1 Inputs (QoS: RELIABLE, VOLATILE, KEEP_LAST 10)

| Topic | Type | Machine | Content |
|---|---|---|---|
| `/<m>/front_cmd` | `com3_msgs/msg/JointCmd` | Both | Joints are looked up **by name** (order is ignored). Excavator: `swing_joint`, `boom_joint`, `arm_joint`, `bucket_joint`. Wheel loader: `lift_joint`, `tilt_joint`. A subset of the joints is fine. Unknown names are ignored and counted. |
| `/<m>/cmd_vel` | `geometry_msgs/msg/Twist` | Both | `linear.x` (m/s, forward is positive) and `angular.z` (rad/s, counterclockwise is positive). The rest is ignored. |
| `/<m>/track_cmd` | `com3_msgs/msg/JointCmd` | Excavator | `velocity` of `left_track` and `right_track`. Taken as **track speed in m/s** (not sprocket rad/s). Same slot as `cmd_vel`; the newer one takes effect. |
| `/<m>/emg_stop_cmd` (alias `/<m>/emg_stop`) | `std_msgs/msg/Bool` | Both | true stops and holds. Commands received while it is true are discarded. false releases it. After release, a new command is needed. |

Contents of `com3_msgs/msg/JointCmd` (summary): an array of joint names, the control type (a number for position, velocity or force), and per-joint arrays of position, velocity and force. There is no stamp.

Command type for the front joints:

- The default is position (the `position` array, rad, absolute). With `--front-control-mode velocity` it is velocity (the `velocity` array, rad/s).
- Handling of `control_type` (the external stack's simulator does not look at it; the external stack's hydraulic excavator control node and teleop do not set it):
  - Default: 0 is treated as "not set" and the bridge's mode is used. A non-zero value that differs from the bridge's mode (example: a velocity sample sends 1 to a position bridge) is rejected and counted in `control_type_mismatch`. The reason is that using the other array would move the joints to the 0 that the sample put there. A 0 that reaches a velocity bridge is accepted, and is also counted in the same number.
  - `--use-control-type`: the mode is chosen from the message value (0 position, 1 velocity; 2, force, is rejected).
  - `--ignore-control-type`: it is not looked at at all (same as the external stack's simulator).
- Position commands are turned into joint speed commands by P control (default `--kp 2.0` 1/s). They are clipped at the speed limit.
- The swing target is treated as equal modulo 2π and is moved to the angle closest to the current angle before use. The `cad_backhoe` swing joint stops at ±π (no continuous rotation). If turning the short way would cross ±π, it stops at ±π (it does not go the long way around).

### 2.2 Command expiry

- The external stack's commands have no stamp. When the bridge receives one, it attaches the simulation time, a bridge sequence number and an expiry.
- The default expiry is 0.3 s (simulation time, `--command-ttl`). It is counted per joint.
- On expiry, travel is set to 0 and the joints stop where they are. The state is published on `ext_topics_bridge_status`.
- **Position commands must also be sent continuously** (example: 10 Hz). If one is sent only once, the joint stops where it is after 0.3 s. The external stack's samples send at 10 Hz.

The figure shows the expiry behavior, checked with the excavator adapter (kinematic, no ROS).

![Command expiry: stream boom commands and stop, send to the arm once, emg_stop](images/ext_topics/command_ttl.png)

*Top: when boom commands are streamed at 10 Hz and then stopped, the boom stops 0.3 s after the last command and holds short of the target. Commands (×) during the red band (emg_stop) are discarded. Bottom: when a command is sent to the arm only once, it moves for 0.3 s and stops short of the target. One run of `CommandBook` and `ExcavatorAdapter` (cad_backhoe) at 100 Hz. Created with `env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/ext_topics.py fig_ttl`.*

### 2.3 Outputs

| Topic | Type | QoS | Content |
|---|---|---|---|
| `/<m>/joint_states` | `sensor_msgs/msg/JointState` | RELIABLE, KEEP_LAST 10, 50 Hz (`--state-hz`) | Angle in rad, angular velocity in rad/s (the external stack's directions). effort is empty. stamp is the simulation time. |
| `/<m>/odom_pose` | `nav_msgs/msg/Odometry` | Same as above | Dead reckoning (from quantities the machine can measure itself). frame `<m>/odom_pose`, child `<m>/base_link`. The position at startup is the origin. twist is also filled in (machine frame). z is 0. |
| `/<m>/global_pose` | `nav_msgs/msg/Odometry` | Same as above | **Stand-in for GNSS**: the simulator's true pose (noise on position with `--gnss-noise`). frame `world`, child `<m>/base_link`. twist is also filled in. |
| `/clock` | `rosgraph_msgs/msg/Clock` | RELIABLE, KEEP_LAST 1, every tick (100 Hz) | Simulation time. Clients use `use_sim_time:=true`. |
| `/<m>/ext_topics_bridge_status` | `diagnostic_msgs/msg/DiagnosticStatus` | RELIABLE, TRANSIENT_LOCAL, KEEP_LAST 1, 1 Hz (timer on the monotonic steady clock) and on change | A COARIA extension. OK, WARN (emg_stop, a new expiry), ERROR. The expiry WARN is published once when the command expires; after that it is OK "idle: holding". `hardware_id` is `sim:<machine>` (the samples do not send commands until they see it, §10). Values: `front_state`, `drive_state` (none / active / expired), `emg_stop`, counts of received, rejected and expired commands, `control_type_mismatch`, `window_rtf`, `step_ms_mean` and others. |

Names in `joint_states`:

- Excavator: `swing_joint`, `boom_joint`, `arm_joint`, `bucket_joint`, `right_track`, `left_track` (the external stack's order). The track position is the distance traveled (m), velocity is m/s.
- Wheel loader: `lift_joint`, `tilt_joint`, `articulation_joint`, `rear_left_wheel_joint`, `rear_right_wheel_joint`, `front_left_wheel_joint`, `front_right_wheel_joint` (wheels in rad, rad/s; the Mock has no wheels). The cad_wl wheel joints (`wheel_rear_left_joint` and others) are published under the same names (`mapping.WHEEL_JOINTS`).

Differences from the external stack's simulator:

- The `odom_pose` twist is filled in (the external stack's simulator does not fill it in).
- The child of `global_pose` is `<m>/base_link` (the external stack's simulator uses `<m>_tf/base_link`).
- The type of `global_pose` is `nav_msgs/Odometry`, the same as the external stack's simulator. In the external stack's README, the real machine's `global_pose` is `geometry_msgs/PoseStamped`. The current samples subscribe to Odometry, so they cannot receive the real machine's type as it is (matching it is not supported).
- There is no hydraulics (`main_fluid_pressure` and others), `upper_body_rot`, `soil_volume`, `machine_setting`, or MoveIt / Nav2 actions.

## 3. Joint mapping table (provisional)

Formula: COARIA angle = sign × external stack angle + offset. The tables are the same as `EXCAVATOR_JOINTS` and `WHEEL_LOADER_JOINTS` in the code (`mapping.py`).

The external stack's directions were estimated from the axes in the external stack's public URDF of a hydraulic excavator (not checked against a real machine's `joint_states`). Swing is positive counterclockwise seen from above. Boom, arm and bucket rotate about the +y axis; positive is boom down, arm in, and bucket curl.

Excavator (`cad_backhoe`):

| External stack joint | COARIA | Sign | Offset (rad) | External stack range (rad) | Max speed (rad/s) |
|---|---|---|---|---|---|
| `swing_joint` | swing (counterclockwise is positive) | +1 | 0 | -3.142 – 3.142 | 0.7 |
| `boom_joint` | boom (up is positive) | -1 | 0 | -0.611 – 0.698 | 0.4 |
| `arm_joint` | arm (out is positive) | -1 | 1.0 | 0.564 – 2.309 | 0.5 |
| `bucket_joint` | bucket (curl is positive) | +1 | 0 | -0.698 – 1.658 | 0.8 |

- The arm offset of 1.0 rad only brings the external stack range close to the range of the referenced hydraulic excavator (0.59 to 2.69 rad). The zero poses of the two machines do not correspond geometrically.
- Initial pose (external stack side): swing 0, boom -0.4, arm 1.6, bucket 1.2.

Wheel loader (a COARIA extension):

| Name | COARIA | Sign | Offset | Positive direction |
|---|---|---|---|---|
| `lift_joint` | boom | +1 | 0 | Up |
| `tilt_joint` | bucket | +1 | 0 | Tilt (curl) |
| `articulation_joint` | articulation | +1 | 0 | Left (state only) |

- Range (cad_wl, values from the simulator URDF): lift 0 to 1.484, tilt -1.745 to 0.698 (the CAD export's -0.873 widened by `cad_models`), articulation -0.698 to 0.698 rad. With COARIA normalization, up, curl and left are positive.
- Speed limits are lift +0.35 / -0.45, tilt +0.8 / -0.9 rad/s (provisional values in `WheelLoaderDriveParams`).

The figure places the external stack range and the COARIA range on the same rad axis.

![External stack and COARIA ranges per joint](images/ext_topics/joint_mapping.png)

*Blue is the external stack range, orange is the COARIA range. The arrows show where the ends of the external stack range map in COARIA. For the boom and arm, the arrows cross (sign −1). The arm is shifted by 1.0 rad. ▼ is the initial pose. The wheel loader keeps the same values. Ranges are the `SiteSimulator` joint limits for the excavator and the cad_wl simulator URDF values for the wheel loader. Created with `env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/ext_topics.py fig_joint_map`.*

## 4. Travel

Excavator:

- (v, ω) from `cmd_vel` is passed directly to the kinematic simulator. Limits are |v| 1.0 m/s, |ω| 0.4 rad/s, acceleration 0.8 m/s² and 0.6 rad/s² (provisional values for `cad_backhoe`).
- `track_cmd` becomes v = (left + right) / 2, ω = (right − left) / track gauge. The track gauge is 1.2 m (provisional).
- There is no slip, sinkage or traction limit.

Wheel loader:

- `cmd_vel` → four setpoints (speed, articulation angle, boom speed, bucket speed) → `TargetTracker` → `MachineCommand` → Genesis. Tracking runs at 20 Hz.
- ω is turned into an articulation angle. For steady turning, the curvature at the rear axle center κ = ω / v is used.
  - κ = sin γ / (L_f + L_r cos γ). L_r is from the rear axle to the hinge, L_f is from the hinge to the front axle. For cad_wl, L_r = L_f = 1.65 m (`geometry_from_model("cad_wl")` reads them at run time from the URDF in `assets/models`).
  - γ is clipped exactly at ±40° (0.698 rad, `WL_ARTICULATION_LIMIT` = `coaria.machines.wheel_loader.ARTICULATION_LIMIT_RAD`). There is no inner margin. If the joint range (the URDF for Genesis, `JOINT_LIMITS` for the Mock) is narrower, it is clipped at that range.
  - The minimum turning radius (rear axle center) R = (L_f + L_r cos γ) / sin γ at γ = 40° is about 4.53 m for cad_wl (calculated value).
  - In the Mock, the range in `mock_machine.JOINT_LIMITS` applies (the Mock is also ±40°).
  - At |v| < 0.05 m/s the curvature is undefined, so the angle setpoint is held as it is (it cannot turn in place).
- Speed is clipped at |v| ≤ 3.0 m/s.

The figure shows the relation between articulation angle and turning radius.

![cad_wl articulated shape and turning radius per angle](images/ext_topics/articulation_geometry.png)

*Top: the shape of cad_wl seen from above when bent to the ±40° limit (schematic). The rear axle center follows a circle with a radius of 4.53 m. Bottom: turning radius per angle (cad_wl). It is clipped at 40°, so it does not get smaller than this. The values are calculated by `articulated_curvature`; they are not measured values. Created with `env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/ext_topics.py fig_steering`.*

## 5. Separating odometry and GNSS

- `odom_pose` is integrated only from quantities the machine can measure itself.
  - Excavator: track speed (the speed the simulator actually applied). The kinematic simulator has no slip, so the excavator odom equals the true motion. The "odom vs. global difference" in §11 does not represent the dead-reckoning error of a real machine.
  - Wheel loader: wheel speed (`vehicle_speed` in machine feedback), the articulation angle and its rate of change.
    - Yaw rate of the rear body ω = (v sin γ − L_f γ̇) / (L_f + L_r cos γ). The formula assumes that the front and rear axles do not slip sideways.
    - The γ̇ term is the part by which the rear body turns the opposite way while the angle is changing. Without this term, the heading drifts on paths where the angle changes (figure below).
- `--odom-scale` applies a factor to the speed (a stand-in for calibration error; default 1.0).
- `global_pose` is the simulator's true pose. On a real machine it corresponds to GNSS (and its heading).
  - Quantities not available on a real machine (terrain, soil volume, bucket contents) are not published on any topic.
  - Control that uses `global_pose` must assume the accuracy and delay of a real machine's GNSS. Noise can be added with `--gnss-noise` (default 0). There is no delay model.

The figure compares odometry with and without the γ̇ term.

![Difference in odometry with and without the γ̇ term](images/ext_topics/odom_gamma_dot.png)

*(a)(b) The planned path of the E2E path scenario driven with the Mock using cad_wl's lengths (the Mock has no true pose), and two odoms integrated from the same v and γ. Without the term, the heading difference is −0.328 rad after the first turn and +0.328 rad after the second (the same magnitude on both turns), and the final position is off by 2.15 m (final γ +0.634 rad). The Genesis E2E comparison with the true pose (cad_wl, with the term) is in §11. Created with `env -u PYTHONPATH PYTHONPATH=src python scripts/docs_figures/ext_topics.py fig_odom` (one run).*

## 6. How to run

```bash
scripts/ros2_ext_topics.sh build     # build coaria:ros2-ext-topics (FROM coaria:ros2-genesis)
scripts/ros2_ext_topics.sh test      # with no test file: tests/test_ext_topics_mapping.py and tests/test_ros2_ext_topics_bridge.py
scripts/ros2_ext_topics.sh demo excavator --rtf 1 -- ros2 topic echo --once /backhoe/joint_states
scripts/ros2_ext_topics.sh demo excavator        # bridge + dig_and_drive sample (drive then dig)
scripts/ros2_ext_topics.sh demo wheel_loader     # same (wheel loader, Genesis)
scripts/ros2_ext_topics.sh e2e --machine all --out-dir docs/bench   # §11 measurement (about 5 min)
scripts/ros2_ext_topics.sh test tests/test_ros2_ext_topics_e2e.py        # E2E tests (about 4 min)
scripts/ros2_ext_topics.sh shell
```

- `test` adds the two files above when no test file is passed (no arguments, or only options such as `-rs`).
- `demo` starts the bridge container, waits for "ready", and then runs the command in a sample container in the same network namespace. If no command is given, it runs `dig_and_drive`.
- For the plots, running `python scripts/plot_ext_topics_e2e.py` on the host creates `docs/images/ext_topics_e2e_*.png` from `docs/bench/ext_topics_e2e_*.csv` (matplotlib is required).

- Examples of starting it by hand inside the container:

```bash
python3 -m coaria.adapters.ros2.ext_topics.bridge --machine excavator
python3 -m coaria.adapters.ros2.ext_topics.bridge --machine wheel_loader --scenario flat
python3 -m coaria.adapters.ros2.ext_topics.bridge --machine wheel_loader --model cad_wl --scenario flat
python3 -m coaria.adapters.ros2.ext_topics.bridge --machine excavator --front-control-mode velocity
```

- Main options: `--rtf` (simulation seconds / wall-clock seconds; 0 runs as fast as possible), `--command-ttl`, `--state-hz`, `--kp`, `--odom-scale`, `--gnss-noise`, `--scenario pile|flat`, `--duration`.
- Machine and model: `--machine excavator|wheel_loader`, `--name` (namespace), `--model` (`cad_backhoe` for the excavator, `cad_wl` for the wheel loader), `--backend genesis|mock` (wheel loader only; default genesis), `--material`, `--seed`.
- Execution model: the physics thread advances 10 ms at a time, paced by the wall clock. It does not wait for ROS. Commands are read from `CommandBook` (short lock), state is handed over in a newest-first slot, and the executor publishes it.
- With `--rtf 0`, expiry is also counted in simulation time. For a client at 10 Hz in wall-clock time, commands expire quickly.

Base image:

- `coaria:ros2-genesis` is used. It is not rebuilt.
- `scripts/ros2_ext_topics.sh build` stops when the local `coaria:ros2-genesis` does not exist (build it with `scripts/ros2_docker.sh build-genesis`). Run `scripts/ros2_ext_topics.sh test` afterwards.
- The build context is empty (`docker/Dockerfile.ros2-ext-topics.dockerignore`). No repository files go into the image.

Container isolation (`docker/compose.ros2-ext-topics.yaml`, project name `coaria-ext-topics`):

- No network (`network_mode: none`). The demo sample shares the namespaces of the bridge container (loopback and IPC).
- `assets/` is hidden with tmpfs, and only `assets/models` is mounted read-only. Local machine descriptions are not mounted. For local-only use, `scripts/ros2_ext_topics.sh --private-models <command>` adds a read-only mount and `COARIA_ALLOW_PRIVATE_MODELS=1` ([machine_io.md](machine_io.md) §11).
- `outputs/` is tmpfs (the cache of CAD meshes).
- ROS_DOMAIN_ID=42, localhost discovery. The bridge does not start unless it passes `check_sim_domain`.

## 7. License

- COARIA itself is Apache-2.0 ([LICENSE](../LICENSE)).
- The command type `JointCmd` is in `com3_msgs`. com3_msgs is a package in OPERA's public `com3_ros` repository ([github.com/pwri-opera/com3_ros](https://github.com/pwri-opera/com3_ros), Public Works Research Institute). It is fetched when the Docker image is built (URL and version pinned in the Dockerfile).
- `com3_msgs` is not in the COARIA repository (it is not copied). It is neither shipped nor redistributed.
- When the image is built, the tarball of the pinned commit is fetched, its sha256 is checked, and only `com3_msgs` is built. The commit and the sha256 are in `docker/Dockerfile.ros2-ext-topics`.
- `com3_msgs/LICENSE.md` is the Apache-2.0 text. The license in `package.xml` is `TODO`. There is no LICENSE at the top level of com3_ros.
- The image `coaria:ros2-ext-topics` contains the built `com3_msgs`. Handing over the image would be redistribution, so the image is not distributed.
- The source and sha256 are written in `/opt/ext_topics_ws/SOURCE.txt` in the image.

## 8. Not supported / not verified

- The rough-terrain hauler (`rot_dump_cmd`, `dump_joint`) and the bulldozer (`blade_cmd`) are not supported.
- Force commands (effort) are rejected, because their unit is not agreed.
- The excavator is kinematic. There is no reaction force, hydraulics or slip. Soil can be dug (T0 terrain), but its reaction force is not returned to the machine.
- Joint signs and zero points are estimates. They have not been compared with a real machine's `joint_states`.
- The unit of `track_cmd` (m/s or rad/s) is not consistent even within the external stack. COARIA uses m/s.
- QoS, rate and expiry are not defined by the external stack. They are COARIA's choice.
- It has never been connected to the external stack's actual samples (Humble).
- The external stack has no definition for a wheel loader. `lift_joint`, `tilt_joint` and the others are provisional names chosen by COARIA.
- Whether the excavator actually digs the soil pile (whether the bucket enters the terrain and takes soil) was not checked in E2E, because terrain and soil volume are not published on the external stack's topics.
- The bridge has no camera rendering. No videos were made.

## 9. Container isolation and short measurements

- Container isolation is checked by a test (`tests/test_ros2_ext_topics_bridge.py`). `assets/` is tmpfs, and only `assets/models` is visible, read-only. Writes are rejected.
- The image build checks the sha256 of the `com3_msgs` tarball (§7).
- One tick of the excavator adapter: about 0.66 ms (host, no ROS, mean of 500 ticks, one run).
- Connection time: excavator 0.8 to 6.6 s (longer without the CAD mesh cache).
- cad_wl (CPU, RTF 1 for 5 s, one run): `window_rtf` 1.0, one tick mean 2.95 ms, max 11.9 ms, overrun 1 / 500 ticks. Checked: lift to +0.4 rad, turning left, `global_pose` and `odom_pose` moving forward by 1 m or more, front wheels rotating forward, stopping on expiry.
- RTF including ROS is the E2E value in §11. The drop caused by the bridge has not been measured.

## 10. Samples (using only the external stack's topics)

Location: `src/coaria/adapters/ros2/ext_topics/samples/` (rclpy nodes), `src/coaria/control/path_following.py`, `src/coaria/control/front_sequence.py` (algorithms without ROS, usable from the core), `examples/ros2_ext_topics/*.yaml` (configuration examples).

- Every sample uses only `joint_states`, `global_pose` (default) or `odom_pose`, plus `cmd_vel` and `front_cmd`. Ground-truth terrain and soil volume are not used.
- `global_pose` is a stand-in for GNSS. On a real machine, GNSS has accuracy limits and delay. By default there is no noise and no delay, so the samples run on the simulator's true pose.
- Before starting, the SIM ROS domain is checked (`check_sim_domain`). If it differs, the sample stops with exit code 2.
- After that, no command is sent until a status with `hardware_id` starting with `sim:` is received on `/<m>/ext_topics_bridge_status` (this topic is a COARIA extension). There is no option to turn this check off.
- When stopping (timeout, SIGINT), the periodic processing is stopped first, then a final 0 is sent. The last command sent is 0.
- If the sample passes the end of the path and stops outside the goal tolerance, it reports `done_outside_tolerance` and exits with code 1.
- Commands are sent continuously at 10 Hz (an interval shorter than the bridge's 0.3 s expiry).
- When `--use-sim-time` is not given, the periodic timer runs on the monotonic (steady) clock. With the default clock of an rclpy node (the system clock without sim time), sending stops for as long as the system clock jumps backward, and the commands expire at the bridge. The system clock can step back (seen on WSL2).
- When the input is older than 0.5 s: path following sends velocity 0. Velocity mode sends joint speed 0. Position mode sends nothing and stops through the bridge's expiry.

| Sample | Launch | Content |
|---|---|---|
| Path following | `python3 -m coaria.adapters.ros2.ext_topics.samples.path_follower examples/ros2_ext_topics/excavator_path.yaml --machine backhoe` | Pure pursuit. Lookahead 1.5 m + 1.0 s × \|v\| (1 to 5 m). Speed is reduced by the distance to the goal, the curvature and the yaw-rate limit. The crawler turns in place when the heading error exceeds 60°. The articulated machine clips curvature at a minimum turning radius of 5 m and does not turn in place. |
| Work-tool sequence | `python3 -m coaria.adapters.ros2.ext_topics.samples.front_controller examples/ros2_ext_topics/excavator_cycle.yaml --machine backhoe --mode position` | For each step, an S-curve reference to the target angle is generated. Position mode sends the reference and moves to the next step within 0.1 rad. Velocity mode (`--mode velocity`, and `--front-control-mode velocity` on the bridge) sends reference speed + 1.5 × (reference − measured). A step fails after 15 s. If the mode differs from the bridge, the bridge rejects the commands (§2.1). |
| Drive then dig | `python3 -m coaria.adapters.ros2.ext_topics.samples.dig_and_drive examples/ros2_ext_topics/excavator_dig_and_drive.yaml --machine backhoe` | Drives along the path to the front of the pile, stops, and then runs the work-tool sequence. With `return: true` it returns along the same path. |

- Excavator sequence (default): swing to the pile → extend the arm → boom down → arm in → bucket curl → boom up → 90° swing → dump → return.
- Wheel loader sequence (default): carry pose → tilt → lift up → dump → level → lift down.
- Path points are in `frame: start` by default (the machine frame at the first received pose; x is forward, y is left).
- All angles, speeds, gains and tolerances are provisional. They have not been tuned on a real machine.
- The excavator joint ranges (sample side) are the overlap of the bridge's ranges and the referenced hydraulic excavator's ranges: swing ±π (not treated as continuous rotation, to match the bridge), boom -0.61 to 0.69, arm 0.60 to 2.30, bucket -0.62 to 1.65 rad.

## 11. Results of connecting the bridge and the samples (E2E)

> The excavator rows and the wheel loader (cad_wl) rows come from separate runs (one run each, see Method).

Method:

- Excavator: `scripts/ros2_ext_topics.sh e2e --machine all --out-dir docs/bench` (image `coaria:ros2-ext-topics`, CPU, RTF 1, one run only).
- Wheel loader: `scripts/ros2_ext_topics.sh e2e --machine wheel_loader --out-dir docs/bench --prefix ext_topics_e2e_cad_wl` (Genesis cad_wl, image `coaria:ros2-ext-topics`, source mounted, CPU, RTF 1, one run only).
- The bridge is a separate process. The sample and recording nodes run in the E2E process in the same container (a separate rclpy Context per node). They connect to the bridge only through the external stack's topics.
- One bridge runs several scenes in a row (the machine state is not reset). Velocity-mode scenes run with a `--front-control-mode velocity` bridge.
- Time is the bridge's stamp and `/clock` (simulation time).
- Lateral deviation is the distance between `global_pose` (true pose, no noise) and the path (polyline) set by the sample. The progress along the path (arc length) only moves forward, and the distance is taken to points near it (up to 2 m ahead). Coming close to another segment at a corner does not make it count as smaller.
- The sample's control uses the same `global_pose`, so this is not an independent check.
- Joint error is |reference − `joint_states`| at the sample's 10 Hz ticks. In position mode it includes the lag of the bridge's P control (kp 2).
- Results: `docs/bench/ext_topics_e2e_summary.csv` (metrics), `_pose.csv`, `_joints.csv`, `_paths.csv`, `_expiry.csv` (time series). These hold the excavator rows. The cad_wl wheel loader is in `docs/bench/ext_topics_e2e_cad_wl_*.csv` (same five files).

Path following:

| Machine / scene | Path length | Lateral deviation max / RMS | Time to goal | Goal error | odom vs. global difference (end) |
|---|---|---|---|---|---|
| Excavator / path (square) | 12.0 m | 0.47 / 0.19 m | 17.0 s | 0.47 m (tolerance 0.5) | 0.006 m |
| Excavator / dig_and_drive (to the front of the pile) | 7.6 m | 0.48 / 0.21 m | 10.0 s | 0.36 m (tolerance 0.4) | 0.001 m |
| Wheel loader / path (right turn) | 14.0 m | 0.99 / 0.55 m | 13.1 s | 1.00 m (tolerance 1.0) | 0.48 m, heading 0.063 rad |
| Wheel loader / dig_and_drive (straight 3.5 m) | 3.5 m | 0.005 / 0.001 m | 5.3 s | 0.46 m (tolerance 0.5) | 0.001 m |

- The excavator's lateral deviation occurs mainly around the corners (because of the lookahead it rounds the corners and swings 0.3 to 0.5 m outward).
- The wheel loader turns with a minimum turning radius of 5 m, so it swings outward at the corners of (3, 0) → (7, −3) → (7, −9).
- The excavator odom difference is small only because the kinematics have no slip (§5). It is not the dead-reckoning error of a real machine.
- Wheel loader odom on the path (from `ext_topics_e2e_cad_wl_pose.csv`): the distance integrated by the odom differs from the true path length by 0.3% (14.51 versus 14.56 m), so the end difference of 0.48 m comes mainly from the heading. The odom heading lags the true heading by 0.063 rad over a 1.83 rad turn (3.4%). Part of the position difference (0.17 m) builds up during the first acceleration. The E2E test (`tests/test_ros2_ext_topics_e2e.py`) bounds this difference at 1.5 m and the heading difference at 0.18 rad. The difference varies between runs: 16 runs (some at the same time as other work) gave 0.35 to 0.75 m and 0.04 to 0.12 rad, and some runs reached 1.0 m. 3 runs without the γ̇ term gave 2.7 to 3.0 m and 0.24 to 0.28 rad. The cause of the variation was not investigated.
- The goal errors of path following are all inside the tolerance (no `done_outside_tolerance`). The excavator square stopped close to the tolerance. The sample ends when the machine comes within the tolerance, so the wheel loader path goal error equals the tolerance (1.0 m, a value chosen for cad_wl).

Work-tool sequence (max joint error, rad):

| Machine / scene | Sequence time | swing | boom | arm | bucket | lift | tilt |
|---|---|---|---|---|---|---|---|
| Excavator / position mode | 39.3 s | 0.21 | 0.15 | 0.19 | 0.29 | | |
| Excavator / velocity mode | 39.4 s | 0.007 | 0.006 | 0.008 | 0.013 | | |
| Excavator / dig_and_drive (position) | 39.3 s | 0.21 | 0.15 | 0.19 | 0.29 | | |
| Wheel loader / position mode | 21.4 s | | | | | 0.13 | 0.25 |
| Wheel loader / velocity mode | 20.6 s | | | | | 0.012 | 0.072 |
| Wheel loader / dig_and_drive (position) | 21.3 s | | | | | 0.12 | 0.24 |

- In every scene, all steps finished (no failed step). No command expired during the sequence (0 by the bridge's count).
- The error in position mode is large because the bridge follows the position with P control (kp 2 1/s), so while moving it lags by speed / kp. After stopping, it gets within 0.1 rad.
- In velocity mode the sample feeds back the measured value, so the error is small.

Command expiry (`cmd_vel` and a position `front_cmd` sent at 10 Hz for 1.5 s, then stopped without sending 0):

| Machine | Expiry reported (from the last send) | Until speed < 0.02 m/s | Distance traveled after the last send | Joint motion after expiry |
|---|---|---|---|---|
| Excavator (v 0.5 m/s, boom_joint) | 0.31 s (both travel and joint) | 0.91 s | 0.30 m | 0.000 rad |
| Wheel loader (v 0.8 m/s commanded, lift_joint) | 0.31 s (both travel and joint) | 0.81 s | 0.33 m | 0.003 rad |

- After the 0.3 s expiry, travel decelerated toward 0 and the joints stopped where they were (0.4 to 0.9 rad remained to the target).
- With a 0.8 m/s command, the wheel loader reached a max speed of 0.86 m/s (speed at the last send: 0.81 m/s).

Execution:

- RTF (simulation time / wall-clock time): excavator 0.99 to 1.00, wheel loader 0.98 to 0.99 per scene.
- Max per tick: excavator 6 to 13 ms, overruns 0 to 3 per scene. Wheel loader (Genesis) 185 to 186 ms (rare spikes; mean 3.5 to 4.1 ms per bridge run), overruns 2 to 42 per scene.
- Connection time: excavator 0.5 to 6.6 s, wheel loader 9.7 to 9.8 s.

Plots:
The plots are from the excavator run in `ext_topics_e2e_*.csv` (made by `scripts/plot_ext_topics_e2e.py`). The cad_wl wheel loader is not plotted.


- Path: ![Path and pose](images/ext_topics_e2e_paths.png)
- Joints: ![Joint reference and measured](images/ext_topics_e2e_joints.png)
- Expiry: ![Speed and joints after expiry](images/ext_topics_e2e_expiry.png)

Tests:

- `tests/test_ros2_ext_topics_e2e.py` (container): excavator (path, expiry, velocity-mode sequence, dig_and_drive) and wheel loader (dig_and_drive, expiry, right-turn path, velocity-mode sequence). For the right turn, it checks that the odom heading error is less than 0.18 rad and the position error less than 1.5 m. The limits are loose guidelines, not machine requirements.
- `tests/test_ext_topics_e2e_metrics.py` (host): metric calculation.

What cannot be said from these results:

- This is a single measurement. The variation is not known.
- It has not been checked on a real machine, with the external stack's actual samples (Humble), or with actual GNSS error and delay.
- The numbers are for this simulator (kinematic excavator) and provisional gains.
