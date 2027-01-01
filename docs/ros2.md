# ROS 2 adapter (SIM bridge)

English | [日本語](ros2.ja.md)

ROS 2 Jazzy (Docker), rclpy 7.1.13. Measurements were made on WSL2 (the environment in [manual.md](manual.md) §2.1); this page gives only the main results. Conditions, tables and commands are in [ros2_measurements.md](ros2_measurements.md) under the same section numbers.
The place of the bridge in the whole system is in [architecture.md](architecture.md) §11; the equations of the tracking control are in [algorithms.md](algorithms.md) §11.3.

> The bridge starts only in a ROS domain for SIM (§9).
> The command and message formats are **provisional**. They are not fixed until agreed with the real-machine integrator.
>
> By default, the Genesis backend of the bridge uses the rigid grain pool (soil with cohesion) and the hollow bucket. Values measured with the height field only (`--grains 0`) are marked as such in each section.

## Contents

<!-- toc:start -->
- [Quick start: move a machine with standard topics](#quick-start-move-a-machine-with-standard-topics)
- [1. Overview](#1-overview)
- [2. Running in Docker](#2-running-in-docker)
- [3. Topics and services](#3-topics-and-services)
- [4. Messages](#4-messages)
- [5. Time, epoch, expiry](#5-time-epoch-expiry)
- [6. Modes](#6-modes)
- [7. Rule-based control (M4)](#7-rule-based-control-m4)
- [8. Latency measurement (`scripts/bench_ros2_bridge.py`)](#8-latency-measurement-scriptsbench_ros2_bridgepy)
- [9. Separating SIM and real-machine domains](#9-separating-sim-and-real-machine-domains)
- [10. Tests](#10-tests)
- [11. Not verified / not implemented](#11-not-verified--not-implemented)
- [12. Putting the Genesis wheel loader on the bridge](#12-putting-the-genesis-wheel-loader-on-the-bridge)
- [13. C++ ROS frontend (experimental)](#13-c-ros-frontend-experimental)
- [14. Machine I/O profiles (docs/machine_io.md)](#14-machine-io-profiles-docsmachine_iomd)
- [15. Cameras and reset](#15-cameras-and-reset)
- [16. Joint-level commands and conversion from received signals](#16-joint-level-commands-and-conversion-from-received-signals)
- [17. LiDAR and the sensors of cad_backhoe, cad_dozer, cad_truck](#17-lidar-and-the-sensors-of-cad_backhoe-cad_dozer-cad_truck)
- [18. Depth images](#18-depth-images)
- [19. Standard-message teleop sample](#19-standard-message-teleop-sample)
- [20. Several machines on one bridge (scene bridge)](#20-several-machines-on-one-bridge-scene-bridge)
<!-- toc:end -->

---

## Quick start: move a machine with standard topics

```bash
scripts/ros2_docker.sh build-genesis            # once: the image coaria:ros2-genesis
scripts/ros2_simple_teleop.sh up cad_backhoe    # terminal 1: bridge + relay (also cad_wl, cad_backhoe20, cad_dozer, cad_truck)
scripts/ros2_simple_teleop.sh shell             # terminal 2: a ROS shell in the same network
ros2 topic pub -r 10 /backhoe/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.2}}"
ros2 topic pub -r 10 /backhoe/joint_cmd sensor_msgs/msg/JointState "{name: [swing_joint], velocity: [0.3]}"
ros2 topic echo /backhoe/joint_states
scripts/ros2_simple_teleop.sh down              # stop
```

- Only standard messages (`geometry_msgs/Twist`, `sensor_msgs/JointState`). A small sample relay turns them into the bridge's command (§19).
- When `ros2 topic pub` stops, the machine stops 0.5 s later (drives 0, joints hold).
- The commands for each machine (topic names, joint names) are in [examples/ros2_simple_teleop/commands.sh](../examples/ros2_simple_teleop/commands.sh).
- Machine packages ([extending/tutorial_own_machine.md](extending/tutorial_own_machine.md)) work too: `COARIA_MACHINE_DIR=<directory> scripts/ros2_simple_teleop.sh up <package>`.
- A machine package with a torque-mode joint (kind `custom`, [extending/tutorial_own_machine.md](extending/tutorial_own_machine.md) §12) needs the dynamic model (the default). The kinematic model refuses torque joints.
- The first start builds the scene and compiles kernels (minutes).
- To watch the machine in the Genesis viewer window while you drive it: `scripts/ros2_simple_teleop.sh up --viewer cad_backhoe` (add `--wsl-gpu` on WSL2 for GPU OpenGL). It needs a display on the host and may lower the RTF (§19.5).

## 1. Overview

- The bridge (`coaria.adapters.ros2.bridge`) is a ROS 2 node that receives machine-level commands (`MachineCommand`), advances the simulator, and returns the state (`MachineFeedback`).
- Inside it runs `MockMachineBackend` (no physics engine, the M2 drive model), the Genesis wheel loader (`--backend genesis`, §12), or a Genesis machine driven by joint-level commands (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck; §16.6). The list of machine types is `GENESIS_MODELS` and `SITE_JOINT_MODELS` in `backend.py` in the code.
  - Genesis runs in the image `coaria:ros2-genesis`, which contains both ROS 2 and Genesis.
  - A machine package (on `COARIA_MACHINE_PATH` or given with `--machine-file`) can also be passed to `--model` ([extending/tutorial_own_machine.md](extending/tutorial_own_machine.md)).
- This bridge hosts one machine. For several machines on one terrain, use the scene bridge (§20).
- The rule-based control on the ROS 2 side (M4) is in §7. The setpoint tracking control is in `coaria.control` (no ROS), and the ROS nodes use it.
- The core (`coaria.core` and others) does not depend on ROS. The ROS part is only `src/coaria/adapters/ros2/`. The list of modules is in [src/coaria/adapters/README.md](../src/coaria/adapters/README.md).
- The ROS 2 parts run inside Docker. In a Python environment without ROS 2, tests that use ROS are skipped.
- A separate bridge that runs with an external ROS 2 topic set (the external topic bridge, an optional extension) and its samples are in [ext_topics_bridge.md](ext_topics_bridge.md).

## 2. Running in Docker

```bash
scripts/ros2_docker.sh build    # build the image coaria:ros2-jazzy (builds coaria_msgs and the C++ frontend coaria_bridge_cpp)
scripts/ros2_docker.sh test     # run the ROS 2 tests inside the container
scripts/ros2_docker.sh bench --seconds 30   # latency measurement (§8)
scripts/ros2_docker.sh shell    # shell with ROS sourced
```

- Base: `ros:jazzy-ros-base` (Ubuntu 24.04, Python 3.12). The version is pinned by digest in the Dockerfile.
- Added: `python3-pytest`, `ros-jazzy-rmw-cyclonedds-cpp` (2.2.4). The NumPy used by the core is in the base (1.26.4).
- The build context is `ros2/` (`coaria_msgs` and `coaria_bridge_cpp`). The repository is mounted at `/workspace` at run time.
- Inside the container, `assets/` is hidden by an empty tmpfs. Machine descriptions are in neither the image nor the container.
- There is no network (`network_mode: none`). DDS communicates only over the loopback inside the container.

Example of starting the bridge by hand (inside the shell):

```bash
python3 -m coaria.adapters.ros2.bridge --mode ros2_realtime
python3 -m coaria.adapters.ros2.bridge --mode ros2_lockstep
RMW_IMPLEMENTATION=rmw_cyclonedds_cpp python3 -m coaria.adapters.ros2.bridge
```

| Option | Default | Meaning |
|---|---|---|
| `--machine` | `wheel_loader` | Topic namespace |
| `--mode` | `ros2_realtime` | `ros2_realtime` / `ros2_lockstep` |
| `--backend` | `mock` | `mock` / `genesis` (§12) |
| `--tick-ns` | 10000000 | Physics tick (100 Hz) |
| `--rtf` | 1.0 | realtime pace (simulation time / wall clock) |
| `--no-clock`, `--no-joint-states` | | Do not publish `/clock`, `joint_states` |
| `--status-period` | 1.0 | Period of `bridge_status` (seconds, on the monotonic steady clock; it does not stop when the system clock jumps) |
| `--tick-profile` | | Measurement only (opt-in): adds the time per tick of the backend timer to `bridge_status` and prints a `tick_profile` line on stop. In realtime, also the delay from each tick's deadline and its breakdown (§16.7.2). Rejected with `--frontend cpp` |
| `--no-lockstep-prepare` | | lockstep: do not run the terrain work of the next tick ahead after the response (by default it runs; only effective for Genesis; §12.10) |
| `--config` | | Configuration file of the simulator (§12.1) |
| `--model`, `--motion`, `--resistance`, `--relaxation`, `--pile-soil`, `--swell`, `--firm-cohesion`, `--firm-angle`, `--ground-grip`, `--actuators`, `--material`, `--scenario`, `--truck`, `--device`, `--seed`, `--grains`, `--field`, `--no-scenery`, `--plant`, `--cell` | | Genesis only (§12, §15.1). The Mock computes no digging force, but refuses `wedge` for the same machines and motion models as the Genesis backend. |

## 3. Topics and services

The namespace is `/<machine>` (default `/wheel_loader`).

| Name | Type | Direction | QoS |
|---|---|---|---|
| `/<machine>/command` | `coaria_msgs/msg/MachineCommand` | Subscribe | realtime: reliable, keep last 10. lockstep: reliable, keep all |
| `/<machine>/feedback` | `coaria_msgs/msg/MachineFeedback` | Publish | reliable, keep last 1, transient local (late subscribers also receive the latest) |
| `/<machine>/joint_states` | `sensor_msgs/msg/JointState` | Publish | Default (depth 10). For the wheel loader, the angles of `articulation`, `boom`, `bucket`. For cad_backhoe, cad_backhoe20, cad_dozer and cad_truck, the work joints (§17.4) |
| `/clock` | `rosgraph_msgs/msg/Clock` | Publish | best effort, keep last 1. Simulation time |
| `/<machine>/step` | `coaria_msgs/srv/Step` | Service | lockstep only |
| `/<machine>/bridge_status` | `diagnostic_msgs/msg/DiagnosticStatus` | Publish | reliable, keep last 1, transient local. Bridge state (§12) |
| `/<machine>/reset` | `coaria_msgs/srv/Reset` | Service | Both modes. The type is `Reset.srv` in `ros2/coaria_msgs` (§15.4) |
| `/<machine>/sensors/camera/<cam>/{image_raw,camera_info,frame_info}` | `sensor_msgs/Image`, `sensor_msgs/CameraInfo`, `coaria_io_msgs/SensorFrameInfo` | Publish | Only with `--cameras`. realtime: best effort, keep last 1. lockstep: reliable, keep last 40 (§15) |

- Ground truth (loaded amount, body position, and so on) is not published on any topic.

The figure shows the topics and services of the bridge.

![Topics and services of the SIM bridge. command and step come in from the client; feedback, joint_states, /clock and bridge_status go out from the Backend](images/ros2/bridge_topics.png)

*Schematic. Commands come in on the left, and state goes out on the right. Gray text is the QoS (RT = realtime, LS = lockstep). step exists only in lockstep. Made with `scripts/docs_figures/ros2.py bridge_graph` (graphviz).*

Example of starting the Mock bridge (lockstep) inside the container and looking at it with ROS 2 commands.

![Output of ros2 topic list, ros2 service list, ros2 topic echo --once /wheel_loader/feedback](images/ros2/topic_list_echo.png)

*Right after start, the feedback has epoch 1, time 0, command_state 0 (NO_COMMAND), and the second element of applied_inputs (brake) is 1. `coaria:ros2-jazzy`, Mock, one run. Captured with `scripts/docs_figures/ros2.py capture` and turned into an image with `terminal`. Arrays are folded into one line, and the parameter services are removed with grep.*

## 4. Messages

The definitions are in `ros2/coaria_msgs/`. The content is the same as the types in `coaria.core.machine`. The conversion is in `coaria.adapters.ros2.mapping`.

**MachineCommand**

| Field | Meaning |
|---|---|
| `header` | `header.stamp` is a copy of `stamp_ns` (for ROS tools). The receiver does not use it |
| `stamp_ns`, `clock_domain`, `epoch` | `Stamp(ns, domain, epoch)`. Integer ns, carried without rounding |
| `sequence` | Must increase monotonically |
| `valid_until_ns` | Expiry (this time itself is not included) |
| `schema_id` | `wheel_loader/0.1` and so on |
| `names`, `values` | Input names and values. If `names` is empty, `values` holds all inputs in schema order. If `names` is given, any order is allowed, and inputs not written take their release value |

- Out-of-range, non-finite, unknown names, duplicate names, length mismatch, and unknown `clock_domain` are rejected (not rounded).
- Messages carry `schema_id` and arrays of names and values instead of fixed per-machine fields, so a new machine needs no new message. The schema validates the values. The drawback is that ROS tools show them less readably. A fixed-field form may be decided with the real-machine integrator.

**MachineFeedback**

| Field | Meaning |
|---|---|
| `stamp_ns`, `clock_domain`, `epoch` | Observation time (SIM time) |
| `schema_id`, `names`, `values` | Outputs (in schema order) |
| `command_state` | 0 = NO_COMMAND, 1 = ACTIVE, 2 = EXPIRED (fallback in use) |
| `last_sequence` | Sequence of the last accepted command (-1 if none) |
| `applied_inputs` | The inputs actually in effect (command or fallback) |
| `commands_received`, `commands_rejected` | Number received and number rejected by the bridge |
| `commands_overwritten` | In realtime, number replaced by a newer command before being used |
| `last_reject_reason` | Reason for the last rejection |

**Step.srv** (lockstep)

| Field | Meaning |
|---|---|
| `ticks` | Number of physics ticks to advance (1 or more) |
| `with_command`, `command` | Command applied before advancing (no ordering race with the topic) |
| `wait`, `wait_sequence`, `wait_timeout_s` | Wait until a command with sequence `wait_sequence` or higher arrives on the topic. A time of 0 or less means 1 second. On timeout, fail without advancing |
| Response `success`, `message`, `feedback` | State after advancing |

## 5. Time, epoch, expiry

- The command `stamp` uses `stamp_ns` and `epoch` of the received `feedback`. `valid_until_ns` is, for example, `stamp_ns + 100 ms`.
- The bridge checks each command with `validate_command` at the start of a physics tick. It rejects commands with a mismatched clock domain or epoch, expired commands, commands with a future time, and commands whose sequence did not increase.
- On expiry it uses `fallback` (brake 1, forward/reverse neutral), and `command_state` becomes EXPIRED (a simulation convention).
- `/clock` is simulation time. When a reset changes the epoch, it returns to 0. When using `use_sim_time` on the ROS side, note that time goes backward. The reset service is in §15.4.

Figure checking expiry and epoch behavior with Mock.

![Vehicle speed, command_state and the inputs in effect when 50 Hz commands stop at 2 seconds in Mock. 100 ms after the last command it becomes EXPIRED and the brake goes to 1](images/ros2/expiry_epoch_mock.png)

*At the tick 100 ms after the last command (1.98 s), the state becomes EXPIRED, and the machine stops with the fallback (brake 1, accelerator 0). After a reset, commands with the old epoch are rejected (text below the plot). Mock, no ROS, one run. Made with `scripts/docs_figures/ros2.py expiry`.*

## 6. Modes

**ros2_realtime** (default)

- The physics thread advances one tick at a time at the wall-clock rate. It does not wait for ROS.
- Commands: the executor thread converts them and puts them into a single newest-first slot (`LatestSlot`). Physics takes the command out at the start of a tick. Replaced commands are counted in `commands_overwritten`.
- State: physics puts the latest observation into another single slot and only wakes the executor with a guard condition. Publishing happens in the executor thread.
- If physics falls behind by more than 5 periods, it does not try to catch up; it restarts the period (to prevent bursts).

![How LatestSlot works. Commands arrive about every 10 ms, and the physics tick takes out only the newest one. When two arrive within the same tick, the older one is replaced](images/ros2/latest_slot.png)

*The upper row is command arrival, the lower row is the physics tick (10 ms). When two arrive within the same tick, the older one (red ×) is not used, and `commands_overwritten` increases. Ticks with no arrival (-) keep the previous command. The arrival times are made-up values; `LatestSlot` is the real class. Made with `scripts/docs_figures/ros2.py latest_slot`.*

**ros2_lockstep**

- Physics advances only through the `step` service.
- Topic commands go into a bounded FIFO (default 1024). When it is full, commands are **rejected and counted**. Old ones are not silently dropped.
- `step` applies all commands in the FIFO in arrival order, then applies the command in the request, and then advances.
- The arrival order between topic and service is not guaranteed, so wait with `wait` or use `with_command`.
- All callbacks of the bridge run in one thread (a single-threaded executor). The `wait` does not block the thread. The `step` callback is a coroutine and awaits a future. Either the command callback or the timeout timer (steady clock) completes the future. Commands are received while waiting.
- The feedback, `/clock` and `joint_states` topics are published **after** sending the `step` response. The order stays in tick order. They are published before the next `step` is taken out.
  - So if you read `/feedback` (depth 1) or `/clock` right after receiving the response, it can be the value of the previous tick. Use the feedback in the response for the latest state.

![Top: commands pile up in a CommandFifo of capacity 8; when it is full they are rejected, and step applies all of them. Bottom: the processing order of step](images/ros2/fifo_lockstep.png)

*Top: number of commands in the FIFO. Commands arriving when it is full are red × and counted as rejections (old ones are not dropped). The purple lines are `step`, and the number below is how many were applied at that time. The figure uses a capacity of 8 (the bridge default is 1024). The command and `step` times are made-up values; `CommandFifo` is the real class. Bottom: the order of `step` (schematic). Made with `scripts/docs_figures/ros2.py fifo_lockstep`.*

## 7. Rule-based control (M4)

The layering of the [machine-level commands](interface_contract.md#machine-level-commands) runs on top of ROS 2.

```
planner (rules) ─ /<machine>/target ─→ tracker (setpoint tracking) ─ /<machine>/command ─→ bridge
      ↑                                     ↑                                                │
      └──────────────── /<machine>/feedback (MachineFeedback only) ──────────────────────────┘
```

![In realtime, planner, tracker and bridge are connected by topics. In lockstep, the tracker runs the rules in the same process and advances the bridge with the step service](images/ros2/m4_planner_tracker.png)

*Schematic. Left is realtime (three processes; the green lines are feedback), right is lockstep (the tracker puts the command in the `step` request and receives feedback in the response). Made with `scripts/docs_figures/ros2.py m4_graph` (graphviz).*

- **Tracking control**: `coaria.control.TargetTracker` (no ROS; pure Python like the core).
  - The inputs are only the setpoint `Action` (target vehicle speed, target articulation angle, target angular velocities of boom / bucket) and `MachineFeedback`. Ground truth is not used.
  - The outputs are the `wheel_loader/0.1` inputs (accelerator, brake, forward/reverse, steering, boom / bucket levers).
  - Vehicle speed: a signed PI. Positive means accelerator, negative means brake. Forward/reverse follows the sign of the target. While moving in the opposite direction, it brakes in neutral and then switches. If the target is almost 0, it brakes in neutral and stops.
  - Articulation: steering is an angular velocity command, so the angular velocity is set from the angle error (proportional, with a limit) and converted to the lever.
  - Boom / bucket: the lever is set from the inverse of the nominal valve characteristic (dead band, gradual increase, angular velocity at full flow), with a limited integral correction using the angular velocity measured from the difference of the reported angles. With a target of 0, the lever is released.
  - Engine: hydraulic flow depends on engine speed, so the accelerator is raised to match the required flow (the larger of this and the travel demand).
  - The nominal parameters are `WheelLoaderDriveParams` (provisional values). This is the controller's model of the machine, not ground truth. The gains are also provisional (tuned with Mock; on the Genesis cad_wl checked by the ROS-free test below, the tracker overshoot measurement in [algorithms.md](algorithms.md) §11.3 and the external-topic E2E in [ext_topics_bridge.md](ext_topics_bridge.md) §11, one run each).
  - When the target has expired or there is no target: vehicle speed 0 with brake; articulation and work equipment hold in place (a simulation convention).
- **Setpoint topic** `/<machine>/target`: the type is `coaria_msgs/msg/MachineCommand`, and `schema_id` is `wheel_loader_target/0.1` (`coaria.control.TARGET_SCHEMA`).
  - It carries the same time, epoch, sequence and expiry as commands and is validated with the same rules. Values outside the range (provisional and wide) are rejected.
  - A generic message is used so that new commands are added through schemas (§4). Whether to use a dedicated message is decided by agreement with the real-machine integrator.
- **Nodes**:

| Node | Start | Role |
|---|---|---|
| tracker | `python3 -m coaria.adapters.ros2.tracker --source topic` | Receives `target` and `feedback`, publishes `command` every 20 ms (simulation time) |
| planner | `python3 -m coaria.adapters.ros2.planner --policy dig` | Builds an Observation from `feedback`, runs the rules (`dig` = `WheelLoaderDigPolicy`, `raise_lower` = approach → raise boom → lower → reverse, `truck_loading` = loading into a truck ("Truck loading" below)) and publishes `target` |
| tracker (lockstep) | `python3 -m coaria.adapters.ros2.tracker --source dig --drive lockstep` | Runs the rules in the same process and advances the bridge by putting the command in the `step` service |

- The planner extends the target expiry to `stamp + 200 ms` or more (`--target-valid-ns`). This is because the rules assume use in the same process and set the expiry to one period.
- The tracker in realtime judges the period by the feedback time. It does not use a wall-clock timer.
- lockstep is limited to rules in the same process. With topic targets, the result would depend on message arrival times.
- Example (inside the container shell, in three terminals or with `&`):

```bash
python3 -m coaria.adapters.ros2.bridge --mode ros2_realtime &
python3 -m coaria.adapters.ros2.tracker --source topic &
python3 -m coaria.adapters.ros2.planner --policy dig    # exits when phase becomes done
```

- What was checked (container, Mock backend):
  - lockstep: the dig cycle (`dig`) commands via ROS are **bit for bit identical** to the direct path without ROS. The phase times are also the same.
  - realtime (`--rtf 2`): with planner → tracker → bridge, the dig cycle passes through all phases (approach → crowd → curl → reverse → dump_raise → dump → done). Zero rejections.
  - When the target stops, the tracker stops and holds. Targets whose sequence does not increase are rejected.
- The tracking control is also tested connected directly to the Genesis cad_wl (`control_mode="machine"`) without ROS (only where Genesis is installed; end of `tests/test_target_tracking.py`; target 1.5 m/s within ±0.2 m/s, boom 0.2 rad/s within ±30% over 2 seconds).
- raise_lower on the bridge with Genesis, and the dig cycle on a pile (lockstep), are in §12.

### Truck loading (sample)

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_realtime \
    --scenario truck_loading --truck cad_truck --material crushed_stone   # without --model: cad_wl
python3 -m coaria.adapters.ros2.tracker --source topic --period-ns 50000000 &
python3 -m coaria.adapters.ros2.planner --policy truck_loading --period-ns 50000000 \
    --model cad_wl --truck cad_truck --passes 1          # exits when phase becomes done
# lockstep: tracker --source truck_loading --drive lockstep --period-ns 50000000 --model cad_wl ...
```

- The procedure is `TruckLoadingPolicy` (dig → reverse and turn → to the truck → dump → reverse → next pass or park). An untuned sample.
- The layout, such as the truck position, is a planner setting (a prior site plan, `coaria.policies.truck_loading_site`). It does not come from the simulator. The own position is from dead reckoning only. The truck is stationary.
- Use the same `--model` and `--truck` for the bridge and the nodes (not checked). The nodes' `--motion` is `dynamic` only (the bridge's wheel loader is always the dynamic variant).
- What was checked (`tests/test_ros2_truck_loading_genesis.py`, cad_wl and cad_truck, crushed_stone, one run): lockstep via ROS is bit for bit identical to the direct loop in machine mode of the same machine, for the 618 commands, the phases, and the final state. done at 30.85 s. **However, 1.08 m³ goes into the bed and 3.15 m³ spills to the side** (at dump, the heading is about 32° off the plan, and the cutting edge is short of the rear end of the bed). This part is `xfail(strict=True)`. The three realtime processes (4 runs) also reach done at 31.2 to 31.3 s, RTF about 1.0, zero rejections, 1.37 to 1.65 m³ in the bed and 2.66 to 2.91 m³ at the side. The direct path in action mode (`scripts/run_truck_loading.py`) can load the bed.

## 8. Latency measurement (`scripts/bench_ros2_bridge.py`)

- The time from publishing a command until receiving a feedback whose `last_sequence` includes that sequence is measured with the client's monotonic clock. p50 / p90 / p99 / max are written to a CSV (`docs/bench/ros2_bridge_latency.csv`).
- Combinations: RMW (Fast DDS = B08, CycloneDDS = B09). The bridge has a single-threaded executor (B05). The bridge and the client are separate processes.
- The latency includes the wait until the next physics tick (up to 10 ms at 100 Hz). It is not the DDS transfer time alone.
- The command rate and the physics rate are the same (100 Hz), so the latency changes with their phase. When comparing, also measure with `--tick-ns 1000000`.

Results (Mock, 3 runs each; not the values with Genesis):

- 1 ms tick: p50 0.5 to 1.2 ms, p99 0.7 to 1.3 ms. This is a guide for the round trip of the bridge (rclpy) and DDS.
- 10 ms tick: p50 2.4 to 3.9 ms, p99 3.1 to 4.6 ms. Most of it is the wait until the next tick.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §8.
## 9. Separating SIM and real-machine domains

The bridge does not start (exit code 2) unless all of the following hold.

1. `ROS_DOMAIN_ID` is set explicitly (unset is rejected; it does not fall back to the ROS default of 0).
2. The value is in `COARIA_SIM_DOMAIN_IDS` (default `42`; ranges like `40-49` are also allowed).
3. The value is not in `COARIA_DENIED_DOMAIN_IDS` (default `0`). Deny takes priority over allow.
4. `ROS_AUTOMATIC_DISCOVERY_RANGE` is `LOCALHOST` (if unset, it is set to `LOCALHOST`).
5. `ROS_STATIC_PEERS` is empty.

![Inside a Docker container (network_mode none), the bridge and the client communicate only over the loopback. There is no path to the host ROS or to a real machine](images/ros2/domain_isolation.png)

*Schematic. DDS works only inside the container, and the domain and other settings are checked at start. Made with `scripts/docs_figures/ros2.py domain` (graphviz).*

- The container uses `network_mode: none`. There is only the loopback, so DDS does not leave the container.
- If another ROS (Humble and so on) is sourced in the host shell, `ROS_DOMAIN_ID` and `PYTHONPATH` are set. pytest in the host venv can then fail with the Humble `launch_testing` plugin. In that case run `env -u PYTHONPATH python -m pytest`.

## 10. Tests

| File | Where | Content |
|---|---|---|
| `tests/test_ros2_config.py` | Host and container | Domain check, settings, newest-first slot, FIFO, backend selection |
| `tests/test_ros2_bridge.py` | Container (skipped on the host) | Message conversion, round trip via ROS, expiry and fallback, rejection, no dropped commands in lockstep, rejection when the FIFO is full, rejection of non-SIM domains |
| `tests/test_ros2_tracking.py` | Container (skipped on the host) | M4: lockstep dig cycle gives the same commands as the direct path, the dig cycle finishes with planner → tracker in realtime, hold when the target stops, rejection of target sequences, rejection of non-SIM domains |
| `tests/test_ros2_genesis.py` | `coaria:ros2-genesis` (skipped elsewhere) | Bridge with the Genesis cad_wl (§12) |
| `tests/test_ros2_cpp_frontend.py` | Container (skipped on the host) | Experimental C++ frontend and shared memory (§13) |
| `tests/test_ros2_scene_config.py` | Host and container | Command line and settings of the scene bridge (§20) |
| `tests/test_ros2_scene_bridge.py` | Container (skipped on the host) | Scene bridge (§20): topics per machine, the same result as the scene stepped directly, waiting for several machines, refusals, reset, failures |
| `tests/test_ros2_scene_sensors.py` | Container with `coaria_io_msgs` (skipped elsewhere) | Sensors of the scene bridge (§20.3): images, clouds and suite values compared with the scene stepped directly, realtime, reset |
| `tests/test_ros2_scene_options.py` | Container with `coaria_io_msgs` (skipped elsewhere) | Options of the scene bridge (§20.3, §20.4): depth and compressed images, status of the suites, renamed topics, converters |
| `tests/test_ros2_convert.py` | Host and container | Command conversion without ROS (range of `sequence`), NUL marker of the shared memory slot (§13) |
| `tests/test_target_tracking.py` | Host and container | Tracking control (Mock): vehicle speed, forward/reverse switching and stopping, articulation angle, boom / bucket angular velocity, hold on expiry, dig and raise_lower cycles, no new dependencies added to the core. The Genesis cad_wl test runs only when Genesis is present (skipped in the container) |

- When no test file is passed (no arguments, or only options such as `-rs`), `scripts/ros2_docker.sh test` adds `test_ros2_config.py` and `test_ros2_bridge.py`. For the M4 tests, specify the files.

```bash
scripts/ros2_docker.sh test tests/test_ros2_config.py tests/test_ros2_bridge.py \
    tests/test_ros2_tracking.py tests/test_target_tracking.py
```

## 11. Not verified / not implemented

- Communication performance (B05 to B12 of [DEVELOPMENT_ROADMAP.md](../DEVELOPMENT_ROADMAP.md)): B05, B08 and B09 were measured with Mock (§8). B07 (C++ / SHM) is the experimental `--frontend cpp` (§13). B10 (Zenoh), B11 (RViz) and B12 (MCAP) are not measured. Latency, RTF and bridge overhead with Genesis are in §16.7 (cad_backhoe, cad_dozer, cad_truck) and [rtf_matrix.md](rtf_matrix.md) §9. The wheel loader (cad_wl) values are in §12.5, §12.6, §12.10.1 and §15.7.
- What is not verified for the bridge with Genesis (GPU, rock materials, and so on) is in §12.
- Checking the M4 tracking control on slopes and with a loaded bucket. On the Genesis pile, it was checked that the dig cycle finishes and that the truck loading procedure proceeds to done (it misses the bed; §7).
- A dedicated message for setpoints (currently `wheel_loader_target/0.1` is carried in the generic `MachineCommand`).
- By default, LiDAR sees only the terrain (height field) (with `--lidar-objects`, grains, the truck and the own machine also appear; §17). RGB cameras are in §15, depth in §18; IMU, GNSS, joint encoders and wheel speed can be published when a machine I/O profile is used (§14).
- An identifier for process restarts (future IPC in `interface_contract.md`). The reset service is in §15.
- Communication outside the container (host ROS, another machine). It is closed on purpose.
- Checking on native Linux. It has run only on Docker Desktop on WSL2.
- The message format (arrays of names and values, or fixed fields) has not been agreed with the real-machine integrator.

## 12. Putting the Genesis wheel loader on the bridge

### 12.1 How to run

```bash
scripts/ros2_docker.sh build-genesis   # build the image coaria:ros2-genesis (several minutes)
scripts/ros2_docker.sh test-genesis    # without test files: test_ros2_config.py and test_ros2_genesis.py
scripts/ros2_docker.sh bench-genesis --seconds 30 --rate 100 --out docs/bench/<file>.csv
scripts/ros2_docker.sh rtf-genesis --reps 3 --out docs/bench/<file>.csv   # RTF (§12.6)
scripts/ros2_docker.sh shell-genesis   # shell with ROS sourced (the Genesis venv first in PATH)
```

Example of starting the bridge by hand inside the shell:

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep --scenario pile
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --scenario flat
```

- On start, it first builds the Genesis scene (build and kernel compilation). Until it is ready, nothing appears on ROS. When ready, it prints `ready after ... s` and publishes the first feedback and `bridge_status` (ready).
  - The first start takes longer because of compilation. The cache is kept in the named volume `coaria-ros2-genesis-cache`.
- Clients should wait until feedback or `bridge_status` arrives before sending commands.

| Option | Default | Meaning |
|---|---|---|
| `--backend genesis` | | Genesis wheel loader (`control_mode="machine"`; cameras (§15) and the viewer (§19.5) are opt-in) |
| `--model` | `cad_wl` | `cad_wl`, or a machine package (`COARIA_MACHINE_PATH` or `--machine-file`, [extending/tutorial_own_machine.md](extending/tutorial_own_machine.md)). Local models (not distributed) only with opt-in (`COARIA_ALLOW_PRIVATE_MODELS=1` and a local description; in Docker, `scripts/ros2_machine_io.sh --private-models`, `scripts/ros2_docker.sh --private-models <*-genesis>`, `scripts/ros2_ext_topics.sh --private-models`). Rejected if absent ([machine_io.md](machine_io.md) §11) |
| `--material` | `soil` | `soil`, `crushed_stone`, `coarse_rock` (rock is not verified on the bridge) |
| `--scenario` | `pile` | `pile` (pile in front), `flat` (pile placed outside the terrain), `truck_loading` (truck loading, §7) |
| `--truck` | `cad_truck` | `--scenario truck_loading` only: a static truck or a dump-truck machine package |
| `--device` | `cpu` | `cpu`. `gpu` can also be chosen, but this image has no CUDA torch (not verified) |
| `--seed` | 0 | Genesis random seed |
| `--motion` | `dynamic` | Motion model: `kinematic` or `dynamic` (§16.6). The wheel loader takes `dynamic` only: `--motion kinematic` is rejected (the kinematic wheel loader takes the 4-value `Action` only) |
| `--resistance` | `auto` | Digging resistance model: `auto`, `simple`, or `wedge`. `auto` is `wedge` where its force acts on the machine, else `simple`. In the kinematic motion model the force of `wedge` is only logged. In the dynamic motion model `wedge` is available for `cad_wl`, `cad_backhoe`, `cad_backhoe20` and `cad_dozer`, and acts on the machine. The wheel loader is always dynamic here, so the force acts on it. The parts of the force are not published. The same option exists in `shm_host` (`--frontend cpp`) |
| `--relaxation` | `isotropic` | How slopes steeper than the angle of repose collapse: `isotropic` or `axis` ([algorithms.md](algorithms.md) §1.8). The same option exists in `shm_host` |
| `--pile-soil`, `--swell`, `--firm-cohesion`, `--firm-angle` | `loose`, values of the material | `--pile-soil firm`: the piles are firm soil, which has not been dug yet ([manual.md](manual.md) §6.6; material `soil`). The other three set its values. The same options exist in `shm_host` |
| `--ground-grip` | `fixed` | `soil`: friction of wheels and tracks from the soil under them ([manual.md](manual.md) §6.8; dynamic motion model, material `soil` or `crushed_stone`). The same option exists in `shm_host` |
| `--dig-area`, `--ground-soil` | None, `firm` | Part of the flat ground that an excavator can dig, and its soil (§16.6) |
| `--pit-entry`, `--dig-ramp`, `--track-support` | Off, none, `surface` | An excavator or a bulldozer goes down into the `--dig-area` (§16.6) |
| `--actuators` | None | Response of the machine to its joint commands: `none`, `DEADTIME,TAU` (s) or a `.toml` file ([manual.md](manual.md) §4.6). For `cad_wl` it needs `--joint-converter`: the lever commands have a drive model with its own response, so a start with both is refused. The same option exists in `shm_host` |
| `--field`, `--no-scenery` | `pit`, scenery drawn | Background field (`pit`, `river`); do not draw the scenery |
| `--plant` | `field` | Wheel loaders only: `field` (the plant of the field) or `cad` (the conveyor of `assets/models`) |
| `--cell` | 0.1 | Terrain grid (m) |
| `--tick-ns` | 10000000 | Only 10 ms for Genesis. Other values are rejected (because they are not checked) |

- When rejected, it stops with exit code 2 (same as a domain rejection).
- `cad_wl`, cad_backhoe, cad_backhoe20, cad_dozer and cad_truck (§16.6) need `assets/models`. The `ros2-genesis` container mounts only the public `assets/models`, read-only.

#### Starting from a configuration file (`--config`)

The bridge takes the files of `scripts/simulate.py` (`configs/sim/`, keys in [manual.md](manual.md) §4):

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --config configs/sim/wheel_loader.toml
# every machine except a wheel loader needs a joint converter (§16)
python3 -m coaria.adapters.ros2.bridge --backend genesis --config configs/sim/backhoe.toml \
    --joint-converter sample_skid_drive
```

- The shipped files set `cameras`. The bridge needs `coaria:ros2-mio` for cameras (§15.1). In `coaria:ros2-genesis`, add `--cameras=` to start without cameras.
- The order is: default of the bridge < file < typed argument. Without `--backend genesis` the Mock runs. It uses only the namespace and the cameras of the file.
- A file sets the options of the bridge as follows. All other keys have the option of the same meaning (`field` → `--field`, `cell` → `--cell`, ...):

| File | Bridge |
|---|---|
| `model` | `--model` |
| `name` | `--machine` (topic namespace). It must not start with a digit |
| `layout = "truck_loading"` | `--scenario truck_loading`. The wheel loader receives the commands; the dump truck is `--truck` |
| `resolution`, `quality` | `--camera-res`, `--render-quality` |
| `policy`, `seconds`, `demo`, `args` | Not used. One line lists them |
| `dig_area`, `ground_soil` | `--dig-area`, `--ground-soil`. Only for excavators, and for bulldozers with `pit_entry`; any other model is refused |
| `pit_entry`, `track_support`, `dig_ramp` | `--pit-entry`, `--track-support`, `--dig-ramp`. `pit_entry` needs `dig_area`, the other two need `pit_entry` |
| `layout = "fleet"`, `particles` | Refused (exit code 2) |

- A typed `--model` changes the model, not the namespace.
- `material` of the file, or a typed `--material` together with a file, also applies to the machines other than a wheel loader. Without a file their material is `crushed_stone`, except with firm soil (`--pile-soil firm`, or `--dig-area` with firm ground) or `--ground-grip soil`, where `--material` (default `soil`) applies.
- The bridge prints the settings of the scene. It also prints one line for each omitted key that has another default in the run scripts:
  - `grains` for the machines other than a wheel loader: 0 in the bridge, 60 in `run_site.py`.
  - `plant` for a wheel loader: `field` in the bridge, `cad` in the scripts.
  - `material` in `truck_loading`: `soil` in the bridge, `crushed_stone` in `run_truck_loading.py`.
- `--frontend cpp` does not take `--config`.
- With `scripts/ros2_simple_teleop.sh up <model> --config <file>` (§19), the model and the namespace of the script win over the file. This script uses `coaria:ros2-genesis`, so a file with `cameras` needs `--cameras=` here.

### 12.2 Image `coaria:ros2-genesis`

- `docker/Dockerfile.ros2-genesis`. The base is the same `ros:jazzy-ros-base` as §2 (same pin).
- Added with apt: `python3-venv`, `python3-dev`, `python3-pytest` (7.4.4), `ros-jazzy-rmw-cyclonedds-cpp` (2.2.4; CycloneDDS itself is `ros-jazzy-cyclonedds` 0.10.5), and the Mesa OpenGL libraries (the same as `docker/Dockerfile`).
  - The packages named are pinned to versions (the versions when the image was made). If an old version disappears from the repository, the build fails instead of silently changing.
  - Their dependencies are not pinned (no snapshot repository is used). The list of installed packages is in `/opt/dpkg-list.txt` in the image.
- `/opt/venv` (`--system-site-packages`): torch `2.11.0+cpu`, NumPy 2.5.5, genesis-world 1.5.0 and the rest of `[sim]` in `pyproject.toml`. Transitive dependencies are also pinned with `docker/ros2-genesis-constraints.txt` (pip hash checking is not used).
  - gs-madrona (a Genesis dependency) requires `nvidia-cuda-nvrtc-cu12` and `nvidia-nvjitlink-cu12` (12.8.93) from pip. NVIDIA libraries are not put in the image, so they are deleted right after installation. The build fails if `libnv*` or `libcuda*` remain.
  - It was checked that `gs.init(backend=gs.cpu)` and the tests below pass even after the deletion. The GPU is not passed to the container.
- At the end of the build, `find` checks that the paths of local-only descriptions (`assets/local*`, `*.xacro` files under `assets/`, `local_models.toml`) are not in the image.
- `coaria_msgs` and the ROS messages, built like apt against the headers of the system NumPy 1.26, are used from the NumPy 2.5.5 venv. This works because the generated C code does not use the NumPy C-API table. At the end of the image build, the import and the creation of messages are checked.
- The build context is limited by `docker/Dockerfile.ros2-genesis.dockerignore` to `pyproject.toml`, the constraints file, `ros2/coaria_msgs` and `ros2/coaria_bridge_cpp`.
- compose (`docker/compose.ros2-genesis.yaml`): `network_mode: none`, `ROS_DOMAIN_ID=42`, no GPU.
  - `assets/` is hidden by an empty tmpfs, and only the public `assets/models` is mounted read-only (same as `ros2-mio`).
  - `outputs/` is also hidden by an empty tmpfs. This is because the host `outputs/` may contain URDFs and reports made from local models. Files Genesis writes, such as the URDFs in `outputs/urdf/`, stay only inside the container and disappear at the end. Bench CSVs are written to `docs/bench/`.
  - `docker/compose.ros2.yaml` (Mock) is the same.
  - `test_container_hides_private_files` in `tests/test_ros2_config.py` checks inside the container that nothing other than `models` is visible in `assets/` and that there are no files with the names of local models in `assets/` or `outputs/` (skipped on the host and in `--private-models` containers; for the latter, `test_container_private_models_mount_is_read_only` checks that the mount is read-only).
- Versions in the image: Python 3.12.3, rclpy 7.1.13, NumPy 2.5.5 (venv) / 1.26.4 (apt), torch 2.11.0+cpu, genesis 1.5.0. The version lists inside are `/opt/venv/pip-freeze.txt` (matches the constraints file minus the two NVIDIA packages) and `/opt/dpkg-list.txt`.

### 12.3 Bridge state and failures

- `/<machine>/bridge_status` (`diagnostic_msgs/DiagnosticStatus`) is published at start, every `--status-period` (default 1 second), and at stop. The periodic timer runs on the monotonic clock (steady). The bridge node does not use `use_sim_time`, so the node's default clock is the system clock; when it steps backward (seen on WSL2), timers on that clock are delayed by that amount. The timeout timer of the `lockstep` wait is also steady, and the state and wait timers of the C++ frontend are `create_wall_timer` (steady). Message stamps are simulation time (steady is used only for the period and timeout timers).
  - level: OK (ready / running), WARN (a realtime delay = overrun occurred in that window), ERROR (failure), STALE (stopped).
  - values: `backend`, `mode`, `model`, `ticks`, `overruns`, `resyncs`, `window_rtf` (simulation time / wall clock in that window), `window_step_ms_mean` / `_max`, `step_ms_mean` / `_max` (wall-clock time of one tick of `backend.step`), `connect_s`, `commands_received`, `commands_rejected`.
- A `ValueError` / `RuntimeError` when applying a command is counted as a rejection (`commands_rejected`, `last_reject_reason`).
- Any other exception (physics thread, `step` service, command / feedback / state callbacks), and non-finite feedback values (physics divergence), are bridge failures.
  - The traceback is logged, `bridge_status` is set to ERROR immediately, and physics is stopped. Later commands and `step` calls are rejected. A `step` call in progress gets `success=False`.
  - Callback exceptions are not thrown to the executor (rclpy stops spinning on a thrown exception). The executor keeps running and can publish ERROR. Even if the executor has stopped, ERROR is published directly.
  - `python3 -m coaria.adapters.ros2.bridge` exits with exit code 1.
- On stop, the executor is stopped first and then the final state (stopped, STALE) is published. A timer does not overwrite it with running afterwards.
- If start fails partway (after the backend has connected), ROS resources are cleaned up and the backend is disconnected before the exception is raised.
- Even when a backend is passed directly to `SimBridge(backend=...)`, a Genesis backend (one with `cfg.model`) is allowed only with a public model and a 10 ms tick (`check_hosted_backend`).
- A backend that does not return `observe().machine` (such as Genesis in action mode) is rejected before ROS starts.
- Ground truth (loaded amount, body position, terrain) is not published. There are no debug topics either.

### 12.4 Tests (`tests/test_ros2_genesis.py`)

- The Genesis scene is built only once per module (cad_wl, flat ground). The bridge reconnects for each test (the epoch changes and the terrain is rebuilt). The tests switch between flat ground and a pile by changing `cfg.pile_center` before connecting.
- Content:
  - lockstep: round trip and `bridge_status` (ready); the boom rises with the boom lever and holds when released; accelerates past 3 m/s and stops with the brake; EXPIRED and fallback on expiry; rejections (sequence, epoch) are counted; if the command in the request is rejected, it does not advance.
  - lockstep raise_lower (the tracker calls `step`): passes through all phases and the boom rises. Zero rejections.
  - lockstep dig (pile): the commands via ROS are **bit for bit identical** to running the same backend directly. The phase times are also the same (approach → crowd → curl → reverse → dump_raise → dump → done).
  - realtime: 50 Hz commands for 4 seconds. Feedback arrives, the machine moves forward, and the boom rises. The physics thread is alive. `bridge_status` is OK or WARN. The RTF over the interval in which commands were sent (difference of feedback stamps / wall clock) is greater than 0.9.
  - `--model` with a local model without the opt-in, and `--tick-ns 5000000`, give exit code 2.
- Failure handling was put into `tests/test_ros2_bridge.py` with Mock.
  - An exception in the physics thread leads to ERROR and does not stop silently. The lockstep `step` returns failure. Rejection of backends without feedback.
  - Also: even if an unexpected exception (`TypeError`) occurs when applying a command, `step` answers, ERROR is published before `stop()`, and the executor keeps running (both for the command in the request and the topic command). NaN feedback is a failure. `main` ends with exit code 1 on failure. The backend is disconnected on a failure during start. The last state is stopped (STALE).

### 12.5 Latency measurement (Genesis, 3 runs per condition)

- cad_wl, realtime, 100 Hz commands: p50 3.7 to 11.6 ms, p99 5.0 to 13.1 ms (including the wait of up to 10 ms until the next tick). 0 overruns.
- The provisional target "P99 within 5 ms until the command arrives" is not met.
- The latency of cad_backhoe, cad_dozer and cad_truck is in §16.7.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §12.5.
### 12.6 RTF and bridge overhead (Genesis)

- cad_wl without sensors in realtime kept RTF 1.000 in all 12 runs (0 to 4 overruns).
- The lockstep overhead of the default bridge with the rigid grain pool is 19.7% (100 Hz commands) and 10.9% (50 Hz) (without sensors, §15.7). The target of 10% or less is not met.
- The measuring tool is `scripts/bench_ros2_genesis_rtf.py` (`scripts/ros2_docker.sh rtf-genesis [args]`).
- The current values and the recommended settings are summarized in [rtf_matrix.md](rtf_matrix.md) §9.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §12.6.

### 12.7 Not verified

- Putting the GPU (`--device gpu`) and rock materials (`coarse_rock`) on the bridge.
- Long realtime runs (longer than 30 seconds), native Linux.
- The time breakdown inside the bridge with sensors (the breakdown was measured without sensors).
- With the rigid grain pool, `disconnect` then `connect` again on the same backend does not give the same result as the first connect (in the pile dig, `curl` starts 0.02 s later; with `grain_pool=0` the results match). The cause has not been investigated.
- Sending messages with fixed-length arrays (`sensor_msgs/Imu` and others) from the NumPy 2 venv.
- Pinning apt dependencies (snapshot repository), pip hash checking.

### 12.8 lockstep executor

- There is one kind of executor, single-threaded (in realtime too). `wait` waits with `await`, and the feedback, `/clock` and `joint_states` topics are published after the response (§6).
- Why there is no multi-threaded executor: in rclpy 7.1.13, a coroutine resume scheduled from another thread while the coroutine is still running can be dropped, so `step` could hang. Publishing could also overlap the next `step`, so "topics before the next step" would not hold.

### 12.9 How the lockstep client waits

- The tracker's lockstep client waits for the `step` response with `spin_until_future_complete` (it has no executor thread). The default of `--client-wait` in the bench (`scripts/bench_ros2_genesis_rtf.py`) is also `spin` (`event` can also be chosen; the `client` column in the CSV).
- Not verified: lockstep RTF through the tracker (the tracker's own computation is added; RTF is measured with the bench client).

### 12.10 lockstep prefetch: running the next tick's terrain work during the round trip

- How it works:
  - `GenesisWheelLoaderBackend.prepare_next_tick()`: finishes the next tick's terrain processing (bucket position, digging and filling, external force on the bucket) ahead of time. The next `step` applies the command and then skips that tick's terrain processing. The wheel support boxes and rocks move inside `step` after the command.
  - The lockstep bridge and the physics host of the C++ frontend call this after answering `step`. While the response is being sent and the client builds and sends the next request, the physics side advances the terrain work.
  - Enabled by default. Disable with `--no-lockstep-prepare` (`BridgeConfig.lockstep_prepare=False`). Not used in realtime.
  - Both hosts, only when started from the command line (`freeze_gc=True`), run GC once after the backend connects and then call `gc.freeze()` (without freezing, there is one generation-2 GC of about 100 ms in 3000 `step` calls; direct does not have it). It affects the whole process, so library use does not freeze, and a bridge that froze calls `gc.unfreeze()` in `stop()` (left as is if something else froze first).
- Are the results the same:
  - The command and the terrain processing touch different state (command: drive model, actuator targets and forces, read from the joint state; terrain: terrain, external force on the bucket, read from the bucket link position).
  - In a cycle digging a pile (tracker and dig policy, every 20 ms), the commands, feedback and terrain ground truth were bit for bit identical (`tests/test_genesis_machine.py::test_prepare_next_tick_gives_the_same_dig`). Via ROS (rclpy, C++ frontend), the commands are also bit for bit identical to the direct path (`tests/test_ros2_genesis.py`, `tests/test_ros2_cpp_frontend.py`; both check `prepares > 0`).
  - When the wheel support boxes were moved before the command, values changed from the 210th command (4.2 s) of the same dig. Therefore the support boxes are not run ahead. The cause was not investigated (thought to be processing inside Genesis's `set_base_links_pos`).
  - With a particle patch (granular), this is not checked, so nothing is done (returns `False`).
  - After `prepare_next_tick` and before the next `step`, `ground_truth()` and the terrain already include the next tick's terrain processing. `observe()` (joint state) does not change. `reset()` discards it.
- CPU: `--spin-us 5000` keeps the frontend spinning throughout the steps (by design), so `--spin-us 0` is recommended. Its gain over `--spin-us 0` was 2.0 points at 100 Hz and 0.4 points at 50 Hz with cad_wl ([ros2_measurements.md](ros2_measurements.md) §12.10.1); the CPU use was not measured with cad_wl.
- Why it does not help with rclpy:
  - With the C++ frontend, the ROS work is in another process. While the physics host runs the terrain work, the round trip between the frontend and the client finishes and the next request has already arrived. The host does not wait.
  - With the rclpy bridge, the ROS work (taking out the request, sending the response, publishing topics, the executor's Python) is in the same thread. Overlapping the terrain work with the round trip just makes the bridge thread busy instead.
- prepare is not used in `realtime` (checked by tests). The effect of `--spin-us` on realtime was not measured (it is a setting not used in realtime).

#### 12.10.1 Measurement (cad_wl, height field only)

- lockstep overhead (100 Hz / 50 Hz commands): default rclpy 22.0% / 12.2%, C++ frontend (`--spin-us 0`) **8.6% / 4.5%**. One 100 Hz run was 10.0%, so the margin is small.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §12.10.1.

## 13. C++ ROS frontend (experimental)

- The ROS side is a separate C++ (rclcpp) process, connected to the Python physics process by POSIX shared memory. The physics process does not import rclpy.
- **The default is not changed**. Select it with `--frontend cpp`. The processes, the shared memory and its lifetime are in §13.8.

### 13.1 How to run

```bash
scripts/ros2_docker.sh build-genesis      # coaria_bridge_cpp is also built inside the image
scripts/ros2_docker.sh shell-genesis
python3 -m coaria.adapters.ros2.bridge --frontend cpp --mode ros2_lockstep \
    --backend genesis --model cad_wl --spin-us 5000
```

- Topics, services, messages and QoS are the same as the rclpy bridge. The tracker and the bench can be used as they are.
- `--spin-us N` (lockstep only): both processes keep watching the shared memory for up to N µs before sleeping. This is faster, but by design it keeps 1 to 2 cores spinning during lockstep (usage not measured). The default is 0 (sleep immediately).
- The frontend runs only when the host wakes it. It does not run on its own.
- Location: `ros2/coaria_bridge_cpp` (ament_cmake; `coaria_bridge_cpp` and the measurement tool `coaria_lockstep_client`), `src/coaria/adapters/ros2/{shm,shm_host,convert}.py`.
- Time log for investigation: with the environment variable `COARIA_CPP_TRACE=<file>`, the frontend writes per-step times (CLOCK_MONOTONIC).

### 13.2 Tests (`tests/test_ros2_cpp_frontend.py`)

- The shared memory layout (sizes and offsets in C++ and Python), round trip of the command slot.
- Rejection of non-SIM domains (both host and frontend; the frontend exits with code 2). Reporting when only the frontend refuses.
- Nothing is left in `/dev/shm` after stopping. The name is removed right after connecting. When the host goes away, the frontend also stops.
- realtime: round trip, the substitute input on expiry, number and reason of rejections, rejection of commands that do not fit in the slot, number of newest-first replacements (received = taken + replaced).
- lockstep (both sleep-immediately and `--spin-us`): no dropped commands, waiting for later commands, timeout, wait load (200 times), rejection when the queue is full, rejection count, expiry, physics failure (ERROR state, later `step` calls refused).
- CLI: `--frontend cpp` execs from the rclpy module and stops with exit code 0 on SIGTERM.
- Failure modes: rejection of NUL in strings and of sequences of 2^63 or more (feedback stays readable); in lockstep, a sequence of 2^63 or more fails only that `step`; physics advances even if the latest-command slot is left half-written; the frontend can stop even if the feedback is left half-written (realtime / lockstep); SIGKILL of the host also stops the frontend; SIGKILL of the frontend makes the host fail (realtime / lockstep); the C++ measurement client also rejects non-SIM domains.
- Tests without ROS (`tests/test_ros2_convert.py`, also runs on the host): range of `sequence`, NUL marker of the slot.
- Genesis image only: with the tracker and the dig policy, the commands are **bit for bit identical** to the direct path, and the phases have the same times.

### 13.3 RTF and bridge overhead

- Wheel loader (cad_wl, height field only, Fast DDS, Python client): with `--spin-us 0`, 8.6% at 100 Hz and 4.5% at 50 Hz; with `--spin-us 5000`, 6.6% and 4.1%; the default rclpy 22.0% and 12.2% ([ros2_measurements.md](ros2_measurements.md) §12.10.1).
- The C++ frontend can help because the frontend and the client in another process finish the round trip while the physics host runs the next tick's terrain work (`prepare_next_tick`) (§12.10).
- Values for the kinematic cad_backhoe and cad_dozer are in §13.7.
- Not measured: CycloneDDS, the wheel loader with the C++ client (`--client-impl cpp`), realtime.

### 13.4 Image

- The build only builds `ros2/coaria_bridge_cpp` with colcon in the last layer. It uses only the base ROS packages (rclcpp, `diagnostic_msgs`, `sensor_msgs`, `rosgraph_msgs`). NVIDIA libraries are not installed. Local machine descriptions do not enter the build context (dockerignore).

### 13.5 Decision and remaining work

- **The default is rclpy (`--frontend python`)**. When speed is needed in lockstep, use `--frontend cpp --spin-us 0` as the recommended option. rclpy stays the default because the C++ frontend does not support machine I/O profiles, its realtime latency and dropped commands have not been compared with rclpy, it has not been tried with sensor topics or particle mode, and the 100 Hz margin is small.
- Not verified: with sensors, long runs (300 s), native Linux, lockstep RTF through the tracker, bridge overhead in realtime, architectures other than x86-64.

### 13.6 Protection against failures

- Host feedback write: first pack into bytes, then make the seqlock number odd (even if packing a value raises an exception, the number is not left odd).
- `sequence` accepts only 0 to 2^63−1 (`convert.msg_to_command`; the rclpy bridge is the same).
- Seqlock readers are bounded. The host (latest realtime command) gives up on that tick after 64 tries (`latest_busy`). The frontend (feedback) gives up after 50 ms. Physics does not wait for the frontend. If either one dies, the other notices EOF and stops.
- The frontend uses `PR_SET_PDEATHSIG` so it stops even if the host is SIGKILLed (`--host-pid` checks the parent right after start).
- NUL in strings: the frontend marks it, and the host rejects it.
- The C++ measurement client also does the same SIM domain check as the frontend (`sim_domain.hpp`).
- tracker (lockstep): after the stepping loop ends, the executor keeps spinning until stopped (so the feedback subscription does not become stale). When the context is shut down from outside, it ends quietly.
- When `bridge.main([...])` is called as a function, it does not `exec`.
- Dockerfile: the checks that there are no local machine descriptions and no NVIDIA libraries run after the C++ layer (at the end). `Dockerfile.ros2` also checks that there are no local machine descriptions.

### 13.7 cad_backhoe, cad_dozer, cad_truck (joint command schema)

- `--frontend cpp` accepts the `--joint-converter` of `cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck` (`--motion kinematic|dynamic`) and machine packages other than wheel loaders (`--machine-file`). The host builds the same `ConvertingBackend` as the rclpy bridge. The wheel loader's `--joint-converter` (`identity`, `sample_wl_drive`) has not been compared with rclpy on the C++ frontend, so it is rejected (exit code 2; `ShmHost` rejects it before building the backend).
- The lengths of commands and feedback are taken from the schema (up to 16 channels; names are written in the header). The schemas of these machines have 6 to 10 channels, and the slot layout is not changed.
- `joint_states`: the same rules as the rclpy bridge. For these machines, the positions and velocities of the work joints (URDF names). The host writes the backend's `joint_state_indices()` (a method of `SiteJointBackend`; the positions of the feedback values that `joint_state(obs)` reads) once into the shared memory header, and the frontend packs them directly from the feedback values each time (without calling Python). A backend that has `joint_state()` but not `joint_state_indices()` is rejected before starting. Machines without `joint_state` do not publish it (same as rclpy).
- The shared memory header version is 2. The version 1 header items are at the same positions, followed by a `joint_states` table (count, names, indices of position and velocity). The positions and sizes of the feedback, command, request and reply areas are the same as in version 1. The host writes version 2 when the table is not empty (cad_backhoe, cad_dozer and cad_truck) and version 1 when it is empty (wheel loader) (`shm.header_version`). The frontend accepts version 1 only with a table of 0 entries. Any other version mismatch (version 2 header with a version 1 frontend, version 1 with a non-empty table, unknown version) stops without connecting (frontend exit code 3, host exit code 1). The wheel loader has an empty table (0 entries) and publishes articulation, boom and bucket from `Feedback.joints`.
- Rejected: cameras, LiDAR, `--machine-io-profile`, `--tick-profile`, and `--sensor-suite` give exit code 2 with the C++ frontend. The host (`ShmHost`) also rejects them when they are in its settings.
- C++ measurement client: with `--ns <namespace> --site <w0>:<limit>,<w1>:<limit>`, it sends the same test signals as `scripts/bench_site_signals.py` (4 names). It also outputs the wall time of one step (`step_wall_ms_mean/p50/p99`, same definition as the Python client). The bench accepts `--client-impl cpp` for these machines. The C++ client has no warm-up, so the bench rejects the combination of `--client-impl cpp` and `--warmup-commands` of 1 or more (otherwise `bridge_cost_ms_*` would have warm-up only on the direct side, and the phase of the site signals would also shift).
- Tests (`tests/test_ros2_cpp_frontend.py`): with a fake cad_backhoe without Genesis (joint schema, behind the `sample_skid_drive` converter), the same lockstep requests (command in the request, topic command with `wait_sequence`, rejection of old sequences, expiry) are sent to the rclpy bridge and the C++ frontend, and the response feedback (stamp, values, names, state, counts) and `joint_states` (names, positions, velocities, stamp) are **all identical**. Also realtime `joint_states`, `--no-joint-states`, the empty table for the wheel loader, rejections (no indices, cameras, version 1 header with a non-empty table and unknown version 3 header, the frontend's table checks: name without terminating NUL, out-of-range position, negative velocity index, 17 entries), the version 1 header for the wheel loader, rejection of the wheel loader's `--joint-converter`, rejection of `--sensor-suite` in the CLI. In the Genesis image, the same comparison with a Genesis cad_backhoe (kinematic) built from settings (60 commands). Without ROS (`tests/test_ros2_convert.py`): header layout and table packing, rules of `joint_state_map`.

**Bridge cost** (kinematic cad_backhoe and cad_dozer, 2 ticks / command)

- With the Python client, the C++ frontend hardly changes the cost (about 0.5 ms per step call).
- With the C++ frontend and the C++ client it is 0.27 to 0.34 ms. The overhead is 22 to 24% for cad_backhoe and 31 to 33% for cad_dozer, which does not reach 10% or less.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §13.7.

### 13.8 Processes, shared memory and lifetime

- The physics host (`shm_host.py`, Python, does not import rclpy) owns the backend and starts the frontend (`coaria_bridge_cpp`, rclcpp) as a child process. `--frontend cpp` execs the host from the bridge module.
- One POSIX shared memory segment `/dev/shm/coaria_bridge_<pid>_<random>` (mode 0600, `O_EXCL`) holds the header (version, sizes, offsets, schema name), the feedback area (the host writes; seqlock), the latest-command area (realtime; the frontend writes; seqlock and write count) and one request/reply pair (lockstep). Two AF_UNIX `SOCK_SEQPACKET` socket pairs are the doorbells; EOF means the peer is gone.
- The host creates the segment and unlinks the name as soon as the frontend has attached, so nothing is left in `/dev/shm` after that. If the host is SIGKILLed before the frontend attaches (up to 10 s), remove `coaria_bridge_*` by hand (with `ipc: private` the container removes it).
- The frontend ignores SIGINT and stops on the host's quit message, on EOF, or through `PR_SET_PDEATHSIG`. Call `ShmHost.start()` from a thread that lives as long as the host.
- Command validation stays in Python (`convert.msg_to_command` and the backend's `send_command`). The frontend only counts; it rejects by itself only when the lockstep queue is full or after a bridge failure. `commands_received` is counted by the frontend, `commands_rejected` is the sum of both sides, and `last_reject_reason` comes from the side that counted last. `bridge_status` has `frontend=cpp` and no `window_step_ms_max`.
- Limits: the seqlock assumes x86-64 memory ordering (TSO). The frontend has one executor thread, which waits during a `step`; commands that arrive meanwhile queue in DDS (KEEP_ALL).

## 14. Machine I/O profiles (docs/machine_io.md)

User guide: [machine_io.md](machine_io.md)

When `--machine-io-profile <id|yaml>` is added to the bridge, `command` / `feedback` use the profile's RAW schema (for example, the valve duty % and pedal % of `wl_ecu_example/0.2`), and instead of `joint_states` with the true joint angles, the bridge publishes the sensor suite topics (`<ns>/sensors/{gnss,imu,joint,wheel_speed}/<name>`) and `machine_io/info`, `machine_io/status` (and `machine_io/sensor_sync` in lockstep). Without it, the bridge behaves as in §3.

| Additional option | Meaning |
|---|---|
| `--machine-io-profile` | Profile ID (`configs/machine_io/profiles/`) or YAML path |
| `--sensor-suite` | Sensor suite `<id>/<version>` (default: the one the profile points to). Without a profile, for cad_backhoe, cad_backhoe20, cad_dozer or cad_truck combined with `--joint-converter`, the suite of that machine (for example `cad_backhoe_basic/0.1`) |
| `--publish-tf-static` | Publish the sensor mounts to `/tf_static` |
| `--publish-eval-gt` | Publish ground truth for evaluation to `/coaria_eval/<machine>/ground_truth/odom`. The environment variable `COARIA_EVAL_GT=1` is also required (exit code 2 if only one of them is given) |

- The physics thread only puts sensor values into a bounded queue (at least 2000 entries; from the sensor suite, 4 times the count of a 100-tick step) and does not wait for ROS. On overflow, the oldest are dropped and counted (`sensor_queue_overflow` in `machine_io/status`; ERROR in lockstep). In lockstep, the sensor values of that step are published after the response, following the same ordering rules as feedback, and finally `sensor_sync` (latched, depth 1) is published.
- In lockstep with a profile, one step is limited to 100 ticks (1 second). More is rejected (`success=false`; call in parts). The depth of the sensor topics is 200.
- Cannot be used together with `--frontend cpp` (exit code 2).
- The new messages are in `ros2/coaria_io_msgs` (`MachineIoInfo`, `SensorSync`). The image is `coaria:ros2-mio` (`docker/Dockerfile.ros2-mio`, which adds only this package on top of `coaria:ros2-genesis`). `coaria:ros2-jazzy` / `coaria:ros2-genesis` do not have this package, so a bridge with a profile does not start there (without a profile it runs).
- The controller node (INTENT → RAW), sample nodes, Docker commands, and opt-in for local models are in docs/machine_io.md §7 and §11. The tests are `tests/test_ros2_machine_io_{bridge,nodes,genesis}.py`.

## 15. Cameras and reset

Cameras are opt-in; without them there are no camera topics or processing (only the reset service is always present in images that have `Reset`).

### 15.1 How to run

```bash
scripts/ros2_machine_io.sh build                       # coaria:ros2-mio (overlay with Reset and SensorFrameInfo)
scripts/ros2_machine_io.sh --wsl-gpu shell             # WSL2: render on the GPU (Mesa D3D12)
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep \
    --cameras ego --camera-res 640x360 --machine-io-profile cad_wl_canonical
```

| Option | Default | Meaning |
|---|---|---|
| `--cameras` | none | Comma-separated. For Genesis, preset names (`ego`, `side` and so on); for Mock, synthetic images (tick and epoch written into the pixels) |
| `--camera-res` | `640x360` | widthxheight |
| `--camera-hz` | 20 | A value that divides the physics rate (100 Hz) |
| `--render-mode` | `auto` | `auto` (`async` is a deprecated alias, with a warning): picks per machine. The wheel loader renders in a render worker (separate process); cad_backhoe, cad_dozer and cad_truck use **`split` in realtime and `deferred` in lockstep** (same images and stamps). `sync`: render inside `step` (lockstep only; rejected in realtime). `deferred` / `split`: these machines only; fixes that mode (§16.7.3). `deferred` is deferred readback (the rendered image is read back at the next camera tick), not deferred shading |
| `--renderer` | `rasterizer` | Genesis rendering method: `rasterizer` or `raytracer` (offline; look `camera` only). With cameras only `rasterizer` |
| `--render-quality` | `fast` | Genesis look: `fast`, `balanced` or `camera`. For cameras, `fast` or `balanced`. `camera` (with either renderer) applies lens distortion and chromatic aberration that CameraInfo (pinhole without distortion) cannot represent, so it is rejected (exit code 2). The old values `photo` / `raytrace` are deprecated aliases of `camera` / `--renderer raytracer --render-quality camera` and are rejected the same way |
| `--publish-tf-static` | none | Publish the mount of cameras fixed to the machine (`ego`) to `/tf_static` (with a profile, combined into one message with the sensor mounts) |
| `--grains` | Material default | Number of grains in the rigid grain pool (60 for soil). `0` = height field only. The same applies to `shm_host` (`--frontend cpp`) and the bench (`scripts/bench_ros2_genesis_rtf.py --grains`) |

- Small sensors such as the IMU use `--machine-io-profile cad_wl_canonical` (§14).
- `--frontend cpp` and `--cameras` cannot be used together (exit code 2).
- Runs only in `coaria:ros2-mio` (needs `coaria_io_msgs`). On WSL2, without `--wsl-gpu` (`docker/compose.ros2-mio.wsl.yaml`), rendering inside the container uses llvmpipe (CPU).

### 15.2 Topics

| Name | Type | QoS |
|---|---|---|
| `/<m>/sensors/camera/<cam>/image_raw` | `sensor_msgs/Image` (rgb8, step = 3 × width) | realtime: best effort, keep last 1, volatile. lockstep: reliable, keep last 40 (at 20 Hz, twice a 100-tick step) |
| `/<m>/sensors/camera/<cam>/image_raw/compressed`, `.../image_raw/zstd`, `.../image_raw/ffmpeg` | `CompressedImage` / `FFMPEGPacket` (only with `--camera-transport`; one topic instead of `image_raw`; §15.8) | Same as above |
| `/<m>/sensors/camera/<cam>/camera_info` | `sensor_msgs/CameraInfo` (pinhole K, `plumb_bob` with 0, R = identity, P = [K \| 0]) | Same as above |
| `/<m>/sensors/camera/<cam>/frame_info` | `coaria_io_msgs/SensorFrameInfo` (sensor, epoch, sequence, stamp_ns) | Same as above |
| `/<m>/sensors/sync` | `coaria_io_msgs/SensorSync` | In lockstep without a profile. With a profile, `machine_io/sensor_sync` also contains the camera frame count |
| `/<m>/sensors/lidar/<name>` | `sensor_msgs/PointCloud2` (x y z intensity, float32) | With `--lidars` (§17) |

- The three camera topics share the same header: stamp = **acquisition time** (the simulated time of the rendered state, not the publish time), frame_id = `camera_<cam>_optical` (REP-103 optical frame).
- `frame_info.sequence` counts from 0 in each epoch, in the order the bridge received the frames. Frames overwritten in realtime and frames lost in transport leave gaps in the numbers. No gaps for: camera ticks skipped because the renderer was busy (no frame is made; `render_skipped`), and frames that overflowed the backend's bounded handoff (before numbering; `camera_drain_dropped`, ERROR in lockstep).
- K is `coaria.rendering.ego_camera.pinhole_K` (for ego, `vfov_deg` of the mount; 55° for the other presets). It is published only for images without distortion (fail closed, `coaria.rendering.quality.pinhole_refusal`): `render_randomize` and camera models that move pixels (k1, k2 and lateral chromatic aberration of `--render-quality camera`) are rejected. The latter is a mapping in the opposite direction to plumb_bob and also includes magnification and per-color shift, so there are no exact plumb_bob coefficients. `balanced` only has vignetting, blur, noise and exposure, and pixels do not move, so it passes.
- Ground truth is not published. The camera's pose in the world is not published either.
- `--publish-tf-static`: publishes the `ego` mount as `rear_body` → `camera_ego_optical` (a static extrinsic parameter that can also be obtained on a real machine by calibration; for cad_wl, x 1.78 m, z about 3.4 m (from the ground below the rear axle; 2.60 m above the rear axle center), 12° downward). `/tf_static` is transient local with depth 1, so it is combined into one message with the mounts of the whole sensor suite (if split into two messages, late subscribers get only the last one). It is not published for presets fixed to the world or following the machine, such as `side` and `chase` (their pose would be ground truth). Their frame_id cannot be resolved. The simulator does not publish the pose of `rear_body` in the map (localization publishes it).

### 15.3 From the physics thread to publishing

- The backend's `drain_frames()` hands over all accepted frames in acquisition order (`observe()` gives only the latest one, and a step longer than 5 ticks loses the frames in between). The physics thread only moves references to those frames into `CameraOut`. Conversion and publishing happen in the executor thread.
- realtime: a newest-first slot per camera. Rendering is asynchronous with `render_wait=False` (if busy, that camera tick is skipped).
- lockstep: a bounded FIFO. After the step response, the images returned during that step are published, then the sync marker. Asynchronous rendering uses `render_wait=True` and waits for the previous image at the camera tick. Images arrive one render late, so the image for the time at the end of a step is published by the next camera tick. A lockstep step with cameras is limited to 100 ticks.
- At the end of an episode there is no next camera tick, so on lockstep reset and stop, the image being rendered is waited for with the backend's `flush_render()`, published with its epoch, and a sync marker with the same time is published again (counted in `camera_tail_published`). In-progress images discarded on a realtime reset are counted in `camera_reset_dropped`.
- The image at connect time (t = 0) is published together with the first step (the first tick in realtime) (at start, there are no subscribers yet).
- Copies (not zero-copy): renderer output → shared memory (worker) → new array (physics process, `poll()`) → `Image.data` (executor, once) → rclpy serialization. With synchronous rendering, the frame handed over is copied once (as far as checked, the renderer does not reuse its output: output `aliases ... False` of `tests/test_genesis_camera_drain.py`).

### 15.4 Reset

`/<m>/reset` (`coaria_msgs/srv/Reset`, `seed` → `success`, `message`, `epoch`, `feedback`).

- realtime: the callback asks the physics thread and waits for it to run at a tick boundary (with `await`, so the executor keeps running). The answer comes when the reset is done. If physics fails or the bridge stops, failure is answered. The command slot is discarded (`commands_flushed`), `backend.reset(seed)` runs, the camera slots are emptied, and the deadline is set to now. `stop()` waits up to 125 s for a thread that is inside a step or a reset (realtime: physics, lockstep: executor), and if it is still running, does not disconnect the backend.
- lockstep: the same mutually exclusive callback group as `step`. After publishing the topics of the previous step and the in-progress image (above), inside the physics lock it discards the command FIFO (and the seen sequence), resets, and publishes the new feedback, `/clock` (0), the reset image (t = 0, sequence 0), and the sync marker.
- The lockstep command topic is bound to the current epoch (no epoch is accepted during a reset). Commands of other epochs are rejected on arrival, and their sequence is not counted as "seen". This prevents an old-epoch command (with a large sequence) that the executor takes after the reset from satisfying a `wait_sequence = 0` wait in the new epoch and advancing a tick without a new command.
- After that, commands of the old epoch are rejected. `/clock` returns to 0 (nodes with `use_sim_time` see time going backward).
- `bridge_status` reports `resets`, `commands_flushed`, `reset_service` (`False` in images without `Reset`).

### 15.5 Tests

| File | Where | Content |
|---|---|---|
| `tests/test_ros2_sensor_buffers.py` | Host and container | `CameraOut` (newest first and overwrite count, lockstep FIFO and overflow, sequence per epoch, reset), CameraInfo and PointCloud2 layout, rejection of options, Mock synthetic camera and `drain_frames`, passing through `MachineIoBackend` |
| `tests/test_ros2_sensors.py` | `coaria:ros2-mio` (Mock) | Topic types and QoS, frame_id, K, stamp = acquisition time, 20 Hz, no loss in lockstep with steps of 1, 10 and 100 ticks, rejection of steps over 100 ticks, frame count in the sync marker, together with a profile, realtime, reset (both modes: epoch + 1, FIFO and slots discarded, rejection of old-epoch commands, `/clock` 0), rejection of `cpp`, no ground truth topics, round trip of Image and PointCloud2 |
| `tests/test_ros2_sensors_genesis.py` | `coaria:ros2-mio` (Genesis, `--wsl-gpu`) | lockstep images are pixel-identical to the direct-path images at the same time (160×96, 10 of 10). Reset with the render worker still running (the reset image is the same as the first t = 0 image). realtime RTF > 0.9 and the camera receive rate |
| `tests/test_genesis_camera_drain.py` | Host (Genesis) | All frames are handed over in order even with multi-tick steps, ownership (a separate array even when synchronous), same pixels with synchronous and asynchronous rendering, intrinsic parameters |

### 15.6 Measurement conditions (cad_wl, 3 runs each, rigid grain pool as default)

- Compared: with a camera, IMU and so on (S3), without sensors (S0), and without sensors on the height field only (R0).
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §15.6.

### 15.7 Measurement results (cad_wl, 3 runs each)

- realtime kept RTF 1.000 with sensors too (all 6 runs), with 0 to 2 overruns.
- lockstep overhead (100 Hz / 50 Hz commands): 27.6% / 23.1% with sensors, 19.7% / 10.9% without. The target of 10% or less is not met.
- Images in realtime are best effort, so a few can be lost. None were lost in lockstep. Acquisition to publish takes about 31 ms in realtime.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §15.7.

### 15.8 Image compression (opt-in)

The default is `raw` (`sensor_msgs/Image` rgb8). With compression, the image is published on **only one** topic with the standard image_transport topic name (`image_raw` is not published).

#### 15.8.1 How to run

```bash
# Image coaria:ros2-camcomp (= coaria:ros2-mio + image_transport plugins and FFMPEGPacket, apt versions pinned)
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml build mio
docker compose -f docker/compose.ros2-mio.yaml -f docker/compose.ros2-camcomp.yaml \
    -f docker/compose.ros2-mio.wsl.yaml run --rm mio bash      # WSL: GPU rendering and NVENC
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --scenario pile \
    --cameras ego --camera-res 1280x720 --camera-transport jpeg --camera-quality 75
```

| Option | Default | Meaning |
|---|---|---|
| `--camera-transport` | `raw` | `raw` / `jpeg` / `png` / `zstd` / `h264` / `hevc` |
| `--camera-quality` | Per transport | `jpeg`: quality 1 to 100 (75). `png`: compression level 0 to 9 (1). `zstd`: zlib level 1 to 9 (1; see the note below). `h264` / `hevc`: CRF (libx264 / libx265) or CQ (NVENC) 0 to 51 (28 / 30; smaller is higher quality) |
| `--camera-encoder` | `auto` | `h264` / `hevc`: `auto` (`h264_nvenc` / `hevc_nvenc` if NVENC can be opened, otherwise `libx264` / `libx265`) or that name |
| `--camera-bitrate-kbps` | 0 | `h264` / `hevc`: 0 = CRF / CQ. Positive means a target bitrate |
| `--camera-preset` | `ultrafast` / `p1` | Encoder preset for `h264` / `hevc` |
| `--camera-gop-s` | 1.0 | `h264` / `hevc`: keyframe interval (seconds) |
| `--camera-timing-log` | none | Measurement only (for short benches): keeps per-frame acquisition, compression and publish times (CLOCK_MONOTONIC) in memory and writes them to a CSV on stop (up to 200,000 rows; about 1.4 hours for 2 cameras at 20 Hz) |

- The apt versions in `docker/Dockerfile.ros2-camcomp` are pinned to the versions in the ROS apt repository on the build day (down to `-1noble.<date-time>`). The ROS apt repository keeps only the latest versions, so after a ROS sync the versions disappear and the build fails. In that case, look up the current versions with `apt-cache policy ros-jazzy-ffmpeg-image-transport-msgs` and so on, and rewrite the versions (or use the snapshot repository).

#### 15.8.2 Topics

| Transport | Topic | Type | format / encoding |
|---|---|---|---|
| `raw` | `.../<cam>/image_raw` | `sensor_msgs/Image` | `rgb8` |
| `jpeg` | `.../<cam>/image_raw/compressed` | `sensor_msgs/CompressedImage` | `rgb8; jpeg compressed bgr8` (same as compressed_image_transport 4.0.7; 4:2:0, libjpeg-turbo) |
| `png` | `.../<cam>/image_raw/compressed` | `sensor_msgs/CompressedImage` | `rgb8; png compressed bgr8` |
| `zstd` | `.../<cam>/image_raw/zstd` | `sensor_msgs/CompressedImage` | `zstd` (the same 17-byte header as zstd_image_transport 4.0.7 + encoding + **gzip**) |
| `h264` / `hevc` | `.../<cam>/image_raw/ffmpeg` | `ffmpeg_image_transport_msgs/FFMPEGPacket` | `h264;yuv420p;rgb8;rgb8` (codec;av pixel format;cv_bridge format;original encoding), bit 0 of flags = keyframe, pts = running number. The publisher of the official ffmpeg_image_transport 3.0.5 writes `h264;yuv420p;bgr8;rgb8` for rgb8 input (because it converts to BGR before encoding). This bridge converts RGB directly to YUV, so the third field is `rgb8`. It is a compatible form that is not identical; it was checked that the official subscriber (`republish`) decodes it with the correct colors (`tests/test_ros2_camera_transport.py`) |

- QoS, header (stamp = acquisition time, frame_id), `camera_info` (still one per frame; with `serialize_message` CDR, 373 B per message, `frame_info` 76 B; the part of CompressedImage other than the compressed data is 72 B, FFMPEGPacket 92 B; measured with rclpy's `serialize_message` in the container), `frame_info`, `sync`, and depth (stays `32FC1`) are not changed.
- Readable with the standard `image_transport republish` (checked in the container, `tests/test_ros2_camera_transport.py`):
  `ros2 run image_transport republish --ros-args -p in_transport:=compressed -p out_transport:=raw --remap in/compressed:=/wheel_loader/sensors/camera/ego/image_raw/compressed --remap out:=/view`
  (for `zstd`, `in_transport:=zstd` and `in/zstd:=...`; for H.264 / HEVC, `in_transport:=ffmpeg` and `in/ffmpeg:=...`).
- **realtime needs a QoS override**: the realtime bridge publishes cameras as best effort. `republish` subscribes as reliable by default, so the QoS does not match and it receives no images ("incompatible QoS ... RELIABILITY" is printed). Add:
  `-p qos_overrides./wheel_loader/sensors/camera/ego/image_raw/compressed.subscription.reliability:=best_effort`
  (the topic name is the one being subscribed; checked with `tests/test_ros2_camera_transport.py::test_standard_republish_realtime_best_effort`). Not needed in lockstep (reliable).
- Not checked with rqt_image_view and RViz. Both read through image_transport plugins, so they should be able to read it, but this is not verified. In realtime they also need a best-effort subscription.
- **H.264 receivers should specify a software decoder**: `-p in.ffmpeg.decoders.h264:=h264` (for HEVC, `in.ffmpeg.decoders.hevc:=hevc`). Without it, ffmpeg_image_transport 3.0.5 uses `h264_cuvid` first when it sees an NVIDIA GPU. What was seen with `h264_cuvid` (NVIDIA GPU on WSL, Mock images):
  - From the lockstep bridge (2 frames arriving together per step): the output stamps did not match the pixels. In a test (320×240, 6 steps), they were off by 2 frames in all 3 runs. When 20 steps were sent in a row, only 7 of 41 frames came out, and the stamps were about 30 frames ahead of the pixels (one run).
  - realtime (arriving steadily at 20 Hz): stamps and pixels matched (one run). A check with a direct publisher and robust pixel numbering also matched, and the output was delayed by 4 to 5 frames (200 to 250 ms at 20 Hz).
  - HEVC `hevc_cuvid` produced nothing at 64×48 (it did at 320×240).
  - The cause (on the plugin side) was not investigated. With software decoders, stamps and pixels matched under all conditions.
- **Note on `zstd`**: the publisher of zstd_image_transport 4.0.7 (Jazzy), despite its name, compressed with **gzip** (the official publisher's output starts with `1f 8b`; when given a real zstd frame, its subscriber produced an empty image). For compatibility, this bridge also writes gzip. It is lossless, but as shown below it is neither fast nor small.
- The `--topic-map` replacement applies only to `image_raw` topics (`image_raw/compressed` and others stay as they are).

#### 15.8.3 Threads and dropped frames

- Compression is not done in the physics thread.
- **realtime: a dedicated `images` thread** compresses and publishes. The executor only wakes this thread after publishing the machine feedback, `/clock` and `joint_states`, and does not wait for the compression. Images overwritten in the per-camera newest-first slot are discarded (and counted) **before compression**. The H.264 stream is not broken. raw is published by the executor.
  - Check (Mock, realtime, 1280×720, ego and side, 6 s, 2 runs each): feedback received at raw 100.0 messages/s (interval p99 19.7 ms, max 20.5 ms), JPEG 100.0 to 100.2 messages/s (p99 14.0 to 14.6 ms, max 15.5 ms), PNG 100.0 messages/s (p99 12.5 ms, max 13.2 ms), H.264 libx264 640×360 100.0 messages/s (p99 11.6 ms). For all 4 transports, compression ran only in the `images` thread. The raw conversion and publish are in the executor.
- lockstep: compression is done in the executor thread, inside the topic publishing after the step (because the `sync` marker must be published after the images). The lockstep response includes the feedback, so even if the topic feedback is delayed, the step is not.
- For OpenCV JPEG / PNG, RGB → BGR is done with `cv2.cvtColor` (which releases the GIL during conversion) before passing to `imencode`.
- **When packets are lost on best-effort transport, H.264 / HEVC receivers cannot decode until the next keyframe** (`--camera-gop-s`, default 1 s; the sender does not know about the loss). JPEG / PNG / zstd frames are independent.
- Connect and reset (the first image after the epoch changes) are always keyframes. A receiver that subscribes midway can decode from the next keyframe. Nothing is lost in lockstep (reliable).
- **Lossy transports (`jpeg`, `h264`, `hevc`) change the pixels**. For training data and tests that compare pixels, use `raw` (or the lossless `png` / `zstd`).

#### 15.8.4 Measurement (rough guide)

- Size (1280×720, ego) compared with raw: JPEG q75 1/55, H.264 1/226 (libx264) to 1/313 (NVENC).
- realtime: with one 1280×720 camera, raw lost about 2 to 4% of the images (none with one 640×360 camera); JPEG, H.264 and HEVC lost none. Only JPEG has many overruns (17 to 29), for an unknown reason.
- lockstep: compression lowered the RTF by 0 to 16%.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §15.8.4.

#### 15.8.5 Which to use (rough guide from this measurement)

- **realtime monitoring and remote display: JPEG q75**. At 1280×720, 1/55 (1 MB/s per camera), PSNR about 40 dB, compression 1.4 ms, each frame independent (if one is dropped, the next can be read), readable with the standard `image_transport republish` (realtime needs a best-effort subscription, §15.8.2; rqt / RViz not verified). **However, realtime overruns are higher, 17 to 29 (per about 3,300 ticks, under 1%), compared with 2 to 4 for raw and H.264, and the cause is not known** ([ros2_measurements.md](ros2_measurements.md) §15.8.4 (2)). RTF and feedback (100 messages/s) did not drop. To avoid overruns, use H.264.
- **Low-bandwidth links, long logs (rosbag): H.264** (`h264_nvenc` if NVENC is available, otherwise `libx264`). At 1280×720, 1/220 to 1/310 (0.2 MB/s). However, if frames are dropped on best effort, nothing can be read until the next keyframe (a shorter `--camera-gop-s` recovers faster but increases the size). Receivers should specify a software decoder (§15.8.2). HEVC is even smaller, but fewer receivers can decode it.
- **Training, or when exact pixels are needed: raw** (default). The lossless PNG / zstd only reach 1/4 to 1/5 and take 13 to 22 ms to compress (1280×720), so they are not recommended.
- **When lockstep RTF must not drop: raw** (compression lowered it by 0 to 16%; JPEG by 0 to 10% depending on the run, [ros2_measurements.md](ros2_measurements.md) §15.8.4 (3)).
- The default stays raw (so as not to change the training path and the pixel-match tests).

#### 15.8.6 Does a faster GPU make it faster (not measured)

- One camera frame goes through rendering (GPU; Mesa D3D12 on WSL) → GPU to CPU readback (`glReadPixels`) → shared memory → conversion (raw: copy in the executor; compression: CPU in the `images` thread in realtime; NVENC: RGB → YUV conversion on the CPU and encoding on the GPU) → DDS. A faster GPU shortens only rendering and NVENC encoding; readback, copies, JPEG / x264 compression and DDS are set by the CPU and the link. It was not measured on another GPU, so how much faster it would be is not known.

#### 15.8.7 Tests

| File | Where | Content |
|---|---|---|
| `tests/test_camera_encode.py` | Host (skipped without OpenCV / PyAV) | Option checks, zstd header layout, JPEG / PNG round trip and color order, zstd is gzip and lossless, H.264 / HEVC give one packet per frame, keyframe interval, forced keyframes, decoding from midway, fallback when NVENC cannot be opened |
| `tests/test_ros2_camera_transport.py` | `coaria:ros2-camcomp` (Mock) | The default raw is unchanged, topic names and types, format, stamp and sequence of each transport, H.264 keyframes (first in each epoch) and pts, realtime compression runs only in the `images` thread, decoding with `ros2 run image_transport republish` (software decoders for JPEG, PNG, zstd, H.264 and HEVC (320×240) checked down to pixels and stamps; the `h264_cuvid` default only that images come out; receiving realtime JPEG with the best-effort QoS override) |

**Not verified**: spread (mostly 1 to 2 runs). The cause of the high realtime overrun with JPEG (physics thread wake-up delay). Whether the lockstep RTF drop can be reduced by also using a dedicated thread in lockstep (the order of the `sync` marker must be kept). Not compressing when there are no subscribers. The cause of stamps and pixels not matching with `h264_cuvid` when frames arrive in lockstep batches. Display in rqt_image_view and RViz. CycloneDDS, native Linux, real-machine links. Depth compression. The C++ frontend.

## 16. Joint-level commands and conversion from received signals

The final signals sent to the embedded system of a real machine (electrical signals to the ECU (electronic control unit), CAN values, digital values, and so on) differ for each developer. In the form of this section, the developer's signals are received on a ROS 2 topic and turned into **per-joint commands** (including wheels) in front of Genesis. The developer replaces the conversion part.

```
developer's node ──/wheel_loader/command (developer's signals)──▶ SIM bridge
                                                          │ conversion (the replaceable part)
                                                          ▼
                                    joint commands: angular velocity rad/s of articulation, boom, bucket, 4 wheels
                                                          ▼
                                                 Genesis wheel loader
```

### 16.1 Start

```bash
scripts/ros2_docker.sh shell-genesis
# Sample conversion (vehicle speed → wheel angular velocity)
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --mode ros2_lockstep \
  --joint-converter sample_wl_drive
# Receive joint commands as they are
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --joint-converter identity
# Your own conversion (a module on PYTHONPATH; the factory receives MachineInfo)
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl \
  --joint-converter my_package.my_converter:MyConverter
```

- Genesis backend only. Cannot be used together with `--machine-io-profile`. For cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages other than wheel loaders it can also be used with `--frontend cpp` (experimental) (§13.7; sensors and `--sensor-suite` are rejected with the C++ frontend; the wheel loader's `--joint-converter` is rejected with the C++ frontend).
- The restrictions for public models (`cad_wl`) are the same as §12.1.

### 16.2 topic

| topic | Type | Content |
|---|---|---|
| `command` | `coaria_msgs/MachineCommand` | `schema_id` = the conversion schema (`sample_wl_drive/0.1`; `<model>_joints/0.1` for `identity`). Signal names and values in `names` and `values`. The conventions for time, epoch, sequence and expiry are the same as §5 |
| `feedback` | `coaria_msgs/MachineFeedback` | `names` / `values`: `<joint>_position` (articulation, boom, bucket; rad), `<joint>_velocity` (including wheels; rad/s). `applied_inputs`: the received signals (in the developer's units); on expiry, the conversion's fallback |
| `joint_states` | `sensor_msgs/JointState` | articulation, boom, bucket |

### 16.3 Joint commands (`<model>_joints/0.1`, provisional)

| Input | Unit | Range (cad_wl) | Positive direction |
|---|---|---|---|
| Articulation joint | rad/s | ±`steer_rate` (0.5) | Left |
| Boom joint | rad/s | ±`boom_rate` (0.35) | Raise |
| Bucket joint | rad/s | ±`bucket_rate` (0.8) | Curl |
| Wheel joints ×4 | rad/s | ±`max_speed / wheel_radius` | Rolling forward |

- Names are the joint names in the model's URDF. Out-of-range values are rejected (not rounded). All values are provisional simulation values.
- Neutral and fallback are all 0. On expiry the wheels stop and the work joints hold (a simulation convention).
- Inside Genesis: the wheels are velocity-controlled (with a torque range), and the work joints track a target obtained by integrating the angular velocity, with a force limit. The engine and hydraulic drive model is not used.

### 16.4 Writing a conversion

The full steps (choosing among the extension points, the interface, loading, a unit test) are in [extending/control_io.md](extending/control_io.md).

Copy `src/coaria/joint_io/samples/wheel_loader_drive.py` and edit it.

```python
class MyConverter:
    def __init__(self, info):              # info: MachineInfo (joint names, wheel radius, joint schema)
        self.joint_schema = info.joint_schema
        self.schema = MachineSchema("my_signal", "0.1", inputs=(...), outputs=info.joint_schema.outputs)

    def convert(self, values):             # input order of self.schema → input order of joint_schema
        ...
        return (articulation, boom, bucket, w_rl, w_rr, w_fl, w_fr)
```

- Set the inputs of `schema` (names, units, ranges, neutral, fallback) to match your own signals. Out-of-range values are rejected.
- The outputs of `schema` stay `info.joint_schema.outputs` (feedback is returned as is).
- Make the fallback convert to all 0 (checked on load; an error otherwise).
- The conversion runs once per received command. Per-tick behavior such as delays and filters cannot be put in (that is the scope of the [machine I/O profiles](machine_io.md)).
- If a converted value exceeds the joint's limit, that command is rejected.

### 16.5 What was checked

- Genesis (CPU, cad_wl, flat ground): with 2.0 rad/s on the 4 wheels, the wheels track it and the machine moves forward; it stops when the command ends; the boom rises with a boom angular velocity and holds at 0; 1.5 m/s with the sample conversion (`tests/test_genesis_joint_command.py`).
- ROS 2 (lockstep, Docker): with the sample conversion, it drives for 3 seconds, and the wheel angular velocity tracks 1.5 m / wheel radius (`tests/test_ros2_genesis.py::test_lockstep_joint_converter_drives_forward`).

### 16.6 cad_backhoe, cad_dozer, cad_truck

```bash
# Excavator (kinematic), sample conversion: vehicle speed, yaw rate, work joint angular velocities → left and right tracks
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_backhoe --machine backhoe \
  --mode ros2_lockstep --motion kinematic --joint-converter sample_skid_drive
# Dump truck (dynamic), joint commands as they are (bed + 6 wheels)
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_truck --machine truck \
  --joint-converter identity
```

| Machine | Work joints | Travel drive (rad/s) |
|---|---|---|
| cad_backhoe | `swing_joint`, `boom_joint`, `arm_joint`, `bucket_joint` | `track_left`, `track_right` |
| cad_dozer | `blade_lift_joint`, `blade_tilt_joint` | `track_left`, `track_right` |
| cad_truck | `bed_joint` (negative raises the bed) | `wheel_0_left` … `wheel_2_right` (6 wheels) |

- The track drive is the angular velocity of the simulated track rollers (provisional; not the sprocket speed of a real machine).
- The dynamic variant uses the drive velocities as they are (no yaw-rate feedback; tracks slip, so it turns less than commanded).
- The kinematic variant converts the mean of left and right into vehicle speed and yaw rate.
- Ranges (provisional, not machine data): work joints ±`SiteMachineSpec.joint_speed`; dump-truck wheels ±(max_speed + max_yaw_rate × track / 2) / wheel radius; track rollers ±(max_speed + yaw_boost × max_yaw_rate × gauge / 2) / roller radius. Out-of-range values are rejected. Neutral and fallback are all 0: the drives stop and the work joints hold (a simulation convention).
- Joint commands only (`--joint-converter` is required).
- Limitations:
  - Cameras, LiDAR and `joint_states` are in §17.
  - The site scenario stays as it is (`--scenario` has no effect, `--material` only together with `--config` or firm soil, §12.1). Grains are 0 by default.
- `--dig-area X Y LENGTH WIDTH DEPTH` lets an excavator dig the flat ground ([manual.md](manual.md) §6.7). No topic gives the depth of the soil. `--frontend cpp` refuses the option; the mock ignores it.
- With `--pit-entry` the machine goes down into that ground. This also works with a bulldozer. `--dig-ramp RATIO` starts with a pit that has a ramp at each end, `--track-support firm` lets tracks press through loose soil. The bridge has no motion of its own that drives into the pit or cuts the ground. The start is fixed: excavators at (0, 0), bulldozers at (-1, 0), looking along +x. Choose an area in front of it, a machine cannot start in the pit. `--frontend cpp` refuses these options too, the mock ignores them.
- When writing a conversion, copy `src/coaria/joint_io/samples/skid_steer_drive.py`. `MachineInfo.wheel_sides` and `track` give the left/right sides and the spacing.

**Not verified / not implemented**:
- The lockstep prefetch (`prepare_next_tick`) is not done in the wheel loader's joint mode.
- The difference between inner and outer wheels when turning. Joints with torque commands or position commands.
- Fleet machines.

### 16.7 Latency and RTF of cad_backhoe, cad_dozer, cad_truck (3 runs per condition, rough guide)

- Accepted models: `cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck` (`scripts/bench_ros2_bridge.py` and `scripts/bench_ros2_genesis_rtf.py`).
- Latency: every p99 is 15 ms or less (including the wait for one 10 ms physics tick).
- realtime: RTF 1.000 and 0 overruns in all conditions without sensors.
- lockstep overhead: 34 to 43% for the kinematic variants; for the dynamic variants 9% for cad_backhoe and 12% for cad_dozer.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §16.7.

#### 16.7.1 First tick of cad_truck dynamic (payload link kernels)

When the bed payload is first written to the `payload` link on the first tick after connecting (`PhysicalSiteTruck.update_payload`; 1 kg even when empty), Genesis's `set_links_mass`, `set_links_COM` and `set_links_inertia` each load and compile their kernels (about 0.65 to 0.77 s in total, even with a warm kernel cache). So the empty payload is written once when the scene is built (`PhysicalSiteTruck.post_build`, inside `ensure_built` of `connect()`) (`src/coaria/backends/site_physical.py`). The kernels compile during connect, and the first tick does not stall. Measurements start timing after a warm-up (`--warmup-commands`).

Including the first tick, the longest step of the bridge was 4.4 to 9.7 ms, and realtime had 0 overruns. Connecting takes 9 to 10 s. A cold kernel cache was not measured.

Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §16.7.1.

#### 16.7.2 Overrun breakdown and the fixed cost of the bridge

**How it is measured (measurement only; default behavior and output are not changed)**

- `SiteSimulator.timing_snapshot()` (forwarded by `SiteJointBackend.timing_snapshot()`): `timing` (machine, terrain, physics, granular, grains, vis, render; cumulative wall seconds) plus `readback`. `readback` is the part of render that reads back deferred images (`CameraFrames.flush`: wait for the GPU to finish + `glReadPixels` + post-processing). It is included in render (`render_draw = render − readback`). It is 0 with sync (the readback is inside rendering).
- Bridge (`coaria.adapters.ros2.tick_profile`, no ROS; **opt-in**: `--tick-profile` / `BridgeConfig.tick_profile`, off by default): in the realtime physics loop, for each tick it records the "delay from the deadline" (tick end − deadline; 0 for ticks that made it) and the breakdown. The breakdown is wake (how much later than scheduled the tick started), step (backend.step), each backend timer, step_other (the part of step outside the timers: wrappers, image copies, converters), and bridge (the loop outside step: applying commands, handing over images and point clouds, the feedback slot). Means are kept separately for all ticks and for overrun ticks. `bridge_status` reports `late_ms_p50/p99/max`, `late_ticks` (= overruns), `late_own` (overruns where the tick itself was longer than the period), `late_render` (overruns on rendering ticks), `tick_ms_<part>`, `overrun_ms_<part>`, and `backend_<timer>_ms_per_tick` (also in lockstep). On stop, it prints one JSON line `tick_profile`. The added work in the physics thread per tick is two copies of the timer dictionary and additions (not measured separately).
  - When off (default), neither the `bridge_status` keys nor the `tick_profile` line are added, and the physics thread does no per-tick measurement (no `TickProfile` is created; overruns are counted). It cannot be combined with `--frontend cpp` (exit 2).
  - Delay values are kept in a bounded uniform sample (a reservoir of 4096; exact for all if there are no more overruns than that). Overruns outside the sample are still counted as late ticks, and percentiles are taken by scaling the rank among late ticks down to the sample (dropped ticks are not counted as on-time ticks). The max and the mean of overruns are from all of them (cumulative).
  - For the `bridge_status` / stop summaries, only a copy of the raw values (the sample and the per-part sums) is taken inside the lock of the statistics that the physics thread updates every tick; sorting and averaging happen outside the lock.
- `scripts/bench_ros2_genesis_rtf.py`: passes `--tick-profile` to the bridge (with the python frontend; `--no-tick-profile` does not pass it). The `TIMING_FIELDS` columns are written at the end (`step_wall_ms_mean/p50/p99`, `bridge_cost_ms_mean/p99`, `late_ms_p99/max`, `late_own`, `late_render`, `be_vis_ms_tick`, `be_render_ms_tick`, `be_readback_ms_tick`, `be_ms_tick`, `overrun_ms`, `tick_ms`). `step_wall_ms` is the wall time of one command's step (direct: command + step + taking out images; lockstep: from the client's request to the response). `bridge_cost_ms` is lockstep − direct in the same rep (mean is the difference of the means, p99 is the difference of the p99 values, not the p99 of the difference). When using `--append` on a CSV with an older header without `TIMING_FIELDS`, rows are written with that header (the new columns are not written). Both kinds of CSV can be read with DictReader (tested).
- Tests: `tests/test_tick_profile.py` (host: delay percentiles, percentiles after samples are dropped, the snapshot is a bounded raw copy, assignment of the breakdown, how the timers are taken, `CameraFrames.readback_s`, bench columns and the `--append` header), `tests/test_ros2_config.py` (off by default), `tests/test_ros2_bridge.py` (Mock in Docker: when off, no `bridge_status` keys and no `tick_profile` line; when on, late ticks = overruns, summaries outside the lock, `{}` for the lockstep Mock, rejection of the combination with `--frontend cpp`).

**Results**

- The bridge costs about 0.44 to 0.63 ms per step call regardless of the machine. The lighter the tick (kinematic variants), the larger the share.
- In realtime with a camera rendered in `deferred`, 5.9 to 9.6% of the ticks overrun. Almost all of them are rendering ticks, where vis, rendering and readback take most or a large part of the time. The realtime default `split` (§16.7.3) reduces this.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §16.7.2.

**A knob for training speed: ticks per step call**

- `Step.Request.ticks` of the lockstep `step` service (`--ticks-per-command` in the bench, default 2 = 50 Hz commands) is the number of physics ticks advanced per round trip. The bridge cost is paid per round trip, so more ticks lower the cost per tick: for cad_backhoe kinematic, 0.47 ms per tick (1 tick) → 0.25 ms (2 ticks) → 0.11 ms (5 ticks), and lockstep RTF 10.5 → 13.7 → 17.5 (both means of 3 runs).
- More ticks lower the command rate (5 ticks = 20 Hz). The command rate is the operation rate to be decided with the real-machine integrator and is not something to change just for training speed. The default is not changed. With sensors (cameras, LiDAR, machine I/O), one step is at most `MAX_IO_STEP_TICKS` (100) ticks.

#### 16.7.3 Splitting rendering across ticks: render_mode `split` (realtime default)

For cad_backhoe, cad_dozer and cad_truck, `SiteConfig.render_mode` has `split` in addition to `deferred`. **The bridge's `--render-mode auto` (default) becomes `split` in realtime and `deferred` in lockstep (and in the bench's direct) for these machines** (`SITE_RENDER_MODES`, split by `render_wait` in `make_backend`). `--render-mode deferred` / `split` fixes one of them (these machines only; for the wheel loader, `BridgeConfig` and `make_backend` reject it). The measurements that compare `deferred` and `split` are summarized below.

**Tick assignment** (`coaria.backends.split_render`, `camera_ticks.CameraTicks.split_step`; example with physics at 100 Hz and camera at 20 Hz)

| Tick | deferred | split |
|---|---|---|
| k (camera tick, acquisition) | vis + rendering + readback of the image of the previous tick k−5 | vis (pose, terrain mesh, grain display), camera pose, sync of the render nodes |
| k+1 | – | Rendering (all cameras) |
| k+4 (the tick before the next camera tick) | – | Readback (color, and depth if present). stamp is k |
| k+5 | Read back the image of tick k | Next vis |

- Sync and freeze: Genesis 1.5.0 copies the solver state to the render nodes only in `RasterizerContext.update` (called by `Camera.render` before drawing; when forced, or when the number of simulation steps has advanced). split calls `update(force_render=True)` on tick k to copy, and makes `update` do nothing during rendering on tick k+1 (`split_render.frozen()`). vis writes the terrain tiles, payload mesh (`marker_inplace`), grain display (`EntityVisibility`) and camera nodes (`Camera.set_pose`) directly to the nodes. So the physics of tick k+1 (`scene.step()` of dynamic machines, grains, particles) does not appear in the rendering.
- Readback happens on the tick before the next camera tick (on the tick after rendering if the period is 3 ticks or less). It always reads before rendering again (both `step` and `flush_render` do readback → rendering in that order).
- stamp, epoch, sequence and the number of frames are the same as deferred (the time of the acquisition tick). Images are handed over 4 ticks later instead of 5 (20 Hz). The tick of the image visible in the response to a lockstep request also becomes one earlier.
- Reset: images that were synced but not rendered are discarded like unread deferred images and counted in `render_discarded` / `reset_dropped`. `flush_render` first reads what was rendered, then renders and reads what was only synced. When the camera period is 1 tick (`camera_hz` = physics rate), both exist (what was rendered on the last tick, and what was synced): `SiteJointBackend.flush_render` hands over the image of the first readback (`take`) before `frames` is overwritten by the second. When `SiteSimulator.flush_render` is called directly without `take`, the first image is counted in `render_discarded`. The first rendering when the scene is built and `render_now` (the reset image) do all three on the spot (after a reset and when the scene is built there is nothing left; if called midway, it reads the remainder and then overwrites it with the current image, so it is counted in `render_discarded`).
- Flush and reset with periods of 1 and 2 ticks (cad_backhoe, cad_dozer, cad_truck, real rendering and readback) are checked with `tests/test_site_split_render.py` (lockstep reset with `--camera-hz 100` is `test_backhoe_split_camera_every_tick_lockstep_reset` in Docker). `flush_render` first reads what was rendered, then renders and reads what was only synced. In the measurement of [ros2_measurements.md](ros2_measurements.md) §16.7.3 (period 5 ticks, 20 Hz), `flush_render` never reads twice.
- Limitations: no on-screen viewer (same as deferred), rasterizer only (the ray tracer is rejected). One call of `SiteSimulator.step(ticks)` is counted as one "tick" (the bridge and `SiteJointBackend` call one tick at a time).
- Meaning of the timers: in split, vis includes the sync of the nodes (which was in rendering for deferred). `render_draw` is smaller by that amount. Compare the totals.

**Summary of the measurements** (cad_backhoe, ego 640×360 20 Hz)

- Every frame is bit-for-bit the same as with deferred.
- realtime overruns without depth fell from 4.9 to 8.3% of the ticks to 0 to 0.03%. With depth they fell from 19 to 21% to 0.3 to 1.5%, almost all on readback ticks (before the division described in §16.7.4).
- The lockstep RTF of split is the same or a little lower (up to −12% between medians).
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §16.7.3.

**Decision**

- In realtime, split is better in all conditions (overruns 0 to 1 without depth; with depth 19 to 21% → 0.03 to 2.9%, §16.7.4; 15 ms shorter to publish). The images are the same as deferred (bit for bit).
- In lockstep, split is the same or a little slower (−0 to −12% between medians). So it cannot be said to be "better in every case".
- Default: for cad_backhoe, cad_dozer and cad_truck, the bridge's `auto` is **split in realtime and deferred in lockstep** (`SITE_RENDER_MODES` is split by mode). Images and stamps are the same, so training records (lockstep) do not change. The dependency on Genesis 1.5.0 internals (`RasterizerContext.update`) enters the realtime default path (when upgrading Genesis, check with the freeze test in `tests/test_site_split_render.py`).
- Not measured: cad_dozer, cad_truck, 2 or more cameras, resolutions other than 640×360, native Linux, CycloneDDS, realtime with periods of 2 to 3 ticks (50 and 33.3 Hz) (readback on the tick after rendering; for periods of 1 and 2 ticks, only the order, flush and reset were checked in host tests). The bridge's `camera_hz` accepts only values that divide the physics rate (30 Hz is rejected). When `SiteConfig` is used directly, the period is truncated to `physics_hz // camera_hz` ticks (30 Hz becomes 3 ticks = 33.3 Hz).

#### 16.7.4 Moving the depth readback one tick earlier

To reduce the realtime overruns with depth that remain in §16.7.3 (on readback ticks), split divides the readback in two when there is a depth camera: the color and depth blit and the depth readback (`deferred_readback.prefetch_depth`) are done on the tick before readback (k + 3 at 20 Hz), and k + 4 reads only color. Images, stamps and frame counts do not change (`tests/test_site_split_render.py`, bit for bit the same as deferred; flush and reset right after reading depth were also checked). Without depth, and with `deferred`, nothing changes.

- realtime overruns (split with depth): 0.03 to 0.24% for kinematic and 1.2 to 2.9% for dynamic. No depth was missing.
- Most of the readback time is the transfer from the GPU (`glReadPixels`). Waiting for the GPU takes 0.2 to 0.7 ms per frame.
- Part of the reason why split is a little slower in lockstep is that the GL context changes hands twice per frame (3 times with depth, once with deferred). The lockstep default is deferred.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §16.7.4.

## 17. LiDAR and the sensors of cad_backhoe, cad_dozer, cad_truck

The point cloud format, time conventions and frame names are provisional until agreed with the real-machine integrator.

### 17.1 How to run

```bash
# Wheel loader, lockstep, roof LiDAR (ros2-mio because coaria_io_msgs is needed)
scripts/ros2_machine_io.sh shell                       # then, inside it:
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_wl --mode ros2_lockstep \
    --lidars roof --lidar-hz 10 --lidar-pattern generic16 --publish-tf-static
# cad_backhoe: camera and LiDAR (render_mode auto is split in realtime and deferred in lockstep)
... --model cad_backhoe --joint-converter sample_skid_drive --cameras ego --lidars roof
```

- `--lidars`: names in `LIDAR_MOUNTS` (`roof`; only cad_wl also has a second one, `rear`, with `--lidars roof,rear`). Supported: cad_wl, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck (local models are not supported).
- `--lidar-hz`: divides the physics rate and is 10 or less (the scan rate of a 3D LiDAR is at most 10 Hz; default 10). `--lidar-pattern`: `generic16` (16 ch, −15 to 15°, 1024 horizontal, 0.5 to 100 m, default) or `generic32` (32 ch, −22.5 to 22.5°).
- `--frontend cpp` rejects LiDAR (exit 2). Multiple machines (fleet) are out of scope.

### 17.2 Topics

| Name | Type | QoS |
|---|---|---|
| `/<m>/sensors/lidar/<name>` | `sensor_msgs/PointCloud2` (float32 x y z intensity, 16 bytes/point, height 1, unordered, `frame_id = lidar_<name>`; with `--lidar-fields xyzirt`, ring and time are added for 22 bytes/point) | realtime: best effort, keep last 1. lockstep: reliable, depth = 2 × the number of point clouds in the largest step |
| `/<m>/sensors/lidar/<name>/frame_info` | `coaria_io_msgs/SensorFrameInfo` (sequence per epoch) | Same as above |
| `/<m>/sensors/sync` | `coaria_io_msgs/SensorSync` | lockstep. The totals include `lidar_<name>` (published even without cameras) |

- The stamp is **the simulation time of the tick on which the scan was fired** (acquisition time). Points are in the LiDAR frame (REP-103). intensity is a model of incidence angle and distance only (0 to 1; material labels are not used).
- Mounts (`coaria.robots.lidar_mounts`; all are assumed values set from the dimensions of the public models, not real-machine mounts): `roof` on each machine type is 0.15 m above the cab roof, horizontal. The `rear` of cad_wl is at the rear end of the rear frame, (-1.9, 0, 1.25) from the base link (center of the rear axle), horizontal. It sits behind the rear end of the hood (x -1.7, height 1.16), on a virtual stand 0.65 m above the top of the counterweight (0.6) (2.05 m above the ground). It was set by casting vertical rays on the public mesh. As an example of two LiDARs, the example remap table `wl_example_names` remaps `roof` to `/wl/top_lidar/cloud` and `rear` to `/wl/back_lidar/cloud` (opt-in; the names are generic examples and provisional; docs/machine_io.md §7.3). The frames stay `lidar_roof` and `lidar_rear`. The two scan in their own workers (in lockstep, one after the other in the physics thread), and `lidar_roof` and `lidar_rear` appear separately in the sync marker.
- `--publish-tf-static`: for the wheel loader, `rear_body` → `lidar_roof` (about (1.05, 0, 3.57) for cad_wl; the `rear` of cad_wl is `rear_body` → `lidar_rear` (-1.9, 0, 2.05)); for cad_backhoe, `swing_link` → `lidar_roof` (0.35, 0.40, 1.94); for cad_dozer and cad_truck, `base_link` → `lidar_roof`. These go into the same single message as the camera. Connecting `swing_link` of cad_backhoe to `base_link` needs `joint_states` and the URDF.
- `bridge_status` reports LiDAR counts (published, skipped, drain/reset dropped, stale) and `lidar_fields`.
- **`--lidar-fields xyzi|xyzirt`** (provisional; the default `xyzi` is 16 bytes/point): `xyzirt` appends, Velodyne-style, after x y z intensity (float32, offsets 0 / 4 / 8 / 12 unchanged), `ring` (UINT16, offset 16, the pattern's channel number 0 to channels−1, in order of increasing elevation) and `time` (FLOAT32, offset 18, seconds from `header.stamp` = the start of the scan), packed to a `point_step` of 22. `time` = azimuth index k (counterclockwise from +x) / n_azimuth × (1 / lidar_hz). **The whole scan is fired from one pose**, so `time` is a nominal value, and the machine's motion during rotation (motion skew) is not in the points (deskewing changes nothing). Readers are `sc.pointcloud2_points` / `sc.pointcloud2_ring_time` (they check both formats). Provisional until agreed with the real-machine integrator (including the azimuth direction, time origin and packing).
- **`--lidar-objects off|scene|all`** (opt-in, Genesis only; the default `off` is terrain only): `scene` adds rigid grains (spheres of equal volume) and, with the wheel loader's `--scenario truck_loading`, the truck (chassis, cab, bed, and the height field of the payload in the bed); `all` also adds the links of the own machine. The machine and the truck are hit as the same display (visual) triangle meshes as rendering (below). On LiDAR ticks, the physics thread takes a pose snapshot and returns the nearer of terrain and objects. As on a real machine, the own machine appears and hides part of the ground, and objects closer than rmin (0.5 m) block the beam. The poses are only for rendering and do not enter the Observation. `bridge_status` reports `lidar_objects` and `lidar_objects_ms_mean`. Mock rejects it.
- **Machine and truck meshes** (with `--lidar-objects scene|all`): the own machine's links and the truck are hit with the same display (visual) triangle meshes as rendering (cylinders and rods without collision also appear, the inside of the bucket is empty, wheels are round). The ray casting uses numba (declared in `[sim]` as `numba==0.68.1`; images such as `coaria:ros2-genesis` install `[sim]`). If numba cannot be imported, it computes with NumPy and shows one warning. With NumPy one scan takes 85 to 485 ms, which does not fit 10 Hz ([lidar_viz.md](lidar_viz.md) §5.3). `COARIA_LIDAR_MESH_KERNEL=numpy` forces NumPy. `bridge_status` reports `lidar_mesh_kernel` (when `--lidar-objects` is not `off`).

### 17.3 When and where to fire

- Scans are fired on ticks where `tick % (physics_hz / lidar_hz) == 0`. The rays are marched by a numba kernel, which gives the same distances as the NumPy one that is used without numba (`terrain/raycast.py`).
- lockstep: the scan is done **in the physics thread within that tick** (`LidarWorker(inline=True)`, no separate thread). No scan is dropped. The point cloud is handed over in that tick's `step`, so the scan on the last tick of a step is also in that step's sync marker. No LiDAR point clouds remain in the tail on reset or stop (`lidar_tail_published` is 0).
- realtime: a separate thread. The physics thread only hands over a copy of the heights and the pose (0.07 to 0.15 ms each time). If the worker is busy, that tick is skipped and counted (`lidar_skipped`). Physics does not wait.
- Reset and stop: wait for the running scan (realtime), publish it with its epoch, and then publish the sync marker. The t = 0 scan right after a reset is not fired.
- `lidar_capture_ms_mean` in `bridge_status` / `lidar_stats` (one LiDAR tick in the physics thread; includes the scan in lockstep) and `lidar_scan_ms_mean` (wall time of one scan).
- Model: the terrain surface is the bilinear interpolation of the cell-centre heights (the same surface as the display mesh), and the grid sides are solid. A ray that leaves the grid without a hit returns from the flat ground plane outside the grid (`ground_level`), so no phantom walls appear. Beams blocked closer than `rmin` return no point. intensity = clip(cos(incidence), 0, 1) × min(1, (10 m / r)²). Range noise is 0 by default (deterministic); `noise_std` with an `rng` adds normal noise. The mount's `rpy_deg` is R = Rz·Ry·Rx (as for URDF and the cameras).

**What is not seen** (known limitations): by default (`--lidar-objects off`), the machine itself and other machines, the truck bed and payload, rigid grains, and overhangs. Outside the terrain grid there is only flat ground (`ground_level`). With `scene` / `all`, the truck, payload, grains and the own machine appear. The machine and truck are the same triangles as rendering, grains are spheres, and the payload is a height field. Other machines, overhangs and particles are not seen. Genesis's `Raycaster` does not hit the T0 terrain, so it is not used.

### 17.4 Cameras, `joint_states` and reset of cad_backhoe, cad_dozer, cad_truck

- Cameras: `--cameras ego` and so on (`SiteSimulator` presets). These machines have no render worker in a separate process, so rendering is in the physics thread. For them, the bridge's `auto` (default) is `split` in realtime (vis, rendering and readback on separate ticks, §16.7.3) and `deferred` in lockstep (readback moved to the next camera tick). Images and stamps are the same. `--render-mode deferred` / `split` fixes the mode. `sync` is lockstep only. `/tf_static` is for ego only (`swing_link` or `base_link` → `camera_ego_optical`).
- `joint_states`: work joints only (for cad_backhoe, `swing_joint`, `boom_joint`, `arm_joint`, `bucket_joint`). Travel is `<drive>_velocity` in `feedback`. These are the true joint angles of the simulation, not a substitute for real-machine sensors. Stop them with `--no-joint-states`.
- Reset: `/<m>/reset` is available. epoch + 1, `/clock` 0, images and point clouds of the previous epoch are not published. A reset renders one image at t = 0.
- Putting only a LiDAR on a kinematic machine does not build a Genesis scene (connect 0.0 s; 6.9 s with a camera).

### 17.5 Tests

| File | Where | Content |
|---|---|---|
| `tests/test_lidar_raycast.py`, `test_lidar_model.py`, `test_lidar_worker.py` | Host | Comparison with brute force, sides, rmin, the plane outside the grid (no phantom walls), patterns, mounts, worker wait, skip and reset, inline (lockstep) scans |
| `tests/test_lidar_backends.py`, `test_site_camera_drain.py` | Host (Genesis) | LiDAR interfaces of the wheel loader and cad_backhoe, cad_dozer and cad_truck, handoff of their cameras, reset, inline and threaded lockstep point clouds are bit for bit identical. Objects: cad_backhoe sees its own boom and bucket, cad_wl sees its raised bucket and the truck (meshes), the mesh poses match the drawn Genesis links |
| `tests/test_ros2_lidar.py`, `test_ros2_lidar_buffers.py` | `coaria:ros2-mio` (Mock) | Topics, QoS, sync marker, tail, reset, rejection of `cpp`, PointCloud2 layout (default 16 bytes; 22 bytes for `xyzirt` with ring and time) |
| `tests/test_lidar_objects.py` | Host | Objects (`--lidar-objects`): rays against boxes, spheres and bounded height fields, coarse culling matches brute force, nearer of terrain and objects, bit for bit identical without objects, rmin, link poses from the URDF joints |
| `tests/test_ros2_lidar_genesis.py` | `coaria:ros2-mio` (Genesis) | All scans in cad_wl lockstep (stamp intervals, sequence, sync counts), plane fit, `/tf_static`, reset. Newest first in realtime. `xyzirt` ring and time match the point directions. With `--lidar-objects all` in the loading layout, the truck appears (not with `off`) |
| `tests/test_ros2_topic_map_genesis.py` | `coaria:ros2-mio` (Genesis) | The two LiDARs of cad_wl (`roof`, `rear`) and `cad_wl_multi_sensor` under the remap table `wl_example_names`. Both point clouds arrive at the names in the example table, the stamps are acquisition times, the frame_ids differ, the flat-ground height matches the mount, and `lidar_rear` in `/tf_static` |
| `tests/test_ros2_site_sensors_genesis.py` | `coaria:ros2-mio` (Genesis) | Cameras, LiDAR, `joint_states`, `/tf_static` and reset of cad_backhoe (dynamic and kinematic). cad_dozer and cad_truck with LiDAR only do not build a scene. Sensor suites of these machines: counts of all sensors, GNSS and encoder errors, no self-transform in /tf_static, counts restart per epoch on reset |

The cameras in the e2e tests ran with llvmpipe (without `--wsl-gpu`).

### 17.6 Measurement (3 runs each, rough guide)

- cad_backhoe with the LiDAR (generic16) kept RTF 1.000 in realtime, with 0 to 1 overruns.
- In lockstep the RTF fell by 20 to 21% (kinematic) and 8 to 9% (dynamic) compared with no LiDAR.
- `--lidar-objects all` was not measured through the bridge. The values on the direct path are in [lidar_viz.md](lidar_viz.md) §5.3.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §17.6.

## 18. Depth images

Depth is optional per camera, and by default nothing changes (neither the topics nor how rendering is called).

### 18.1 How to run

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep \
    --cameras ego --depth-cameras ego --camera-res 640x360
```

| Option | Default | Meaning |
|---|---|---|
| `--depth-cameras` | none | Comma-separated. A subset of `--cameras` (otherwise exit code 2). Mock is synthetic (1 m + tick × 0.01 m; the top quarter of rows is +inf) |

- Both the wheel loader (`--render-mode auto` = render worker, `sync`) and cad_backhoe, cad_dozer and cad_truck (`auto` = split in realtime and deferred readback in lockstep, `sync`).
- Only with the rasterizer and supersample 1 (`fast`, `balanced`). The ray tracer and supersample overrides are rejected (fail closed).

### 18.2 Topics and values

| Name | Type | QoS |
|---|---|---|
| `/<m>/sensors/camera/<cam>/depth` | `sensor_msgs/Image` (32FC1, step = 4 × width, little endian) | Same as `image_raw` of the same camera |

- The header is the same as `image_raw` of the same camera (stamp = **acquisition time**, frame_id = `camera_<cam>_optical`). `camera_info` and `frame_info` (epoch, sequence) are once per frame, shared by depth and color. The counts in `sensors/sync` also stay the color frame count (the depth frame count is the same).
- Values: m, **distance along the optical axis (z, REP-118)**. Not the ray length (ray length = z × |K⁻¹[u+0.5, v+0.5, 1]|). Pixels where nothing is drawn (nothing up to the far plane at 600 m) are **+inf**. NaN is not used. The near plane is 0.1 m. When there is scenery (`scenery`), rays hit the distant scenery surface, so +inf may hardly appear.
- Unlike the height-field LiDAR, everything rendered appears (the machine itself, the bucket, the truck, rocks, scenery).
- The camera model (noise, blur, vignetting, JPEG) is not applied. Depth sensor noise and dropouts are not modeled either (add them downstream).

### 18.3 Handoff

- Depth is read in the same rendering and the same readback as color (in Genesis 1.5.0 there is no extra draw; a depth buffer blit, `glReadPixels` and linearization are added). With deferred, depth is also read on the next camera tick.
- The backend's `drain_frames()` puts the depth (encoding `32FC1`) with the same name, stamp and frame_id right after the color `SensorFrame`. It is not put into `observe().sensors`. The bridge's `CameraOut` attaches it to the color item and publishes `depth` right after the color. Counts: `depth_published`, `depth_missing` (color without depth), `depth_orphaned` (color was dropped and only depth came), `depth_convert_ms_mean`, `depth_publish_ms_mean` in `bridge_status`. In lockstep, `depth_missing` or `depth_orphaned` leads to ERROR.
- Copies (not zero-copy): Genesis depth → new float32 array (`depth_from_render`, always a copy) → (the wheel loader's render worker: shared memory → new array in `poll()`) → `Image.data` (once) → rclpy serialization.

### 18.4 Tests

| File | Where | Content |
|---|---|---|
| `tests/test_depth_camera.py` | Host and container | Conversion (float32 copy, +inf, no NaN, unchanged even if the buffer is reused), rejections, `BridgeConfig` checks, `CameraOut` pairing (counts of drops and missing), Mock handoff, `CameraPipeline` / `CameraFrames` (fake camera), round trip of 32FC1 messages |
| `tests/test_ros2_sensors.py` (the 7 depth tests) | `coaria:ros2-mio` (Mock) | No loss of 21 frames in lockstep with 1 tick × 100 and 100 ticks × 1, header same as `image_raw` and `camera_info`, values, realtime. With a Mock that drops depth or color from the drain, lockstep sets `bridge_status` to ERROR (`depth_missing` / `depth_orphaned` > 0), and realtime only counts without ERROR |
| `tests/test_genesis_depth_camera.py` | Host (Genesis) | Same depth with sync / deferred / async on cad_wl (bit for bit, 10 of 10), right after color, separate arrays. Match with ray computation against the T0 height field (`tests/depth_geometry.py`). sync and deferred on cad_backhoe (5 of 5) and geometry |
| `tests/test_ros2_sensors_genesis.py` (the depth test) | `coaria:ros2-mio` (Genesis, `--wsl-gpu`) | cad_wl flat ground, lockstep, async worker: header, `camera_info` and `frame_info` the same, match with the height field, same depth as the direct path (10 of 10) |
| `tests/test_ros2_site_sensors_genesis.py` (the depth test) | Same as above | cad_backhoe kinematic, deferred: header the same, match with the height field |

Geometry check: the camera pose and terrain are read from the simulator on the test side (they are not published). Among pixels that hit the terrain, the fraction with |depth − ray computation| ≤ 0.15 m + 3% (`match`) and the fraction farther than that (`behind`, seeing past the terrain) are counted. The machine and rocks appear in front, so they are `nearer`.

Result of the geometry check (one run each without Docker and in the container): cad_backhoe ego `match` 0.92, `behind` 0.

### 18.5 Measurement (3 runs each, same session, rough guide)

- For kinematic cad_backhoe (`deferred`), depth lowered the lockstep RTF by 24% on average.
- **When you use depth in realtime, avoid `--render-mode deferred`**: 18.8 to 19.5% of the ticks overrun. With the default `split` it is 0.03 to 2.9% (§16.7.4). No depth is lost in lockstep.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §18.5.

### 18.6 Not verified

- Breakdown of the depth readback (GPU wait, D3D12 conversion, numba linearization, copies). Native Linux. 100 Hz commands. Two cameras. CycloneDDS.
- A depth sensor model (noise, dropouts, minimum distance), supersample and the ray tracer, depth in `observe().sensors`, `genesis_fleet` and the C++ frontend, `compressedDepth`.

## 19. Standard-message teleop sample

The bridge's command (`MachineCommand`) carries a stamp, an epoch, a sequence and an expiry (§5). That is hard to type with `ros2 topic pub`. The sample relay `coaria.adapters.ros2.samples.simple_teleop` takes standard messages and makes the command. It is a sample to copy: replace it with your own input device, controller or signal.

```
ros2 topic pub ─/<ns>/cmd_vel (Twist)──────────┐
               ─/<ns>/joint_cmd (JointState)───┤ relay ─/<ns>/command (MachineCommand, 20 Hz)─▶ SIM bridge
                                               └◀─/<ns>/feedback (epoch, sim time, schema)──── (--joint-converter)
```

### 19.1 How to run

| Command | What it does |
|---|---|
| `scripts/ros2_simple_teleop.sh up <model> [bridge args]` | Starts the Genesis bridge (`ros2_realtime`, RTF 1, CPU, the model's sample converter) and the relay in the background, and waits until the bridge is ready. `<model>`: `cad_wl`, `cad_backhoe`, `cad_backhoe20`, `cad_dozer`, `cad_truck`, or a machine package name with `COARIA_MACHINE_DIR=<directory>` ([extending/tutorial_own_machine.md](extending/tutorial_own_machine.md)). Extra arguments go to the bridge (e.g. `--motion dynamic`, `--scenario flat`, `--grains 0`) |
| `scripts/ros2_simple_teleop.sh up --viewer [--wsl-gpu] <model> [bridge args]` | The same, with the Genesis viewer window (§19.5) |
| `scripts/ros2_simple_teleop.sh shell` | bash with ROS sourced, in the bridge's network and IPC namespace (for `ros2 topic pub` / `echo`) |
| `scripts/ros2_simple_teleop.sh pub <args>` | One `ros2 topic pub <args>` in that network |
| `scripts/ros2_simple_teleop.sh logs [bridge\|relay]` | Logs (follow) |
| `scripts/ros2_simple_teleop.sh down` | Stops the containers |
| `scripts/ros2_simple_teleop.sh test [pytest args]` | Tests in the container (§19.4) |

- Image `coaria:ros2-genesis` (§12.2). Compose file `docker/compose.ros2-simple-teleop.yaml` (project `coaria-simple-teleop`). As in §2: no network (`network_mode: none`), SIM domain 42, `assets/` hidden except the public `assets/models`.
- By hand, inside `scripts/ros2_docker.sh shell-genesis`:

```bash
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_dozer --machine dozer \
  --mode ros2_realtime --joint-converter sample_skid_drive &
python3 -m coaria.adapters.ros2.samples.simple_teleop --model cad_dozer
```

### 19.2 Topics and mapping

| topic | Type | Content |
|---|---|---|
| `/<ns>/cmd_vel` (in) | `geometry_msgs/Twist` | `linear.x`: travel speed (m/s, forward positive). `angular.z` (rad/s, left positive): see the table below |
| `/<ns>/joint_cmd` (in) | `sensor_msgs/JointState` | `name` + `velocity` (rad/s). URDF joint names, or the converter's channel names. `position` and `effort` are ignored. One velocity per name is required |
| `/<ns>/feedback` (in) | `coaria_msgs/MachineFeedback` | Epoch, clock domain, simulation time, schema id, last accepted sequence |
| `/<ns>/command` (out) | `coaria_msgs/MachineCommand` | The converter's schema (`sample_wl_drive/0.1` or `sample_skid_drive/0.1`), all channels in schema order |

| Model | `<ns>` | Bridge converter | `angular.z` | `joint_cmd` joints |
|---|---|---|---|---|
| cad_wl | `wheel_loader` | `sample_wl_drive` | Articulation rate (the steering joint) | `articulation_joint`, `boom_joint`, `bucket_joint` |
| cad_backhoe, cad_backhoe20 | `backhoe` | `sample_skid_drive` | Yaw rate (left / right tracks) | `swing_joint`, `boom_joint`, `arm_joint`, `bucket_joint` |
| cad_dozer | `dozer` | `sample_skid_drive` | Yaw rate (left / right tracks) | `blade_lift_joint`, `blade_tilt_joint` |
| cad_truck | `truck` | `sample_skid_drive` | Yaw rate (left / right wheels) | `bed_joint` (negative raises the bed) |

- The relay reads the channel names and ranges from the converter itself (`teleop_mapping.teleop_converter`: the same `load_converter` and `MachineInfo` as the bridge, built from the machine descriptions without the simulator). It does not hard-code limits.
- cad_wl has no direct yaw-rate input, so `angular.z` drives the articulation rate. A yaw-rate loop around it is the developer's controller.
- cad_truck: the joint command has no steering input, so the sample drives the 6 wheels left / right at different speeds (skid steering, `sample_skid_drive`). The wheels slip when turning.
- With `--converter identity` (and the bridge's `--joint-converter identity`), `joint_cmd` takes every joint, wheels and tracks included (rad/s). `cmd_vel` is then ignored with a warning.

### 19.3 Rate, timeout, range

- The relay publishes at 20 Hz (`--rate`) on the steady clock. The stamp is the latest feedback time (simulation time). The command is valid for 0.3 s of simulation time (`--ttl`). The sequence is above both its own last one and the feedback's `last_sequence` (a restarted relay is not rejected).
- Each channel times out on its own 0.5 s (`--timeout`, the relay's monotonic clock) after its last message, and goes back to 0. So stopping `ros2 topic pub` stops the drives and holds the joints. When no input is active, the relay keeps sending zeros.
- Out-of-range values: the bridge rejects them (§16.3; it never clamps). The relay clamps them to the converter's range instead and logs a warning (at most every 2 s). This keeps `ros2 topic pub` with a too-large value working at the limit.
- The relay sends nothing until a feedback arrives in the `sim` clock domain with the expected schema id, and a newer one after it (the first one can be the latched feedback of the bridge start, whose stamp is old). It also stops sending when no feedback arrived for 1 s.
- realtime only. In lockstep the client drives the `step` service (§6).
- Rejections reported by the bridge (`commands_rejected`, `last_reject_reason`) are logged by the relay.
- `ros2 topic echo /<ns>/feedback` may print "A message was lost!!!" between messages: feedback is published every tick (100 Hz) with keep last 1 (§3), and the CLI skips samples. The relay keeps only the latest one and is not affected.

### 19.4 Tests and what was checked

- Host: `tests/test_simple_teleop_mapping.py` (no ROS, no Genesis): the relay builds the same joint schema as the backend, the mapping per machine, per-channel timeout, clamping (clamped values pass the bridge's range check), invalid inputs, sequence, the compose file's isolation.
- Docker (`coaria:ros2-genesis`, CPU, Fast DDS): `scripts/ros2_simple_teleop.sh test` runs the host tests and `tests/test_ros2_simple_teleop.py`. For each of cad_wl, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck (bridge in-process, `ros2_realtime`, motion model as the bridge default: dynamic), a test node publishes only `Twist` and `JointState` at 10 Hz.

| Machine | `cmd_vel` 0.8 m/s, 3 s → drive speed | 1.5 s after the last message | `joint_cmd` 2 s | After the timeout (1 s apart) |
|---|---|---|---|---|
| cad_wl | 0.800 m/s | −0.002 m/s | `boom_joint` 0.2 rad/s: 0.000 → 0.399 rad | 0.480 → 0.480 rad |
| cad_backhoe | 0.800 m/s | 0.000 m/s | `swing_joint` 0.3: 0.000 → 0.594 | 0.720 → 0.720 |
| cad_backhoe20 | 0.800 m/s | 0.000 m/s | `swing_joint` 0.3: 0.000 → 0.591 | 0.720 → 0.720 |
| cad_dozer | 0.800 m/s | 0.000 m/s | `blade_lift_joint` 0.1: −0.300 → −0.103 | −0.060 → −0.060 |
| cad_truck | 0.800 m/s | 0.000 m/s | `bed_joint` −0.15: 0.000 → −0.297 | −0.360 → −0.360 |

- Drive speed: the mean wheel / track encoder speed × radius. Rejected commands: 0 in every run. A `Twist` of 100 m/s on cad_backhoe was applied at the range limit, not rejected (`test_teleop_clamps_instead_of_being_rejected`).
- The joint keeps moving a little after the last message (0.04 to 0.13 rad here): up to 0.5 s of timeout plus the time the messages and commands take.
- Through the launcher (`up`, then the real `ros2 topic pub -t 40 -r 10` from the `shell` service, feedback read by a node in the same network): every machine drove with `linear.x 0.8, angular.z 0.1` (left track / wheel slower than the right), stopped 1.5 s after the publisher stopped, and moved the joint with `joint_cmd`. cad_wl bridge in that run: 10 overruns and 1 resync in 4787 ticks (step max 183 ms); the others 0. In some of these runs (cad_backhoe, cad_backhoe20, cad_truck) the bridge rejected exactly one early command as expired (`seq 2`). The relay logs it, and every later command was accepted. A check that started the relay 83 times with these three machines saw no rejection. The cause is not known.

### 19.5 Watching the simulation in the Genesis viewer (`--viewer`)

```bash
scripts/ros2_simple_teleop.sh up --viewer cad_backhoe             # software OpenGL (Mesa llvmpipe)
scripts/ros2_simple_teleop.sh up --viewer --wsl-gpu cad_backhoe   # WSL2: GPU OpenGL (Mesa D3D12)
```

- The bridge option `--viewer` (`BridgeConfig.viewer`, off by default) opens the Genesis interactive viewer window of the hosted machine: cad_wl and the other machines (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck, machine packages). Then drive it with `ros2 topic pub` from `shell` as usual. Closing the window stops the bridge (then `down`).
- The viewer draws on the physics thread (as `scripts/run_site.py --viewer`), so the RTF may drop. Genesis' own real-time pacing of the viewer is off in the bridge (the bridge paces the physics itself).
- Refused: with the Mock backend, with `--cameras` (the camera render modes of the bridge render offscreen), with `--frontend cpp`. lockstep is accepted but not verified.
- `up --viewer` refuses to start when `DISPLAY` is not set on the host. It connects the display to the bridge container only; the network stays `none` and the ROS domain SIM 42:

| Override (added by the script) | When | What |
|---|---|---|
| `docker/compose.ros2-simple-teleop.viewer.yaml` | always with `--viewer` | `/tmp/.X11-unix` (read-only), `DISPLAY` |
| `docker/compose.ros2-simple-teleop.viewer.xauth.yaml` | `$XAUTHORITY` or `~/.Xauthority` exists | the Xauthority file (read-only), `XAUTHORITY` |
| `docker/compose.ros2-simple-teleop.viewer.wslg.yaml` | WSL2 (`/mnt/wslg` exists) | `/mnt/wslg` (read-only), `WAYLAND_DISPLAY`, `XDG_RUNTIME_DIR` |
| `docker/compose.ros2-simple-teleop.viewer.wsl-gpu.yaml` | `--wsl-gpu` (WSL2 only) | `/usr/lib/wsl` (read-only), `/dev/dxg`, `GALLIUM_DRIVER=d3d12` (as `docker/compose.wsl.yaml`) |

- OpenGL: the image already has Mesa (GLX, llvmpipe, D3D12); no image change. Without `--wsl-gpu` the window is drawn by llvmpipe on the CPU.
- Verified on WSL2 (WSLg) only. On native Linux with X11 the generic part should work (the X server may need `xhost +local:` or an Xauthority file) but was not tested. GPU OpenGL on native Linux (NVIDIA container toolkit) is not set up: software OpenGL there.

Checked (WSL2, single runs): the window opened without GL errors, and `ros2 topic pub` moved the machine.

- With llvmpipe (without `--wsl-gpu`) the RTF stayed below 1 in most windows. On WSL2, use `--wsl-gpu` (RTF almost 1.00).
- For cad_wl with the viewer, the first command took one step of 2.5 s.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §19.5.

### 19.6 Not verified

- lockstep (not supported by the relay), `--frontend cpp`, `--converter identity` over ROS (unit tests only), the dynamic motion model of cad_backhoe / cad_dozer / cad_truck with the relay.
- Viewing camera images while teleoperating (`--cameras` can be passed to the bridge; not together with `--viewer`).
- `--viewer` on native Linux X11, in lockstep, with LiDAR, and with machine packages.
- Joysticks and other input devices (`joy` → `Twist` is the user's node).

## 20. Several machines on one bridge (scene bridge)

One bridge hosts a whole scene: any number of machines on one terrain with one clock, each with topics under its own name. The machines come from a configuration file with `layout = "free"` ([manual.md](manual.md) §4.5).

### 20.1 How to run

```bash
scripts/ros2_docker.sh build-genesis    # the image needs the services SceneStep and SceneReset
scripts/ros2_docker.sh shell-genesis
# inside the container
python3 -m coaria.adapters.ros2.scene_bridge --config configs/sim/free_scene.toml
python3 -m coaria.adapters.ros2.scene_bridge --config configs/sim/free_scene.toml --mode ros2_lockstep
```

- `--motion`, `--resistance`, `--relaxation`, `--pile-soil`, `--swell`, `--firm-cohesion`, `--firm-angle`, `--dig-area`, `--ground-soil`, `--pit-entry`, `--dig-ramp`, `--track-support`, `--ground-grip`, `--actuators`, `--material`, `--grains`, `--cell` and `--machine-file` override the file. The dynamic motion model is the default.
- `--backend mock` keeps the names of the machines but has no physics: two joints and two drives each.
- `[run]` and `args` of the file are skipped with one line, without cameras and viewer also `world.field`, `world.scenery` and `[render]`.
- `configs/sim/trench_loading.toml` starts the excavator and the dump truck at the ground that can be dug. The bridge does not dig by itself: the motion of `--policy trench` belongs to `run_scene.py`. No topic gives the depth of the trench or the load of the truck.
- `configs/sim/pit_entry.toml` starts a bulldozer and a wheel loader in front of a pit with ramps. Any machine can go down into it. The motion of `--policy pit` belongs to `run_scene.py`.
- `--rtf`, `--no-clock`, `--no-joint-states` and `--status-period` are as in the bridge of one machine.
- A machine cannot be called `sim`, and its name cannot contain `__` or end with `_`.

### 20.2 Topics and services

| Name | Type | Direction | Content |
|---|---|---|---|
| `/<name>/command` | `coaria_msgs/msg/MachineCommand` | Subscribe | Joint-level inputs, schema `<model>_joints/0.1` (§16.3), also for a wheel loader |
| `/<name>/feedback` | `coaria_msgs/msg/MachineFeedback` | Publish | Joint and wheel / track encoder values, command state and command counters of this machine |
| `/<name>/joint_states` | `sensor_msgs/msg/JointState` | Publish | The work joints |
| `/clock` | `rosgraph_msgs/msg/Clock` | Publish | The one simulation time of all machines |
| `/sim/step` | `coaria_msgs/srv/SceneStep` | Service | lockstep only. Steps all machines |
| `/sim/reset` | `coaria_msgs/srv/SceneReset` | Service | Both modes. Resets the whole scene |
| `/sim/bridge_status` | `diagnostic_msgs/msg/DiagnosticStatus` | Publish | State of the bridge, RTF, overruns |

The QoS is that of §3. The rules for time, epoch and expiry (§5) hold for every machine separately: a command that is refused or expires concerns its own machine only.

### 20.3 Sensors

Cameras, LiDARs and sensor suites are set for each machine. LiDARs (`lidars`) and suites (`sensor_suite`) come from the file ([manual.md](manual.md) §4.5), cameras from `render.cameras` or `--cameras`:

```bash
scripts/ros2_machine_io.sh build         # image coaria:ros2-mio, on top of coaria:ros2-genesis
scripts/ros2_machine_io.sh shell
# inside the container
python3 -m coaria.adapters.ros2.scene_bridge --config my_scene.toml --cameras ego_loader_1,ego_digger_1
```

| Name | Type | Content |
|---|---|---|
| `/<name>/sensors/camera/ego/image_raw`, `camera_info`, `frame_info` | as in §15 | Camera on the machine |
| `/<name>/sensors/lidar/<mount>`, `/<name>/sensors/lidar/<mount>/frame_info` | as in §17 | LiDAR |
| `/<name>/sensors/<kind>/<sensor>` | as in [machine_io.md](machine_io.md) §7 | GNSS, IMU, encoders and speeds of the suite |
| `/<name>/machine_io/info` | `coaria_io_msgs/msg/MachineIoInfo` | Which suite the machine has |
| `/<name>/machine_io/status` | `diagnostic_msgs/msg/DiagnosticStatus` | Counters of the suite: acquired and dropped frames of each sensor, and the total published |
| `/<name>/machine_io/sensor_sync`, without a suite `/<name>/sensors/sync` | `coaria_io_msgs/msg/SensorSync` | lockstep only. Number of frames of each sensor so far |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | With `--publish-tf-static`: the mounts |

- The messages are in `coaria_io_msgs`. The image `coaria:ros2-genesis` does not have it; there the bridge runs only without sensors.
- `frame_id` starts with the name of the machine, for example `loader_1/lidar_roof`, so that two machines of one model stay apart.
- Only cameras on the machines (`ego_<name>`) are published. The others in the file (`overview`, `top`, `follow_<name>`) are skipped with one line.
- `--camera-res`, `--camera-hz`, `--render-quality`, `--field`, `--no-scenery` and the `--lidar-*` options override the file. The background is drawn only for cameras and the viewer.
- realtime: the physics waits for no image and no scan. The latest image and scan win, and `bridge_status` counts what was replaced or skipped.
- lockstep: no frame is lost. A step of a scene with sensors is limited to 100 ticks.

**Options for images**

- `--depth-cameras ego_digger_1` also publishes `/<name>/sensors/camera/ego/depth` for those of `--cameras` (32FC1, §18). It has the header of its image.
- `--camera-transport jpeg | png | zstd | h264 | hevc` publishes compressed images instead of `image_raw`, for all cameras. The topics and the `--camera-*` options are those of §15.8. In realtime a thread of its own encodes the images of all machines, so that the encoder does not hold back the feedback. The last image before a reset can therefore arrive after the answer of `/sim/reset`; `frame_info` has its `epoch`.

### 20.4 Converters, topic names, viewer

```bash
python3 -m coaria.adapters.ros2.scene_bridge --config configs/sim/free_scene.toml \
  --joint-converter digger_1=sample_skid_drive --joint-converter loader_1=sample_wl_drive
```

- `--joint-converter MACHINE=SPEC`, once per machine, or `joint_converter` of the machine in the file: `/<name>/command` then takes the signal of the converter (§16.4). The other machines still take joint commands. The typed option comes before the file. Genesis backend only.
- `--topic-map TABLE`, once per machine: a remap table ([machine_io.md](machine_io.md) §7.3) renames the topics of the machine that is named like its `namespace`. The bridge does not start with a table without its machine.
- `--viewer` opens the interactive Genesis viewer (§19.5). Not together with cameras.
- `--device cpu | gpu` is what Genesis calculates on (default `cpu`). `--seed` is that of the pictures.

### 20.5 Modes

- realtime: the latest command of every machine wins. The physics does not wait for ROS.
- lockstep: `/sim/step` takes `ticks` and, if wanted, one command per machine (`machines[i]`, `commands[i]`). The answer has the feedback of every machine. With `wait_machines` and `wait_sequences` it first waits for the topic commands of several machines. If a command of the request is refused, or the wait times out, the scene does not step. If the bridge stops or fails during the wait, the request is answered with `success=false` and the reason.
- `/sim/reset` puts the terrain, the piles and every machine back to the start. The time goes back to 0 and the epoch increases by one.
- An error of the simulation stops the whole scene: `bridge_status` turns ERROR and the process ends with 1.

### 20.6 RTF

- `free_scene.toml` (4 machines, no grains, dynamic): 1.66 without ROS, 1.61 in lockstep. realtime is 1.00.
- With a LiDAR and the sensor suite on all 4 machines, realtime is 0.96, slightly short of real time. With them on one machine it is 1.00.
- `lidar_hz` 5 and fewer LiDARs reduce the load.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §20.6.

### 20.7 Not available

- Machine I/O profiles (raw commands) and `--frontend cpp`. They are in the bridge of one machine.
- The layout `fleet`.
