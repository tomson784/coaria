# ROS 2 adapter (SIM bridge)

English | [日本語](ros2.ja.md)

ROS 2 Jazzy (Docker), rclpy 7.1.13. Measurements were made on WSL2 (the environment in [manual.md](manual.md) §2.1); this page gives only the main results. The conditions, tables and commands of the measurements are in [ros2_measurements.md](ros2_measurements.md).

| Document | Content |
|---|---|
| This page | How to use the bridge |
| [ros2_sensors.md](ros2_sensors.md) | Cameras, depth, LiDAR |
| [ros2_internals.md](ros2_internals.md) | Internals, the C++ frontend, tests |
| [ros2_measurements.md](ros2_measurements.md) | Latency and RTF measurement records |

The four documents share one set of section numbers. A number that is missing on this page is in one of the others.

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
| `--no-lockstep-prepare` | | lockstep: do not run the terrain work of the next tick ahead after the response (by default it runs; only effective for Genesis; ros2_internals.md §12.10) |
| `--config` | | Configuration file of the simulator (§12.1) |
| `--model`, `--motion`, `--resistance`, `--relaxation`, `--pile-soil`, `--swell`, `--firm-cohesion`, `--firm-angle`, `--ground-grip`, `--actuators`, `--material`, `--scenario`, `--truck`, `--device`, `--seed`, `--grains`, `--field`, `--no-scenery`, `--plant`, `--cell` | | Genesis only (§12.1). The Mock computes no digging force, but refuses `wedge` for the same machines and motion models as the Genesis backend. |

## 3. Topics and services

The namespace is `/<machine>` (default `/wheel_loader`).

| Name | Type | Direction | QoS |
|---|---|---|---|
| `/<machine>/command` | `coaria_msgs/msg/MachineCommand` | Subscribe | realtime: reliable, keep last 10. lockstep: reliable, keep all |
| `/<machine>/feedback` | `coaria_msgs/msg/MachineFeedback` | Publish | reliable, keep last 1, transient local (late subscribers also receive the latest) |
| `/<machine>/joint_states` | `sensor_msgs/msg/JointState` | Publish | Default (depth 10). For the wheel loader, the angles of `articulation`, `boom`, `bucket`. For cad_backhoe, cad_backhoe20, cad_dozer and cad_truck, the work joints (§17) |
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
| `ticks` | Number of physics ticks to advance (1 or more; at most 100 when sensors are published) |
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
- With Fast DDS (the default of ROS 2), a request sent before the bridge has discovered the client is lost, and no answer ever comes. `wait_for_service` does not exclude this.
  - A client of your own therefore first sends a request with `ticks=0` and repeats it until an answer comes. The bridge refuses it (`success=false`) and nothing steps. `wait_step_answers` in `src/coaria/adapters/ros2/first_call.py` does this for `step` and `/sim/step`; tracker and the controller node use it.
  - Do not repeat a request that steps: if only its answer is late, the simulation steps twice.
  - The first request to `reset` or `/sim/reset` can be lost in the same way, also after `step` has answered. Wait for the answer with a time limit and send the reset again if none comes. If only the answer was late, the simulation is reset twice and the epoch increases by two.

```python
from coaria_msgs.srv import Step

from coaria.adapters.ros2.first_call import wait_step_answers

# node: your node, already added to executor
cli = node.create_client(Step, "/wheel_loader/step")
# the executor runs in this thread; if another thread spins it, pass lambda fut, s: time.sleep(0.001)
if not wait_step_answers(cli, lambda fut, s: executor.spin_until_future_complete(fut, timeout_sec=s), 30.0):
    raise RuntimeError("the step service does not answer")
```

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
- The checks of raise_lower on the bridge with Genesis, and of the dig cycle on a pile (lockstep), are in [ros2_internals.md](ros2_internals.md) §12.4.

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

The ROS 2 tests run in Docker. The commands are in [testing.md](testing.md) §2; what each file covers is in [ros2_internals.md](ros2_internals.md) §10.

## 11. Not verified / not implemented

- Communication performance (B05 to B12 of [DEVELOPMENT_ROADMAP.md](../DEVELOPMENT_ROADMAP.md)): B05, B08 and B09 were measured with Mock (§8). B07 (C++ / SHM) is the experimental `--frontend cpp` (§13). B10 (Zenoh), B11 (RViz) and B12 (MCAP) are not measured. Latency, RTF and bridge overhead with Genesis are in §16.7 (cad_backhoe, cad_dozer, cad_truck) and [rtf_matrix.md](rtf_matrix.md) §9. The wheel loader (cad_wl) values are in §12.5, §12.6, ros2_measurements.md §12.10.1 and ros2_measurements.md §15.7.
- What is not verified for the bridge with Genesis (GPU, rock materials, and so on) is in §12.
- Checking the M4 tracking control on slopes and with a loaded bucket. On the Genesis pile, it was checked that the dig cycle finishes and that the truck loading procedure proceeds to done (it misses the bed; §7).
- A dedicated message for setpoints (currently `wheel_loader_target/0.1` is carried in the generic `MachineCommand`).
- By default, LiDAR sees only the terrain (height field) (with `--lidar-objects`, grains, the truck and the own machine also appear; §17). RGB cameras are in §15, depth in §18; IMU, GNSS, joint encoders and wheel speed can be published when a machine I/O profile is used (§14).
- An identifier for process restarts (future IPC in `interface_contract.md`). The reset service is in §15.
- Communication outside the container (host ROS, another machine). It is closed on purpose.
- Checking on native Linux. It has run only on Docker Desktop on WSL2.
- The message format (arrays of names and values, or fixed fields) has not been agreed with the real-machine integrator.

## 12. Putting the Genesis wheel loader on the bridge

The internals of lockstep (the executor, how clients wait, preparing the next tick ahead) are in [ros2_internals.md](ros2_internals.md) §12.8 to §12.10.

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
| `--grains` | Material default | Number of grains in the rigid grain pool (60 for soil). `0` = height field only. The same applies to `shm_host` (`--frontend cpp`) and the bench (`scripts/bench_ros2_genesis_rtf.py --grains`) |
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

- The shipped files set `cameras`. The bridge needs `coaria:ros2-mio` for cameras (ros2_sensors.md §15.1). In `coaria:ros2-genesis`, add `--cameras=` to start without cameras.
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

- It contains both ROS 2 and Genesis (CPU). The GPU is not passed to the container.
- `outputs/` inside the container is an empty temporary area. Files written there are gone when the container ends.
- By default the only machine models it can see are the public `assets/models`. `COARIA_MACHINE_DIR` adds machine packages (§12.1).
- How it is built and how versions are pinned: [ros2_internals.md](ros2_internals.md) §12.2.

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

### 12.5 Latency measurement (Genesis, 3 runs per condition)

- cad_wl, realtime, 100 Hz commands: p50 3.7 to 11.6 ms, p99 5.0 to 13.1 ms (including the wait of up to 10 ms until the next tick). 0 overruns.
- The provisional target "P99 within 5 ms until the command arrives" is not met.
- The latency of cad_backhoe, cad_dozer and cad_truck is in §16.7.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §12.5.

### 12.6 RTF and bridge overhead (Genesis)

- cad_wl without sensors in realtime kept RTF 1.000 in all 12 runs (0 to 4 overruns).
- The lockstep overhead of the default bridge with the rigid grain pool is 19.7% (100 Hz commands) and 10.9% (50 Hz) (without sensors, ros2_measurements.md §15.7). The target of 10% or less is not met.
- The measuring tool is `scripts/bench_ros2_genesis_rtf.py` (`scripts/ros2_docker.sh rtf-genesis [args]`).
- The current values and the recommended settings are summarized in [rtf_matrix.md](rtf_matrix.md) §9.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §12.6.

### 12.7 Not verified

- Putting the GPU (`--device gpu`) and rock materials (`coarse_rock`) on the bridge.
- Long realtime runs (longer than 30 seconds), native Linux.
- The time breakdown inside the bridge with sensors (the breakdown was measured without sensors).
- With the rigid grain pool, `disconnect` then `connect` again on the same backend does not give the same result as the first connect (in the pile dig, `curl` starts 0.02 s later; with `grain_pool=0` the results match). The cause has not been investigated.
- Sending messages with fixed-length arrays (`sensor_msgs/Imu` and others) from the NumPy 2 venv.
- Pinning the apt dependencies from Ubuntu, pip hash checking.

## 13. C++ ROS frontend (experimental)

An option that runs the ROS side in a separate C++ (rclcpp) process. Select it with `--frontend cpp`. The default is rclpy.

```bash
scripts/ros2_docker.sh shell-genesis      # image coaria:ros2-genesis; run the next command inside it
python3 -m coaria.adapters.ros2.bridge --frontend cpp --mode ros2_lockstep \
    --backend genesis --model cad_wl --spin-us 0
```

- Topics, the `step` service, messages and QoS are the same as with the rclpy bridge. There is no reset service (`/<machine>/reset`).
- When to use it: to speed up lockstep with the wheel loader. The overhead falls from 22.0% to 8.6% with 100 Hz commands and from 12.2% to 4.5% with 50 Hz (height field only, no sensors). For cad_backhoe and cad_dozer it hardly changes as long as the client is in Python.
- Not available (exit code 2): cameras, LiDAR, `--machine-io-profile`, `--sensor-suite`, `--topic-map`, `--viewer`, `--tick-profile`, `--config`, `--field`, `--no-scenery`, `--plant`, `--cell`, `--dig-area` and `--pit-entry`, and `--joint-converter` for the wheel loader.
- How to run it, failure handling, shared memory and tests are in [ros2_internals.md](ros2_internals.md) §13; the measurements are in [ros2_measurements.md](ros2_measurements.md) §12.10.1 and §13.7.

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

```bash
scripts/ros2_docker.sh build-genesis            # once: the base image coaria:ros2-genesis
scripts/ros2_machine_io.sh build                # coaria:ros2-mio
scripts/ros2_machine_io.sh --wsl-gpu shell      # WSL2: render on the GPU
python3 -m coaria.adapters.ros2.bridge --backend genesis --mode ros2_lockstep --cameras ego
```

- Images are published on `/<m>/sensors/camera/<cam>/image_raw`, the intrinsics on `camera_info`.
- lockstep loses no image. One `step` is at most 100 ticks, and an image arrives by the next camera tick.
- realtime prefers the newest image, and some images may not arrive (best effort).
- Options, topics, image compression and which transport to use are in [ros2_sensors.md](ros2_sensors.md) §15.

### 15.4 Reset

`/<m>/reset` (`coaria_msgs/srv/Reset`, `seed` → `success`, `message`, `epoch`, `feedback`).

- realtime: the callback asks the physics thread and waits for it to run at a tick boundary (with `await`, so the executor keeps running). The answer comes when the reset is done. If physics fails or the bridge stops, failure is answered. The command slot is discarded (`commands_flushed`), `backend.reset(seed)` runs, the camera slots are emptied, and the deadline is set to now. `stop()` waits up to 125 s for a thread that is inside a step or a reset (realtime: physics, lockstep: executor), and if it is still running, does not disconnect the backend.
- lockstep: the same mutually exclusive callback group as `step`. After publishing the topics of the previous step and the in-progress image (ros2_sensors.md §15.3), inside the physics lock it discards the command FIFO (and the seen sequence), resets, and publishes the new feedback, `/clock` (0), the reset image (t = 0, sequence 0), and the sync marker.
- The lockstep command topic is bound to the current epoch (no epoch is accepted during a reset). Commands of other epochs are rejected on arrival, and their sequence is not counted as "seen". This prevents an old-epoch command (with a large sequence) that the executor takes after the reset from satisfying a `wait_sequence = 0` wait in the new epoch and advancing a tick without a new command.
- After that, commands of the old epoch are rejected. `/clock` returns to 0 (nodes with `use_sim_time` see time going backward).
- `bridge_status` reports `resets`, `commands_flushed`, `reset_service` (`False` in images without `Reset`).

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

- Genesis backend only. Cannot be used together with `--machine-io-profile`. For cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages other than wheel loaders it can also be used with `--frontend cpp` (experimental) (ros2_internals.md §13.7; sensors and `--sensor-suite` are rejected with the C++ frontend; the wheel loader's `--joint-converter` is rejected with the C++ frontend).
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
  - LiDAR and `joint_states` are in §17, cameras in ros2_sensors.md §17.4.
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

- `--tick-profile` (off by default) adds the lateness per tick and the time breakdown to `bridge_status`. It only measures; the bridge behaves the same. It cannot be combined with `--frontend cpp`.
- The items of the breakdown and how they are taken are in [ros2_internals.md](ros2_internals.md) §16.7.2.

**Results**

- The bridge costs about 0.44 to 0.63 ms per step call regardless of the machine. The lighter the tick (kinematic variants), the larger the share.
- In realtime with a camera rendered in `deferred`, 5.9 to 9.6% of the ticks overrun. Almost all of them are rendering ticks, where vis, rendering and readback take most or a large part of the time. The realtime default `split` (§16.7.3) reduces this.
- Conditions, tables and commands: [ros2_measurements.md](ros2_measurements.md) §16.7.2.

**A knob for training speed: ticks per step call**

- `Step.Request.ticks` of the lockstep `step` service (`--ticks-per-command` in the bench, default 2 = 50 Hz commands) is the number of physics ticks advanced per round trip. The bridge cost is paid per round trip, so more ticks lower the cost per tick: for cad_backhoe kinematic, 0.47 ms per tick (1 tick) → 0.25 ms (2 ticks) → 0.11 ms (5 ticks), and lockstep RTF 10.5 → 13.7 → 17.5 (both means of 3 runs).
- More ticks lower the command rate (5 ticks = 20 Hz). The command rate is the operation rate to be decided with the real-machine integrator and is not something to change just for training speed. The default is not changed. With sensors (cameras, LiDAR, machine I/O), one step is at most `MAX_IO_STEP_TICKS` (100) ticks.

#### 16.7.3 Splitting rendering across ticks: render_mode `split` (realtime default)

How cameras are rendered for cad_backhoe, cad_dozer and cad_truck. The default (`--render-mode auto`) is **`split` in realtime and `deferred` in lockstep**. Images and stamps are the same with both.

- `split` puts the rendering work on separate ticks, which keeps ticks from running late in realtime.
- When you use depth in realtime, avoid `--render-mode deferred`.
- The tick assignment, the limitations and the depth readback are in [ros2_sensors.md](ros2_sensors.md) §16.7.3 and §16.7.4.

## 17. LiDAR and the sensors of cad_backhoe, cad_dozer, cad_truck

`--lidars roof` publishes a point cloud on `/<m>/sensors/lidar/roof` (`sensor_msgs/PointCloud2`). It works with cad_wl, cad_backhoe, cad_backhoe20, cad_dozer and cad_truck. Use the image `coaria:ros2-mio`.

- The point cloud format, time conventions and frame names are provisional until agreed with the real-machine integrator.
- By default only the terrain is seen. `--lidar-objects scene` adds the grains and the loading truck; `--lidar-objects all` adds the machine itself as well.
- Options, topics, mounts and scan times are in [ros2_sensors.md](ros2_sensors.md) §17.
- `joint_states` of cad_backhoe, cad_backhoe20, cad_dozer and cad_truck is published with or without a LiDAR: work joints only (for cad_backhoe, `swing_joint`, `boom_joint`, `arm_joint`, `bucket_joint`). Travel is `<drive>_velocity` in `feedback`. These are the true joint angles of the simulation, not a substitute for real-machine sensors. Stop them with `--no-joint-states`.

## 18. Depth images

`--depth-cameras ego` publishes the depth image of a camera (`32FC1`, m, distance along the optical axis) on `/<m>/sensors/camera/<cam>/depth`. Only names that are in `--cameras` can be chosen. Pixels where nothing is drawn are +inf.

- The value conventions, the handover and the combinations that are refused are in [ros2_sensors.md](ros2_sensors.md) §18.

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
- The relay sends nothing until a feedback arrives in the `sim` clock domain with the expected schema id, and a newer one after it (the first one can be the latched feedback of the bridge start, whose stamp is old). It also sends nothing while the latest feedback arrived longer ago than half the validity (0.15 s by default), because the command could be expired on arrival, and resumes with the next feedback. After 1 s without feedback it logs a warning.
- realtime only. In lockstep the client drives the `step` service (§6).
- Rejections reported by the bridge (`commands_rejected`, `last_reject_reason`) are logged by the relay.
- `ros2 topic echo /<ns>/feedback` may print "A message was lost!!!" between messages: feedback is published every tick (100 Hz) with keep last 1 (§3), and the CLI skips samples. The relay keeps only the latest one and is not affected.

### 19.4 Tests and what was checked

Checked with five machines (cad_wl, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck): they move with only `Twist` and `JointState`, and stop when the messages stop. Run the tests with `scripts/ros2_simple_teleop.sh test`. The result table is in [ros2_internals.md](ros2_internals.md) §19.4.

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
| `/<name>/sensors/camera/ego/image_raw`, `camera_info`, `frame_info` | as in ros2_sensors.md §15.2 | Camera on the machine |
| `/<name>/sensors/lidar/<mount>`, `/<name>/sensors/lidar/<mount>/frame_info` | as in ros2_sensors.md §17.2 | LiDAR |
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
- `--camera-transport jpeg | png | zstd | h264 | hevc` publishes compressed images instead of `image_raw`, for all cameras. The topics and the `--camera-*` options are those of ros2_sensors.md §15.8. In realtime a thread of its own encodes the images of all machines, so that the encoder does not hold back the feedback. The last image before a reset can therefore arrive after the answer of `/sim/reset`; `frame_info` has its `epoch`.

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
- lockstep: `/sim/step` takes `ticks` and, if wanted, one command per machine (`machines[i]`, `commands[i]`). The answer has the feedback of every machine. With `wait_machines` and `wait_sequences` it first waits for the topic commands of several machines. If a command of the request is refused, or the wait times out, the scene does not step. If the bridge stops or fails during the wait, the request is answered with `success=false` and the reason. The first request of a client of your own: §6.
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
