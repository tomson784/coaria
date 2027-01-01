# ROS 2 bridge internals and tests

English | [日本語](ros2_internals.ja.md)

For people who **change or debug** the ROS 2 bridge (SIM): how the image is built, threads and waiting, the C++ frontend, and what the tests cover.
How to use the bridge is in [ros2.md](ros2.md); cameras, depth and LiDAR are in [ros2_sensors.md](ros2_sensors.md); the measurement records are in [ros2_measurements.md](ros2_measurements.md).

- **These four documents share one set of section numbers.** A number that is missing here is in one of the others.

## Contents

<!-- toc:start -->
- [10. Tests](#10-tests)
- [12. The bridge with Genesis](#12-the-bridge-with-genesis)
  - [12.2 Image `coaria:ros2-genesis`](#122-image-coariaros2-genesis)
  - [12.4 Tests (`tests/test_ros2_genesis.py`)](#124-tests-teststest_ros2_genesispy)
  - [12.8 lockstep executor](#128-lockstep-executor)
  - [12.9 How the lockstep client waits](#129-how-the-lockstep-client-waits)
  - [12.10 lockstep prefetch: running the next tick's terrain work during the round trip](#1210-lockstep-prefetch-running-the-next-ticks-terrain-work-during-the-round-trip)
- [13. C++ ROS frontend (experimental)](#13-c-ros-frontend-experimental)
  - [13.1 How to run](#131-how-to-run)
  - [13.2 Tests (`tests/test_ros2_cpp_frontend.py`)](#132-tests-teststest_ros2_cpp_frontendpy)
  - [13.3 RTF and bridge overhead](#133-rtf-and-bridge-overhead)
  - [13.4 Image](#134-image)
  - [13.5 Decision and remaining work](#135-decision-and-remaining-work)
  - [13.6 Protection against failures](#136-protection-against-failures)
  - [13.7 cad_backhoe, cad_dozer, cad_truck (joint command schema)](#137-cad_backhoe-cad_dozer-cad_truck-joint-command-schema)
  - [13.8 Processes, shared memory and lifetime](#138-processes-shared-memory-and-lifetime)
- [15. Tests of the cameras](#15-tests-of-the-cameras)
  - [15.5 Tests](#155-tests)
  - [15.8.7 Tests](#1587-tests)
- [16. Time breakdown (`--tick-profile`)](#16-time-breakdown---tick-profile)
  - [16.7.2 Overrun breakdown and the fixed cost of the bridge](#1672-overrun-breakdown-and-the-fixed-cost-of-the-bridge)
- [17. Tests of the LiDAR](#17-tests-of-the-lidar)
  - [17.5 Tests](#175-tests)
- [18. Tests of the depth images](#18-tests-of-the-depth-images)
  - [18.4 Tests](#184-tests)
- [19. Tests of the standard-message sample](#19-tests-of-the-standard-message-sample)
  - [19.4 Tests and what was checked](#194-tests-and-what-was-checked)
<!-- toc:end -->

## 10. Tests

| File | Where | Content |
|---|---|---|
| `tests/test_ros2_config.py` | Host and container | Domain check, settings, newest-first slot, FIFO, backend selection |
| `tests/test_ros2_bridge.py` | Container (skipped on the host) | Message conversion, round trip via ROS, expiry and fallback, rejection, no dropped commands in lockstep, rejection when the FIFO is full, rejection of non-SIM domains |
| `tests/test_ros2_tracking.py` | Container (skipped on the host) | M4: lockstep dig cycle gives the same commands as the direct path, the dig cycle finishes with planner → tracker in realtime, hold when the target stops, rejection of target sequences, rejection of non-SIM domains |
| `tests/test_ros2_genesis.py` | `coaria:ros2-genesis` (skipped elsewhere) | Bridge with the Genesis cad_wl (ros2.md §12) |
| `tests/test_ros2_cpp_frontend.py` | Container (skipped on the host) | Experimental C++ frontend and shared memory (§13) |
| `tests/test_ros2_scene_config.py` | Host and container | Command line and settings of the scene bridge (ros2.md §20) |
| `tests/test_ros2_scene_bridge.py` | Container (skipped on the host) | Scene bridge (ros2.md §20): topics per machine, the same result as the scene stepped directly, waiting for several machines, refusals, reset, failures |
| `tests/test_ros2_scene_sensors.py` | Container with `coaria_io_msgs` (skipped elsewhere) | Sensors of the scene bridge (ros2.md §20.3): images, clouds and suite values compared with the scene stepped directly, realtime, reset |
| `tests/test_ros2_scene_options.py` | Container with `coaria_io_msgs` (skipped elsewhere) | Options of the scene bridge (ros2.md §20.3, ros2.md §20.4): depth and compressed images, status of the suites, renamed topics, converters |
| `tests/test_ros2_convert.py` | Host and container | Command conversion without ROS (range of `sequence`), NUL marker of the shared memory slot (§13) |
| `tests/test_target_tracking.py` | Host and container | Tracking control (Mock): vehicle speed, forward/reverse switching and stopping, articulation angle, boom / bucket angular velocity, hold on expiry, dig and raise_lower cycles, no new dependencies added to the core. The Genesis cad_wl test runs only when Genesis is present (skipped in the container) |

- When no test file is passed (no arguments, or only options such as `-rs`), `scripts/ros2_docker.sh test` adds `test_ros2_config.py` and `test_ros2_bridge.py`. For the M4 tests, specify the files.

```bash
scripts/ros2_docker.sh test tests/test_ros2_config.py tests/test_ros2_bridge.py \
    tests/test_ros2_tracking.py tests/test_target_tracking.py
```

## 12. The bridge with Genesis

### 12.2 Image `coaria:ros2-genesis`

- `docker/Dockerfile.ros2-genesis`. The base is the same `ros:jazzy-ros-base` as ros2.md §2 (same pin).
- Added with apt: `python3-venv`, `python3-dev`, `python3-pytest` (7.4.4), `ros-jazzy-rmw-cyclonedds-cpp` (2.2.4; CycloneDDS itself is `ros-jazzy-cyclonedds` 0.10.5), and the Mesa OpenGL libraries (the same as `docker/Dockerfile`).
  - The packages named are pinned to versions. ROS packages come from the dated snapshot repository `snapshots.ros.org/jazzy/2026-11-16` (build argument `ROS_SNAPSHOT`), because the normal ROS repository keeps only the latest versions. Its public key is `docker/ros-snapshot-key.asc` (expires 2027-06-01). After that date `apt-get update` is expected to fail with a signature error; replace the file with the renewed key from `keyserver.ubuntu.com` (see [SnapshotRepository](https://wiki.ros.org/SnapshotRepository)), after checking that its fingerprint is the one written in the Dockerfile.
  - Ubuntu packages come from the normal Ubuntu repository. If a pinned version disappears from it, the build fails instead of silently changing. Dependencies from Ubuntu are not pinned. The list of installed packages is in `/opt/dpkg-list.txt` in the image.
- `/opt/venv` (`--system-site-packages`): torch `2.11.0+cpu`, NumPy 2.5.5, genesis-world 1.5.0 and the rest of `[sim]` in `pyproject.toml`. Transitive dependencies are also pinned with `docker/ros2-genesis-constraints.txt` (pip hash checking is not used).
  - gs-madrona (a Genesis dependency) requires `nvidia-cuda-nvrtc-cu12` and `nvidia-nvjitlink-cu12` (12.8.93) from pip. NVIDIA libraries are not put in the image, so they are deleted right after installation. The build fails if `libnv*` or `libcuda*` remain.
  - It was checked that `gs.init(backend=gs.cpu)` and the tests below pass even after the deletion. The GPU is not passed to the container.
- At the end of the build, `find` checks that the paths of local-only descriptions (`assets/local*`, `*.xacro` files under `assets/`, `local_models.toml`) are not in the image.
- `coaria_msgs` and the ROS messages, built like apt against the headers of the system NumPy 1.26, are used from the NumPy 2.5.5 venv. This works because the generated C code does not use the NumPy C-API table. At the end of the image build, the import and the creation of messages are checked.
- The build context is limited by `docker/Dockerfile.ros2-genesis.dockerignore` to `pyproject.toml`, the constraints file, the public key `docker/ros-snapshot-key.asc`, `ros2/coaria_msgs` and `ros2/coaria_bridge_cpp`.
- compose (`docker/compose.ros2-genesis.yaml`): `network_mode: none`, `ROS_DOMAIN_ID=42`, no GPU.
  - `assets/` is hidden by an empty tmpfs, and only the public `assets/models` is mounted read-only (same as `ros2-mio`).
  - `outputs/` is also hidden by an empty tmpfs. This is because the host `outputs/` may contain URDFs and reports made from local models. Files Genesis writes, such as the URDFs in `outputs/urdf/`, stay only inside the container and disappear at the end. Bench CSVs are written to `docs/bench/`.
  - `docker/compose.ros2.yaml` (Mock) is the same.
  - `test_container_hides_private_files` in `tests/test_ros2_config.py` checks inside the container that nothing other than `models` is visible in `assets/` and that there are no files with the names of local models in `assets/` or `outputs/` (skipped on the host and in `--private-models` containers; for the latter, `test_container_private_models_mount_is_read_only` checks that the mount is read-only).
- Versions in the image: Python 3.12.3, rclpy 7.1.13, NumPy 2.5.5 (venv) / 1.26.4 (apt), torch 2.11.0+cpu, genesis 1.5.0. The version lists inside are `/opt/venv/pip-freeze.txt` (matches the constraints file minus the two NVIDIA packages) and `/opt/dpkg-list.txt`.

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

### 12.8 lockstep executor

- There is one kind of executor, single-threaded (in realtime too). `wait` waits with `await`, and the feedback, `/clock` and `joint_states` topics are published after the response (ros2.md §6).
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

- Topics, the `step` service, messages and QoS are the same as the rclpy bridge. There is no reset service. The tracker and the bench can be used as they are.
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

## 15. Tests of the cameras

### 15.5 Tests

| File | Where | Content |
|---|---|---|
| `tests/test_ros2_sensor_buffers.py` | Host and container | `CameraOut` (newest first and overwrite count, lockstep FIFO and overflow, sequence per epoch, reset), CameraInfo and PointCloud2 layout, rejection of options, Mock synthetic camera and `drain_frames`, passing through `MachineIoBackend` |
| `tests/test_ros2_sensors.py` | `coaria:ros2-mio` (Mock) | Topic types and QoS, frame_id, K, stamp = acquisition time, 20 Hz, no loss in lockstep with steps of 1, 10 and 100 ticks, rejection of steps over 100 ticks, frame count in the sync marker, together with a profile, realtime, reset (both modes: epoch + 1, FIFO and slots discarded, rejection of old-epoch commands, `/clock` 0), rejection of `cpp`, no ground truth topics, round trip of Image and PointCloud2 |
| `tests/test_ros2_sensors_genesis.py` | `coaria:ros2-mio` (Genesis, `--wsl-gpu`) | lockstep images are pixel-identical to the direct-path images at the same time (160×96, 10 of 10). Reset with the render worker still running (the reset image is the same as the first t = 0 image). realtime RTF > 0.9 and the camera receive rate |
| `tests/test_genesis_camera_drain.py` | Host (Genesis) | All frames are handed over in order even with multi-tick steps, ownership (a separate array even when synchronous), same pixels with synchronous and asynchronous rendering, intrinsic parameters |

### 15.8.7 Tests

| File | Where | Content |
|---|---|---|
| `tests/test_camera_encode.py` | Host (skipped without OpenCV / PyAV) | Option checks, zstd header layout, JPEG / PNG round trip and color order, zstd is gzip and lossless, H.264 / HEVC give one packet per frame, keyframe interval, forced keyframes, decoding from midway, fallback when NVENC cannot be opened |
| `tests/test_ros2_camera_transport.py` | `coaria:ros2-camcomp` (Mock) | The default raw is unchanged, topic names and types, format, stamp and sequence of each transport, H.264 keyframes (first in each epoch) and pts, realtime compression runs only in the `images` thread, decoding with `ros2 run image_transport republish` (software decoders for JPEG, PNG, zstd, H.264 and HEVC (320×240) checked down to pixels and stamps; the `h264_cuvid` default only that images come out; receiving realtime JPEG with the best-effort QoS override) |

## 16. Time breakdown (`--tick-profile`)

### 16.7.2 Overrun breakdown and the fixed cost of the bridge

**How it is measured (measurement only; default behavior and output are not changed)**

- `SiteSimulator.timing_snapshot()` (forwarded by `SiteJointBackend.timing_snapshot()`): `timing` (machine, terrain, physics, granular, grains, vis, render; cumulative wall seconds) plus `readback`. `readback` is the part of render that reads back deferred images (`CameraFrames.flush`: wait for the GPU to finish + `glReadPixels` + post-processing). It is included in render (`render_draw = render − readback`). It is 0 with sync (the readback is inside rendering).
- Bridge (`coaria.adapters.ros2.tick_profile`, no ROS; **opt-in**: `--tick-profile` / `BridgeConfig.tick_profile`, off by default): in the realtime physics loop, for each tick it records the "delay from the deadline" (tick end − deadline; 0 for ticks that made it) and the breakdown. The breakdown is wake (how much later than scheduled the tick started), step (backend.step), each backend timer, step_other (the part of step outside the timers: wrappers, image copies, converters), and bridge (the loop outside step: applying commands, handing over images and point clouds, the feedback slot). Means are kept separately for all ticks and for overrun ticks. `bridge_status` reports `late_ms_p50/p99/max`, `late_ticks` (= overruns), `late_own` (overruns where the tick itself was longer than the period), `late_render` (overruns on rendering ticks), `tick_ms_<part>`, `overrun_ms_<part>`, and `backend_<timer>_ms_per_tick` (also in lockstep). On stop, it prints one JSON line `tick_profile`. The added work in the physics thread per tick is two copies of the timer dictionary and additions (not measured separately).
  - When off (default), neither the `bridge_status` keys nor the `tick_profile` line are added, and the physics thread does no per-tick measurement (no `TickProfile` is created; overruns are counted). It cannot be combined with `--frontend cpp` (exit 2).
  - Delay values are kept in a bounded uniform sample (a reservoir of 4096; exact for all if there are no more overruns than that). Overruns outside the sample are still counted as late ticks, and percentiles are taken by scaling the rank among late ticks down to the sample (dropped ticks are not counted as on-time ticks). The max and the mean of overruns are from all of them (cumulative).
  - For the `bridge_status` / stop summaries, only a copy of the raw values (the sample and the per-part sums) is taken inside the lock of the statistics that the physics thread updates every tick; sorting and averaging happen outside the lock.
- `scripts/bench_ros2_genesis_rtf.py`: passes `--tick-profile` to the bridge (with the python frontend; `--no-tick-profile` does not pass it). The `TIMING_FIELDS` columns are written at the end (`step_wall_ms_mean/p50/p99`, `bridge_cost_ms_mean/p99`, `late_ms_p99/max`, `late_own`, `late_render`, `be_vis_ms_tick`, `be_render_ms_tick`, `be_readback_ms_tick`, `be_ms_tick`, `overrun_ms`, `tick_ms`). `step_wall_ms` is the wall time of one command's step (direct: command + step + taking out images; lockstep: from the client's request to the response). `bridge_cost_ms` is lockstep − direct in the same rep (mean is the difference of the means, p99 is the difference of the p99 values, not the p99 of the difference). When using `--append` on a CSV with an older header without `TIMING_FIELDS`, rows are written with that header (the new columns are not written). Both kinds of CSV can be read with DictReader (tested).
- Tests: `tests/test_tick_profile.py` (host: delay percentiles, percentiles after samples are dropped, the snapshot is a bounded raw copy, assignment of the breakdown, how the timers are taken, `CameraFrames.readback_s`, bench columns and the `--append` header), `tests/test_ros2_config.py` (off by default), `tests/test_ros2_bridge.py` (Mock in Docker: when off, no `bridge_status` keys and no `tick_profile` line; when on, late ticks = overruns, summaries outside the lock, `{}` for the lockstep Mock, rejection of the combination with `--frontend cpp`).

## 17. Tests of the LiDAR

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

## 18. Tests of the depth images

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

## 19. Tests of the standard-message sample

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
