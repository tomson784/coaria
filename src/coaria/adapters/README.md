# Optional adapters

English | [日本語](README.ja.md)

Adapters connect COARIA to third-party frameworks. Core (`coaria.core`, `machines`, `terrain`,
`policies`) never imports them.

## Contents

<!-- toc:start -->
- [ROS 2 (`ros2/`, docs/ros2.md)](#ros-2-ros2-docsros2md)
- [LeRobot (`lerobot/`, provisional)](#lerobot-lerobot-provisional)
- [Not implemented](#not-implemented)
<!-- toc:end -->

## ROS 2 (`ros2/`, docs/ros2.md)

- `config.py`, `buffers.py`, `backend.py`: ROS-free (SIM domain guard, latest-wins slot and
  lockstep FIFO, `make_backend`, which builds a `coaria.core.interfaces.CommandSimBackend`).
  Tested on the host without ROS.
- `first_call.py`: `wait_step_answers`, which a lockstep client calls before its first step (docs/ros2.md §6).
- `mapping.py`: `coaria.core.machine` <-> `coaria_msgs` (needs the built messages).
- `bridge.py`: SIM bridge node, `python3 -m coaria.adapters.ros2.bridge`. Hosts
  `MockMachineBackend` or Genesis (`--backend genesis`: no viewer by default (`--viewer` opens one), CPU by default
  (`--device gpu` optional), 10 ms tick only). Genesis models: the public wheel loader
  cad_wl (machine-level commands), or cad_backhoe /
  cad_backhoe20 / cad_dozer / cad_truck (joint-level commands); see
  `GENESIS_MODELS` and `SITE_JOINT_MODELS` in `backend.py`. Cameras, depth images and LiDAR
  are opt-in. Modes `ros2_realtime` and `ros2_lockstep`. Publishes `bridge_status` (diagnostics); backend failures
  are logged and reported, never silent. No ground truth on any topic.
- `scene_bridge.py`, `scene_config.py` (ROS-free): SIM bridge of a scene with several machines,
  `python3 -m coaria.adapters.ros2.scene_bridge --config FILE`. Topics by machine name, `/sim/step`
  and `/sim/reset` for the whole scene (docs/ros2.md §20). `scene_sensors.py`: cameras, LiDARs and
  sensor suites of its machines.
- `tracker.py`: `TrackerNode`, `python3 -m coaria.adapters.ros2.tracker`. Target (`/<machine>/target`,
  schema `wheel_loader_target/0.1`) -> `coaria.control.TargetTracker` -> `/<machine>/command`.
  Realtime (topic or in-process policy) or lockstep (drives the bridge `step` service).
- `planner.py`: `PlannerNode`. Runs `dig` or `raise_lower` on an Observation built from feedback
  and publishes targets.
- Messages: `ros2/coaria_msgs` (MachineCommand, MachineFeedback, Step.srv, Reset.srv,
  SceneStep.srv, SceneReset.srv) and
  `ros2/coaria_io_msgs` (MachineIoInfo, for the machine I/O profiles).
- Runs in Docker: `scripts/ros2_docker.sh {build,test,bench,shell}`
  (ROS 2 Jazzy, `docker/Dockerfile.ros2`, no network, SIM domain 42), and
  `scripts/ros2_docker.sh {build,test,bench,shell}-genesis` (ROS 2 + Genesis,
  `docker/Dockerfile.ros2-genesis`, docs/ros2.md §12).
- The bridge and nodes refuse non-SIM ROS domains.
- `scripts/ros2_docker.sh test` without arguments runs only the config and bridge tests; pass
  `tests/test_ros2_tracking.py tests/test_target_tracking.py` explicitly for M4.
- C++ ROS front-end with POSIX shared memory (experimental, opt-in `--frontend cpp`; the
  default stays `--frontend python`): `shm.py` (segment layout), `shm_host.py` (ROS-free
  physics host) and `ros2/coaria_bridge_cpp`. See docs/ros2_internals.md §13.
- `machine_io/` (+ `machine_io_demo.py`, `machine_io_eval.py`): machine I/O profiles, the
  algorithm-side nodes and sample algorithms (docs/machine_io.md,
  `scripts/ros2_machine_io.sh`).
- `samples/`: sample nodes on the SIM bridge. `simple_teleop.py` relays standard messages
  (`cmd_vel` Twist, `joint_cmd` JointState) to `MachineCommand` for the sample joint converters;
  `teleop_mapping.py` is its ROS-free part (docs/ros2.md §19, `scripts/ros2_simple_teleop.sh`).
- `ext_topics/`: an optional extension, a bridge for one external ROS 2 topic set on top of the
  simulators (docs/ext_topics_bridge.md, `scripts/ros2_ext_topics.sh`).

## LeRobot (`lerobot/`, provisional)

- `recording.py` (NumPy only): records one episode driven by joint-level commands into a folder: the joint feedback, the commands, the camera images, the times, the task text and the response of the machine to its commands (`actuators`, [manual.md](../../../docs/manual.md) §4.6). No ground truth goes into it. How the work went is written to a separate `result.json`, which the conversion does not read.
- `scripts/record_dig_episode.py`: records the built-in dig motion (cad_wl, 20 Hz, forward camera fixed to the machine; `--actuators` gives the machine a delay).
- `scripts/lerobot_convert.py`: converts recordings to a LeRobot dataset and reads it back to check it. Recordings of machines with a different response are not put into one dataset. It runs in a LeRobot environment, separate from that of COARIA because the two need different PyAV versions. Checked with lerobot 0.7.1 (dataset format v3.0). Nothing is uploaded.

```bash
python scripts/record_dig_episode.py --out EPISODE            # COARIA environment
python scripts/lerobot_convert.py --out DATASET EPISODE [...]  # LeRobot environment
```

## Not implemented

- LeRobot: driving a machine with a trained model, a Robot adapter compatible with the real-machine integrator's setup, a Gymnasium environment.
- Eden, OpenPI, GR00T, Gymnasium: optional, not core dependencies.
