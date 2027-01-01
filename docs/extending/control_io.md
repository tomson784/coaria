# Writing the control input/output for your own machine

English | [日本語](control_io.ja.md)

Audience: developers who want the simulator to take the same control signals as their own machine and return the same kind of feedback, much like writing a Gazebo plugin for an original robot.

This page collects what is already in COARIA. The schemas, channel names, ranges and sample values below are provisional simulation values.

## Contents

<!-- toc:start -->
- [1. The idea](#1-the-idea)
- [2. Two extension points and how to choose](#2-two-extension-points-and-how-to-choose)
- [3. Writing a joint command converter, step by step](#3-writing-a-joint-command-converter-step-by-step)
  - [3.1 What the simulator takes](#31-what-the-simulator-takes)
  - [3.2 The interface](#32-the-interface)
  - [3.3 Copy a sample and change it](#33-copy-a-sample-and-change-it)
  - [3.4 How the bridge finds it](#34-how-the-bridge-finds-it)
  - [3.5 Try it without ROS](#35-try-it-without-ros)
  - [3.6 Run it with the SIM bridge](#36-run-it-with-the-sim-bridge)
  - [3.7 Write a unit test](#37-write-a-unit-test)
- [4. Rules to keep](#4-rules-to-keep)
- [5. Where to look next](#5-where-to-look-next)
<!-- toc:end -->

---

## 1. The idea

Your stack (planners, controllers, teleoperation, your own drivers) sends commands in its own form: lever amounts, joystick axis values, vehicle speed and joint rates, or anything else. COARIA does not provide a generic control framework (in the style of ros2_control or MoveIt) that tries to fit every machine. Instead you write a small **I/O layer** for your machine:

```
your stack ──(your own signals)──▶ your I/O layer ──(COARIA contract)──▶ simulator
            ◀──(feedback, sensors)──                ◀──────────────────
```

- The I/O layer is the swap point between your stack and the simulator. Your stack talks only to this layer, so the layer is the one place that knows the simulator's side.
- COARIA keeps two things fixed: the contract (`MachineSchema`, `MachineCommand`, `MachineFeedback`, time, epoch, sequence, expiry; [../interface_contract.md](../interface_contract.md)) and the simulator itself.
- COARIA ships samples of such layers. They are starting points to copy, not reference implementations ([README.md](README.md), "Demos and samples").

---

## 2. Two extension points and how to choose

| Extension point | What you write | Where it runs | Machines today | Samples | Details |
|---|---|---|---|---|---|
| Joint command converter (`--joint-converter`) | A Python class: your signal schema and a `convert` function to one angular velocity per driven joint (wheels and tracks included) | In the SIM bridge process, in front of Genesis | cad_wl, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck, machine packages | `src/coaria/joint_io/samples/wheel_loader_drive.py`, `src/coaria/joint_io/samples/skid_steer_drive.py`, `examples/machine_package/sample_excavator/control/sample_converter.py` | [../ros2.md](../ros2.md) §16.3–16.6 |
| Machine I/O profile (RAW schema, sensor suite, `RawCommandSink`) | YAML files: the RAW command schema with calibration curves and actuator response, and the sensor suite | Profile: in the SIM bridge (`--machine-io-profile`); suite: also with a joint converter, on the bridge of one machine for cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages other than wheel loaders, on the bridge for several machines for every machine | Profiles: cad_wl and the generic wheel-loader examples; suites: cad_wl, cad_backhoe, cad_backhoe20, cad_dozer, cad_truck, machine packages (`[control] suites`) | `configs/machine_io/profiles/`, `configs/machine_io/suites/` | [../machine_io.md](../machine_io.md) §4, §5, §9, §10 |

How to choose:

- **Your signal is the final command of your machine** (the values your embedded system takes: lever counts, travel and joint rates, CAN values) and you want the joints driven directly: write a **joint command converter**. It is the closest match to "writing a plugin for my robot", and §3 walks through it.
- **You want COARIA's drive model with your signal format in front of it** (lever stroke, joystick axis or pedal percent through calibration curves, actuator delay and lag per tick, a CAN encoding) and a fixed sensor suite: write a **machine I/O profile** ([../machine_io.md](../machine_io.md) §9). A profile and a joint converter cannot be used together. On the bridge of one machine, a sensor suite can be added to a joint converter on cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages other than wheel loaders (`--sensor-suite cad_backhoe_basic/0.1`, [../machine_io.md](../machine_io.md) §4.8).
- **Your joints should answer with a delay** (dead time, lag): this needs no converter. Set `actuators` ([../manual.md](../manual.md) §4.6); it acts after the converter, on the joint commands.
- If you only need other names for the SIM bridge's topics, the SIM bridge's `--topic-map` renames them (tables in `configs/machine_io/remaps/`, [../machine_io.md](../machine_io.md) §7.3).
- On the other direction of a profile, the RAW command towards a machine, the interface is `RawCommandSink` (`coaria.core.machine_io`: a `schema` and `write(cmd)`). COARIA defines the Protocol only; the implementation is yours ([../machine_io.md](../machine_io.md) §10).

Extensions: the external topic bridge (ext_topics) is an optional extension for one external topic set (cad_backhoe kinematic motion model, cad_wl Genesis). Your own machine does not need it ([../ext_topics_bridge.md](../ext_topics_bridge.md)).

---

## 3. Writing a joint command converter, step by step

### 3.1 What the simulator takes

With `--joint-converter`, the backend runs in control mode `joint`. It takes one angular velocity (rad/s) per driven joint, wheels and tracks included, under the schema `<model>_joints/0.1` (provisional). The order is the work joints first, then the wheels or tracks.

| Model | Work joints | Drives |
|---|---|---|
| cad_wl | articulation, boom, bucket (URDF names) | 4 wheels |
| cad_backhoe, cad_backhoe20 | `swing_joint`, `boom_joint`, `arm_joint`, `bucket_joint` | `track_left`, `track_right` |
| cad_dozer | `blade_lift_joint`, `blade_tilt_joint` | `track_left`, `track_right` |
| cad_truck | `bed_joint` (negative raises the bed) | `wheel_0_left` … `wheel_2_right` (6 wheels) |
| Machine package (excavator, bulldozer) | The joints of `[joints]`, in that order | `track_left`, `track_right` |
| Machine package (dump truck) | The bed joint of `[joints]` | `wheel_<k>_<left\|right>` (one pair per axle of `[bed]`) |
| Machine package (wheel loader) | Articulation, boom, bucket of `[joints]` (URDF names) | The 4 wheels of `wheels` in `[joints]` |
| Machine package (`custom`) | The joints of `[joints]`, in that order | Set by `type` of `[locomotion]`: `tracks` gives `track_left`, `track_right`; `wheels` gives `drive_left`, `drive_right`; `articulated` gives `drive`; `none` gives no drive |

- Every input has a symmetric range ±limit. Values outside it are rejected, not clamped.
- Neutral and fallback are all 0: on expiry the drives stop and the work joints hold (a simulation convention).
- A machine package of kind `custom` ([tutorial_own_machine.md](tutorial_own_machine.md) §12) uses the joint schema `<name>_joints/0.2`: each driven joint has a drive mode (`position` in rad or m, `velocity` in rad/s or m/s, `torque` in `N m` or `N`), given by `MachineInfo.joint_modes` and `MachineInfo.mode_of(joint)`. On expiry, position and torque joints hold where they are within their effort limit. The built-in machines stay on `/0.1` (all velocity).
- The feedback (`outputs`) is `<joint>_position` (rad, m for a prismatic joint; work joints) and `<joint>_velocity` (rad/s, m/s for a prismatic joint; every driven joint): encoder values, no ground truth.
- A track drive value is the angular velocity of the simulated track rollers (provisional; not a sprocket speed).

### 3.2 The interface

The Protocol is `coaria.joint_io.JointCommandConverter` (`src/coaria/joint_io/converter.py`):

| Member | Meaning |
|---|---|
| constructor `Factory(info)` | Called once with a `MachineInfo`. Any callable that takes `info` and returns a converter works (a class is the usual choice) |
| `schema: MachineSchema` | Your signal: what the ROS 2 `command` topic carries. Its id (`<machine>/<version>`) becomes the `schema_id` of commands and feedback |
| `joint_schema: MachineSchema` | Set it to `info.joint_schema` |
| `convert(values) -> tuple[float, ...]` | From `schema` input order to `joint_schema` input order |

`MachineInfo` (frozen dataclass) gives:

| Field | Meaning |
|---|---|
| `model` | e.g. `cad_backhoe` |
| `joint_schema` | the `<model>_joints/0.1` schema (`/0.2` for kind `custom`; names, limits in `ChannelSpec.hi`) |
| `work_joints` | work joint names in `joint_schema` order |
| `joint_modes` | drive mode per work joint (kind `custom`); empty: all `velocity` |
| `wheel_joints` | wheel or track joint names in `joint_schema` order |
| `wheel_radius` | m: the track roller radius on cad_backhoe, cad_backhoe20, cad_dozer; the wheel radius on cad_truck, cad_wl |
| `wheel_sides` | `"left"` / `"right"` per drive joint (set on cad_backhoe, cad_backhoe20, cad_dozer, cad_truck; empty on cad_wl) |
| `track` | m between the left and right contact lines (set on cad_backhoe, cad_backhoe20, cad_dozer, cad_truck; 0 on cad_wl) |

What you decide in `schema` (`coaria.core.machine.MachineSchema` with `ChannelSpec` inputs):

- Channel names, units and ranges. Units come from the closed vocabulary `UNITS` (`1`, `permille`, `percent`, `V`, `mA`, `rad`, `rad/s`, `m/s`, `1/m`, `deg`, `mm`, `m`, `bool`, `enum`, `rpm`, `bar`, `N m`, `N`); others are rejected when the schema is built.
- `neutral` per channel (released, no operation; default 0) and optional `fallback` overrides (the values applied on expiry). The fallback inputs must still convert to the joint schema's fallback (all 0 for the built-in machines, §4).
- Signs: write the positive direction in each channel's `doc` and keep it consistent with the joint (for example "raise positive").
- `outputs` must be `info.joint_schema.outputs` (the feedback is passed through unchanged).
- `role=SchemaRole.RAW` is what the samples use for a developer's signal.

What COARIA checks for you:

- On load (`check_converter`): the converter has `schema`, `joint_schema` and `convert`; `joint_schema` equals the machine's; `schema.outputs` equals `joint_schema.outputs`; the neutral and fallback inputs convert to values inside the joint limits; the fallback inputs convert to the joint schema's fallback. Any failure stops the bridge at start with an error.
- On every command (`ConvertingBackend.send_command`): the `schema_id` matches, the inputs are inside your ranges (rejected otherwise), and the converted values are inside the joint limits (the command is rejected otherwise, so a converter that can exceed them should limit its output itself). Clock domain, epoch, expiry and sequence are checked by the backend behind the converter.
- `convert` runs once per accepted command. Per-tick dynamics (filters, ramps, dead time) do not belong here; use `actuators` for them ([../manual.md](../manual.md) §4.6). With a machine I/O profile they are its actuator model.
- On expiry the backend applies the joint fallback (all 0 for the built-in machines), and the feedback reports your schema's fallback in `applied_inputs`.

### 3.3 Copy a sample and change it

Start from the sample that matches the drive layout:

- `src/coaria/joint_io/samples/wheel_loader_drive.py` (`WheelLoaderDriveSample`, schema `sample_wl_drive/0.1`): vehicle speed and three joint rates → the same spin on every wheel.
- `src/coaria/joint_io/samples/skid_steer_drive.py` (`SkidSteerDriveSample`, schema `sample_skid_drive/0.1`): vehicle speed, yaw rate and work joint rates → left and right drive spins.

Below is a generic example written the same way (lever percent per work joint and per drive side). It fits the machines with left and right drives (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck). `my_package` is a placeholder name.

```python
# my_package/lever_converter.py
"""Example converter: lever percent per work joint and per drive side -> joint rates."""
from __future__ import annotations

from coaria.core.machine import ChannelSpec, MachineSchema, SchemaRole
from coaria.joint_io import MachineInfo


def _lever(name: str, doc: str) -> ChannelSpec:
    return ChannelSpec(name, "percent", -100.0, 100.0, doc=doc)  # neutral 0


class LeverConverter:
    def __init__(self, info: MachineInfo) -> None:
        if not {"left", "right"} <= set(info.wheel_sides):
            raise ValueError("needs left / right drives (MachineInfo.wheel_sides)")
        self.joint_schema = js = info.joint_schema
        self.limit = {c.name: c.hi for c in js.inputs}  # rad/s (limits are +-hi)
        self.work, self.drives, self.sides = info.work_joints, info.wheel_joints, info.wheel_sides
        self.schema = MachineSchema(
            machine="my_lever", version="0.1",
            inputs=tuple(_lever(f"{j}_lever", "the joint's sign") for j in self.work)
            + (_lever("left_lever", "forward positive"),
               _lever("right_lever", "forward positive")),
            outputs=js.outputs,  # joint / drive encoder feedback, passed through
            role=SchemaRole.RAW)

    def convert(self, values: tuple[float, ...]) -> tuple[float, ...]:
        n = len(self.work)
        work = tuple(v / 100.0 * self.limit[j] for v, j in zip(values[:n], self.work))
        side = {"left": values[n], "right": values[n + 1]}
        drive = tuple(side[s] / 100.0 * self.limit[d] for s, d in zip(self.sides, self.drives))
        return work + drive  # joint_schema order: work joints, then drives
```

The linear lever-to-rate mapping is only an example. Replace it with the curve, dead band and limits of your own signal.

### 3.4 How the bridge finds it

`--joint-converter` (or `BridgeConfig.joint_converter`) takes one of:

- a built-in name from `coaria.joint_io.CONVERTERS`: `identity` (the topic carries `<model>_joints/0.1` itself), `sample_wl_drive`, `sample_skid_drive`;
- `path/to/file.py:Factory`: the bridge loads the file itself (no `PYTHONPATH` needed);
- `package`: the converter named in `[control]` of the machine package ([tutorial_own_machine.md](tutorial_own_machine.md) §14; `identity` without one);
- `package.module:Factory`: the bridge imports `package.module` with `importlib` and calls `Factory(info)` (`load_converter`). The module must be importable by the bridge process, so put its directory on `PYTHONPATH`. In the Docker shell (`scripts/ros2_docker.sh shell-genesis`) the repository is mounted at `/workspace` and `PYTHONPATH` is `/workspace/src`.

There is no registry file to edit. `MachineInfo` comes from the hosted backend (`machine_info()` of `SiteJointBackend` for cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages; `wheel_loader_info` for cad_wl).

### 3.5 Try it without ROS

The direct path wraps a backend in control mode `joint` with `ConvertingBackend`. cad_backhoe in the kinematic variant builds no Genesis scene, so this runs on the host without a GPU or ROS, with `assets/models` present. It needs the `test` extra (no Genesis, no torch) or the `sim` extra:

```python
from coaria.backends.genesis_site import SiteSimulator
from coaria.backends.site_joint import SiteJointBackend
from coaria.backends.site_scenarios import build_scenario
from coaria.joint_io import ConvertingBackend, load_converter

cfg, _ = build_scenario("cad_backhoe", motion="kinematic", grain_pool=0)
inner = SiteJointBackend(SiteSimulator(cfg))
be = ConvertingBackend(inner, load_converter("my_package.lever_converter:LeverConverter",
                                             inner.machine_info()))
obs = be.reset()
st = obs.stamp
cmd = be.schema.command(st, st.ns + 200_000_000, 0, boom_joint_lever=50.0,
                        left_lever=30.0, right_lever=30.0)  # 0.2 s expiry
be.send_command(cmd)
obs = be.step(10)
print(obs.machine.command_state, obs.machine.applied_inputs)  # ACTIVE, your values
obs = be.step(20)  # past the expiry: the fallback (all 0) is applied
print(obs.machine.command_state, obs.machine.applied_inputs)  # EXPIRED, all 0
```

`MachineSchema.command(stamp, valid_until_ns, sequence, **named)` builds a command from named inputs; channels not named take their neutral value.

### 3.6 Run it with the SIM bridge

Inside `scripts/ros2_docker.sh shell-genesis` (with your directory added to `PYTHONPATH`):

```bash
# the shipped sample for the same machine
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_backhoe --machine backhoe \
  --mode ros2_lockstep --joint-converter sample_skid_drive
# your converter
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_backhoe --machine backhoe \
  --mode ros2_lockstep --joint-converter my_package.lever_converter:LeverConverter
# with the machine's sensor suite (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck)
python3 -m coaria.adapters.ros2.bridge --backend genesis --model cad_backhoe --machine backhoe \
  --mode ros2_lockstep --joint-converter my_package.lever_converter:LeverConverter --sensor-suite cad_backhoe_basic/0.1
```

- Topics are under `/<machine>` (here `/backhoe`): `command` (`coaria_msgs/MachineCommand`, `schema_id` = your schema id, e.g. `my_lever/0.1`), `feedback` (`coaria_msgs/MachineFeedback`: joint and drive encoder values; `applied_inputs` in your units), `joint_states` ([../ros2.md](../ros2.md) §16.2).
- Your node takes `stamp_ns`, `clock_domain` and `epoch` from the latest `feedback`, sets `valid_until_ns` (for example `stamp_ns` + 100 ms), increases `sequence` for every command, and fills `names` and `values` (empty `names`: `values` in schema order and complete). `coaria.adapters.ros2.mapping.command_to_msg` turns a `MachineCommand` into the message.
- cad_backhoe, cad_backhoe20, cad_dozer and cad_truck use the dynamic motion model by default; `--motion kinematic` selects the kinematic one. The wheel loader runs with `dynamic` only. For the wheel loader use `--model cad_wl` with `sample_wl_drive` or your own converter.
- `--joint-converter` needs `--backend genesis` and cannot be combined with `--machine-io-profile`. With `--frontend cpp` (experimental) it is accepted for cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages other than wheel loaders ([../ros2.md](../ros2.md) §16.1).

### 3.7 Write a unit test

Converter tests need no simulator and no ROS. The existing tests show the pattern:

- `tests/test_joint_command.py`: a toy `MachineInfo` from `coaria.core.machine.joint_rate_schema`, `check_converter`, loading by `module:Factory`, a converter with a wrong fallback being refused, and `ConvertingBackend` over a fake backend.
- `tests/test_site_joint_command.py::test_sample_skid_drive_inverts_the_skid_travel`: the skid-steer sample on the real joint schema of each of cad_backhoe, cad_backhoe20, cad_dozer and cad_truck.

A test for the example above:

```python
import pytest

from coaria.backends.site_joint import drive_layout, site_joint_schema
from coaria.joint_io import MachineInfo, load_converter
from my_package.lever_converter import LeverConverter  # your package


def backhoe_info() -> MachineInfo:
    js, lay = site_joint_schema("cad_backhoe"), drive_layout("cad_backhoe")
    work = tuple(c.name for c in js.inputs if c.name not in lay.names)
    return MachineInfo("cad_backhoe", js, work, lay.names, lay.radius,
                       wheel_sides=lay.sides, track=lay.track)


def test_lever_converter():
    info = backhoe_info()
    conv = load_converter("my_package.lever_converter:LeverConverter", info)  # runs the checks
    assert isinstance(conv, LeverConverter) and conv.schema.id == "my_lever/0.1"
    full = conv.convert((100.0,) * len(conv.schema.inputs))
    info.joint_schema.check_inputs(full)  # full lever stays inside the joint limits
    assert conv.convert(conv.schema.fallback_inputs()) == (0.0,) * len(full)
    with pytest.raises(ValueError):  # out of range: rejected, not clamped
        conv.schema.check_inputs((101.0,) + (0.0,) * (len(conv.schema.inputs) - 1))
```

Run it with `PYTHONPATH=src:<your directory> python -m pytest -q <your test>` (pytest comes with the `dev` extra).

---

## 4. Rules to keep

These are the rules of [../interface_contract.md](../interface_contract.md) as they apply to your I/O layer.

- **Units**: SI and the closed unit vocabulary (§3.2). Write the unit of every channel in its `ChannelSpec`; the joint side is rad/s.
- **Signs**: write the positive direction of each channel and convert it explicitly to the joint's sign. Joint directions follow the URDF (for example the cad_truck bed rises with a negative rate). An external stack's signs and zero points go into a mapping table, never into hidden code paths.
- **Ranges**: out-of-range values are rejected, not clamped, on both sides of the converter. Size your ranges so that full scale converts inside the joint limits.
- **Rate**: physics runs at 100 Hz (10 ms tick). A converter runs once per command; the command rate is yours (the latency benchmarks of [../ros2_measurements.md](../ros2_measurements.md) §16.7 send at 50 and 100 Hz). Per-tick dynamics belong in `actuators` ([../manual.md](../manual.md) §4.6).
- **Time, epoch, sequence, expiry**: every command carries `stamp` (the time of the feedback it answers, in the simulator's clock domain), `epoch` (changes on every reset; older epochs are rejected), a strictly increasing `sequence`, and an exclusive expiry `valid_until_ns`. On expiry the simulator applies the fallback. Host-side timers in your nodes use a monotonic clock.
- **Fallback**: your schema's fallback must convert to the joint schema's fallback (all 0 for the built-in machines: drives stopped, joints held). This is checked on load.
- **Sensor time**: sensor messages carry the acquisition time.
- **No ground truth in policy or controller input**: use the feedback, `joint_states` and sensor topics. Ground truth exists only for evaluation, behind a double opt-in (`--publish-eval-gt` and `COARIA_EVAL_GT=1`, machine I/O profiles only); algorithm nodes do not subscribe to it.
- **Versioning**: when you change your schema's channels, ranges or meaning, raise its `version` so that the `schema_id` changes.

---

## 5. Where to look next

- [../ros2.md](../ros2.md) §16 (joint-level commands, topics) and [../ros2_sensors.md](../ros2_sensors.md) §17 (cameras, LiDAR and sensors of the machines with joint-level commands)
- [../ros2.md](../ros2.md) §19 (a sample relay from standard messages, `Twist` / `JointState`, to the command of a sample converter; a small example of a node in front of the bridge)
- [../machine_io.md](../machine_io.md) (profiles, sensor suites, `RawCommandSink`, adding a profile for your machine in §9)
- [../ext_topics_bridge.md](../ext_topics_bridge.md) (extension: the external topic bridge and its mapping constants)
- [../interface_contract.md](../interface_contract.md) (the contract: time, expiry, schemas, sensors)
- [policies_and_backends.md](policies_and_backends.md) (a policy or a backend instead of an I/O layer)
- [tutorial_own_machine.md](tutorial_own_machine.md) (your own machine as a machine package, with its converter) and [own_machine_models.md](own_machine_models.md) (models in the source tree)
- [../ros2.md §16](../ros2.md#16-joint-level-commands-and-conversion-from-received-signals) (joint-level commands) and [../machine_io.md](../machine_io.md) (machine I/O)
