# Writing your own hydraulics or actuator model

English | [日本語](actuator_models.ja.md)

Audience: developers who want the joints of a machine to answer their commands as on their own machine, for example joints that share a pump and slow down when they move together.

COARIA has delays per joint only. How hydraulics or motors are modelled is up to you: write one Python class and name it in a settings file. The sources of COARIA stay as they are.

## Contents

<!-- toc:start -->
- [1. Which way fits](#1-which-way-fits)
- [2. What the class gets and returns](#2-what-the-class-gets-and-returns)
- [3. Steps](#3-steps)
  - [3.1 Copy the sample](#31-copy-the-sample)
  - [3.2 Write the settings](#32-write-the-settings)
  - [3.3 Run it](#33-run-it)
- [4. Rules to keep](#4-rules-to-keep)
- [5. Check it](#5-check-it)
<!-- toc:end -->

---

## 1. Which way fits

| What you want | Way |
|---|---|
| Dead time, a lag or a limited rate for each joint | No code: the settings `actuators` ([../manual.md](../manual.md) §4.6) |
| Joints that depend on each other, or another response | **A class of your own: this page** |
| Your own signals (levers, CAN values) as commands | A joint command converter ([control_io.md](control_io.md) §3). It works together with a class of this page, which comes after it |
| Other values of the engine, pump and drive behind the lever commands of `cad_wl` | `WheelLoaderDriveParams` ([machines.md](machines.md) §6.2), from Python: `GenesisWLConfig(control_mode="machine", drive_params=...)`. `actuators` cannot be used with these commands |

---

## 2. What the class gets and returns

It derives from `JointResponse` in [`joint_response.py`](../../src/coaria/core/joint_response.py) and stands between the commands and the joints. It works in both motion models.

| Method | When | What to do |
|---|---|---|
| `__init__(channels, tick_ns, config)` | At the first command | Read the values: `config.params` is the table `[params]` of the settings. Raise `ValueError` for a wrong one |
| `reset(position)` | At the start of an episode | Start at rest |
| `step(command, position, velocity, hold)` | Every physics tick (0.01 s by default) | Return the commands that act in this tick |

- `channels` lists the work joints first, then the travel. The lists in `step` and its result have the same order.
- Each channel has a `name` (the joint), a `group` (its role, for example `boom`; `TRAVEL` for wheels, tracks and travel speed), a `mode` (`position`, `velocity` or `torque`) and a `scale` (its usual full speed).
- `hold` is true when there is no valid command. The velocities in `command` are then 0.
- The soil force, the load of the joints and the pressure are not handed over. A pump that depends on the load cannot be written with this interface.

---

## 3. Steps

### 3.1 Copy the sample

[`shared_flow.py`](../../examples/actuator_model/shared_flow.py) lets the work joints share one flow, and [`shared_flow.toml`](../../examples/actuator_model/shared_flow.toml) holds its values. All values are invented: the sample shows how to write a model and is no model of a real machine.

```bash
cp -r examples/actuator_model ~/my_actuators
```

It derives from `PerJointResponse`, so dead time, lag and rate limit per joint still work. Only the last part is new:

```python
def step(self, command, position, velocity, hold):
    out = super().step(command, position, velocity, hold)       # each joint for itself
    need = sum(k * abs(u) for k, u in zip(self.per_speed, out, strict=True) if k)
    if need <= self.flow:                                       # enough for all
        return out
    share = self.flow / need                                    # all get the same share
    return [u * share if k else u for k, u in zip(self.per_speed, out, strict=True)]
```

### 3.2 Write the settings

```toml
model = "shared_flow.py:SharedFlow"   # path relative to this file

[channels]                            # each joint for itself
default = { deadtime_s = 0.1, tau_s = 0.1 }

[params]                              # for your class
flow = 1.5
use = { boom = 1.0, arm = 0.8, bucket = 0.6, swing = 0.5 }
```

### 3.3 Run it

```bash
PYTHONPATH=src python scripts/run_site.py --machine cad_backhoe --material soil --grains 0 \
    --actuators ~/my_actuators/shared_flow.toml
```

`report.json` holds the model and its values (`actuators`) and the times of the work steps (`phases`). With the values of the sample the built-in motion took 44.8 s, with the same delays but no shared flow (`--actuators 0.1,0.1`) 42.55 s, and with neither 42.2 s (one run each, 2026-12-31).

The other places to name the settings:

| Place | How |
|---|---|
| Every run script and both ROS bridges | `--actuators FILE` |
| One machine of a scene file | `actuators` of the machine ([../manual.md](../manual.md) §4) |
| Your own machine, always | `[actuators]` of the machine package ([machine_package_format.md](machine_package_format.md) §11) |
| Python | `actuators=ActuatorConfig("file.py:Class", params={...})` in the configuration of the simulator |

---

## 4. Rules to keep

- Return one finite number per channel. `None` is only for position and torque channels: the machine then holds that joint.
- A velocity whose command is 0 must reach exactly 0, not only come close to it.
- After `hold` the machine may need its response time to stop, but it must stop.
- A position channel gets the target position itself, not a speed.
- Import only the standard library and `coaria.core` if the class is to run in the ROS bridge and in tests without Genesis.
- Write next to each value where it comes from: a measurement, a document or an assumption.

This is the model of a machine in the simulator. It is not a safety function.

---

## 5. Check it

Test the class without a simulator first. [`test_actuator_example.py`](../../tests/test_actuator_example.py) does it for the sample:

```python
from coaria.core.actuator_table import actuators_from_argument
from coaria.core.joint_response import CommandResponse, velocity_channel

config = actuators_from_argument("examples/actuator_model/shared_flow.toml")
joints = [velocity_channel("boom_joint", "boom", 0.5), velocity_channel("arm_joint", "arm", 0.5)]
response = CommandResponse(config, "my_machine", {"joint": joints})
for _ in range(300):  # 3 s
    speed = response.step("joint", {"boom_joint": 0.5, "arm_joint": 0.5}, {}, {}, 0.01)
print(speed)  # both 0.5 x 1.5 / 1.8
```

1. One joint alone reaches its full speed.
2. Joints that move together change as you expect.
3. After the command 0 every speed becomes exactly 0.
4. Then run the machine and compare `phases` with and without the model.
5. To set the values, give your machine the same commands as the simulator and compare the joint angles over time.
