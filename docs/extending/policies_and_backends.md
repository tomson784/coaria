# Adding policies and backends

English | [日本語](policies_and_backends.ja.md)

Audience: people who build scripted or trained-model policies, and people who connect another simulator or the replay of recordings as a backend.

The policy (the part that decides the next command from observations; `Policy` in the code, `act(observation) -> Action`) and the backend are connected only through the contracts (`coaria.core.contracts`, `coaria.core.machine`). Each is kept replaceable without knowing about the other.

## Contents

<!-- toc:start -->
- [1. Commands on two layers](#1-commands-on-two-layers)
- [2. Adding a policy](#2-adding-a-policy)
  - [2.1 Form](#21-form)
  - [2.2 The only input is the Observation](#22-the-only-input-is-the-observation)
  - [2.3 Output rules](#23-output-rules)
  - [2.4 Policies that issue machine-level commands](#24-policies-that-issue-machine-level-commands)
  - [2.5 Trained models](#25-trained-models)
  - [2.6 Testing policies](#26-testing-policies)
- [3. Adding a backend](#3-adding-a-backend)
  - [3.1 Form (`core/interfaces.py`)](#31-form-coreinterfacespy)
  - [3.2 Rules to keep](#32-rules-to-keep)
  - [3.3 Backends that accept machine-level commands](#33-backends-that-accept-machine-level-commands)
  - [3.4 When using Genesis](#34-when-using-genesis)
- [4. Contract tests](#4-contract-tests)
<!-- toc:end -->

---

## 1. Commands on two layers

| Layer | Type | Contents | Backends that accept it |
|---|---|---|---|
| Upper-level setpoints | `Action` | Target vehicle speed, target articulation angle, target angular velocities of boom and bucket (4 values) | `MockBackend`, Genesis wheel loader |
| Machine level | `MachineCommand` | Pedals, levers, switches (normalized, with a schema) | `MockMachineBackend`, Genesis wheel loader (`control_mode="machine"`) |
| Machine level (joint commands) | `MachineCommand` (schema `<model>_joints/0.1`; `/0.2` for a machine package of kind `custom`) | One value per driven joint (wheels and tracks included; [control_io.md §3.1](control_io.md#31-what-the-simulator-takes)) | Genesis wheel loader (`control_mode="joint"`), `SiteJointBackend` (cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages) |

- The rules for time, expiry, and sequence are the same for both (`docs/interface_contract.md`).
  - `Stamp(ns, domain, epoch)`. `ns` is an integer number of nanoseconds.
  - The `stamp` of a command is the time of the observation it was based on.
  - A command is valid only when `stamp.ns <= now.ns < valid_until_ns` and the domain and epoch match.
  - `sequence` increases monotonically.
- cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages take joint-level commands through `SiteJointBackend` (`backends/site_joint.py`). `SiteDriveCommand` (`robots/site_commands.py`), used by the policies of `run_site.py`, is provisional and is none of the above (machines.md §3.1).

A schematic of where the commands on the two layers flow from and to.

![Flow of upper-level setpoints and machine-level commands](../images/extending/two_layer_commands.png)

*Schematic. Upper-level setpoints (`Action`) are passed directly to the Backend, or converted by `TargetTracker` into machine-level commands (`MachineCommand`). The real-machine ECU (electronic control unit) in gray dashed lines only has its form aligned so that it could accept the same commands; it is on the integrator side, not part of COARIA. Only quantities that can also be measured on a real machine return to the policy and the tracking control (no ground truth). How it was made: `scripts/docs_figures/extending.py` (`fig_two_layers`).*

---

## 2. Adding a policy

### 2.1 Form

Create a class that satisfies `coaria.core.interfaces.Policy`.

```python
from coaria.core.contracts import Action, Observation


class CreepForward:
    """Example: drive slowly forward until 4 m have been travelled (dead reckoning)."""

    def __init__(self, period_ns: int) -> None:
        self.period_ns = period_ns
        self.reset()

    def reset(self) -> None:
        self.seq, self.dist, self.last_ns = 0, 0.0, None

    def act(self, obs: Observation) -> Action:
        if self.last_ns is not None:
            self.dist += obs.state.vehicle_velocity * (obs.stamp.ns - self.last_ns) / 1e9
        self.last_ns = obs.stamp.ns
        self.seq += 1
        v = 0.5 if self.dist < 4.0 else 0.0
        return Action(obs.stamp, obs.stamp.ns + 2 * self.period_ns, self.seq,
                      target_vehicle_velocity=v)
```

This is an example of how to write one (it is not in `policies/`). Run it for 400 steps with `MockBackend` as below and it stops at about 4 m. `run_episode` also calls `connect()`.

```python
from coaria.backends.mock import MockBackend
from coaria.core.config import RunConfig
from coaria.core.runtime import run_episode

result = run_episode(MockBackend(), CreepForward(50_000_000), RunConfig(steps=400))
```

The models to follow are `policies/wheel_loader_dig.py` (dig sequence) and `policies/truck_loading.py` (truck loading).

### 2.2 The only input is the Observation

- What you may use:
  - `obs.stamp` (time)
  - `obs.state` (`RobotState`: vehicle speed, articulation angle, boom angle, bucket angle)
  - `obs.sensors` (`SensorFrame` from cameras and so on; each has the `stamp` of its acquisition time)
  - `obs.machine` (`MachineFeedback`; only when present, otherwise `None`)
  - Scenario knowledge passed at construction (pile position, truck position, and so on). Limited to information a person could also provide on a real machine.
  - Quantities computed from your own past inputs (dead reckoning and the like).
- **What you must not use:** the backend's `ground_truth()` (exact payload amount, true position, terrain height field, rock positions, and so on), and internal state such as `backend.terrain`. They are not available on a real machine.
- Reading ground truth for evaluation or recording is done outside the policy (on the script side). `scripts/run_dig.py` is an example.
- The policies of `run_site.py` (`policies/site_scripts.py`) receive only `SiteState` (time, body position, height, heading and pitch, velocity, joint angles). They are assumed to come from GNSS and an IMU.

### 2.3 Output rules

- Set `Action.stamp` to the received `obs.stamp`. Do not use the host clock.
- Set `valid_until_ns` from the observation clock. One to two times the control period is a guideline (two times in the example).
- Increase `sequence` by one each time. It may be reset in `reset()` (the backend advances the epoch on `reset` and forgets the previous sequence).
- Keep values finite. `Action` rejects non-finite values with `ValueError`.
- Range limits are applied by the backend (the Mock limits are assumed values for testing, not real-machine limits).

### 2.4 Policies that issue machine-level commands

Build commands from the schema. Channels you do not specify take their release values.

```python
from coaria.backends.mock_machine import MockMachineBackend
from coaria.core.machine import WHEEL_LOADER_SCHEMA as S

be = MockMachineBackend(tick_ns=10_000_000)
be.connect()
obs = be.observe()
seq = 0
for _ in range(100):  # 50 Hz commands, 100 ms validity
    seq += 1
    cmd = S.command(obs.stamp, obs.stamp.ns + 100_000_000, seq,
                    accelerator=0.6, direction=1.0, boom_lever=0.5)
    be.send_command(cmd)
    obs = be.step(2)
print(obs.machine.command_state, S.named(obs.machine.values, outputs=True)["vehicle_speed"])
be.disconnect()
```

This example prints `ACTIVE` and the vehicle speed. The vehicle speed comes from the Mock's assumed drive model, not from a real machine's response.

- Out-of-range values are rejected without clamping (`ValueError`).
- On expiry, the backend uses the `fallback` inputs (brake 1, forward/reverse neutral) and sets `command_state` to `EXPIRED`. This is a simulation convention.
- The tracking control that turns setpoints (equivalent to `Action`) into machine-level commands is `coaria.control.TargetTracker` (M4). The same one is used by the ROS 2 tracker node and by the direct path without ROS. The computation is in §11.3 of [../algorithms.md](../algorithms.md).

### 2.5 Trained models

- Keep torch and similar libraries enclosed inside the policy module. Do not import them from `core` or `terrain`.
- Doing heavy imports lazily when the policy is constructed avoids trouble in tests and with the Mock.
- Record observations and actions with aligned times (`SensorFrame.stamp` is the acquisition time).
- A LeRobot dataset can be made by recording and conversion ([adapter README](../../src/coaria/adapters/README.md)). There is no path to drive a machine from LeRobot with a trained model, and no Gymnasium environment (roadmap P5).

### 2.6 Testing policies

- Without a backend, feed synthesized `Observation`s and check the output of `act` (time, expiry, sequence, values).
- With `MockBackend` and `coaria.core.runtime.run_episode`, run a fixed number of steps and check that the result is the same (`tests/test_contract.py::test_run_deterministic`).
- Check task success in Genesis with the scripts (`run_dig.py`, `run_truck_loading.py`). Record the resulting numbers together with the conditions.

---

## 3. Adding a backend

### 3.1 Form (`core/interfaces.py`)

| Protocol | What it requires | Applies to |
|---|---|---|
| `RobotBackend` | `capabilities`, `connect()`, `disconnect()`, `observe()`, `send_action(action)` | Both real machines and simulators |
| `SimulationBackend` | In addition to the above, `reset(seed=)`, `step(ticks)` | Simulators only |

- **`step` / `reset` are not required of real machines.** Time does not stop on a real machine.
- `Capabilities`: name, `simulation`, `can_step`, `can_reset`, `devices`, `sensors`, `state_source` (`ideal`: noise-free simulator values; `measured`: only what the machine reports; `docs/interface_contract.md`).

### 3.2 Rules to keep

`backends/mock.py` (`MockBackend`) and `backends/mock_machine.py` (`MockMachineBackend`) are the models to follow.

| Item | Rule |
|---|---|
| Connection | Calling `observe` / `step` while not connected raises `RuntimeError`. A second `connect` also raises `RuntimeError` |
| Time | `Stamp(tick × tick_ns, ClockDomain.SIM, epoch)`. `tick_ns` is an integer, and the physics frequency divides 1e9 evenly |
| reset | Advance the epoch by one, set tick to 0, set the last received sequence to −1, discard commands |
| Command acceptance | Commands that are expired, have a future time, a different clock or epoch, or a sequence that has not increased raise `ValueError` |
| Command expiry | Do not use a command after it expires. The Mock stops and holds its angles. At the machine level, `fallback` |
| Observation | Do not put ground truth into the `Observation`. Provide ground truth through a separate entry point such as `ground_truth()` |
| Sensors | `SensorFrame.stamp` is the acquisition time. Frames that arrive late also carry their acquisition time (asynchronous rendering) |
| Physics loop | Do not wait for rendering or communication (ROS publish and so on). Wait only when explicitly requested, for lockstep or recording |
| Scene | Do not rebuild it every frame |

### 3.3 Backends that accept machine-level commands

- Add `send_command(cmd)` and pass the command through `validate_command(cmd, schema, now, last_sequence)`.
- In `step`, feed the drive model with the command's values if the command is valid, and with `schema.fallback_inputs()` otherwise.
- In `observe`, put `MachineFeedback` (output values, `command_state`, last sequence, inputs in effect) into `Observation.machine`.
- The ROS 2 SIM bridge (M3, [../ros2.md](../ros2.md)) hosts a backend that satisfies `CommandSimBackend` (`core/interfaces.py`; `connect`, `disconnect`, `observe`, `send_command`, `step`, `schema`, `tick_ns`). `make_backend` (`adapters/ros2/backend.py`) builds `MockMachineBackend` (`mock`), `GenesisWheelLoaderBackend` (`genesis`) or, for cad_backhoe, cad_backhoe20, cad_dozer, cad_truck and machine packages, `SiteJointBackend`.
- A backend with several machines satisfies `SceneBackend` (`core/interfaces.py`): one clock, `step` and `reset` for all, and `machines`, a `MachinePort` by name (`name`, `model`, `schema`, `send_command`). `coaria.core.scene` and `coaria.core.command_slot` hold the clock and the command rules. Examples: `backends/mock_scene.py` (standard library only) and `backends/machine_scene.py`.

### 3.4 When using Genesis

- Do `import genesis` lazily (so that `import coaria` alone does not need Genesis).
- Keep the terrain conventions of `terrain_algorithms.md` (ledger, `revision`, check display and collision separately).
- Measure speed per phase with `timing` or the like, and record it together with the conditions.

---

## 4. Contract tests

A new backend passes the same contract tests as the Mock. In the following form, the Mock and your backend can be run side by side.

```python
import pytest

from coaria.backends.mock import MockBackend
from coaria.core.contracts import Action, ClockDomain, Stamp


@pytest.fixture(params=[MockBackend])  # add your backend class here
def backend(request):
    b = request.param()
    b.connect()
    yield b
    b.disconnect()


def _act(obs, seq, ms=50, **kw):
    return Action(obs.stamp, obs.stamp.ns + ms * 1_000_000, seq, **kw)


def test_clock_and_sequence_rules(backend):
    obs = backend.reset(seed=0)
    assert obs.stamp.domain is ClockDomain.SIM
    a = _act(obs, 1)
    backend.send_action(a)
    with pytest.raises(ValueError):
        backend.send_action(a)  # sequence must increase
    obs2 = backend.reset(seed=0)
    assert obs2.stamp.epoch != obs.stamp.epoch
    with pytest.raises(ValueError):
        backend.send_action(_act(obs, 2))  # old epoch
    with pytest.raises(ValueError):
        backend.send_action(Action(Stamp(0, ClockDomain.ROS, obs2.stamp.epoch), 10**8, 3))


def test_time_advances_by_whole_ticks(backend):
    obs = backend.reset(seed=0)
    obs1 = backend.step(5)
    assert obs1.stamp.ns - obs.stamp.ns == 5 * backend.tick_ns


def test_expired_action_is_not_applied(backend):
    obs = backend.reset(seed=0)
    backend.send_action(_act(obs, 1, ms=10, target_vehicle_velocity=1.0))
    backend.step(1)
    later = backend.step(5)
    assert later.state.vehicle_velocity == 0.0
```

- This example passes with `MockBackend`. It is not in the repository as a test file.
- The last test assumes the Mock's behavior of stopping on expiry. In a backend with physics, the speed does not become 0 immediately. Rewrite it to match that backend's rules (brake, hold).
- Existing contract tests: `tests/test_contract.py` (`Action`, Mock, run loop), `tests/test_machine_contract.py` (schema, drive model, `MockMachineBackend`, the core having no heavy dependencies).
- Add `pytest.importorskip("genesis")` to tests that need Genesis.
- The contract version is `coaria.core.contracts.INTERFACE_VERSION` (0.4.0, provisional). Do not silently convert between different versions.
