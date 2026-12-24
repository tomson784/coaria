"""Direct path (no ROS) for profiled machines: intent policy -> controller -> RAW ->
`MachineIoBackend`. The policy and the controller see only `Observation.machine` (RAW outputs) and
`Observation.sensors`. Pure Python."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Protocol

from coaria.core.contracts import Observation
from coaria.core.machine import MachineCommand
from coaria.core.machine_io import CommandController, EncodeInfo
from coaria.core.naming import warn_renamed


class IntentPolicy(Protocol):
    def reset(self) -> None: ...
    def act(self, obs: Observation) -> MachineCommand | None: ...  # intent schema


@dataclass(frozen=True)
class ProfiledRunConfig:
    steps: int  # command periods
    seed: int = 0


@dataclass(frozen=True)
class ProfiledStep:
    obs: Observation  # observation the command was computed from
    intent: MachineCommand | None
    raw: MachineCommand
    info: EncodeInfo


def run_profiled_episode(backend, policy: IntentPolicy, controller: CommandController | None = None,
                         cfg: ProfiledRunConfig | None = None, on_step=None, *,
                         encoder: CommandController | None = None) -> list[ProfiledStep]:
    """Reset, then `cfg.steps` command periods. `on_step(step)` (optional) is called after
    each period, e.g. to record evaluation data. Returns the per-period records.
    `encoder=` is the deprecated keyword of `controller`."""
    if encoder is not None:
        if controller is not None:
            raise TypeError("run_profiled_episode: both 'controller' and 'encoder' given")
        warn_renamed("encoder", "controller", "run_profiled_episode")
        controller = encoder
    if controller is None or cfg is None:
        raise TypeError("run_profiled_episode needs a controller and cfg")
    obs = backend.reset(seed=cfg.seed)
    policy.reset()
    state = controller.init()
    out = []
    for _ in range(cfg.steps):
        intent = policy.act(obs)
        state, raw, info = controller.encode(state, intent, obs.machine, obs.sensors, obs.stamp)
        backend.send_command(raw)
        rec = ProfiledStep(obs, intent, raw, info)
        out.append(rec)
        obs = backend.step(backend.ticks_per_command)
        if on_step is not None:
            on_step(rec)
    return out


__all__ = ["IntentPolicy", "ProfiledRunConfig", "ProfiledStep", "run_profiled_episode"]
