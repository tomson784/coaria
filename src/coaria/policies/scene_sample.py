"""Sample commands for a scene with several machines (`scripts/run_scene.py`): joint-level inputs
by machine name.

    policy = SceneSample({name: m.schema for name, m in scene.machines.items()})
    for name, cmd in policy.act(obs).items():
        scene.machines[name].send_command(cmd)

They show how to address the machines and do no work: every work joint and drive moves slowly to
and fro around its start. Not part of the agreed contract. Standard library and Core only."""
from __future__ import annotations

import math
from collections.abc import Mapping

from coaria.core.contracts import Observation
from coaria.core.machine import MachineCommand, MachineSchema, joint_modes

PERIOD_S = 8.0  # to and fro
FRACTION = 0.12  # of the smaller limit of a speed, of the free range of a position
VALID_NS = 100_000_000  # two control periods at 20 Hz


class SceneSample:
    """One command per machine and control step. `fraction` 0: every machine stands still."""

    def __init__(self, schemas: Mapping[str, MachineSchema], fraction: float = FRACTION) -> None:
        self.schemas = dict(schemas)
        self.fraction = fraction
        self.sequence = 0
        self._modes = {n: joint_modes(s) for n, s in self.schemas.items()}
        self._centre: dict[tuple[str, str], float] = {}  # position inputs: where they started

    def _input(self, name: str, c, wave: float, obs: Observation) -> float:
        if self._modes[name][c.name] != "position":
            return wave * min(abs(c.lo), abs(c.hi))
        key = (name, c.name)
        if key not in self._centre:
            q = self.schemas[name].named(obs.machine.values, outputs=True)[f"{c.name}_position"]
            self._centre[key] = min(max(q, c.lo), c.hi)
        q0 = self._centre[key]
        return q0 + wave * min(q0 - c.lo, c.hi - q0)

    def act(self, obs: Mapping[str, Observation]) -> dict[str, MachineCommand]:
        """The commands for the observations of this step, by machine name."""
        out = {}
        for i, (name, schema) in enumerate(self.schemas.items()):
            st = obs[name].stamp
            # every machine at its own time; one full period ends where it started
            wave = self.fraction * math.sin(2 * math.pi * (st.ns / 1e9 / PERIOD_S)) \
                * (-1.0 if i % 2 else 1.0)
            out[name] = schema.command(st, st.ns + VALID_NS, self.sequence, **{
                c.name: self._input(name, c, wave, obs[name]) for c in schema.inputs})
        self.sequence += 1
        return out


__all__ = ["SceneSample"]
