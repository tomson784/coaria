"""Sample motion for a scene with an excavator and a dump truck (`scripts/run_scene.py --policy
trench`): the excavator digs a trench and fills the truck that stands beside it, the other machines
stand still.

    policy = TrenchLoading({name: m.schema for name, m in scene.machines.items()}, "digger", trench)
    for name, cmd in policy.act(obs).items():
        scene.machines[name].send_command(cmd)

`trench`: an `ExcavatorTrenchPolicy` with the truck of the site plan
(`coaria.backends.site_scenarios.trench_loading` makes it from the places in the file). Its inputs
are the joint angles that the excavator reports; the machine is taken to stay where it started."""
from __future__ import annotations

from collections.abc import Mapping

from coaria.core.contracts import Observation
from coaria.core.machine import MachineCommand, MachineSchema
from coaria.policies.scene_sample import VALID_NS, SceneSample
from coaria.policies.site_scripts import ExcavatorTrenchPolicy
from coaria.robots.site_commands import SiteState


class TrenchLoading:
    """One command per machine and control step."""

    def __init__(self, schemas: Mapping[str, MachineSchema], excavator: str,
                 trench: ExcavatorTrenchPolicy) -> None:
        self.excavator, self.trench = excavator, trench
        self._schema = schemas[excavator]
        self._inputs = {c.name: c for c in self._schema.inputs}
        self._still = SceneSample(schemas, fraction=0.0)

    @property
    def done(self) -> bool:
        return self.trench.phase == "done"

    def act(self, obs: Mapping[str, Observation]) -> dict[str, MachineCommand]:
        """The commands for the observations of this step, by machine name."""
        out = self._still.act(obs)
        o, joints = obs[self.excavator], self.trench.spec.joints
        q = self._schema.named(o.machine.values, outputs=True)
        rates = self.trench.act(SiteState(
            t=o.stamp.ns / 1e9, x=0.0, y=0.0, yaw=0.0, v=0.0,
            joints={role: q[f"{j}_position"] for role, j in joints.items()})).joint_rates
        speed = dict.fromkeys(self._inputs, 0.0)
        for role, rate in rates.items():
            c = self._inputs[joints[role]]
            speed[c.name] = min(max(float(rate), c.lo), c.hi)
        out[self.excavator] = self._schema.command(o.stamp, o.stamp.ns + VALID_NS,
                                                   out[self.excavator].sequence, **speed)
        return out


__all__ = ["TrenchLoading"]
