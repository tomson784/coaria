"""Sample motion for machines that go down into a pit (`scripts/run_scene.py --policy pit`): lift the
tool, drive down to the middle, wait, drive up on the other side. All other machines stand still.

    policy = PitDrive({name: m.schema for name, m in scene.machines.items()}, routes)
    for name, cmd in policy.act(obs).items():
        scene.machines[name].send_command(cmd)

`routes`: a `PitRoute` by machine name (`coaria.backends.site_scenarios.pit_routes` makes them from the
places in the file). Its inputs are the joint angles and the wheel or track speeds that the machines
report; it does not steer. Standard library and Core only."""
from __future__ import annotations

from collections.abc import Mapping
from dataclasses import dataclass, field

from coaria.core.contracts import Observation
from coaria.core.machine import MachineCommand, MachineSchema
from coaria.policies.scene_sample import VALID_NS, SceneSample

SPEED = 1.0  # m/s
LIFT_RATE = 0.2  # rad/s
WAIT_S = 3.0  # in the middle


@dataclass(frozen=True)
class PitRoute:
    """Way of one machine, m along its heading from the start."""
    middle: float
    end: float
    drives: tuple[str, ...]  # names of its wheel or track inputs
    radius: float  # m, of what these turn
    lift: Mapping[str, float] = field(default_factory=dict)  # joint -> angle to drive with (rad)


class PitDrive:
    """One command per machine and control step."""

    def __init__(self, schemas: Mapping[str, MachineSchema], routes: Mapping[str, PitRoute]) -> None:
        self.schemas, self.routes = dict(schemas), dict(routes)
        self._still = SceneSample(schemas, fraction=0.0)
        self.travelled = dict.fromkeys(self.routes, 0.0)  # m, from the reported speeds
        self._waited = dict.fromkeys(self.routes, 0.0)  # s
        self._last_ns: int | None = None

    @property
    def done(self) -> bool:
        return all(self.travelled[n] >= r.end for n, r in self.routes.items())

    def act(self, obs: Mapping[str, Observation]) -> dict[str, MachineCommand]:
        """The commands for the observations of this step, by machine name."""
        out = self._still.act(obs)
        for name, route in self.routes.items():
            o, schema = obs[name], self.schemas[name]
            dt = 0.0 if self._last_ns is None else (o.stamp.ns - self._last_ns) / 1e9
            now = schema.named(o.machine.values, outputs=True)
            spin = sum(now[f"{d}_velocity"] for d in route.drives) / len(route.drives)
            s = self.travelled[name] = self.travelled[name] + spin * route.radius * dt
            inputs = {c.name: c for c in schema.inputs}
            values = dict.fromkeys(inputs, 0.0)
            lifted = True
            for joint, angle in route.lift.items():
                gap = angle - now[f"{joint}_position"]
                lifted = lifted and abs(gap) < 0.02
                values[joint] = min(max(2.0 * gap, -LIFT_RATE), LIFT_RATE)
            waiting = s >= route.middle and self._waited[name] < WAIT_S
            if waiting:
                self._waited[name] += dt
            if (lifted or s > 0.5) and not waiting and s < route.end:
                values |= dict.fromkeys(route.drives, SPEED / route.radius)
            values = {n: min(max(v, inputs[n].lo), inputs[n].hi) for n, v in values.items()}
            out[name] = schema.command(o.stamp, o.stamp.ns + VALID_NS, out[name].sequence, **values)
        self._last_ns = next(iter(obs.values())).stamp.ns
        return out


__all__ = ["PitDrive", "PitRoute"]
