"""Joint converter of the sample excavator package (docs/extending/tutorial_own_machine.md).

A converter turns the signal YOUR controller sends (the `MachineCommand` on the topic) into
the joint-level command the simulator takes (one rate per driven joint, tracks included). The
manifest names it in [control] converter = "control/sample_converter.py:make_converter"; the
bridge loads it with `--joint-converter package` (or this file's path:factory).

This sample's signal (`sample_excavator_cmd/0.1`, an example, not a standard):

| channel | unit | meaning |
|---|---|---|
| `vehicle_speed` | m/s | travel speed, forward positive |
| `yaw_rate` | rad/s | turn rate, left positive |
| `swing_lever`, `boom_lever`, `arm_lever`, `bucket_lever` | -1..1 | lever position; the joint rate is lever x the joint's rate limit, with a dead band of 0.05 |

Fallback (no command or an expired one): all 0, which converts to all 0 (tracks stopped,
joints held), as the simulator requires.
"""
from __future__ import annotations

from coaria.core.machine import ChannelSpec, MachineSchema, SchemaRole
from coaria.joint_io import MachineInfo

DEAD_BAND = 0.05
ROLES = ("swing", "boom", "arm", "bucket")  # MachineInfo.work_joints order ([joints] order)


class SampleExcavatorConverter:
    def __init__(self, info: MachineInfo) -> None:
        self.joint_schema = js = info.joint_schema  # what the simulator takes
        lim = {c.name: c.hi for c in js.inputs}
        self.work = info.work_joints  # URDF joint names, [joints] order
        self.rate_max = [lim[j] for j in self.work]
        self.sides = info.wheel_sides  # "left" / "right" per track drive
        self.r, self.track = float(info.wheel_radius), float(info.track)
        self.w_max = min(lim[n] for n in info.wheel_joints)
        v_max = self.w_max * self.r
        self.schema = MachineSchema(  # what YOUR controller sends
            machine="sample_excavator_cmd", version="0.1",
            inputs=(ChannelSpec("vehicle_speed", "m/s", -v_max, v_max, doc="forward positive"),
                    ChannelSpec("yaw_rate", "rad/s", -2 * v_max / self.track,
                                2 * v_max / self.track, doc="left positive"))
            + tuple(ChannelSpec(f"{role}_lever", "1", -1.0, 1.0, doc=f"{role} lever")
                    for role in ROLES[:len(self.work)]),
            outputs=js.outputs,  # the joint / track encoder feedback, passed through
            role=SchemaRole.RAW)

    def convert(self, values: tuple[float, ...]) -> tuple[float, ...]:
        v, w, *levers = values
        rates = tuple(0.0 if abs(x) < DEAD_BAND else x * m
                      for x, m in zip(levers, self.rate_max, strict=True))
        half = w * self.track / 2

        def spin(x: float) -> float:  # track roller speed (rad/s), within the drive limit
            return max(-self.w_max, min(self.w_max, x / self.r))

        side = {"left": spin(v - half), "right": spin(v + half)}
        return rates + tuple(side[s] for s in self.sides)


def make_converter(info: MachineInfo) -> SampleExcavatorConverter:
    return SampleExcavatorConverter(info)
