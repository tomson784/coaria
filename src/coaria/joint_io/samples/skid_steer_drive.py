"""Sample converter: travel / yaw / work-joint rates -> joint-level commands
of a skid-steered site machine (cad_backhoe, cad_dozer: tracks; cad_truck: 6 wheels).

This is a TEMPLATE for the part a developer replaces. Here the topic carries
(`sample_skid_drive/0.1`, provisional):

| channel | unit | meaning |
|---|---|---|
| `vehicle_speed` | m/s | travel speed demand, forward positive |
| `yaw_rate` | rad/s | turn rate demand, left positive |
| `<joint>_rate` | rad/s | one per work joint (e.g. `boom_joint_rate`), the joint's sign |

and the conversion gives the left / right wheels or tracks the spin
`(vehicle_speed -+ yaw_rate * track / 2) / radius` (rad/s, clipped to the drive limit) and
passes the work-joint rates through. Simplifications of the sample: no slip compensation (a
physical crawler turns noticeably less than the yaw-rate demand: skid steering),
no acceleration limit, a speed beyond the drive limit is clipped per side (the turn then
differs from the demand).

To use your machine's own signal, copy this file, change `schema` and `convert`, and keep the
fallback converting to all zeros (drives stopped, joints held).
"""
from __future__ import annotations

from coaria.core.machine import ChannelSpec, MachineSchema, SchemaRole

from ..converter import MachineInfo


class SkidSteerDriveSample:
    def __init__(self, info: MachineInfo) -> None:
        if not info.wheel_joints or len(info.wheel_sides) != len(info.wheel_joints) \
                or info.track <= 0 or not {"left", "right"} <= set(info.wheel_sides):
            raise ValueError("the skid-steer sample needs left / right wheel or track joints "
                             "and the track width (MachineInfo.wheel_sides, track)")
        self.joint_schema = js = info.joint_schema
        lim = {c.name: c.hi for c in js.inputs}
        self.r, self.track = float(info.wheel_radius), float(info.track)
        self.w_max = min(lim[n] for n in info.wheel_joints)
        self.sides = info.wheel_sides
        self.work = info.work_joints
        v_max = self.w_max * self.r
        self.schema = MachineSchema(
            machine="sample_skid_drive", version="0.1",
            inputs=(ChannelSpec("vehicle_speed", "m/s", -v_max, v_max, doc="forward positive"),
                    ChannelSpec("yaw_rate", "rad/s", -2 * v_max / self.track,
                                2 * v_max / self.track, doc="left positive"))
            + tuple(ChannelSpec(f"{j}_rate", "rad/s", -lim[j], lim[j],
                                doc="work joint rate (joint sign)") for j in self.work),
            outputs=js.outputs,  # the joint / drive encoder feedback, passed through
            role=SchemaRole.RAW)

    def convert(self, values: tuple[float, ...]) -> tuple[float, ...]:
        v, w, *rates = values
        half = w * self.track / 2

        def spin(x: float) -> float:
            return max(-self.w_max, min(self.w_max, x / self.r))

        side = {"left": spin(v - half), "right": spin(v + half)}
        return tuple(rates) + tuple(side[s] for s in self.sides)
