"""Sample converter: a wheel loader's drive signals -> joint-level commands.

This is a TEMPLATE for the part a developer replaces. Here the topic carries four signals
(`sample_wl_drive/0.1`, provisional):

| channel | unit | meaning |
|---|---|---|
| `vehicle_speed` | m/s | travel speed demand, forward positive |
| `articulation_rate` | rad/s | articulation (steering) rate, left positive |
| `boom_rate` | rad/s | boom, raise positive |
| `bucket_rate` | rad/s | bucket, curl positive |

and the conversion gives every wheel the spin `vehicle_speed / wheel_radius` (rad/s), and
passes the three joint rates through. Simplifications of the sample: no difference between
inner and outer wheels while turning (the tyres slip), no acceleration limit (the simulator's
wheel velocity control and torque range do the rest).

To use your machine's own signal (ECU duty, CAN values, lever counts, ...), copy this file,
change `schema` (names, units, ranges, neutral, fallback) and `convert`, and start the bridge
with `--joint-converter your_package.your_module:YourConverter`. Keep the fallback converting
to all zeros (wheels stopped, joints held).
"""
from __future__ import annotations

from coaria.core.machine import ChannelSpec, MachineSchema, SchemaRole

from ..converter import MachineInfo


class WheelLoaderDriveSample:
    def __init__(self, info: MachineInfo) -> None:
        if len(info.work_joints) != 3 or not info.wheel_joints:
            raise ValueError("the wheel-loader sample needs articulation, boom, bucket and "
                             "wheel joints")
        self.joint_schema = js = info.joint_schema
        self.radius = float(info.wheel_radius)
        lim = {c.name: c.hi for c in js.inputs}
        w_max = min(lim[n] for n in info.wheel_joints)
        art, boom, bucket = info.work_joints
        self.schema = MachineSchema(
            machine="sample_wl_drive", version="0.1",
            inputs=(
                ChannelSpec("vehicle_speed", "m/s", -w_max * self.radius, w_max * self.radius,
                            doc="forward positive"),
                ChannelSpec("articulation_rate", "rad/s", -lim[art], lim[art],
                            doc="left positive"),
                ChannelSpec("boom_rate", "rad/s", -lim[boom], lim[boom], doc="raise positive"),
                ChannelSpec("bucket_rate", "rad/s", -lim[bucket], lim[bucket],
                            doc="curl positive"),
            ),
            outputs=js.outputs,  # the joint / wheel encoder feedback, passed through
            role=SchemaRole.RAW)
        self.n_wheels = len(info.wheel_joints)
        self.w_max = w_max

    def convert(self, values: tuple[float, ...]) -> tuple[float, ...]:
        v, art, boom, bucket = values
        # rad/s, the same for every wheel (sample simplification); the clip only absorbs the
        # rounding of (w_max * r) / r at full speed (inputs beyond the range are rejected)
        omega = max(-self.w_max, min(self.w_max, v / self.radius))
        return (art, boom, bucket) + (omega,) * self.n_wheels
