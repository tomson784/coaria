"""Joint converter of the sample mucking loader ([control] converter in coaria_machine.toml).

The developer's signal (what the ROS 2 topic carries, `schema`), a stand-in for an operator's
levers or a controller's output:

- `travel_speed` (m/s): wheel spin of all four wheels (`drive`, rad/s = speed / wheel radius);
- `articulation` (rad): the articulation angle target (the joint is in position mode);
- `boom_lever`, `bucket_lever` (percent, -100..100): joint rates, 100 % = the joint's speed
  limit (velocity mode);
- `side_dump_lever` (percent, -100..100): joint torque of the side dump, 100 % = its effort
  limit (torque mode, N m).

The joint command (`joint_schema`, `sample_mucking_loader_joints/0.2`) takes, per joint, the
value of its drive mode (`MachineInfo.joint_modes`): position rad, velocity rad/s, torque N m.
The neutral / fallback signal (all 0) converts to the joint fallback (0 rates, articulation 0,
torque 0: on expiry the simulator holds the position and torque joints where they are).
"""
from coaria.core.machine import ChannelSpec, MachineSchema, SchemaRole


class MuckingLoaderConverter:
    def __init__(self, info):
        self.joint_schema = js = info.joint_schema
        self.info = info
        steer = js.inputs[js.input_index("articulation_joint")]
        self._limits = {c.name: (c.lo, c.hi) for c in js.inputs}
        self.schema = MachineSchema(
            machine="sample_mucking_loader_levers", version="0.1",
            inputs=(ChannelSpec("travel_speed", "m/s", -2.5, 2.5),
                    ChannelSpec("articulation", "rad", steer.lo, steer.hi),
                    ChannelSpec("boom_lever", "percent", -100.0, 100.0),
                    ChannelSpec("bucket_lever", "percent", -100.0, 100.0),
                    ChannelSpec("side_dump_lever", "percent", -100.0, 100.0)),
            outputs=js.outputs, role=SchemaRole.RAW)

    def convert(self, values):
        speed, steer, boom, bucket, side = values
        lim = self._limits
        out = {"drive": speed / self.info.wheel_radius,
               "articulation_joint": steer,
               "boom_joint": boom / 100.0 * lim["boom_joint"][1],
               "bucket_joint": bucket / 100.0 * lim["bucket_joint"][1],
               "side_dump_joint": side / 100.0 * lim["side_dump_joint"][1]}
        return tuple(float(out[c.name]) for c in self.joint_schema.inputs)


def make_converter(info):
    return MuckingLoaderConverter(info)
