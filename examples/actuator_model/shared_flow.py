"""Sample actuator model: the work joints share one flow, so they slow down when they move together.

    --actuators examples/actuator_model/shared_flow.toml

It shows how to write a model of your own (docs/extending/actuator_models.md); the values are
invented and it is no model of a real hydraulic system. Copy the file and change it.
"""
from coaria.core.joint_response import TRAVEL, PerJointResponse


class SharedFlow(PerJointResponse):
    """First every channel for itself: `[channels]` with dead time, lag and rate limit, as "per_joint".
    Then the work joints with velocity commands get at most `flow` together.

    [params]
    flow: what the pump gives; 1.0 moves one joint with `use` 1.0 at full speed.
    use: what a joint takes at full speed, by role or joint name (default 1.0)."""

    def __init__(self, channels, tick_ns, config):
        super().__init__(channels, tick_ns, config)
        params = dict(config.params)
        self.flow = float(params.pop("flow", 1.0))
        use = dict(params.pop("use", {}))
        if params or self.flow <= 0:
            raise ValueError(f"params are flow (above 0) and use, got {dict(config.params)}")
        # what 1 rad/s (or m/s) of each channel takes, 0: not from this pump
        self.per_speed = [
            float(use.get(c.name, use.get(c.group, 1.0))) / c.scale
            if c.mode == "velocity" and c.group != TRAVEL else 0.0 for c in self.channels]

    def step(self, command, position, velocity, hold):
        out = super().step(command, position, velocity, hold)
        need = sum(k * abs(u) for k, u in zip(self.per_speed, out, strict=True) if k)
        if need <= self.flow:
            return out
        share = self.flow / need
        return [u * share if k else u for k, u in zip(self.per_speed, out, strict=True)]
