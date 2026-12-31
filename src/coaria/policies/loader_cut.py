"""Sample motion of a wheel loader that cuts flat ground in thin layers (`scripts/run_scene.py
--policy strip`): it fills the bucket with a layer, carries the soil out of the area, tips it there and
backs up for the next layer. All other machines stand still.

    policy = StripCut({name: m.schema for name, m in scene.machines.items()}, cuts)
    states = {name: scene.machines[name].state() for name in cuts}
    for name, cmd in policy.act(obs, states).items():
        scene.machines[name].send_command(cmd)

`cuts`: a `LoaderCutPolicy` by machine name (`coaria.backends.site_scenarios.strip_cuts` makes them from
the places in the file). Its inputs are the ideal pose and the joint angles (`SiteState`), not the soil."""
from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass, replace

import numpy as np

from coaria.core.contracts import Observation
from coaria.core.machine import MachineCommand, MachineSchema
from coaria.policies.scene_sample import VALID_NS, SceneSample
from coaria.policies.site_scripts import _Phased, _wrap
from coaria.robots.kinematics import URDFKinematics
from coaria.robots.site_commands import SiteState
from coaria.robots.wheel_loader import WheelLoaderSpec


@dataclass
class LoaderCutScenario:
    """Cuts along x into ground at height 0, in a frame in which the machine looks along +x."""
    ends: tuple[float, float]  # m, x of the ends of the area
    depth: float  # m, how deep it can be dug
    lane_y: float = 0.0
    layer: float = 0.1  # m, how much deeper each pass cuts
    passes: int = 2
    length: float = 7.0  # m of one cut: about what the bucket holds
    slope: float = 0.2  # of the ends of the cut
    attack: float = -0.06  # rad, of the bucket floor against the horizontal
    speed: float = 0.8  # m/s
    carry_speed: float = 1.2
    return_speed: float = -1.4
    gain: float = 6.0  # 1/s, of the arm joints during the cut
    curl: float = 0.8  # rad, boom + bucket with a full bucket
    carry_boom: float = 0.35  # rad
    dump_boom: float = 0.9
    dump_rel: float = -0.7  # rad, boom + bucket
    dump_time: float = 4.0  # s
    clear: float = 2.5  # m beyond the area where the edge is when the bucket opens
    run_up: float = 1.5  # m between the edge and the area before a cut
    # forward speed below which the bucket counts as stuck, for how long, and how far it goes up then
    stall_speed: float = 0.15  # m/s
    stall_time: float = 1.0  # s
    stall_raise: float = 0.02  # m


class LoaderCutPolicy(_Phased):
    """The height of the edge follows a line: down into the ground, along the layer, up again. It comes
    from the pose of the machine (with its pitch) and the arm joints, not from the soil. The bucket keeps
    a flat angle and the boom sets the height; with the boom at its lower stop the bucket tilts further.
    The edge goes down only when the whole floor of the bucket is over the area. When the machine gets
    stuck, the line of this pass goes up a little."""

    def __init__(self, spec: WheelLoaderSpec, kin: URDFKinematics, sc: LoaderCutScenario) -> None:
        self.spec, self.sc, self._kin = spec, sc, kin
        self._boom, self._bucket = kin.limits(spec.boom_joint), kin.limits(spec.bucket_joint)
        ex, ez = spec.bucket.edge_xz
        floor = ex - min(x for x, z in spec.bucket.profile_xz if abs(z - ez) < 0.02)
        self.x0 = sc.ends[0] + floor + 0.1  # where the edge goes down
        self.x1 = min(self.x0 + sc.length, sc.ends[1])  # and where it is up again
        self.deepest = min(sc.layer * sc.passes, sc.depth)
        self.reach = self.edge(0.0, 0.0, 0.0, 0.0, 0.0)[0]  # m, of the lowered bucket
        super().__init__()

    def reset(self) -> None:
        super().reset()
        self.k = 0
        self.raised = 0.0  # m, of the line of this pass
        self.stall_retries: list[tuple[float, float]] = []  # (time, `raised` after it)
        self._slow_t = 0.0

    def check(self) -> None:
        """ValueError if the arm does not reach the angles of this motion."""
        sc, (_, high), (low, curled) = self.sc, self._boom, self._bucket
        if high < sc.dump_boom - 1e-3 or low > sc.dump_rel - sc.dump_boom + 1e-3 \
                or curled < sc.curl - sc.carry_boom - 1e-3:
            raise ValueError("the built-in cut needs a boom that goes up to "
                             f"{sc.dump_boom:g} rad and a bucket joint from "
                             f"{sc.dump_rel - sc.dump_boom:g} to {sc.curl - sc.carry_boom:g} rad")

    @property
    def start_x(self) -> float:
        """x of the base before a cut."""
        return self.sc.ends[0] - self.sc.run_up - self.reach

    def edge(self, x: float, z: float, pitch: float, boom: float, bucket: float) -> tuple[float, float]:
        """x and z of the cutting edge; x, z, pitch: of the base."""
        T = self._kin.link_transform(self.spec.bucket_link,
                                     {self.spec.boom_joint: boom, self.spec.bucket_joint: bucket})
        ex, ez = self.spec.bucket.edge_xz
        px, _, pz = T[:3, :3] @ np.array([ex, 0.0, ez]) + T[:3, 3]
        c, s = math.cos(pitch), math.sin(pitch)
        return float(x + c * px - s * pz), float(z + s * px + c * pz)

    def line(self, x: float) -> float:
        """Height of the edge of this pass at x."""
        depth = min(self.sc.layer * (self.k + 1), self.deepest)
        inside = min(x - self.x0, self.x1 - x) * self.sc.slope
        return self.raised - min(max(inside, 0.0), depth)

    def arm(self, z: float, pitch: float, height: float) -> tuple[float, float]:
        """Boom and bucket angles that put the edge at `height`; z, pitch: of the base."""
        flat = self.sc.attack - pitch
        low = self._boom[0]
        if self.edge(0.0, z, pitch, low, flat - low)[1] < height:
            boom = self._solve(lambda b: self.edge(0.0, z, pitch, b, flat - b)[1] - height,
                               low, low + 0.5)
            return boom, flat - boom
        lowest = max(flat - low - 0.35, self._bucket[0])
        return low, self._solve(lambda q: self.edge(0.0, z, pitch, low, q)[1] - height,
                                lowest, flat - low)

    @staticmethod
    def _solve(f, lo: float, hi: float) -> float:
        """Root of the rising `f` between lo and hi, else the nearer end."""
        for _ in range(16):
            mid = 0.5 * (lo + hi)
            lo, hi = (mid, hi) if f(mid) < 0.0 else (lo, mid)
        return 0.5 * (lo + hi)

    def act(self, s: SiteState) -> dict[str, float]:
        """Speeds of the joints of the machine (rad/s)."""
        dt, sc = self._tick(s), self.sc
        boom, bucket = s.joints["boom"], s.joints["bucket"]
        rel = boom + bucket
        if self.phase == "start":
            # s, for a long area or a start far before it
            self.phase_timeout = max(60.0, 2.0 * (self.sc.ends[1] - s.x) / sc.speed)
            self._goto("cut", s.t)
        ex, _ = self.edge(s.x, s.z, s.pitch, boom, bucket)
        late = self.phase != "start" and self._late(s.t)
        if self.phase == "cut":
            self._slow_t = self._slow_t + dt if s.v < sc.stall_speed and self.phase_t > 3.0 else 0.0
            if self._slow_t > sc.stall_time:
                self._slow_t = 0.0
                self.raised += sc.stall_raise
                self.stall_retries.append((round(s.t, 2), round(self.raised, 3)))
            if ex > self.x1 or late:
                self._goto("curl", s.t)
            before = 0.1 if ex < self.x0 - 0.3 else 0.0  # above the ground on the way there
            height = self.line(ex + 0.1) + before  # a little ahead: the arm follows late
            return self._joints(s, sc.speed, *self.arm(s.z, s.pitch, height), sc.gain)
        full = sc.carry_boom, sc.curl - boom
        if self.phase == "curl":
            if (rel > sc.curl - 0.05 and boom > sc.carry_boom - 0.05) or late:
                self._goto("carry", s.t)
            return self._joints(s, 0.3, *full)
        if self.phase == "carry":
            if ex > sc.ends[1] + sc.clear or late:
                self._goto("raise", s.t)
            return self._joints(s, sc.carry_speed, *full)
        if self.phase == "raise":
            if boom > sc.dump_boom - 0.05 or late:
                self._goto("dump", s.t)
            return self._joints(s, 0.0, sc.dump_boom, sc.curl - boom)
        if self.phase == "dump":
            if (self.phase_t > sc.dump_time and rel < sc.dump_rel + 0.1) or late:
                self._goto("reverse", s.t)
            return self._joints(s, 0.0, sc.dump_boom, sc.dump_rel - boom)
        # level the bucket before the boom goes down: its edge would meet the ground
        level = (0.3 if rel > -0.1 else boom), -boom
        if self.phase == "reverse":
            if s.x < self.start_x or late:
                self.k += 1
                self.raised = self._slow_t = 0.0
                self._goto("cut" if self.k < sc.passes else "done", s.t)
            return self._joints(s, sc.return_speed, *level)
        return self._joints(s, 0.0, *level)

    def _joints(self, s: SiteState, v: float, boom: float, bucket: float,
                gain: float = 3.0) -> dict[str, float]:
        spec = self.spec
        steer = 0.0  # the articulation turns the machine the other way round in reverse
        if v:
            # and folding turns the rear body against the front one: higher gains make it weave
            steer = float(np.clip(-1.0 * _wrap(s.yaw) * math.copysign(1.0, v)
                                  - 0.15 * (s.y - self.sc.lane_y), -0.2, 0.2))
        return {spec.steer_joint: 2.0 * (steer - s.joints["steer"]),
                spec.boom_joint: gain * (boom - s.joints["boom"]),
                spec.bucket_joint: gain * (bucket - s.joints["bucket"]),
                **dict.fromkeys(spec.wheel_joints, v / spec.wheel_radius)}


class StripCut:
    """One command per machine and control step."""

    def __init__(self, schemas: Mapping[str, MachineSchema],
                 cuts: Mapping[str, tuple[LoaderCutPolicy, float]]) -> None:
        """cuts: by machine name its policy and the direction of its x along that of the world (1, -1)."""
        self.schemas, self.cuts = dict(schemas), dict(cuts)
        self._still = SceneSample(schemas, fraction=0.0)

    @property
    def done(self) -> bool:
        return all(p.phase == "done" for p, _ in self.cuts.values())

    def act(self, obs: Mapping[str, Observation],
            states: Mapping[str, SiteState]) -> dict[str, MachineCommand]:
        """The commands for the observations and states of this step, by machine name."""
        out = self._still.act(obs)
        for name, (policy, way) in self.cuts.items():
            schema, stamp, s = self.schemas[name], obs[name].stamp, states[name]
            if way < 0:
                s = replace(s, x=-s.x, y=-s.y, yaw=_wrap(s.yaw + math.pi))
            values = policy.act(s)
            values = {c.name: min(max(values.get(c.name, 0.0), c.lo), c.hi) for c in schema.inputs}
            out[name] = schema.command(stamp, stamp.ns + VALID_NS, out[name].sequence, **values)
        return out


__all__ = ["LoaderCutPolicy", "LoaderCutScenario", "StripCut"]
