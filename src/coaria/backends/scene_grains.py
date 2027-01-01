"""Rigid grains of a scene with several named machines (`machine_scene.MachineScene`): one
`parts.grain_pool.GrainPool` that all machines share, in the Genesis scene of `scene_physics`.

Every grain is taken from a volume the terrain model already moves, and goes back into it when it
comes to rest:
- a bucket (excavator, wheel loader): a part of its cut and of its spill;
- a dozer blade: a part of its cut, ahead of the moldboard;
- a dump truck: a part of what a tipped bed pours.
A grain that settles in the bucket it came from joins that payload, one that comes to rest over a
truck bed joins that load, any other the terrain. A machine of kind `custom` gives no grains.

The grains hit the ground, the bodies of dynamic machines, and the tools: an invisible proxy of the
plates of every bucket and blade, and the hollow bucket itself of a dynamic wheel loader. The body
and the bed of a kinematic machine do not stop them, and neither do the piles."""
from __future__ import annotations

from functools import partial
from types import SimpleNamespace

import numpy as np

from coaria.backends.parts.grain_sources import blade_grains, pour_grains
from coaria.backends.parts.loader_kinematics import POOL_JUMP_SPEED, _calm_pose, carry_grains
from coaria.backends.parts.pool_scene import (
    add_proxy_grain_pool,
    add_tool_proxy,
    attach_pool,
    check_proxies,
    drive_proxy,
    proxy_plates,
    warm_up_pool,
)
from coaria.backends.parts.scene_reads import links_pos, links_quat
from coaria.backends.parts.tool import tool_pose
from coaria.backends.parts.truck_bed import grain_into_bed
from coaria.robots.registry import DOZER, EXCAVATOR, WHEEL_LOADER

BUCKETS = (EXCAVATOR, WHEEL_LOADER)
UPDATE_HZ = 20  # grains back into the terrain, the payloads and the beds
WARMUP_MARGIN = 20.0  # m outside the terrain: where the grains of the warm-up fall


class SceneGrains:
    """The pool, the tool proxies and their hooks. The host of its `GrainPool` (`cfg`,
    `material`, `scene`, `terrain`, `_tick`). `members`: `machine_scene.SceneMachine`s; a machine
    owns the grains that come from it, under its place in this sequence."""

    def __init__(self, cfg, n: int, members, material) -> None:
        if cfg.grain_cohesion < 0:
            raise ValueError("grain_cohesion must be >= 0")
        self.n, self.members, self.material = n, tuple(members), material
        self.beds = tuple(m.bed for m in self.members if m.bed is not None)
        self._owner = {m.name: k for k, m in enumerate(self.members)}
        x, y = cfg.terrain_origin
        self._warmup_xy = x - WARMUP_MARGIN, y - WARMUP_MARGIN
        self.cfg = SimpleNamespace(
            out_dir=cfg.out_dir, seed=cfg.seed, physics_hz=cfg.physics_hz,
            grain_cohesion=cfg.grain_cohesion, hide_parked_grains=cfg.hide_parked_grains,
            grain_spawn_rate=cfg.grain_spawn_rate, grain_cut_fraction=cfg.grain_cut_fraction,
            grain_settle_time=cfg.grain_settle_time, grain_bucket_max=cfg.grain_bucket_max)
        self.dt = 1.0 / cfg.physics_hz
        self.every = cfg.physics_hz // UPDATE_HZ
        self.scene = self.terrain = self.pool = None
        self.proxies: dict = {}  # by machine name
        self._tick = 0
        self._source = None

    # ------------------------------------------------------------------ Genesis scene
    def add_entities(self, scene) -> None:
        """Proxies and grains, before scene.build()."""
        self.scene = scene
        for m in self.members:
            if m.kind == DOZER or (m.kind in BUCKETS
                                   and not (m.kind == WHEEL_LOADER and m.dynamic)):
                self.proxies[m.name] = add_tool_proxy(
                    scene, proxy_plates(m.kind, m.unit.tool_geometry), f"{m.name}_tool_proxy")
        self.pool = add_proxy_grain_pool(self, self.n, generic_opening=True)

    def post_build(self) -> None:
        """After scene.build(), before the machines are placed: the warm-up resets the scene."""
        warm_up_pool(self.scene, self.proxies.values(), self.pool, *self._warmup_xy)

    # ------------------------------------------------------------------ episode
    def restart(self, terrain) -> None:
        """No active grain, on a new `terrain`; after the scene and the machines are reset."""
        self.terrain, self._tick, self._source = terrain, 0, None
        attach_pool(self.pool, terrain, cut_sink=None, spill_sink=terrain.spill_sink,
                    vessel_sink=self._to_bed, payload_sink=self._to_payload)
        self._tool_prev = {}
        self._lip_prev = {}
        self._T_prev = self._proxy_targets()
        self.log = {"proxy_err_max_m": 0.0, "proxy_jumps": [], "tool_jumps": 0, "carried": 0,
                    "dynamic_err_max_m3": 0.0}

    def _proxy_targets(self) -> dict:
        return {m.name: m.unit.tool_T() for m in self.members if m.name in self.proxies}

    # ------------------------------------------------------------------ sources
    def source(self, member) -> None:
        """The grains that spawn from now on come from `member`; None: from nobody."""
        kind = None if member is None else member.kind
        self._source = member
        self.terrain.cut_sink = (self._cut if kind in BUCKETS
                                 else self._blade if kind == DOZER else None)
        if member is not None:
            self.pool.set_owner(self._owner[member.name])

    @staticmethod
    def _jumps(member) -> bool:
        """Whether the pose of the tool can jump: a kinematic wheel loader follows the terrain. A fast
        motion of any other tool is real (the bucket of a large excavator that swings: 6 m/s)."""
        return member.kind == WHEEL_LOADER and not member.dynamic

    def _spawn_pose(self, pose):
        """`pose` with the velocity that new grains of the source get: none of a pose jump."""
        return _calm_pose(pose) if self._jumps(self._source) else pose

    def _cut(self, dv: float, geom, pose) -> float:
        return self.pool.cut_sink(dv, geom, self._spawn_pose(pose))

    def _blade(self, dv: float, geom, pose) -> float:
        return blade_grains(self.pool, dv, geom, self._spawn_pose(pose))

    def spill(self, out: float, geom, pose) -> float:
        """The part of a bucket's spill away from every truck bed that falls as grains."""
        if self._source is None or self._source.kind not in BUCKETS:
            return 0.0
        return self.pool.spill_sink(out, geom, self._spawn_pose(pose))

    def pour(self, member):
        """Grain hook of `truck_bed.pour_tipped` for the bed of `member`."""
        def hook(out: float, lip: np.ndarray, v_out: np.ndarray) -> float:
            self.pool.set_owner(self._owner[member.name])
            prev = self._lip_prev.get(member.name)
            self._lip_prev[member.name] = self._tick, lip.copy()
            v = np.zeros(3)
            if prev is not None and prev[0] == self._tick - 1:
                v = (lip - prev[1]) / self.dt
                if float(np.linalg.norm(v)) > POOL_JUMP_SPEED:
                    v = np.zeros(3)
            spec = member.unit.spec
            return pour_grains(self.pool, out, member.bed.T[:3, :3], lip, v + v_out,
                               spec.extra["vessel_box"][1])
        return hook

    # ------------------------------------------------------------------ one tick
    def before_step(self) -> None:
        """The proxies follow their tools over the coming step, the grains hold together."""
        T = self._proxy_targets()
        for name, px in self.proxies.items():
            jumps = self._jumps(self.members[self._owner[name]])
            drive_proxy(px, self._T_prev[name], T[name], self.dt, jump_speed=POOL_JUMP_SPEED,
                        carry=partial(self._carry, name) if jumps else None)
        self._T_prev = T
        self.pool.apply_cohesion(self.dt)

    def _carry(self, name: str, T_a: np.ndarray, T_b: np.ndarray) -> None:
        """A pose jump of a tool takes along what its bucket holds."""
        self.log["tool_jumps"] += 1
        m = self.members[self._owner[name]]
        self.log["carried"] += carry_grains(self.scene.sim.rigid_solver, self.pool,
                                            m.unit.tool_geometry, T_a, T_b)

    def after_step(self) -> None:
        """At `UPDATE_HZ` the grains that came to rest go back; the end of the tick."""
        if self._tick % self.every == 0:
            dt = self.every * self.dt
            tools = {}
            for k, m in enumerate(self.members):
                if m.kind in BUCKETS:
                    # what the grains touched: the proxy ended the step at `_T_prev`
                    T, g = self._T_prev.get(m.name), m.unit.tool_geometry
                    if T is None:  # a hollow bucket: the simulated one
                        T = m.unit.tool_T()
                    pose, self._tool_prev[k] = tool_pose(g, T[:3, 3], T[:3, :3],
                                                         self._tool_prev.get(k), dt)
                    tools[k] = g, pose
            self.pool.update_tools(tools, dt)
            check_proxies(self.proxies, self.log, self._tick * self.dt)
            self.log["dynamic_err_max_m3"] = max(
                self.log["dynamic_err_max_m3"],
                abs(self.terrain.dynamic_volume - self.pool.active_volume))
        self._tick += 1

    def _to_payload(self, owner: int, vol: float) -> None:
        self.members[owner].slot.payload_volume += vol

    def _to_bed(self, p: np.ndarray, vol: float) -> bool:
        return grain_into_bed(self.beds, p, vol) is not None

    # ------------------------------------------------------------------ results
    def poses(self) -> tuple[np.ndarray, np.ndarray]:
        """Positions and quaternions of the grains, for drawing."""
        solver, links = self.scene.sim.rigid_solver, self.pool.links
        return links_pos(solver, links), links_quat(solver, links)

    def summary(self) -> dict:
        """Counts since the reset, for a report."""
        p = self.pool
        return {"n": p.n, "grain_cohesion": self.cfg.grain_cohesion, "stats": dict(p.stats),
                "by_machine": {self.members[o].name: dict(v)
                               for o, v in sorted(p.owner_stats.items())},
                "active_end": int(p.active.sum()), "active_end_m3": p.active_volume, **self.log}


__all__ = ["SceneGrains"]
