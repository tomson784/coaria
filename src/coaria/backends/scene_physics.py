"""Simulated bodies of a scene with several named machines (`machine_scene.MachineScene`): the
Genesis scene that holds the ground and the body of every machine in the dynamic motion model.

It draws nothing: `scene_view` has a scene of its own, so cameras do not change the motion. Without
a dynamic machine and rigid grains (`scene_grains`) the scene host makes no `ScenePhysics`.

The machines meet each other: bodies, wheels and tracks as rigid bodies, the work links of a crawler
with everything but the ground (`site_physical.set_tool_masks`). The piles do not collide; plates
under the tracks and boxes under the wheels carry the machines over them. A machine in the kinematic
motion model has no body here."""
from __future__ import annotations

from pathlib import Path

from coaria.robots.registry import WHEEL_LOADER

SUBSTEPS = 2
# rigid collision pairs: the default of Genesis for one or two machines
PAIRS_MIN, PAIRS_PER_MACHINE, PAIRS_PER_GRAIN = 300, 150, 12


class ScenePhysics:
    """The bodies of `members` (dynamic `machine_scene.SceneMachine`s). Every unit gets its `tick`
    and its `support` before `step`, which ends with the `sync` of each. `grains`: the
    `scene_grains.SceneGrains` of the scene."""

    def __init__(self, cfg, members, grains=None) -> None:
        import genesis as gs

        from coaria.backends.site_physical import ELLIPTIC_FRICTION, add_tool_affinity
        if not getattr(gs, "_initialized", False):
            gs.init(backend=gs.cpu, logging_level="warning", seed=cfg.seed)
        self.members = tuple(members)
        # one friction cone for the whole scene
        cone = ({"friction_cone": gs.friction_cone.elliptic} if cfg.resistance != "simple"
                and any(m.model in ELLIPTIC_FRICTION for m in self.members) else {})
        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(dt=1.0 / cfg.physics_hz, substeps=SUBSTEPS),
            rigid_options=gs.options.RigidOptions(
                enable_self_collision=False,
                max_collision_pairs=max(PAIRS_MIN, PAIRS_PER_MACHINE * len(self.members))
                + (PAIRS_PER_GRAIN * grains.n if grains is not None else 0), **cone),
            show_viewer=False)
        self.scene.add_entity(gs.morphs.Plane(visualization=False))
        for m in self.members:
            u = m.unit
            if m.kind == WHEEL_LOADER:
                u.add_entities(self.scene, gs, hollow_bucket=grains is not None, visible=False)
                add_tool_affinity(u.entity)
            else:
                u.add_entities(self.scene, gs, Path(cfg.out_dir) / m.name, m.entry.params)
                add_tool_affinity(u.phys.entity)
        if grains is not None:
            grains.add_entities(self.scene)
        # nothing is drawn from this scene: without an offscreen renderer it has no GL context, which
        # would also take that of an open viewer away
        self.scene.visualizer.rasterizer._offscreen = False
        self.scene.build()
        if grains is not None:
            grains.post_build()
        for m in self.members:
            m.unit.post_build()

    def restart(self) -> None:
        """Every body at its start pose at rest, after the `reset` of the units."""
        self.scene.reset()
        for m in self.members:
            m.unit.supports_parked()
            m.unit.restart()

    def step(self) -> None:
        self.scene.step()
        for m in self.members:
            m.unit.sync()
            if m.kind != WHEEL_LOADER:
                m.unit.t += m.unit.dt
