"""Simulated bodies of a scene with several named machines (`machine_scene.MachineScene`): the
Genesis scene that holds the ground and the body of every machine in the dynamic motion model.

It draws nothing: `scene_view` has a scene of its own, so cameras do not change the motion. Without
a dynamic machine, rigid grains (`scene_grains`) and particles (`scene_particles`) the scene host makes
no `ScenePhysics`.

The machines meet each other: bodies, wheels and tracks as rigid bodies, the work links of a crawler
with everything but the ground (`site_physical.set_tool_masks`). The piles do not collide; plates
under the tracks and boxes under the wheels carry the machines over them. A machine in the kinematic
motion model has no body here."""
from __future__ import annotations

from coaria.backends.parts.genesis_start import start_genesis
from coaria.backends.parts.link_wrenches import apply_wrenches, drop_wrenches
from coaria.terrain.dig_area import dig_rectangle
from coaria.terrain.grip import scene_grip
from coaria.terrain.heightfield import MATERIALS

SUBSTEPS = 2
# floor around a pit (`pit_entry`), m: slabs out to FLOOR_REACH, the plane FLOOR_GAP below the bottom
FLOOR_REACH, FLOOR_GAP = 200.0, 0.05
# rigid collision pairs: the default of Genesis for one or two machines
PAIRS_MIN, PAIRS_PER_MACHINE, PAIRS_PER_GRAIN = 300, 150, 12


class ScenePhysics:
    """The bodies of `members` (dynamic `machine_scene.SceneMachine`s). Every unit gets its `tick`
    and its `support` before `step`, which ends with the `sync` of each. `grains`: the
    `scene_grains.SceneGrains` of the scene, `particles`: its `scene_particles.SceneParticles`, which
    has its own `substeps`. `fixed_boxes`: colliders that stand still, (centre,
    size, yaw [deg]) each."""

    ground_grip = "fixed"  # that the scene was built with
    grip = None  # `parts.ground_grip.SoilGrip`, None with "fixed"

    def __init__(self, cfg, members, grains=None, *, particles=None, substeps: int = SUBSTEPS,
                 fixed_boxes=()) -> None:
        import genesis as gs

        from coaria.backends.site_physical import ELLIPTIC_FRICTION
        start_genesis(cfg.device, cfg.seed)
        self.members, self.particles = tuple(members), particles
        # one friction cone for the whole scene
        cone = ({"friction_cone": gs.friction_cone.elliptic} if cfg.resistance != "simple"
                and any(m.model in ELLIPTIC_FRICTION for m in self.members) else {})
        self.scene = gs.Scene(
            sim_options=gs.options.SimOptions(
                dt=1.0 / cfg.physics_hz,
                substeps=substeps if particles is None else particles.substeps),
            rigid_options=gs.options.RigidOptions(
                enable_self_collision=False,
                max_collision_pairs=max(PAIRS_MIN, PAIRS_PER_MACHINE * len(self.members))
                + (PAIRS_PER_GRAIN * grains.n if grains is not None else 0), **cone),
            **({} if particles is None else particles.scene_options()), show_viewer=False)
        before = len(self.scene.entities)
        self._add_ground(gs, cfg)
        ground = self.scene.entities[before:]
        for m in self.members:
            couple = None if particles is None else particles.couples(m)
            m.add_body(self.scene, gs, cfg, hollow_bucket=grains is not None or bool(couple),
                       couple=couple)
        if grains is not None:
            grains.add_entities(self.scene)
        apart = {} if particles is None else {"material": gs.materials.Rigid(needs_coup=False)}
        for pos, size, yaw in fixed_boxes:
            self.scene.add_entity(gs.morphs.Box(pos=pos, size=size, euler=(0.0, 0.0, yaw),
                                                fixed=True, visualization=False), **apart)
        if particles is not None:
            particles.add_entities(self.scene)
        # nothing is drawn from this scene: without an offscreen renderer it has no GL context, which
        # would also take that of an open viewer away
        self.scene.visualizer.rasterizer._offscreen = False
        self.scene.build()
        if grains is not None:
            grains.post_build()
        if particles is not None:
            particles.post_build()
        for m in self.members:
            m.bind_body()
        self.ground_grip = cfg.ground_grip
        values = scene_grip(MATERIALS[cfg.material], cfg.ground_grip)
        if values is not None:
            from coaria.backends.parts.ground_grip import SoilGrip
            self.grip = SoilGrip(self.scene, ground, [(m.name, m.unit) for m in self.members],
                                 values, cfg.physics_hz)

    def _add_ground(self, gs, cfg) -> None:
        """What the bodies stand on, before the scene is built. With `pit_entry` the plane lies at the
        bottom of the `dig_area` and four slabs around the area are the floor: in the area the machines
        stand on their wheel boxes and track plates."""
        if cfg.pit_entry:
            (x0, x1), (y0, y1) = dig_rectangle(cfg.dig_area)
            depth, far = cfg.dig_area[4] + FLOOR_GAP, FLOOR_REACH
            self.scene.add_entity(gs.morphs.Plane(pos=(0.0, 0.0, -depth), visualization=False))
            for a, b, c, d in ((x0 - far, x0, y0 - far, y1 + far), (x1, x1 + far, y0 - far, y1 + far),
                               (x0, x1, y0 - far, y0), (x0, x1, y1, y1 + far)):
                self.scene.add_entity(gs.morphs.Box(
                    pos=((a + b) / 2, (c + d) / 2, -depth / 2), size=(b - a, d - c, depth),
                    fixed=True, visualization=False))
            return
        self.scene.add_entity(gs.morphs.Plane(visualization=False), **(
            {} if self.particles is None
            else {"material": self.particles.ground_material(gs)}))

    def restart(self) -> None:
        """Every body at its start pose at rest, after the `reset` of the units."""
        self.scene.reset()
        self.drop_reactions()
        for m in self.members:
            m.restart_body()
        if self.grip is not None:
            self.grip.restart()

    def apply_reactions(self) -> None:
        """The tool reactions of all machines go to Genesis, once every tool has met the terrain."""
        apply_wrenches(self.scene.sim.rigid_solver)

    def drop_reactions(self) -> None:
        """Forget reactions that wait: the bodies start again."""
        drop_wrenches(self.scene.sim.rigid_solver)

    def step(self) -> None:
        apply_wrenches(self.scene.sim.rigid_solver)  # one that came from outside after the tools
        self.scene.step()
        for m in self.members:
            m.read_body()
