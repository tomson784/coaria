"""The scene behind `genesis_site.SiteSimulator`: a `MachineScene` of one machine (`SiteScene`) that
the simulator commands, resets and draws at its own times, and its picture (`SiteView`) with the
cameras of `SiteConfig`."""
from __future__ import annotations

import weakref
from dataclasses import replace

import numpy as np

from coaria.backends.camera_ticks import CameraTicks
from coaria.backends.machine_scene import (
    RELAX_HZ,
    MachineEntry,
    MachineScene,
    MachineSceneConfig,
)
from coaria.backends.parts.conveyor import Conveyor, ConveyorFlow
from coaria.backends.render_setup import quality_of
from coaria.backends.scene_view import SceneView
from coaria.robots.registry import DOZER
from coaria.terrain.protocol import ledger_errors

NAME = "machine"
LEDGER_HZ = 20
# of the configuration, what a view takes over when it is made
VIEW_FIELDS = ("cameras", "camera_fixed", "depth_cameras", "camera_res", "camera_hz", "render_mode",
               "show_viewer", "out_dir")


def scene_config(sim) -> MachineSceneConfig:
    """The scene of `sim.cfg`."""
    c = sim.cfg
    # a kinematic machine without grains or particles has no scene that is stepped: nothing to pace
    paced = sim.physical or sim.n_grains or sim.particles
    return MachineSceneConfig(
        machines=(MachineEntry(NAME, c.machine, tuple(c.start), c.motion,
                               joints=dict(c.init_joints), params=c.physical_params),),
        piles=tuple(c.piles), material=c.material, terrain_origin=tuple(c.terrain_origin),
        terrain_size=tuple(c.terrain_size), cell=c.cell, resistance=c.resistance,
        relaxation=c.relaxation, conveyor=c.conveyor, physics_hz=c.physics_hz, out_dir=c.out_dir,
        contacts=False, grain_pool=sim.n_grains, grain_cohesion=c.grain_cohesion,
        grain_spawn_rate=c.grain_spawn_rate, grain_cut_fraction=c.grain_cut_fraction,
        grain_settle_time=c.grain_settle_time, grain_bucket_max=c.grain_bucket_max,
        hide_parked_grains=c.hide_parked_grains, cameras=tuple(c.cameras),
        camera_fixed=c.camera_fixed, depth_cameras=tuple(c.depth_cameras),
        camera_res=tuple(c.camera_res), camera_hz=c.camera_hz, render_mode=c.render_mode,
        renderer=c.renderer, render_quality=c.render_quality,
        render_randomize=c.render_randomize, render_overrides=c.render_overrides,
        scenery=c.scenery, scenery_field=c.scenery_field, show_viewer=c.show_viewer,
        viewer_realtime_factor=c.viewer_realtime_factor if paced else None, seed=c.seed,
        device=c.device, particles=sim.particle_config)


class SiteScene(MachineScene):
    """`sim`: the `SiteSimulator`. Between two calls the terrain holds the state of the tool (its
    payload), as a terrain with a single tool does."""

    def __init__(self, sim) -> None:
        self._sim = weakref.ref(sim)
        super().__init__(scene_config(sim))
        (self.member,) = self._members
        self.member.driven_by_host = True
        if self._grains is not None:
            self._grains.beds = ()  # grains that end over the bed go to the terrain
        if self.member.bed is not None:
            self.member.bed.rim = False
            self.member.bed.clear()
        self.cameras = self._camera_ticks()

    def _camera_ticks(self) -> CameraTicks:
        if self._view is not None:
            return self._view.ticks
        return CameraTicks(None, self.cfg.render_mode, (), 1, self.timing)

    def _make_view(self) -> SiteView:
        return SiteView(self._sim(), self.cfg, self._members, self.material, self.timing,
                        self._grains, self.conveyor, self._particles)

    def _check_rate(self, hz: int) -> None:
        """The stamps of `SiteSimulator` are whole ns, rounded down."""
        if hz % RELAX_HZ:
            raise ValueError(f"physics_hz must be a multiple of {RELAX_HZ}")

    def _check_joints(self) -> None:
        """The start joints are up to `SiteConfig`, and commands for the simulator itself are no
        joint commands (`SiteUnit.send` checks those)."""

    def _check(self) -> None:
        """The start and the background are up to `SiteConfig`."""

    def build(self) -> None:
        if self.genesis_scene is None:
            self._take_config()
        super().build()
        if self._view is not None:
            self._view.build()
        self._note_particles()

    def _restart_bodies(self) -> None:
        for m in self._dynamic:
            m.unit.restart()

    def _take_config(self) -> None:
        """The configuration of the simulator can have changed since the scene was made."""
        sim, m, old = self._sim(), self.member, self.cfg
        if self._particles is not None and self._particles.patch is None:
            c, pc = sim.cfg, sim.particle_config
            sim.particle_config = replace(
                pc, show_proxy=c.granular_show_proxy, overlay=bool(c.lidars),
                opts=replace(pc.opts, vis=c.granular_vis))
            self._particles.take_look(sim.particle_config)
        self.cfg = scene_config(sim)
        (m.entry,) = self.cfg.machines
        m.unit.cfg = sim.cfg
        if m.bed is not None:
            m.bed.relaxation = sim.cfg.relaxation
        self._sync_conveyor()
        if self._grains is not None:
            self._grains.cfg = sim.cfg
        if self._view is not None:
            self._view.cfg = self.cfg
        if (self._view is None or self._view.scene is None) \
                and any(getattr(old, f) != getattr(self.cfg, f) for f in VIEW_FIELDS):
            on = self.cfg.cameras or self.cfg.show_viewer
            self._view = self._make_view() if on else None
            if on:
                self._view.reset(self.terrain)
            self.cameras = sim.cameras = self._camera_ticks()

    def _sync_conveyor(self) -> None:
        """The conveyor of the configuration of now: it can come, go and change in a run."""
        sim, cv = self._sim(), self.conveyor
        cfg, gt = sim.cfg.conveyor, self.member.unit.gt
        if cv is not None and cfg is not None:
            cv.cfg = cfg
        if (cv is None) == (cfg is None):
            return
        if cfg is None:
            cv.on, self.conveyor = False, None
        else:
            self.conveyor = Conveyor(cfg, self.material)
            self.conveyor.fed, self.conveyor.spilled = gt.fed_volume, gt.spilled_feed
        if self._view is not None:
            self._view.set_conveyor(self.conveyor)

    def set_terrain(self, t) -> None:
        """Go on with the terrain `t`, with what is in the tool there."""
        if self._grains is not None or self._particles is not None:
            raise ValueError("the terrain cannot be replaced while there are rigid grains or "
                             "particles")
        if self._beds:
            self._hook_spill(t)
        self.terrain = t
        if self._view is not None:
            self._view.set_terrain(t)

    def new_episode(self) -> None:
        self._take_config()
        self.clock.restart()
        self._new_episode()
        self._ledger = {"ledger_checks": 0, "ledger_errors": 0, "ledger_first_errors": [],
                        "ledger_rel_err_max": 0.0}
        self.member.slot.swap_in(self.terrain)
        self._note_particles()

    def tool_off(self) -> bool:
        """No interaction of the tool with the terrain in this tick, because of the particles."""
        return self._particles is not None and self._particles.tool_off(NAME)

    def display_terrain(self):
        """The terrain as a LiDAR sees it."""
        return self.terrain if self._particles is None else self._particles.display_terrain()

    def advance_site(self, ticks: int) -> None:
        self._sync_conveyor()
        sim, m, t, cv = self._sim(), self.member, self.terrain, self.conveyor
        if m.bed is not None or not m.dynamic:
            sim.conveyor_on = bool(sim.cmd.conveyor_on)
        if cv is not None:
            cv.on = sim.conveyor_on and m.bed is not None
        for _ in range(ticks):
            m.slot.swap_out(t)
            self.advance()
            m.slot.swap_in(t)
            if self._grains is not None \
                    and (self.clock.tick - 1) % (self.cfg.physics_hz // LEDGER_HZ) == 0:
                self._check_ledger(sim)
            if self._view is not None:
                self._view.pace()
        gt = m.unit.gt
        if m.bed is not None:
            gt.vessel_volume = m.bed.load.volume
        if cv is not None:
            gt.fed_volume, gt.spilled_feed = cv.fed, cv.spilled
        self._note_particles()
        gt.total_volume = sim.total_volume()

    def _fed(self) -> float:
        return super()._fed() if self.conveyor is not None else self.member.unit.gt.fed_volume

    def _note_particles(self) -> None:
        if self._particles is not None:
            for k, v in self._particles.truth.items():
                setattr(self.member.unit.gt, k, v)

    def release_particles(self) -> None:
        """Every particle back to the terrain or into the tool, between two calls."""
        if self._particles is None or self._particles.patch is None:
            return
        self.member.slot.swap_out(self.terrain)
        self._particles.release_all(self._volumes)
        self.member.slot.swap_in(self.terrain)
        self._note_particles()

    def _check_ledger(self, sim) -> None:
        """Volumes against those of the start, and the grains against their part of them."""
        t, lg = self.terrain, self._ledger
        ref = sim.v0 + self._fed()
        bed = self.member.bed.load.volume if self.member.bed is not None else 0.0
        errs = ledger_errors(t, ref, extra_volume=bed)
        active = self._grains.pool.active_volume
        if abs(t.dynamic_volume - active) > 1e-9:
            errs.append(f"dynamic_volume {t.dynamic_volume:.9g} != active grains "
                        f"{active:.9g} m^3")
        lg["ledger_checks"] += 1
        lg["ledger_rel_err_max"] = max(lg["ledger_rel_err_max"],
                                       abs(t.total_volume() + bed - ref) / max(ref, 1e-12))
        if errs:
            lg["ledger_errors"] += 1
            if len(lg["ledger_first_errors"]) < 5:
                lg["ledger_first_errors"].append((round(sim.t, 2), errs))

    # ------------------------------------------------------------------ what the simulator shows
    @property
    def genesis_scene(self):
        if self._physics is not None:
            return self._physics.scene
        return self._view.scene if self._view is not None else None

    @property
    def cams(self) -> dict:
        return self._view.cams if self._view is not None else {}

    @property
    def pool(self):
        return self._grains.pool if self._grains is not None else None

    @property
    def particles(self):
        """`scene_particles.SceneParticles`, None without particles."""
        return self._particles

    @property
    def proxies(self) -> dict:
        if self._particles is not None:
            return {f"{part}_proxy": px for t in self._particles.tools
                    for part, px in t.proxies.items()}
        name = "blade_proxy" if self.member.kind == DOZER else "bucket_proxy"
        px = self._grains.proxies.get(NAME) if self._grains is not None else None
        return {} if px is None else {name: px}

    @property
    def pool_log(self) -> dict:
        log = getattr(self._grains, "log", None) or {}  # from the build on
        return {**log, **self._ledger}


class SiteView(SceneView):
    """The picture of a `SiteSimulator`: its cameras, and the tool content as it is at every
    picture."""

    keep_loads = False

    def __init__(self, sim, *args) -> None:
        self._sim = weakref.ref(sim)
        super().__init__(*args)
        self.quality = quality_of(sim.cfg)

    def check(self, cfg, members) -> None:
        """`SiteSimulator` has checked its configuration."""

    def set_conveyor(self, conveyor) -> None:
        self.conveyor = conveyor
        if self.scene is None or conveyor is None:  # the flow of one that stands is not drawn
            return
        if self._flow is None:
            seed = self.cfg.seed
            self._flow = ConveyorFlow(conveyor, np.random.default_rng(seed + 3), seed + 50)
        self._flow.conveyor = conveyor

    def set_terrain(self, t) -> None:
        self.terrain, self._drawn_rev = t, -1

    def camera_fov(self, name: str) -> float:
        return self._sim().camera_fov(name)

    def camera_pose(self, name: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        pos, look, *up = self._sim()._camera_pose(name)
        return pos, look, up[0] if up else np.array([0.0, 0.0, 1.0])

    def background_piles_y(self, hy: float) -> tuple[float, float]:
        return 20.0, 22.0

    def viewer_pose(self) -> tuple:
        return (-8, -14, 9), (4, 0, 1)

    def pose_scene(self) -> None:
        sim = self._sim()
        self._t = sim.t
        sim.unit.track_tool(track_velocity=False)  # the cameras aim at the tool as it is drawn
        super().pose_scene()


__all__ = ["SiteScene", "SiteView", "scene_config"]
