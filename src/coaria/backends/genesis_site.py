"""One excavator, dozer or dump truck on the T0 terrain: the simulator (`SiteSimulator`) of a
configuration (`site_config.SiteConfig`). docs/algorithms.md describes the models.

`SiteSimulator` is a `machine_scene.MachineScene` of one machine (`site_scene`) under commands of
its own (`coaria.robots.site_commands`): travel speed, yaw rate and joint rates, or joint-level
commands through `site_joint.SiteJointBackend`. The scene holds the terrain, the machine
(`site_unit`), the rigid grains or the particles (`scene_particles`), a belt conveyor that feeds a
dump truck, and the pictures.

- "kinematic": the crawler base follows the commanded speeds within its limits and lies on the
  terrain under both tracks; joints are integrated within their speed and position limits. The soil
  reaction is computed, not fed back.
- "dynamic": a Genesis rigid body (`site_physical`) that gets the reaction of the soil.

The commands of this module are provisional; the agreed contract is docs/interface_contract.md.
"""
from __future__ import annotations

import weakref
from dataclasses import replace

import numpy as np

from coaria.backends.parts.conveyor import ConveyorConfig  # noqa: F401 - re-exported
from coaria.backends.parts.grain_pool import pool_spheres, resolve_pool_size
from coaria.backends.parts.truck_bed import Bed
from coaria.backends.parts.util import (  # noqa: F401 - _rot_* re-exported
    _disable_marker_xray,
    _R_to_quat,
    _rot_x,
    _rot_y,
    _rot_z,
)
from coaria.backends.render_setup import (
    quality_of,
    refuse_with_nyx,
)
from coaria.backends.site_config import (  # noqa: F401 - re-exported
    PACKAGE_GRANULAR_SCENES,
    PACKAGE_PARTICLE_BUDGET,
    RENDER_MODES_SITE,
    SITE_GRANULAR_KINDS,
    SITE_GRANULAR_SCENES,
    SITE_PARTICLE_BUDGET,
    SITE_POOL_MACHINES,
    Pile,
    SiteConfig,
    granular_scenes,
    is_pool_machine,
    particle_budget,
)
from coaria.backends.site_unit import SiteGroundTruth
from coaria.core.naming import (
    check_resistance,
    module_aliases,
    normalize_motion,
    resolve_resistance,
    warn_renamed,
)
from coaria.rendering.ego_camera import ego_pose
from coaria.robots.camera_mounts import EGO_CAMERA, ego_mount
from coaria.robots.site_commands import SiteDriveCommand, SiteJointCommand, SiteState
from coaria.robots.site_machines import SiteMachineSpec, site_machine
from coaria.terrain.heightfield import MATERIALS
from coaria.terrain.vessel import VesselLoad


# ---------------------------------------------------------------------------- simulator
def _of_unit(name: str) -> property:
    """Attribute `name` of the simulator's `unit`, to read and to set."""
    return property(lambda self: getattr(self.unit, name),
                    lambda self, value: setattr(self.unit, name, value))


class SiteSimulator:
    """One machine (`unit`, a SiteUnit) on a T0 terrain, with a conveyor and pictures: a
    `MachineScene` of one machine under the interface of this module."""

    # state of the machine: owned by the unit, read and written here under the same names
    x = _of_unit("x")
    y = _of_unit("y")
    yaw = _of_unit("yaw")
    v = _of_unit("v")
    w = _of_unit("w")
    q = _of_unit("q")
    t = _of_unit("t")
    cmd = _of_unit("cmd")
    _phys = _of_unit("phys")  # PhysicalSiteCrawler / PhysicalSiteTruck, None before the build

    def __init__(self, cfg: SiteConfig) -> None:
        self.cfg = cfg
        self.quality = quality_of(cfg)
        self.spec: SiteMachineSpec = site_machine(cfg.machine)
        self.kin = self.spec.kinematics()
        self.material = MATERIALS[cfg.material]
        self.dt = 1.0 / cfg.physics_hz
        # wall times [s]; grains: pool cohesion + terrain-rate update (the step of their scene is in
        # "physics")
        self.timing = {"machine": 0.0, "terrain": 0.0, "vis": 0.0, "render": 0.0,
                       "granular": 0.0, "physics": 0.0, "grains": 0.0}
        self._built = False
        self._last_render_tick = -(10 ** 9)
        self.conveyor_on = False
        if cfg.depth_cameras:
            from coaria.rendering.depth_image import depth_refusal, validate_depth_cameras
            validate_depth_cameras(cfg.depth_cameras, cfg.cameras)
            reason = depth_refusal(self.quality)
            if reason is not None:
                raise ValueError(f"depth_cameras: {reason}")
        if cfg.render_mode not in RENDER_MODES_SITE:
            raise ValueError(f"render_mode must be one of {RENDER_MODES_SITE}")
        if cfg.render_mode in ("deferred", "split") and cfg.show_viewer:
            raise ValueError(f"render_mode {cfg.render_mode!r} needs offscreen cameras "
                             "(no show_viewer)")
        if cfg.render_mode == "split" and self.quality.renderer == "raytracer":
            raise ValueError("render_mode 'split' needs the rasterizer (not the ray tracer)")
        refuse_with_nyx(self.quality, {
            f"granular={cfg.granular!r}": cfg.granular != "t0",
            "render_mode='split'": cfg.render_mode == "split", "show_viewer": cfg.show_viewer})
        if EGO_CAMERA in cfg.cameras and EGO_CAMERA not in cfg.camera_fixed:
            self.ego = ego_mount(cfg.machine, cfg.ego_mount)  # raises for machines without one
            links = {j.parent for j in self.kin.joints.values()} | set(self.kin.parent_joint)
            if self.ego.parent != "base" and self.ego.parent not in links:
                raise ValueError(f"ego mount parent {self.ego.parent!r} is not a link of "
                                 f"{cfg.machine}")
        else:
            self.ego = None
        if cfg.lidars:  # mount names, rate, preset (no Genesis import)
            from coaria.backends.lidar_producer import validate_lidar_config
            mounts = validate_lidar_config(cfg.machine, cfg.lidars, cfg.physics_hz,
                                           cfg.lidar_hz, cfg.lidar_pattern,
                                           cfg.lidar_fields, cfg.lidar_objects)
            links = {j.parent for j in self.kin.joints.values()} | set(self.kin.parent_joint)
            for n, m in mounts.items():
                if m.parent != "base" and m.parent not in links:
                    raise ValueError(f"LiDAR mount {n!r}: parent {m.parent!r} is not a link of "
                                     f"{cfg.machine}")
        self._init_physical()
        self._init_granular()
        self._init_pool()
        self._make()
        off = weakref.WeakMethod(self._t0_tool_suppressed)  # weak: the unit does not hold its host
        self.unit.tool_off = lambda: off()()
        self.reset()
        if self.particles:
            self._host.particles.check(self.terrain)

    def reset(self) -> SiteState:
        c = self.cfg
        # the configuration can have changed since the motion model was taken from it
        c = self._resolve_resistance()
        check_resistance(c.resistance, "dynamic" if self.physical else "kinematic",
                         "SiteConfig.resistance", c.machine)
        if self.physical and self._built and c.resistance != self._built_resistance:
            from coaria.backends.site_physical import built_for_resistance
            if built_for_resistance(c.machine):
                raise ValueError(f"SiteConfig.resistance: the scene of {c.machine} was built for "
                                 f"{self._built_resistance!r}; {c.resistance!r} needs a new "
                                 "simulator")
        self._host.check_grip(c.ground_grip)
        self.conveyor_on = False
        self._last_render_tick = -(10 ** 9)
        self._new_episode()
        self.v0 = self.total_volume()
        return self.state()

    @property
    def needs_scene(self) -> bool:
        """Whether this configuration needs the Genesis scene (cameras, viewer, particles, grain
        pool or physical dynamics); a kinematic machine without them never builds one."""
        c = self.cfg
        return bool(c.cameras or c.show_viewer or self.particles or self.n_grains
                    or self.physical)

    def ensure_built(self) -> bool:
        """Build the Genesis scene now when the configuration needs one (`needs_scene`), so
        that the first `step` does not compile kernels / shaders (e.g. at a backend's
        `connect()`). Returns whether the scene is built. No Genesis import otherwise."""
        if self.needs_scene and not self._built:
            self._build()
        return self._built

    def render_now(self) -> None:
        """Render the cameras at the current tick (acquisition: now, e.g. the frame of a reset)
        and restart the camera-rate grid from this tick. Builds the scene if needed; nothing to
        do without cameras or viewer."""
        if not (self.cfg.cameras or self.cfg.show_viewer):
            return
        self._render()
        self._last_render_tick = self._tick

    def total_volume(self) -> float:
        """Terrain + tool payload + vessel load; the conveyor feed is counted as inflow."""
        v = self.terrain.total_volume()
        if self.vessel is not None:
            v += self.vessel.volume
        return v

    def state(self) -> SiteState:
        return self.unit.state(self.conveyor_on)

    def base_T(self) -> np.ndarray:
        return self.unit.base_T()

    def link_T(self, link: str) -> np.ndarray:
        return self.unit.link_T(link)

    def frame_T(self, frame: str) -> np.ndarray:
        """World pose of a mount parent frame: "base" (`base_T`) or a URDF link (`link_T`)."""
        return self.unit.frame_T(frame)

    def lidar_objects(self):
        """LiDAR objects by `cfg.lidar_objects`, snapshot now (physics
        thread, at the LiDAR tick; rendering input only, never an observation): "scene" = the
        active rigid grains (spheres), "all" = + the visual meshes of this machine's URDF
        links and the vessel load. The meshes are posed from `q` with
        the display linkage (`display_q` of the unit, as they are
        drawn; the physical cad_truck from its suspension URDF with the simulated wheel spin and
        suspension travel). None for "off"."""
        from coaria.rendering.lidar_objects import LidarObjects, concat, vessel_field
        mode = self.cfg.lidar_objects
        if mode == "off":
            return None
        parts = []
        if mode == "all":
            B = self.base_T()
            lm = getattr(self, "_lidar_meshes", None)
            if lm is None:
                from coaria.rendering.lidar_mesh import LinkMeshes
                text = self.spec.urdf_text()
                if self.physical and not self._crawler:  # as the drawn URDF: a suspension hub
                    # above each wheel
                    from coaria.backends.site_physical import truck_wheel_joints
                    from coaria.robots.wheel_suspension import add_wheel_suspension
                    text = add_wheel_suspension(text, truck_wheel_joints(self.cfg.machine))
                lm = self._lidar_meshes = LinkMeshes(text)
            parts.append(LidarObjects(meshes=(lm.world(self.unit.display_q(), B),)))
            if self.vessel is not None:
                parts.append(vessel_field(self.vessel, self.vessel_T()))
        pool = self.pool
        if pool is not None and getattr(pool, "links", None) is not None:
            parts.append(pool_spheres(pool))
        return concat(*parts)

    def _display_terrain(self):
        """The terrain as display / sensor consumers see it."""
        return self._host.display_terrain()

    @property
    def gt(self) -> SiteGroundTruth:
        """PRIVILEGED: for evaluation only."""
        return self.unit.gt

    # ------------------------------------------------------------------ pictures
    # of the last camera ticks, handed out by `cameras` (CameraTicks)
    frames = property(lambda self: self.cameras.frames)
    frame_stamps = property(lambda self: self.cameras.stamps,
                            doc="Acquisition sim time [ns] of each of `frames`.")
    depths = property(lambda self: self.cameras.depths,
                      doc="Depth images of cfg.depth_cameras, of the same time as `frames`.")
    render_discarded = property(lambda self: self.cameras.discarded,
                                doc="Images dropped by resets, or overwritten before they could "
                                    "be taken.")

    # ------------------------------------------------------------------ the scene
    # `site_scene.SiteScene`, a `MachineScene` with this machine alone
    def _make(self) -> None:
        from coaria.backends.site_scene import SiteScene
        self._host = SiteScene(self)
        for k, v in self.timing.items():
            self._host.timing.setdefault(k, v)
        self.timing = self._host.timing
        self.unit = self._host.member.unit
        self.cameras = self._host.cameras

    terrain = property(lambda self: self._host.terrain,
                       lambda self, t: self._host.set_terrain(t))
    scene = property(lambda self: self._host.genesis_scene,
                     doc="The Genesis scene of the body and the grains, else the drawn one.")
    cams = property(lambda self: self._host.cams)
    conveyor = property(lambda self: self._host.conveyor)
    pool = property(lambda self: self._host.pool)
    proxies = property(lambda self: self._host.proxies)
    pool_log = property(lambda self: self._host.pool_log)
    _tick = property(lambda self: self._host.clock.tick)

    @property
    def vessel(self) -> VesselLoad | None:
        """Load of the bed of a dump truck."""
        bed = self._host.member.bed
        return None if bed is None else bed.load

    def _new_episode(self) -> None:
        self._host.new_episode()

    def _advance(self, ticks: int) -> None:
        self._host.advance_site(ticks)

    def _build(self) -> None:
        self._host.build()
        self._built, self._built_resistance = True, self.cfg.resistance
        if self.particles:
            self.v0 = self.total_volume()
        if self.cfg.cameras or self.cfg.show_viewer:
            self._first_picture()

    # ------------------------------------------------------------------ stepping
    def send(self, cmd: SiteDriveCommand | SiteJointCommand) -> None:
        self.unit.send(cmd)

    def joint_modes(self) -> dict:
        """Drive mode by role (`SiteUnit.joint_modes`)."""
        return self.unit.joint_modes()

    def check_joint_modes(self) -> None:
        """ValueError for torque-mode joints in the kinematic model
        (`SiteUnit.check_joint_modes`)."""
        self.unit.check_joint_modes()

    @property
    def _every(self) -> int:
        """Ticks between two pictures."""
        return max(1, self.cfg.physics_hz // self.cfg.camera_hz)

    def step(self, ticks: int) -> SiteState:
        if (self.particles or self.n_grains or self.physical) and not self._built:
            self._build()  # its scene is stepped every tick
        self._advance(ticks)
        due = self._tick - self._last_render_tick >= self._every
        if self.cfg.render_mode == "split" and self.cfg.cameras:
            if not self._built:
                self._build()
            self.cameras.every = self._every
            self.cameras.split_step(self._tick, due, self._stamp_ns())
            if due:
                self._last_render_tick = self._tick
        elif self.cfg.show_viewer or (self.cfg.cameras and due):
            self._render()
            self._last_render_tick = self._tick
        return self.state()

    def _stamp_ns(self) -> int:
        return self._tick * (10**9 // self.cfg.physics_hz)

    def _resolve_resistance(self) -> SiteConfig:
        """`cfg` with the resistance that "auto" stands for (a truck has no tool: "simple")."""
        c = self.cfg
        if c.resistance == "auto":
            self.cfg = c = replace(c, resistance=resolve_resistance(
                c.resistance, "dynamic" if self.physical else "kinematic", (c.machine,),
                particles=c.granular != "t0" and c.granular_scheme == "region"))
        return c

    def _init_physical(self) -> None:
        """Validate `motion` (no Genesis import). Dynamic: cad_truck, cad_backhoe,
        cad_dozer, cad_backhoe20 (PHYSICAL_SITE_MACHINES)."""
        from coaria.backends.site_physical import (
            PHYSICAL_SITE_MACHINES,
            is_physical_crawler,
            is_physical_site_machine,
        )
        c = self.cfg
        motion = normalize_motion(c.motion, "SiteConfig.motion")
        if motion != c.motion:
            self.cfg = c = replace(c, motion=motion)
        self.physical = motion == "dynamic"
        c = self._resolve_resistance()
        check_resistance(c.resistance, motion, "SiteConfig.resistance", c.machine)
        self._crawler = self.physical and is_physical_crawler(c.machine)
        if not self.physical:
            return
        if not is_physical_site_machine(c.machine):
            raise ValueError(f"--motion dynamic is not implemented for {c.machine!r} yet "
                             f"(available: {', '.join(PHYSICAL_SITE_MACHINES)}); the other site "
                             "machines stay kinematic for now (docs/dynamics_scope.md)")

    def _t0_tool_suppressed(self) -> bool:
        """No T0 tool interaction in this tick."""
        return self._host.tool_off()

    def dynamic_summary(self) -> dict | None:
        """Actuator / reaction statistics of the dynamic machine (None when kinematic); report
        key `dynamic_summary` (was `physical`)."""
        return self.unit.summary() if self.physical else None

    def physical_summary(self) -> dict | None:
        """Deprecated alias of `dynamic_summary`."""
        warn_renamed("physical_summary", "dynamic_summary", "SiteSimulator")
        return self.dynamic_summary()

    def work_contact_summary(self) -> dict | None:
        """Physics contacts on the physical crawler's work-link colliders (None otherwise;
        docs/contacts.md)."""
        return self.unit.work_contact_summary()

    def vessel_T(self) -> np.ndarray:
        return self.link_T(self.spec.extra["vessel_link"])

    @property
    def _beds(self) -> tuple:
        return () if self.vessel is None else (Bed(self.vessel_T(), self.vessel, None),)

    def landing_point(self) -> np.ndarray:
        """Where the stream from the conveyor head lands."""
        return self.conveyor.landing_point(self._beds, self.terrain)

    def stream_points(self, n: int, phase: float) -> np.ndarray:
        """Points along the falling stream, for display."""
        return self.conveyor.stream_points(n, phase, self._beds, self.terrain)

    # ------------------------------------------------------------------ cameras
    def _render(self) -> None:
        if not self._built:
            self._build()
        self.cameras.render(self._stamp_ns())

    def _first_picture(self) -> None:
        """The first picture compiles the shaders and uploads every mesh (about 0.5 s): at the
        build, not in the first control step, and not timed."""
        io = self.cameras.io
        saved, read = dict(self.timing), io.readback_s
        self._render()
        self.timing.update(saved)
        io.readback_s = read

    def timing_snapshot(self) -> dict[str, float]:
        """`timing` (cumulative wall time [s] per part) plus "readback": the part of "render"
        spent reading back deferred camera images (`CameraFrames.readback_s`; 0 in sync mode).
        Measurement only (bridge_status, scripts/bench_ros2_genesis_rtf.py)."""
        return {**self.timing, "readback": self.cameras.io.readback_s}

    def flush_render(self, take=None) -> int:
        """Read the images still on their way (end of a run in another render mode than "sync")
        into `frames`; the number read. `take`: called when one image would overwrite another
        that was read just before it (`CameraTicks.flush`)."""
        return self.cameras.flush(take) if self._built else 0

    def camera_fov(self, name: str) -> float:
        """Vertical field of view [deg] (ego: from its mount; others 55)."""
        return self.ego.vfov_deg if name == EGO_CAMERA and self.ego is not None else 55.0

    def ego_parent_T(self) -> np.ndarray:
        """World pose of the ego camera's parent frame (base or a link; NumPy kinematics)."""
        return self.base_T() if self.ego.parent == "base" else self.link_T(self.ego.parent)

    def _camera_pose(self, name: str):
        if name in self.cfg.camera_fixed:
            p, look = self.cfg.camera_fixed[name]
            return np.asarray(p, float), np.asarray(look, float)
        if name == EGO_CAMERA:  # body-fixed: (pos, look-at, up), never tracks the tool
            return ego_pose(self.ego_parent_T(), self.ego)
        base = np.array([self.x, self.y, self.gt.base_z])
        fwd = np.array([np.cos(self.yaw), np.sin(self.yaw), 0.0])
        left = np.array([-fwd[1], fwd[0], 0.0])
        if self.spec.tool is not None:
            focus = 0.5 * (base + self.gt.tool_pos) + np.array([0, 0, 0.8])
            tool = self.gt.tool_edge
        else:
            focus = self.vessel_T()[:3, 3] + np.array([0, 0, 1.0])
            tool = focus
        if name == "chase":
            return base - 11.0 * fwd - 6.0 * left + np.array([0, 0, 6.0]), focus
        if name == "closeup":
            return tool + 4.5 * fwd - 6.5 * left + np.array([0, 0, 3.0]), tool
        if name == "cab":
            return base + 0.3 * fwd + np.array([0, 0, 3.4]), tool + 0.5 * fwd
        if name == "orbit":
            a = 0.05 * self.t
            return focus + np.array([14 * np.cos(a), 14 * np.sin(a), 8.0]), focus
        raise KeyError(f"camera '{name}' needs a fixed pose in SiteConfig.camera_fixed")

    # ------------------------------------------------------------------ particles, grains
    def _init_granular(self) -> None:
        """Validate the particle-mode options (before any build; no Genesis import)."""
        c = self.cfg
        self.particles = c.granular != "t0"
        self.particle_config = None  # `scene_particles.ParticleConfig` of the scene
        if c.granular not in SITE_GRANULAR_KINDS:
            if c.granular == "pbd":
                raise ValueError("granular='pbd' is not offered for the site machines: MPM only "
                                 "(decision 2026-12-08; PBD.Liquid holds nothing: bucket 0, bed "
                                 "spills 34 %, docs/granular_entities.md). The wheel loader keeps "
                                 "its PBD version (scripts/run_dig.py).")
            raise ValueError(f"granular must be one of {SITE_GRANULAR_KINDS} for the site "
                             f"machines, got {c.granular!r} (SPH / FEM are not provided)")
        if c.granular_vis not in ("particle", "levelset"):
            raise ValueError("granular_vis must be 'particle' or 'levelset'")
        if c.granular_scheme not in ("region", "cut"):
            raise ValueError("granular_scheme must be 'region' or 'cut'")
        if c.granular_scheme == "cut" and self.spec.kind not in ("excavator", "dozer"):
            raise ValueError(f"granular_scheme 'cut' is available for the excavator (cad_backhoe) "
                             f"and the dozer (cad_dozer) only, not {c.machine!r}")
        if c.device not in ("cpu", "gpu"):
            raise ValueError("device must be 'cpu' or 'gpu'")
        scenes = granular_scenes(c.machine)
        if c.granular_scene and (scenes is None or c.granular_scene not in scenes):
            raise ValueError(f"granular_scene {c.granular_scene!r} is not available for "
                             f"{c.machine} (available: {scenes or 'none'})")
        if self.particles:
            self.particle_config = self._resolve_particles(scenes)

    def _resolve_particles(self, scenes):
        """The particles of the scene. What is automatic is resolved into `cfg`: the report shows
        the values used."""
        c, kind = self.cfg, self.spec.kind
        if scenes is None:
            raise ValueError(f"granular={c.granular} is available for {tuple(SITE_GRANULAR_SCENES)}"
                             f" only, not {c.machine!r}")
        if c.device != "gpu":
            raise ValueError(f"granular={c.granular} needs device='gpu' (MPM on the CPU backend is "
                             "far below real time, docs/granular_entities.md §4)")
        if self.material.display_stone_diameter is not None:  # the genesis_wl rule
            raise ValueError(f"granular={c.granular} cannot be combined with a rocky material "
                             f"({c.material!r}, rock pool); use soil or "
                             "crushed_stone")
        if c.granular_region is None:
            raise ValueError("granular_region is not set: build the config with "
                             "site_scenarios.build_scenario(..., granular=...)")
        if c.granular_substeps < 1:
            raise ValueError("granular_substeps must be >= 1")
        from coaria.backends.genesis_granular import (
            GranularOptions,
            check_tool_width,
            resolve_budget,
            resolve_grid_density,
        )
        from coaria.backends.scene_particles import ParticleConfig, ParticleTool
        from coaria.backends.site_scene import NAME
        from coaria.terrain.granular import GranularPatchSpec
        from coaria.terrain.granular_profile import resolve_mpm_substeps
        ps, cut = float(c.granular_psize), c.granular_scheme == "cut"
        if kind == "excavator" or (kind == "dozer" and cut):  # what holds or pushes particles
            check_tool_width(c.machine, self.spec.tool.geometry.width, ps, kind)
        self.cfg = c = replace(c, granular_grid_density=resolve_grid_density(
            ps, c.granular_grid_density), particle_budget=resolve_budget(
            ps, c.particle_budget, particle_budget(c.machine)))
        spec = GranularPatchSpec(c.granular, tuple(c.granular_region), float(c.granular_z[0]),
                                 float(c.granular_z[1]), ps, int(c.particle_budget))
        spec.validate()
        if kind == "dump_truck":
            tool = ParticleTool("unload")
        elif cut:
            tool = ParticleTool("cut", spawn=c.granular_spawn)
        else:
            tool = ParticleTool("region", start="reset", cooldown_s=2.0)
        return ParticleConfig(
            {NAME: tool}, spec,
            # the region is the domain of the particles (margin 0)
            GranularOptions(kind=c.granular, grid_density=c.granular_grid_density,
                            vis=c.granular_vis, margin=0.0),
            # raised to the stability bound of the grid
            substeps=resolve_mpm_substeps(self.dt, c.granular_grid_density, c.granular_substeps,
                                          "genesis_site"),
            show_proxy=c.granular_show_proxy, overlay=bool(c.lidars))

    @property
    def patch(self):
        """The particles (`genesis_granular.GenesisParticlePatch`); None without them and before
        the build."""
        return self._host.particles.patch if self.particles else None

    @property
    def granular_log(self) -> dict:
        """What the particles did so far (`scene_particles.SceneParticles.log`)."""
        return self._host.particles.log if self.particles else {}

    def granular_summary(self) -> dict | None:
        """Particle-mode statistics for report.json, None without particles."""
        if not self.particles:
            return None
        c, s = self.cfg, self._host.particle_summary()
        for px, name in zip(s.get("proxies", ()), self.proxies, strict=False):
            px["name"] = name
        return {**s, "scene": c.granular_scene, "scheme": c.granular_scheme,
                "spawn": "front" if "blade" in s else c.granular_spawn,
                "mpm_substeps_requested": c.granular_substeps,
                "mpm_substeps_used": s["substeps"]}

    def granular_check(self) -> list[str]:
        """Ledger errors of the particles (privileged, measurement): [] when there are none."""
        return self._host.particles.errors() if self.particles else []

    def release_patch(self) -> None:
        """Hand the active particles back to T0 now (end of a run, before the final ledger)."""
        if self.particles:
            self._host.release_particles()

    def _init_pool(self) -> None:
        """Resolve the pool size (no Genesis import): the genesis_wl / fleet rule, for the
        machines of SITE_POOL_MACHINES; no pool together with particles."""
        c = self.cfg
        n = 0 if c.grain_pool is None and c.dig_area is not None else c.grain_pool
        if not is_pool_machine(c.machine):
            if n:  # an explicit N for a machine the pool was not run with
                raise ValueError(f"the rigid grain pool is offered for {SITE_POOL_MACHINES} "
                                 f"only, not {c.machine!r} (set grain_pool=0)")
            n = 0
        self.n_grains = resolve_pool_size(n, self.material, self.particles,
                                          rocky_with_particles_ok=False)
        if c.grain_cohesion < 0:
            raise ValueError("grain_cohesion must be >= 0")

    @property
    def dynamic_layer(self) -> str:
        """"rigid_pool", "t0" or the particle kind (report.json, scripts/video_coverage.py)."""
        if self.particles:
            return self.cfg.granular
        return "rigid_pool" if self.n_grains else "t0"

    def firm_soil_report(self) -> dict | None:
        """The firm soil since the reset (`terrain.firm.firm_soil_report`). For evaluation only."""
        return self._host.firm_soil_report()

    def grip_report(self) -> dict | None:
        """The grip of wheels and tracks since the reset (`terrain.grip.grip_report`). For
        evaluation only."""
        return self._host.grip_report()

    def dig_area_report(self) -> dict | None:
        """The ground that can be dug since the reset (`terrain.dig_area.dig_area_report`). For
        evaluation only."""
        return self._host.dig_area_report()

    def pool_summary(self) -> dict | None:
        """Grain pool statistics for report.json (None without a pool)."""
        if self.pool is None:
            return None
        p = self.pool
        src = {"excavator": "cut + spill (bucket)", "dozer": "blade cut (push)",
               "dump_truck": "bed pour (tipping)"}[self.spec.kind]
        return {"n": p.n, "source": src, "grain_cohesion": self.cfg.grain_cohesion,
                "stats": dict(p.stats), "active_end": int(p.active.sum()),
                "active_end_m3": p.active_volume, "cohesion_wall_s": p.cohesion_wall_s,
                **self.pool_log, "proxies": [{**px.summary(), "name": n}
                                               for n, px in self.proxies.items()]}

    def ground_truth(self) -> SiteGroundTruth:
        return self.gt


def granular_profile_kwargs(machine: str, profile, name: str | None = None) -> dict:
    """Keyword arguments for `site_scenarios.build_scenario` from the entry of this machine in
    a `GranularProfile` (pure; name defaults to the machine name). excavator: tool region -> the
    small pile at reset, cut -> hybrid; dozer: tool region -> the windrow, cut -> hybrid (the
    band in front of the blade); dump truck: bed unload -> the dump as particles. Everything
    else -> {"granular": "t0"}."""
    from coaria.terrain.granular_profile import GranularProfile
    if not isinstance(profile, GranularProfile):
        raise TypeError("profile must be a GranularProfile")
    kind = site_machine(machine).kind
    m = profile.for_machine(name or machine, kind)
    on = m.bed == "unload" if kind == "dump_truck" else m.tool != "t0"
    if not on:
        return {"granular": "t0"}
    if profile.solver != "mpm":
        raise ValueError(f"the site machines offer MPM only, profile solver is "
                         f"{profile.solver!r}")
    kw = {"granular": "mpm", "granular_psize": profile.psize,
          "granular_grid_density": profile.grid_density}
    if profile.budget:
        kw["particle_budget"] = profile.budget
    if kind == "excavator":
        kw.update(granular_scheme=m.tool, granular_spawn=m.spawn)
    elif kind == "dozer":
        kw.update(granular_scheme=m.tool)
    return kw


# The provisional site types were renamed (`MachineCommand` clashed with coaria.core.machine): the
# old names still import, with a DeprecationWarning.
__getattr__ = module_aliases(globals(), {"MachineCommand": "SiteDriveCommand",
                                         "JointCommand": "SiteJointCommand",
                                         "MachineState": "SiteState"})
