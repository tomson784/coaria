"""The unit of the site machine scene (`SiteUnit`): pose, joints, command, simulated body, tool
pose and tick of ONE excavator, dozer, dump truck or custom machine. `KinematicSiteUnit` is any of
them in the kinematic motion model; in the dynamic one `CrawlerUnit` is an excavator, dozer or
custom machine and `TruckUnit` a dump truck. `make_site_unit` picks the class.

The host (`machine_scene.MachineScene`) owns the rest: terrain, bed load, conveyor, grains,
particles, cameras, `scene.step`, the tick. No Genesis import at module level."""
from __future__ import annotations

import time
from abc import ABC, abstractmethod
from collections.abc import Callable
from dataclasses import dataclass, field, replace
from functools import cached_property
from pathlib import Path
from typing import TYPE_CHECKING, Any

import numpy as np

from coaria.backends.parts.scene_reads import body_ang, body_vel
from coaria.backends.parts.tool import lift_tool, tool_pose, tool_step
from coaria.backends.parts.truck_body import cad_truck_wheel_q
from coaria.backends.parts.util import _rot_x, _rot_y, _rot_z, _write_atomic
from coaria.core.joint_response import (
    NO_RESPONSE,
    TRAVEL,
    CommandResponse,
    ResponseChannel,
    drive_channel,
    torque_channel,
    velocity_channel,
)
from coaria.core.naming import normalize_motion
from coaria.machines.package import machine_actuators
from coaria.robots.site_commands import SiteDriveCommand, SiteJointCommand, SiteState
from coaria.robots.site_machines import on_tracks
from coaria.terrain.heightfield import BucketPose, StepReport
from coaria.terrain.pit_entry import pit_way

if TYPE_CHECKING:
    from coaria.backends.site_joint import DriveLayout
    from coaria.robots.kinematics import URDFKinematics
    from coaria.robots.site_machines import SiteMachineSpec
    from coaria.terrain.heightfield import HeightfieldTerrain
    from coaria.terrain.vessel import VesselLoad


@dataclass
class SiteGroundTruth:
    payload_volume: float = 0.0
    vessel_volume: float = 0.0
    fed_volume: float = 0.0
    spilled_feed: float = 0.0
    rim_overflow: float = 0.0  # over the boards of the truck bed (`HingedBed.overflow`)
    total_volume: float = 0.0
    tool_pos: np.ndarray = field(default_factory=lambda: np.zeros(3))
    tool_edge: np.ndarray = field(default_factory=lambda: np.zeros(3))
    last: StepReport = field(default_factory=StepReport)
    base_z: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0
    # particle mode (privileged ground truth); volumes are T0 bulk m3 (count * psize^3)
    patch_state: str = "none"  # "none" (t0) | "idle" | "active"
    particles_active: int = 0
    particle_volume: float = 0.0
    particle_held_volume: float = 0.0  # in the bucket / bed (classifier), 0 for the blade
    particles_lost: int = 0  # non-finite + released outside the grid
    proxy_err_m: float = 0.0  # last measured proxy tracking error (max over proxies)
    ledger_rel_err: float = 0.0


class SiteUnit(ABC):
    """State of one site machine and what follows from it alone: the part all its units share."""

    physical = False  # the dynamic motion model: the state is read from a simulated body

    # set by `reset`
    t: float  # time of the episode [s]
    x: float
    y: float
    yaw: float
    v: float
    w: float
    q: dict[str, float]  # joints by URDF name
    response: CommandResponse | None = None  # `cfg.actuators`; None: the commands act at once
    v_ref: float  # ramped travel speed / yaw rate demand of the dynamic machine
    w_ref: float
    cmd: SiteDriveCommand | SiteJointCommand
    gt: SiteGroundTruth

    def __init__(self, cfg: Any, spec: SiteMachineSpec, kin: URDFKinematics, material: Any,
                 timing: dict[str, float]) -> None:
        """`cfg`: a SiteConfig. timing: the host's wall times [s], shared."""
        self.cfg, self.spec, self.kin, self.material = cfg, spec, kin, material
        self.timing = timing
        self.tool_geometry = spec.tool.geometry if spec.tool is not None else None
        self.dt = 1.0 / cfg.physics_hz
        # set by the host: no T0 tool interaction this tick (`interact`)
        self.tool_off: Callable[[], bool] | None = None
        self.response = self._make_response()
        self.vessel: VesselLoad | None = None  # bed load: made and changed by the host
        self.phys: Any = None  # PhysicalSiteCrawler / PhysicalSiteTruck, once the scene has it
        self._T_phys: np.ndarray | None = None  # base pose of the last `sync`
        self._prev_edge: np.ndarray | None = None  # cutting edge of the last tracked tool pose

    def reset(self, terrain: HeightfieldTerrain) -> None:
        """Start pose and joints on `terrain`, no command. The base pose last read from the
        simulated body and the last tracked cutting edge stay: until the host has put the body
        back and read it, `base_T` is where the body was."""
        c = self.cfg
        self.t = 0.0
        self.x, self.y, self.yaw = c.start
        self.v = 0.0
        self.w = 0.0
        self.v_ref = self.w_ref = 0.0
        self.q = {j.name: 0.0 for j in self.kin.joints.values() if j.type != "fixed"}
        for role, val in c.init_joints.items():
            self.q[self.spec.joints[role]] = float(val)
        self.cmd = SiteDriveCommand()
        if self.response is not None:
            self.response.clear()
        self.gt = SiteGroundTruth()
        self.place_base(terrain)
        self.track_tool()

    @abstractmethod
    def tick(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """Command -> motion or actuator targets, and the tool, if there is one, on the
        terrain."""

    def state(self, conveyor_on: bool = False) -> SiteState:
        roles = {r: self.q[j] for r, j in self.spec.joints.items()}
        return SiteState(self.t, self.x, self.y, self.yaw, self.v, roles, conveyor_on,
                         self.gt.base_z, self.gt.pitch)

    def ground_truth(self) -> SiteGroundTruth:
        return self.gt

    @property
    def edge(self) -> np.ndarray:
        """Cutting edge (world) of the last tool pose."""
        return self.gt.tool_edge

    @property
    def last(self) -> StepReport:
        """Last terrain interaction; the same object until the next one."""
        return self.gt.last

    def work_contact_summary(self) -> dict | None:
        """Physics contacts on the work-link colliders, None without them."""
        return None

    # ------------------------------------------------------------------ velocities
    def joint_velocity(self) -> dict[str, float]:
        """Velocities [rad/s] of the work joints that are measured on a simulated body, by URDF
        name; empty when none is."""
        return {}

    def base_twist(self) -> tuple[np.ndarray, np.ndarray] | None:
        """Linear and angular velocity of the simulated base link (at its origin, world frame)
        now, None without a simulated body."""
        if self.phys is None:
            return None
        e = self.phys.entity
        return (body_vel(e).astype(float).reshape(3),
                body_ang(e).astype(float).reshape(3))

    def drive_velocity(self, layout: DriveLayout) -> list[float]:
        """Wheel / track speeds [rad/s] of the travel speed and yaw rate (no slip), in the
        order of the layout's drives."""
        if layout.steering == "none":
            return []
        if layout.steering == "articulated":
            return [self.v / layout.radius]
        half = self.w * layout.track / 2
        side = {"left": (self.v - half) / layout.radius, "right": (self.v + half) / layout.radius}
        return [side[s] for s in layout.sides]

    # ------------------------------------------------------------------ poses
    def base_T(self) -> np.ndarray:
        if self.physical and self._T_phys is not None:  # the simulated chassis
            return self._T_phys.copy()
        T = np.eye(4)
        T[:3, :3] = _rot_z(self.yaw) @ _rot_y(-self.gt.pitch) @ _rot_x(self.gt.roll)
        T[:3, 3] = (self.x, self.y, self.gt.base_z)
        return T

    def link_T(self, link: str) -> np.ndarray:
        return self.kin.link_transform(link, self.q, self.base_T())

    def frame_T(self, frame: str) -> np.ndarray:
        """World pose of a mount parent frame: "base" (`base_T`) or a URDF link (`link_T`)."""
        return self.base_T() if frame == "base" else self.link_T(frame)

    def tool_T(self) -> np.ndarray | None:
        """4x4 world pose of the tool link, None without a tool."""
        return None if self.spec.tool is None else self.link_T(self.spec.tool.link)

    def place_base(self, terrain: HeightfieldTerrain) -> None:
        """Plane fit of the heightfield under both tracks, raised to the highest sample."""
        s = self.spec
        fwd = np.array([np.cos(self.yaw), np.sin(self.yaw)])
        left = np.array([-fwd[1], fwd[0]])
        sa = np.linspace(-s.track_length / 2, s.track_length / 2, 7)
        la = np.array([-s.track_gauge / 2, s.track_gauge / 2])
        S, L = np.meshgrid(sa, la, indexing="ij")
        X = self.x + S * fwd[0] + L * left[0]
        Y = self.y + S * fwd[1] + L * left[1]
        h = terrain.support_heights_at(X, Y, **pit_way(terrain, fwd[0], fwd[1],
                                                      on_tracks(s)))
        A = np.column_stack([np.ones(S.size), S.ravel(), L.ravel()])
        coef, *_ = np.linalg.lstsq(A, h.ravel(), rcond=None)
        resid = h.ravel() - A @ coef
        self.gt.base_z = float(coef[0] + max(resid.max(), 0.0))
        self.gt.pitch = float(np.arctan(np.clip(coef[1], -0.6, 0.6)))
        self.gt.roll = float(np.arctan(np.clip(coef[2], -0.6, 0.6)))

    def track_tool(self, track_velocity: bool = True) -> BucketPose | None:
        """Tool pose now, None without a tool. The edge velocity is the change since the last
        tracked call over one tick. track_velocity=False (drawing) returns velocity 0 and leaves
        that state alone: the tick of a dynamic machine reads the pose of the last step, so a
        drawn frame that tracked would make the next tick see a tool at rest."""
        T = self.tool_T()
        if T is None:
            return None
        prev = self._prev_edge if track_velocity else None
        pose, edge = tool_pose(self.tool_geometry, T[:3, 3], T[:3, :3], prev, self.dt)
        if track_velocity:
            self._prev_edge = edge
        self.gt.tool_pos, self.gt.tool_edge = pose.origin, edge
        return pose

    def interact(self, pose: BucketPose | None, terrain: HeightfieldTerrain, dt: float) -> None:
        """The tool at `pose` (of `track_tool`) on the terrain, None without a tool. `tool_off`
        may count its calls: it is asked once here, and only for a tool."""
        if pose is None or (self.tool_off is not None and self.tool_off()):
            # particle mode: inside an active patch region the particles are the material; no
            # T0 tool this tick, so no cells it occupies for the host's whole-grid relax
            lift_tool(terrain)
            if pose is not None:
                self.gt.last = StepReport()
        else:
            self.gt.last = tool_step(terrain, self.tool_geometry, pose, self.gt.tool_edge, dt)
            self.gt.payload_volume = terrain.payload_volume

    def linkage(self, q: dict) -> dict:
        """Display joints of the assets/models linkage at the joints `q`: URDF mimic joints +
        solved hydraulic cylinders following the driven link."""
        from coaria.robots.cad_models import LinkageSolver, cad_model, mimic_q
        out = {}
        spec = self.spec
        if not hasattr(self, "_cad_solver"):
            m = cad_model(spec.cad)
            self._cad_text = spec.urdf_text()
            self._cad_solver = LinkageSolver(m, self.kin) if m.linkages else None
        out.update(mimic_q(self.kin, self._cad_text, q))
        if self._cad_solver is not None:
            out.update(self._cad_solver({**q, **out}))
        return out

    def display_urdf(self, out_dir: Path) -> Path:
        """URDF to draw, written below `out_dir`; its joints get the values of `display_q`."""
        return self.spec.urdf_path(Path(out_dir))

    def display_q(self) -> dict:
        """Joint values for display: `q` with the `linkage` joints (a new dict)."""
        return {**self.q, **self.linkage(self.q)}

    # ------------------------------------------------------------------ command
    def send(self, cmd: SiteDriveCommand | SiteJointCommand) -> None:
        if isinstance(cmd, SiteJointCommand):
            from coaria.backends.site_joint import drive_layout
            drive_layout(self.cfg.machine)  # raises for machines without joint commands
            self.check_joint_modes()
        self.cmd = cmd

    def joint_modes(self) -> dict:
        """Drive mode by role: a custom machine's [joints.<role>] mode, "velocity"
        for every other machine."""
        drive = self.spec.extra.get("drive", {}) if self.spec.kind == "custom" else {}
        return {r: drive.get(r, {}).get("mode", "velocity") for r in self.spec.joints}

    def check_joint_modes(self) -> None:
        """ValueError when the kinematic model would get torque-mode joints (it has
        no forces; position and velocity joints are fine)."""
        if self.physical:
            return
        tq = [self.spec.joints[r] for r, m in self.joint_modes().items() if m == "torque"]
        if tq:
            raise ValueError(f"{self.cfg.machine}: joints {tq} take torque commands, which the "
                             "kinematic model cannot apply (it moves joints by rates, no "
                             "forces): use the dynamic model (--motion dynamic; bridge: "
                             "--site-motion dynamic), or set their mode to position / "
                             "velocity")

    def _make_response(self) -> CommandResponse | None:
        """The response of the machine (`machine_actuators`), None for the model "none". Channels: the work joints,
        then the travel speed and yaw rate ("drive", a SiteDriveCommand) or the wheels / tracks
        ("joint", a SiteJointCommand)."""
        config = machine_actuators(self.cfg.actuators, self.cfg.machine)
        if config.model == NO_RESPONSE:
            return None
        from coaria.backends.site_joint import drive_layout, is_joint_site_machine
        s = self.spec
        forms = {"drive": [*(velocity_channel(j, r, float(s.joint_speed[r]))
                             for r, j in s.joints.items()),
                           velocity_channel("speed", TRAVEL, float(s.max_speed)),
                           velocity_channel("yaw_rate", TRAVEL, float(s.max_yaw_rate))]}
        if is_joint_site_machine(self.cfg.machine):
            lay = drive_layout(self.cfg.machine)
            self._drives = lay
            modes, joints = self.joint_modes(), []
            for r, j in s.joints.items():
                if modes[r] == "position":
                    lo, hi = self.kin.limits(j)
                    joints.append(ResponseChannel(j, r, "position", float(lo), float(hi)))
                elif modes[r] == "torque":
                    joints.append(torque_channel(j, r))
                else:
                    joints.append(velocity_channel(j, r, float(s.joint_speed[r])))
            forms["joint"] = [*joints, *(drive_channel(n, float(lay.limit))
                                         for n in lay.names)]
        return CommandResponse(config, self.cfg.machine, forms)

    def acting_command(self, dt: float) -> SiteDriveCommand | SiteJointCommand:
        """The command that acts in this tick: `cmd` after the response of the machine. Once per
        tick."""
        c = self.cmd
        if self.response is None:
            return c
        if isinstance(c, SiteJointCommand):
            speed = zip(self._drives.names, self.drive_velocity(self._drives), strict=True)
            u = self.response.step("joint", c.rates, self.q, dict(speed), dt, c.hold)
            return replace(c, rates={n: x for n, x in u.items() if x is not None},
                           held=frozenset(n for n, x in u.items() if x is None))
        joints = self.spec.joints
        u = self.response.step(
            "drive", {"speed": c.v, "yaw_rate": c.yaw_rate,
                      **{joints[r]: x for r, x in c.joint_rates.items()}},
            self.q, {"speed": self.v, "yaw_rate": self.w}, dt)
        return replace(c, v=u["speed"], yaw_rate=u["yaw_rate"],
                       joint_rates={r: u[j] for r, j in joints.items()})

    def travel_and_rates(self, c: SiteDriveCommand | SiteJointCommand
                         ) -> tuple[float, float, dict]:
        """Travel speed / yaw-rate demand and work-joint rates by role of the command `c`
        (a SiteJointCommand: the wheel / track speeds as skid steering, `site_joint.drive_layout`)."""
        if not isinstance(c, SiteJointCommand):
            return c.v, c.yaw_rate, c.joint_rates
        from coaria.backends.site_joint import drive_layout, drive_travel
        v, w = drive_travel(drive_layout(self.cfg.machine), c.rates, self.q)
        rates = {role: float(c.rates.get(j, 0.0)) for role, j in self.spec.joints.items()}
        if self.spec.kind == "custom":  # position targets -> rates, hold -> 0
            modes = self.joint_modes()
            for role, val in rates.items():
                if modes[role] == "position":
                    q = self.q[self.spec.joints[role]]
                    held = c.hold or self.spec.joints[role] in c.held
                    rates[role] = 0.0 if held else (val - q) / self.dt
        return v, w, rates


class KinematicSiteUnit(SiteUnit):
    """Any site machine in the kinematic motion model: it follows its command within the speed
    limits, on the terrain. A `parts.unit.ToolUnit`."""

    def tick(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """Command -> travel and joints, the base on the terrain, then the tool's terrain
        interaction at the new pose. `t_ns` is not used: a site command holds until the next
        `send`. The host advances `t`."""
        t0 = time.perf_counter()
        s = self.spec
        v_c, w_c, joint_rates = self.travel_and_rates(self.acting_command(dt))
        # travel: speed / yaw-rate limits and a 0.8 m/s^2, 0.6 rad/s^2 ramp
        v_t = float(np.clip(v_c, -s.max_speed, s.max_speed))
        w_t = float(np.clip(w_c, -s.max_yaw_rate, s.max_yaw_rate))
        self.v += float(np.clip(v_t - self.v, -0.8 * dt, 0.8 * dt))
        self.w += float(np.clip(w_t - self.w, -0.6 * dt, 0.6 * dt))
        self.yaw += self.w * dt
        self.x += self.v * np.cos(self.yaw) * dt
        self.y += self.v * np.sin(self.yaw) * dt
        for role, rate in joint_rates.items():
            name = s.joints[role]
            lim = s.joint_speed[role]
            lo, hi = self.kin.limits(name)
            self.q[name] = float(np.clip(self.q[name] + np.clip(rate, -lim, lim) * dt, lo, hi))
        self.place_base(terrain)
        pose = self.track_tool()
        t1 = time.perf_counter()
        self.interact(pose, terrain, dt)
        self.timing["machine"] += t1 - t0
        self.timing["terrain"] += time.perf_counter() - t1


class DynamicSiteUnit(SiteUnit):
    """A site machine with a simulated body in the scene that follows the command: the part
    `CrawlerUnit` and `TruckUnit` share. A `parts.unit.SyncedUnit`: `tick` and `support` before
    the scene step, `sync` after it."""

    physical = True
    scene: Any  # Genesis scene of the body, set by `add_entities`

    @abstractmethod
    def _make_body(self, params: Any) -> Any:
        """The body (a class of `site_physical`) with `params`, None = those of the machine."""

    @abstractmethod
    def support(self, terrain: HeightfieldTerrain) -> None:
        """Wheel boxes / track plates onto the terrain as it is now: call it after relaxing."""

    @abstractmethod
    def sync(self) -> None:
        """After the scene step: base pose, speed and joints from the body."""

    def add_entities(self, scene: Any, gs: Any, out_dir: Path, params: Any = None,
                     particles: bool = False) -> None:
        """Add the body to `scene`. params: CrawlerParams / PhysicalTruckParams, None = those of
        the machine. particles: the scene has particles, which the body must not touch."""
        self.scene = scene
        self.phys = self._make_body(params)
        self.phys.add_entities(scene, gs, out_dir, particles=particles)

    def post_build(self) -> None:
        """Bind the built body and read it; the next edge velocity counts from its pose."""
        self.phys.post_build()
        self.sync()
        self.track_tool()

    def supports_parked(self) -> None:
        """The host has put the wheel boxes or track plates back to where they were built (a
        scene reset)."""
        self.phys.supports_parked()

    def restart(self) -> None:
        """After `reset`: put the body to the start pose and read it; the next edge velocity
        counts from there."""
        self.phys.reset()
        self.sync()
        self.track_tool()

    def _ramp_travel(self, c: SiteDriveCommand, dt: float) -> None:
        """Travel demand `v_ref`, `w_ref` towards the command, within the limits and ramps of the
        kinematic machine."""
        s = self.spec
        v_t = float(np.clip(c.v, -s.max_speed, s.max_speed))
        w_t = float(np.clip(c.yaw_rate, -s.max_yaw_rate, s.max_yaw_rate))
        self.v_ref += float(np.clip(v_t - self.v_ref, -0.8 * dt, 0.8 * dt))
        self.w_ref += float(np.clip(w_t - self.w_ref, -0.6 * dt, 0.6 * dt))

    def _take_base(self, st: dict) -> None:
        """Base pose and speeds of the state `st` read from the body."""
        T = st["T"]
        self._T_phys = T
        self.x, self.y = float(T[0, 3]), float(T[1, 3])
        self.yaw, pitch, roll = self.phys.euler(T)
        self.v, self.w = st["v"], st["w"]
        self.gt.base_z, self.gt.pitch, self.gt.roll = float(T[2, 3]), pitch, roll

    def summary(self) -> dict | None:
        """Actuator, reaction and contact statistics, None before the body exists."""
        return None if self.phys is None else self.phys.summary()


class CrawlerUnit(DynamicSiteUnit):
    """A dynamic excavator, dozer or custom machine: a crawler body
    (`site_physical.PhysicalSiteCrawler`) and its tool."""

    def _make_body(self, params: Any) -> Any:
        from coaria.backends.site_physical import PhysicalSiteCrawler
        return PhysicalSiteCrawler(self, params)

    def tick(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """Before the scene step: the tool, at its pose of the last step, meets the terrain; its
        reaction goes to the tool link (resisting only); the command becomes roller speeds and
        joint targets. `t_ns` is not used: a site command holds until the next `send`. The host
        advances `t`."""
        t0 = time.perf_counter()
        s, c, ph = self.spec, self.acting_command(dt), self.phys
        joint = isinstance(c, SiteJointCommand)
        custom = joint and s.kind == "custom"
        if custom:  # per-joint drive modes, the locomotion type's drives
            values = np.array([float(c.rates.get(s.joints[r], 0.0)) for r in ph.roles])
            req = {}
        elif joint:  # track drive speeds as they are, no yaw-rate feedback
            req = {r: c.rates.get(s.joints[r], 0.0) for r in ph.roles}
            tracks = (float(c.rates.get("track_left", 0.0)),
                      float(c.rates.get("track_right", 0.0)))
        else:
            self._ramp_travel(c, dt)
            req = c.joint_rates
        rates = np.array([float(np.clip(req.get(r, 0.0), -s.joint_speed[r],
                                        s.joint_speed[r])) for r in ph.roles])
        pose = self.track_tool()
        t1 = time.perf_counter()
        self.interact(pose, terrain, dt)
        # before the command: the holding torque of the joints counts the load of this tick
        ph.reaction(self.last, pose, self.edge, dt, terrain.last_resistance)
        if custom:
            from coaria.backends.site_joint import drive_layout
            hold = c.hold if c.hold or not c.held else [s.joints[r] in c.held for r in ph.roles]
            ph.command_drive(drive_layout(self.cfg.machine), c.rates, values, hold, self.w, dt)
        elif joint:
            ph.command_tracks(*tracks, rates, dt)
        else:
            ph.command(self.v_ref, self.w_ref, self.w, rates, dt)
        self.timing["machine"] += t1 - t0
        self.timing["terrain"] += time.perf_counter() - t1

    def support(self, terrain: HeightfieldTerrain) -> None:
        self.phys.update_support(terrain, self.base_T())

    def sync(self) -> None:
        st = self.phys.read(self.t)
        self._take_base(st)
        self.q.update(st["q"])

    def work_contact_summary(self) -> dict | None:
        return None if self.phys is None else self.phys.work_contact_summary()

    def joint_velocity(self) -> dict[str, float]:
        ph = self.phys
        if ph is None:
            return {}
        return dict(zip(ph.driven, (float(x) for x in ph.joint_velocity()), strict=True))

    def drive_velocity(self, layout: DriveLayout) -> list[float]:
        """Mean roller speeds [rad/s] of the simulated tracks; articulated: both as one wheel
        speed."""
        if self.phys is None or layout.steering == "none":
            return super().drive_velocity(layout)
        tracks = self.phys.track_velocity()
        return [float(np.mean(tracks))] if layout.steering == "articulated" else list(tracks)


class TruckUnit(DynamicSiteUnit):
    """A dynamic dump truck: wheels, suspension and tipping bed
    (`site_physical.PhysicalSiteTruck`), the bed load of the host on the bed."""

    def _make_body(self, params: Any) -> Any:
        from coaria.backends.site_physical import PhysicalSiteTruck
        return PhysicalSiteTruck(self, params)

    def tick(self, dt: float, t_ns: int, terrain: HeightfieldTerrain) -> None:
        """Before the scene step: the command becomes wheel speeds and the bed target. There is
        no tool, `terrain` is not used; nor is `t_ns`: a site command holds until the next
        `send`. The host advances `t`."""
        t0 = time.perf_counter()
        s, c = self.spec, self.acting_command(dt)
        lim = s.joint_speed["vessel"]
        if isinstance(c, SiteJointCommand):  # the wheel speeds as they are
            from coaria.backends.site_joint import drive_layout
            lay = drive_layout(self.cfg.machine)
            omega = np.array([float(c.rates.get(n, 0.0)) for n in lay.names])
            rate = float(np.clip(c.rates.get(s.joints["vessel"], 0.0), -lim, lim))
            self.phys.command_wheels(omega, rate, dt)
        else:
            self._ramp_travel(c, dt)
            rate = float(np.clip(c.joint_rates.get("vessel", 0.0), -lim, lim))
            self.phys.command(self.v_ref, self.w_ref, rate, dt)
        self.timing["machine"] += time.perf_counter() - t0

    def support(self, terrain: HeightfieldTerrain) -> None:
        """The bed load as it is now onto the bed, then the wheel boxes onto the terrain."""
        if self.vessel is not None:
            self.phys.update_payload(self.vessel, self.material.density)
        self.phys.update_support(terrain)

    def sync(self) -> None:
        st = self.phys.read()
        self._take_base(st)
        self.q[self.spec.joints["vessel"]] = st["q_bed"]

    @cached_property
    def _wheel_names(self) -> tuple[list[str], list[str]]:
        """Wheel and suspension joints of the display URDF, in the order of the body's wheels."""
        from coaria.backends.site_physical import truck_wheel_joints
        from coaria.robots.wheel_suspension import SUFFIX
        wheels = truck_wheel_joints(self.cfg.machine)
        return wheels, [f"{w}{SUFFIX}" for w in wheels]

    def display_urdf(self, out_dir: Path) -> Path:
        """With a sliding joint above every wheel: the drawn wheels follow the suspension."""
        from coaria.backends.site_physical import truck_wheel_joints
        from coaria.robots.wheel_suspension import add_wheel_suspension
        path = Path(out_dir) / f"{self.cfg.machine}_susp.urdf"
        path.parent.mkdir(parents=True, exist_ok=True)
        _write_atomic(path, add_wheel_suspension(self.spec.urdf_text(),
                                                 truck_wheel_joints(self.cfg.machine)))
        return path

    def display_q(self) -> dict:
        """Also the wheel spin and the suspension travel of the body, read now."""
        q = super().display_q()
        if self.phys is not None:
            values, names = cad_truck_wheel_q(self.phys.truck, *self._wheel_names)
            q.update(zip(names, (float(v) for v in values), strict=True))
        return q

    def joint_velocity(self) -> dict[str, float]:
        if self.phys is None:
            return {}
        return {self.spec.joints["vessel"]: self.phys.bed_velocity()}

    def drive_velocity(self, layout: DriveLayout) -> list[float]:
        """Spin [rad/s] of the simulated wheels."""
        if self.phys is None:
            return super().drive_velocity(layout)
        return [float(x) for x in self.phys.wheel_velocity()]


def make_site_unit(cfg: Any, spec: SiteMachineSpec, kin: URDFKinematics, material: Any,
                   timing: dict[str, float]) -> SiteUnit:
    """The unit of `cfg.machine` in the motion model `cfg.motion`."""
    if normalize_motion(cfg.motion, "SiteConfig.motion") == "kinematic":
        return KinematicSiteUnit(cfg, spec, kin, material, timing)
    if spec.kind == "dump_truck":
        return TruckUnit(cfg, spec, kin, material, timing)
    return CrawlerUnit(cfg, spec, kin, material, timing)
