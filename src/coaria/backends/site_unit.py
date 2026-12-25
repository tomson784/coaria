"""The unit of the site machine scene (`SiteUnit`): pose, joints, command, simulated body and tool
pose of ONE excavator, dozer, dump truck or custom machine, kinematic or dynamic.

The host (`genesis_site.SiteSimulator`) owns the rest: terrain, bed load, conveyor, grains,
particles, cameras, `scene.step`, the tick. No Genesis import at module level."""
from __future__ import annotations

from dataclasses import dataclass, field
from typing import TYPE_CHECKING, Any

import numpy as np

from coaria.backends.parts.tool import tool_pose
from coaria.backends.parts.util import _rot_x, _rot_y, _rot_z
from coaria.robots.site_commands import SiteDriveCommand, SiteJointCommand, SiteState
from coaria.terrain.heightfield import BucketPose, StepReport

if TYPE_CHECKING:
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


class SiteUnit:
    """State of one site machine and what follows from it alone. Its host runs the tick.
    A `parts.unit.MachineUnit`."""

    # set by `reset`
    t: float  # time of the episode [s]
    x: float
    y: float
    yaw: float
    v: float
    w: float
    q: dict[str, float]  # joints by URDF name
    v_ref: float  # ramped travel speed / yaw rate demand of the dynamic machine
    w_ref: float
    cmd: SiteDriveCommand | SiteJointCommand
    gt: SiteGroundTruth

    def __init__(self, cfg: Any, spec: SiteMachineSpec, kin: URDFKinematics, material: Any, *,
                 physical: bool = False, crawler: bool = False) -> None:
        """`cfg`: a SiteConfig. physical: the dynamic motion model; crawler: ... of any machine
        but the dump truck."""
        self.cfg, self.spec, self.kin, self.material = cfg, spec, kin, material
        self.physical, self.crawler = physical, crawler
        self.tool_geometry = spec.tool.geometry if spec.tool is not None else None
        self.dt = 1.0 / cfg.physics_hz
        self.vessel: VesselLoad | None = None  # bed load: made and changed by the host
        self.phys: Any = None  # PhysicalSiteCrawler / PhysicalSiteTruck, once the scene has it
        self._T_phys: np.ndarray | None = None  # base pose of the last `read_body`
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
        self.gt = SiteGroundTruth()
        self.place_base(terrain)
        self.track_tool()

    def state(self, conveyor_on: bool = False) -> SiteState:
        roles = {r: self.q[j] for r, j in self.spec.joints.items()}
        return SiteState(self.t, self.x, self.y, self.yaw, self.v, roles, conveyor_on)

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
        h = terrain.heights_at(X, Y)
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

    def travel_and_rates(self) -> tuple[float, float, dict]:
        """Travel speed / yaw-rate demand and work-joint rates by role of the current command
        (a SiteJointCommand: the wheel / track speeds as skid steering, `site_joint.drive_layout`)."""
        c = self.cmd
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
                    rates[role] = 0.0 if c.hold else (val - q) / self.dt
        return v, w, rates

    # ------------------------------------------------------------------ simulated body
    def read_body(self) -> None:
        """Dynamic machine, after the scene step: state from the simulated body (base pose,
        speed, bed / joint angles)."""
        st = self.phys.read(self.t) if self.crawler else self.phys.read()
        T = st["T"]
        self._T_phys = T
        self.x, self.y = float(T[0, 3]), float(T[1, 3])
        self.yaw, pitch, roll = self.phys.euler(T)
        self.v, self.w = st["v"], st["w"]
        if self.crawler:
            self.q.update(st["q"])
        else:
            self.q[self.spec.joints["vessel"]] = st["q_bed"]
        self.gt.base_z, self.gt.pitch, self.gt.roll = float(T[2, 3]), pitch, roll
