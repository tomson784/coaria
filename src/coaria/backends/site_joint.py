"""Joint-level commands for the site machines (provisional).

The command is one angular velocity (rad/s) per driven joint, wheels / tracks included, as for
the wheel loader (`genesis_wl` control_mode "joint"):

- cad_backhoe: swing, boom, arm, bucket (URDF joint names) + `track_left`, `track_right`
- cad_dozer: blade lift, blade tilt + `track_left`, `track_right`
- cad_truck: bed (`bed_joint`) + `wheel_<axle>_<left|right>` (3 axles, 6 wheels)

A track drive is the roller speed of the simulated track (all rollers of one side, radius
`CrawlerParams.roller_radius`): the model has no sprocket, so the value is a provisional stand-in
for a sprocket / travel-motor speed. The dynamic machine (`SiteConfig.motion="dynamic"`)
takes the wheel / track speeds as they are (no yaw-rate feedback: the skid-steering slip is the
command sender's); the kinematic machine turns them into travel speed and yaw rate
(`skid_travel`) under its own limits and ramps. The work joints follow their rates as with the
machine command (joint limits, the physical PD with its torque limits).

`SiteJointBackend` puts a `SiteSimulator` behind the machine command contract: schema,
clock / epoch, exclusive expiry, increasing sequence; on expiry the fallback (all 0: wheels /
tracks stopped, work joints held) is applied (a simulation convention).
Feedback: work-joint positions and velocities, wheel / track velocities (encoder values; no
ground truth).

Joint limits (wheel / track speeds from the provisional travel limits of the site machine
specs) are provisional, not machine data.

Cameras: the hand-over contract of `GenesisWheelLoaderBackend`
(`enable_frame_drain` / `drain_frames` / `flush_render` / `camera_intrinsics` /
`camera_extrinsics`). New images are found by the change of `SiteSimulator.frame_stamps` after
every tick and handed over as copies with their acquisition stamp; `SiteConfig.render_mode`
"deferred" hands them over one render late (the bridge's "async" in lockstep), "split"
(`split_render`; the bridge's "async" in realtime) at the step before the next camera tick,
same stamps. A reset
renders the frame of the new epoch at once (as the wheel loader). `connect()` builds the
Genesis scene when the configuration needs one (`SiteSimulator.needs_scene`), so the first step
does not compile; a kinematic machine without cameras never imports Genesis.

LiDAR (`SiteConfig.lidars` / `lidar_hz` / `lidar_pattern` / `lidar_wait`):
`coaria.backends.lidar_producer.LidarProducer` scans the T0 heights (`SiteSimulator.
_display_terrain()`, re-read at every LiDAR tick: a reset replaces the terrain object) from the
mount's world pose (`SiteSimulator.frame_T`: base or a link, e.g. cad_backhoe's swing_link):
inline on the physics thread in lockstep (`lidar_wait=True`, cloud handed over in the same
tick), on a worker thread in realtime; hand-over by `enable_lidar_drain` / `drain_lidar` / `flush_lidar` /
`lidar_extrinsics`. Pure NumPy: a kinematic machine with LiDAR still never imports Genesis.
`SiteConfig.lidar_objects` (opt-in): "all" adds the machine's own links
as their visual meshes (+ the cad_truck vessel load), "scene" / "all" the
active rigid grains (`SiteSimulator.lidar_objects`, snapshot at the LiDAR tick).
The clouds are not put into `observe().sensors` (separate hand-over).

Machine I/O sensor taps: `sensor_taps()` gives the PRIVILEGED link / joint / drive
states the machine I/O sensor models need (`coaria.machine_io.sensors.models.SensorTaps`, logical
names of `coaria.machines.site_machine_io`), for `coaria.machine_io.SensorSuiteBackend` and
evaluation only, never algorithm inputs. Link poses: forward kinematics (`SiteSimulator.link_T`)
from the base pose and the joint values the simulator holds (physical: the simulated chassis and
joints). Link velocities: the base twist propagated through the chain with the joint rates
(`URDFKinematics.link_twist`). Base twist: physical = the simulated chassis (Genesis base link
origin velocity / angular velocity); kinematic = backward finite difference of `base_T` over
the last tick (on x / y / yaw exactly the kinematic model's travel speed and yaw rate; it also
carries the terrain-following z / pitch / roll changes). Joint rates: physical = the simulated
joint velocities (crawler joints, truck bed), kinematic = the finite difference of the last
tick (= the applied, limited rate). Drive speeds as `observe()` reports them (rad/s x radius).
"""
from __future__ import annotations

import time
from collections import deque
from dataclasses import dataclass

import numpy as np

from coaria.core.contracts import (
    Capabilities,
    ClockDomain,
    Observation,
    RobotState,
    SensorFrame,
    Stamp,
)
from coaria.core.machine import (
    CommandState,
    MachineCommand,
    MachineFeedback,
    MachineSchema,
    joint_rate_schema,
    validate_command,
)
from coaria.rendering.depth_image import depth_sensor_frame
from coaria.robots.camera_mounts import EGO_CAMERA

JOINT_SITE_MACHINES = ("cad_backhoe", "cad_backhoe20", "cad_dozer", "cad_truck")
# machine package without [dynamic]: track drive = roller speed of this radius (m),
# yaw boost of CrawlerParams' default
PACKAGE_ROLLER_RADIUS = 0.2
PACKAGE_YAW_BOOST = 4.0


@dataclass(frozen=True)
class DriveLayout:
    """Wheel / track drives of a site machine (skid steering; custom machines: also
    articulated steering or no drive)."""
    names: tuple[str, ...]  # joint names in schema order
    sides: tuple[str, ...]  # "left" | "right" per name ("both": articulated)
    radius: float  # m: wheel radius / track roller radius
    track: float  # m: distance between the left and right contact lines
    limit: float  # rad/s: |speed| limit of every drive (provisional)
    steering: str = "skid"  # "skid" | "articulated" | "none"
    steer_joint: str = ""  # articulated: the articulation joint (URDF name)
    front_length: float = 0.0  # articulated: hinge -> front axle (m)
    rear_length: float = 0.0  # articulated: hinge -> rear axle (m)


def is_joint_site_machine(machine: str) -> bool:
    """`JOINT_SITE_MACHINES` or a machine package (excavator / dozer: tracks)."""
    if machine in JOINT_SITE_MACHINES:
        return True
    from coaria.machines.package import SITE_KINDS, find_kind
    return find_kind(machine, SITE_KINDS) is not None


def drive_layout(machine: str) -> DriveLayout:
    """The drives of a site machine with joint commands (`JOINT_SITE_MACHINES`, machine
    packages)."""
    from coaria.robots.site_machines import site_machine
    if not is_joint_site_machine(machine):
        raise ValueError(f"joint commands are implemented for {', '.join(JOINT_SITE_MACHINES)}"
                         f" and the machine packages ($COARIA_MACHINE_PATH), not {machine!r}")
    s = site_machine(machine)
    if s.kind == "custom":
        return _custom_layout(machine, s)
    if s.kind == "dump_truck":  # cad_truck or a dump-truck package (its [bed] axles)
        from coaria.robots.dump_truck import truck_spec
        T = truck_spec(machine)
        names = tuple(f"wheel_{k}_{side}" for k in range(len(T.axles_x))
                      for side in ("left", "right"))
        sides = tuple(n.rsplit("_", 1)[1] for n in names)
        r, g = float(T.wheel_radius), float(T.track)
        boost = 1.0
    else:
        from coaria.backends.site_physical import crawler_params
        from coaria.machines.package import find
        pkg = find(machine) if machine not in JOINT_SITE_MACHINES else None
        names, sides = ("track_left", "track_right"), ("left", "right")
        if pkg is not None and pkg.dynamic is None:  # kinematic only: the stand-in roller
            r, boost = PACKAGE_ROLLER_RADIUS, PACKAGE_YAW_BOOST
        else:
            p = crawler_params(machine)
            # room for the yaw-rate boost the machine command's feedback may use (skid slip)
            r, boost = float(p.roller_radius), float(p.yaw_boost)
        g = float(s.track_gauge)
    limit = (s.max_speed + boost * s.max_yaw_rate * g / 2) / r
    return DriveLayout(names, sides, r, g, limit)


def _custom_layout(machine: str, s) -> DriveLayout:
    """Drives of a custom machine from its [locomotion]: tracks -> track_left /
    track_right (roller speed), wheels -> drive_left / drive_right (skid-steered wheels),
    articulated -> drive (all wheels; the articulation joint steers), none -> no drive."""
    lo = s.extra["locomotion"]
    typ = lo["type"]
    g = float(lo["gauge"])
    if typ == "none":
        return DriveLayout((), (), 1.0, g, 1.0, steering="none")
    if typ == "articulated":
        r = float(lo["wheel_radius"])
        return DriveLayout(("drive",), ("both",), r, g, float(lo["max_speed"]) / r,
                           steering="articulated", steer_joint=s.joints[lo["steer"]],
                           front_length=float(lo["front_length"]),
                           rear_length=float(lo["rear_length"]))
    if typ == "wheels":
        r = float(lo["wheel_radius"])
        names = ("drive_left", "drive_right")
    else:
        from coaria.machines.package import find
        pkg = find(machine)
        dyn = pkg.dynamic if pkg is not None else None
        r = float(dyn["roller_radius"]) if dyn else PACKAGE_ROLLER_RADIUS
        names = ("track_left", "track_right")
    limit = (s.max_speed + PACKAGE_YAW_BOOST * s.max_yaw_rate * g / 2) / r
    return DriveLayout(names, ("left", "right"), r, g, limit)


def joint_drives(machine: str):
    """`coaria.core.machine.JointDrive` of each work joint of a custom machine, in
    role order; None for the other machines (every joint is a velocity joint)."""
    from coaria.robots.site_machines import site_machine
    s = site_machine(machine)
    if s.kind != "custom":
        return None
    from coaria.core.machine import JointDrive
    kin = s.kinematics()
    out = []
    for role, jn in s.joints.items():
        d = s.extra["drive"][role]
        j = kin.joints[jn]
        lo, hi = kin.limits(jn)
        out.append(JointDrive(jn, d["mode"], float(s.joint_speed[role]), float(d["effort"]),
                              float(lo), float(hi), prismatic=j.type == "prismatic"))
    return tuple(out)


def site_joint_schema(machine: str) -> MachineSchema:
    """`<machine>_joints/0.1`: work joints (URDF names, `SiteMachineSpec.joint_speed`) and the
    wheel / track drives of `drive_layout`. A custom machine:
    `<machine>_joints/0.2` with a drive mode per joint (`joint_command_schema`)."""
    from coaria.robots.site_machines import site_machine
    s = site_machine(machine)
    lay = drive_layout(machine)
    drives = joint_drives(machine)
    if drives is not None:
        from coaria.core.machine import joint_command_schema
        return joint_command_schema(f"{machine}_joints", drives,
                                    [(n, lay.limit) for n in lay.names])
    return joint_rate_schema(f"{machine}_joints",
                             [(s.joints[r], s.joint_speed[r]) for r in s.joints],
                             [(n, lay.limit) for n in lay.names])


def articulated_yaw_rate(lay: DriveLayout, v: float, gamma: float) -> float:
    """Yaw rate (rad/s, left positive) of the rear frame (the base) of an articulated machine
    at rear-axle speed v and articulation angle gamma (+: front frame turned left), steady
    state, no slip: v sin(gamma) / (L_f cos(gamma) + L_r). The articulation rate's own
    contribution is left out (provisional)."""
    import math
    den = lay.front_length * math.cos(gamma) + lay.rear_length
    return v * math.sin(gamma) / den if den > 1e-9 else 0.0


def drive_travel(lay: DriveLayout, rates: dict, q: dict) -> tuple[float, float]:
    """Travel speed (m/s) and yaw rate (rad/s) of the drive commands: skid steering
    (`skid_travel`), articulated steering (the `drive` speed and the articulation angle in
    `q`), or none (0, 0)."""
    if lay.steering == "none":
        return 0.0, 0.0
    if lay.steering == "articulated":
        v = lay.radius * float(rates.get("drive", 0.0))
        return v, articulated_yaw_rate(lay, v, float(q.get(lay.steer_joint, 0.0)))
    return skid_travel(lay, rates)


def skid_travel(lay: DriveLayout, rates: dict) -> tuple[float, float]:
    """Travel speed (m/s) and yaw rate (rad/s, left positive) of the mean left / right drive
    speed (no slip)."""
    left = [float(rates.get(n, 0.0)) for n, s in zip(lay.names, lay.sides, strict=True)
            if s == "left"]
    right = [float(rates.get(n, 0.0)) for n, s in zip(lay.names, lay.sides, strict=True)
             if s == "right"]
    wl, wr = sum(left) / len(left), sum(right) / len(right)
    return lay.radius * (wl + wr) / 2, lay.radius * (wr - wl) / lay.track


class SiteJointBackend:
    """A `SiteSimulator` (cad_backhoe / cad_dozer / cad_truck, kinematic or dynamic) driven by
    joint-level commands (`site_joint_schema`). Stepping goes tick by tick through
    `SiteSimulator.step(1)` (camera rendering at its own rate). `sim` stays reachable for the
    privileged views (ground truth, terrain: evaluation only)."""

    def __init__(self, sim) -> None:
        from coaria.backends.genesis_site import JointCommand
        self._JointCommand = JointCommand
        self.sim = sim
        self.machine = sim.cfg.machine
        self.layout = drive_layout(self.machine)
        self.schema = site_joint_schema(self.machine)
        self.joint_schema = self.schema
        sim.check_joint_modes()  # torque-mode joints need the dynamic model
        spec = sim.spec
        self.work_joints = tuple(spec.joints[r] for r in spec.joints)
        self.tick_ns = round(1e9 * sim.dt)
        if abs(self.tick_ns - 1e9 * sim.dt) > 1e-6:
            raise ValueError("physics_hz must give an integer tick in ns")
        self.capabilities = Capabilities(f"genesis_site_{self.machine}", simulation=True,
                                         can_step=True, can_reset=True,
                                         sensors=tuple(f"camera_{c}" for c in sim.cfg.cameras)
                                         + tuple(f"lidar_{n}" for n in sim.cfg.lidars),
                                         state_source="ideal")
        self._epoch = 0
        # camera hand-over
        self._drain: deque | None = None
        self.drain_dropped = 0  # drain full: oldest dropped
        self.reset_dropped = 0  # frames not handed over before a reset (drain + deferred)
        self._seen: dict[str, int] = {}  # per camera: acquisition stamp last handed over
        self._cap_t: dict[int, float] = {}  # acquisition stamp -> perf_counter of its render
        # LiDAR
        self._lidar = None
        c = sim.cfg
        if c.lidars:
            from coaria.backends.lidar_producer import LidarProducer
            self._lidar = LidarProducer(self.machine, c.lidars, physics_hz=c.physics_hz,
                                        lidar_hz=c.lidar_hz, pattern=c.lidar_pattern,
                                        wait=c.lidar_wait, fields=c.lidar_fields,
                                        objects=c.lidar_objects)
        self._reset_state()

    # --- bridge hosting (coaria.adapters.ros2: CommandSimBackend) ---------------------------
    control_mode = "joint"
    is_site_machine = True  # the bridge publishes no wheel-loader joint_states for it

    def connect(self) -> None:
        # build the scene now (cameras, physical dynamics, grain pool, particles): the first
        # step must not compile kernels; kinematic without cameras stays free of Genesis
        self.sim.ensure_built()
        lid = self._lidar
        if lid is not None and lid.objects == "all":
            self.sim.lidar_objects()  # build the link meshes / load the kernel now, not at a scan
        self.reset()

    def disconnect(self) -> None:
        self._cmd = None
        if self._lidar is not None:
            self._lidar.close()  # restarted by the next scan

    def timing_snapshot(self) -> dict[str, float]:
        """The simulator's cumulative timers [s] (`SiteSimulator.timing_snapshot`; measurement
        only, read by the bridge's tick profile and the RTF bench)."""
        return self.sim.timing_snapshot()

    def machine_info(self):
        """`coaria.joint_io.MachineInfo` for the converters."""
        return site_machine_info(self)

    def _reset_state(self) -> None:
        self._tick = 0
        self._cmd: MachineCommand | None = None
        self._last_sequence = -1
        self._state = CommandState.NO_COMMAND
        self._applied = self.schema.fallback_inputs()
        self._dq = {j: 0.0 for j in self.work_joints}
        self._base_v = np.zeros(3)  # kinematic: base twist of the last tick (finite difference)
        self._base_w = np.zeros(3)

    def _stamp(self) -> Stamp:
        return Stamp(self._tick * self.tick_ns, ClockDomain.SIM, self._epoch)

    # --- commands ------------------------------------------------------------------------
    def send_command(self, cmd: MachineCommand) -> None:
        validate_command(cmd, self.schema, self._stamp(), self._last_sequence)
        self._last_sequence = cmd.sequence
        self._cmd = cmd

    def send_action(self, action) -> None:
        raise TypeError("SiteJointBackend takes joint-level commands: use send_command")

    # --- SimulationBackend ----------------------------------------------------------------
    def reset(self, *, seed: int = 0) -> Observation:
        self._epoch += 1
        sim = self.sim
        before = sim.render_discarded
        sim.reset()  # also clears the previous episode's frames / frame_stamps
        if self._drain is not None:
            self.reset_dropped += len(self._drain) + sim.render_discarded - before
            self._drain.clear()
        self._seen.clear()
        self._cap_t.clear()
        if self._lidar is not None:  # no scan at t = 0: the first at the first LiDAR tick
            self._lidar.reset(self._epoch)
        self._reset_state()
        if sim.cfg.cameras:  # the frame of the new epoch (acquisition t = 0)
            t0 = time.perf_counter()
            sim.render_now()
            self._take_frames(t0, rendered=True)
        return self.observe()

    def step(self, ticks: int = 1) -> Observation:
        if type(ticks) is not int or ticks < 1:
            raise ValueError("ticks must be a positive integer")
        names = [c.name for c in self.schema.inputs]
        for _ in range(ticks):
            cmd = self._cmd
            hold = False
            if cmd is not None and cmd.valid_at(self._stamp()):
                self._applied, self._state = cmd.values, CommandState.ACTIVE
            else:
                if cmd is not None:
                    self._state = CommandState.EXPIRED
                    self._cmd = None
                self._applied = self.schema.fallback_inputs()
                hold = True  # position / torque joints hold where they are
            q0 = {j: self.sim.q[j] for j in self.work_joints}
            kin = not self.sim.physical
            T0 = self.sim.base_T() if kin else None
            self.sim.send(self._JointCommand(dict(zip(names, self._applied, strict=True)),
                                             hold=hold))
            t0 = time.perf_counter()
            self.sim.step(1)
            self._dq = {j: (self.sim.q[j] - q0[j]) / self.sim.dt for j in self.work_joints}
            if kin:
                self._base_v, self._base_w = _twist_fd(T0, self.sim.base_T(), self.sim.dt)
            self._tick += 1
            self._after_tick(t0)
        return self.observe()

    def _after_tick(self, t0: float) -> None:
        """Sensor hand-over after each tick (`t0`: perf_counter at the tick start). Cameras:
        the new images; the LiDAR scan due on this tick is hooked in here."""
        if self.sim.cfg.cameras:
            self._take_frames(t0, rendered=self.sim._last_render_tick == self.sim._tick)
        lid = self._lidar
        if lid is not None:
            if lid.due(self._tick):  # heights copied now; scanned inline (lockstep) / worker
                lid.capture(self._stamp(), self.sim._display_terrain(), self.sim.frame_T,
                            objects=None if lid.objects == "off" else self.sim.lidar_objects)
            lid.poll()

    def _joint_velocity(self) -> dict[str, float]:
        """Work-joint velocities by URDF name: the simulated joint encoders (physical) or the
        finite difference of the last tick (kinematic)."""
        sim = self.sim
        dq = dict(self._dq)
        ph = sim._phys
        if ph is not None and sim._crawler:  # the simulated joint encoders
            dq.update(zip(ph.driven, (float(x) for x in ph.joint_velocity()), strict=True))
        elif ph is not None:
            dq[sim.spec.joints["vessel"]] = ph.bed_velocity()
        return dq

    def observe(self) -> Observation:
        st = self._stamp()
        sim, S = self.sim, self.schema
        values = [0.0] * len(S.outputs)
        dq = self._joint_velocity()
        drives = self._drive_velocity()
        for j in self.work_joints:
            values[S.output_index(f"{j}_position")] = float(sim.q[j])
            values[S.output_index(f"{j}_velocity")] = float(dq[j])
        for n, w in zip(self.layout.names, drives, strict=True):
            values[S.output_index(f"{n}_velocity")] = float(w)
        fb = MachineFeedback(st, S.id, tuple(values), self._state, self._last_sequence,
                             tuple(self._applied))
        # sim.frames holds the current epoch's images only (SiteSimulator.reset clears them)
        sensors = tuple(
            SensorFrame(f"camera_{name}",
                        Stamp(int(sim.frame_stamps.get(name, st.ns)), ClockDomain.SIM,
                              self._epoch),
                        f"camera_{name}_optical", "rgb8", rgb.shape, "uint8", "cpu", rgb)
            for name, rgb in sim.frames.items())
        return Observation(st, RobotState(vehicle_velocity=float(sim.v)), sensors, machine=fb)

    # --- machine I/O sensor taps -----------------------------------------------
    sensor_machine = property(lambda self: self.machine)  # SensorSuite.machine it serves

    def _base_twist(self) -> tuple[np.ndarray, np.ndarray]:
        ph = self.sim._phys
        if ph is None:
            return self._base_v, self._base_w
        from coaria.backends.genesis_wl import _np
        e = ph.entity  # the simulated chassis: velocity of the base link origin, world frame
        return (_np(e.get_vel()).astype(float).reshape(3),
                _np(e.get_ang()).astype(float).reshape(3))

    def sensor_taps(self):
        """PRIVILEGED link, joint and drive states for the machine I/O sensor models (see
        the module doc): `coaria.machine_io.SensorSuiteBackend` and evaluation only,
        never algorithm inputs. Logical names: `coaria.machines.site_machine_io`."""
        from coaria.machine_io.sensors.models import LinkState, SensorTaps
        from coaria.machines.site_machine_io import logical_names
        sim, lay = self.sim, self.layout
        logical_links, joints, _ = logical_names(self.machine)
        T_base = sim.base_T()
        v_b, w_b = self._base_twist()
        dq = self._joint_velocity()
        links = {}
        for name in logical_links:  # URDF link names
            T, v, w = sim.kin.link_twist(name, sim.q, dq, T_base, v_b, w_b)
            links[name] = LinkState(tuple(float(c) for c in T[:3, 3]), _quat_xyzw(T[:3, :3]),
                                    tuple(float(c) for c in v), tuple(float(c) for c in w))
        surf = [float(x) * lay.radius for x in self._drive_velocity()]
        sides = {}
        if sim.spec.kind != "dump_truck" and lay.steering == "skid":  # left / right drives
            for n, side, v in zip(lay.names, lay.sides, surf, strict=True):
                sides.setdefault(side, []).append(v)
        return SensorTaps(self._stamp(), links, {j: float(sim.q[j]) for j in joints},
                          {j: float(dq.get(j, 0.0)) for j in joints},
                          float(sum(surf) / len(surf)) if surf else 0.0,
                          {k: sum(v) / len(v) for k, v in sides.items()})

    def joint_state(self, obs: Observation) -> tuple[tuple[str, ...], tuple[float, ...],
                                                     tuple[float, ...]]:
        """(names, positions [rad / m], velocities) of the work joints (URDF names) from the
        feedback of `obs` (`<j>_position` / `<j>_velocity`; also under a converter's schema id,
        whose values are this backend's outputs). The drives (tracks / wheels) are not URDF
        joints and are left out. Simulated joint values, for the bridge's joint_states (not a
        machine I/O sensor)."""
        fb = obs.machine
        S = self.schema
        if fb is None or len(fb.values) != len(S.outputs):
            raise ValueError("joint_state: the observation carries no feedback of "
                             f"{S.id} outputs")
        pos = tuple(float(fb.values[S.output_index(f"{j}_position")]) for j in self.work_joints)
        vel = tuple(float(fb.values[S.output_index(f"{j}_velocity")]) for j in self.work_joints)
        return self.work_joints, pos, vel

    def joint_state_indices(self) -> tuple[tuple[str, ...], tuple[int, ...], tuple[int, ...]]:
        """(names, position indices, velocity indices) into the feedback values: the values
        `joint_state` reads, fixed for the backend's life. The C++ ROS front-end publishes
        joint_states from them."""
        S = self.schema
        return (self.work_joints,
                tuple(S.output_index(f"{j}_position") for j in self.work_joints),
                tuple(S.output_index(f"{j}_velocity") for j in self.work_joints))

    # --- cameras (the GenesisWheelLoaderBackend contract) ---------------
    def _take_frames(self, t0: float, rendered: bool) -> None:
        """Hand over the images whose acquisition stamp changed (copies: `sim.frames` is
        overwritten by the next render). `rendered`: this tick rendered, so an image acquired
        now (deferred: handed over at the next camera tick) started its render at `t0`."""
        sim = self.sim
        if rendered:
            self._cap_t[self._tick * self.tick_ns] = t0
        for name, st in sim.frame_stamps.items():
            st = int(st)
            if self._seen.get(name) == st:
                continue
            self._seen[name] = st
            if self._drain is None:
                continue
            rgb = np.array(sim.frames[name], dtype=np.uint8, copy=True)
            stamp = Stamp(st, ClockDomain.SIM, self._epoch)
            d = self._drain
            if len(d) >= d.maxlen:
                self.drain_dropped += 1  # deque(maxlen) drops the oldest on append
            t_cap = self._cap_t.get(st, t0)
            d.append((SensorFrame(f"camera_{name}", stamp, f"camera_{name}_optical", "rgb8",
                                  rgb.shape, "uint8", "cpu", rgb), t_cap))
            depth = sim.depths.get(name)
            if depth is not None:
                # right after its colour frame, same stamp. A new array per read
                # (`depth_from_render`) that the simulator replaces, never writes: no copy
                if len(d) >= d.maxlen:
                    self.drain_dropped += 1
                d.append((depth_sensor_frame(name, stamp, depth), t_cap))
        if self._seen and len(self._cap_t) > 1:  # keep the stamps still to be handed over
            oldest = min(self._seen.values())
            self._cap_t = {k: v for k, v in self._cap_t.items() if k > oldest}

    def enable_frame_drain(self, maxlen: int = 64) -> None:
        """Keep every new camera frame from now on (also those of a multi-tick step, which
        `observe()` would overwrite) for `drain_frames()`. Bounded: when full the oldest is
        dropped and counted in `drain_dropped`. Callable before `connect()` (then the frame
        rendered by the reset is kept as well)."""
        if maxlen < 1:
            raise ValueError("maxlen must be >= 1")
        self._drain = deque(maxlen=maxlen)

    def drain_frames(self) -> list[tuple[SensorFrame, float]]:
        """Frames found since the last call, in acquisition order, with the
        `time.perf_counter()` of the start of the tick that rendered them. Ownership passes to
        the caller: the arrays are copies the backend never writes again. Empty unless
        `enable_frame_drain` was called."""
        d = self._drain
        if not d:
            return []
        out = list(d)
        d.clear()
        return out

    def flush_render(self) -> int:
        """Read back the images still pending (render_mode "deferred": the last camera tick
        before a reset or the end of a run; "split": also the frame synced but not drawn yet,
        handed over after the drawn one) and hand them over in this epoch. Returns the
        number of images read (0 in sync mode or without cameras)."""
        if not self.sim.cfg.cameras:
            return 0
        # split may read twice (drawn, then synced): the older is handed over in between
        n = self.sim.flush_render(
            take=lambda: self._take_frames(time.perf_counter(), rendered=False))
        if n:
            self._take_frames(time.perf_counter(), rendered=False)
        return n

    def camera_intrinsics(self) -> dict[str, dict]:
        """Per configured camera: {"K": 3x3 pinhole intrinsics, "res": (w, h), "vfov_deg",
        "frame_id"} (undistorted pinhole from `SiteSimulator.camera_fov`). Fail closed
        (`coaria.rendering.quality.pinhole_refusal`): raises ValueError with render_randomize
        or a render quality that distorts the geometry (quality "camera", either renderer)."""
        from coaria.rendering.ego_camera import pinhole_K
        c = self.sim.cfg
        from coaria.backends.render_setup import quality_of
        from coaria.rendering.quality import pinhole_refusal
        q = quality_of(c)
        reason = pinhole_refusal(q)
        if reason is not None:  # fail closed: never describe warped images as a pinhole
            hint = "" if q.randomize else ", or the render_overrides camera_model=mild|none"
            raise ValueError(f"camera_intrinsics: {reason}{hint}")
        out = {}
        for name in c.cameras:
            vfov = float(self.sim.camera_fov(name))
            out[name] = {"K": pinhole_K(vfov, c.camera_res), "res": tuple(c.camera_res),
                         "vfov_deg": vfov, "frame_id": f"camera_{name}_optical"}
        return out

    def camera_extrinsics(self) -> dict[str, dict]:
        """Static mount of the body-fixed ego camera: {"ego": {"parent": "base_link" (the
        machine base, cad_dozer / cad_truck) or the mount's URDF link ("swing_link" on
        cad_backhoe), "T": 4x4 optical frame (`camera_ego_optical`) in the parent}}. The
        extrinsic a real machine calibrates, not ground truth. Fixed / tracking presets have
        none (as the wheel loader)."""
        from coaria.rendering.ego_camera import optical_T
        m = self.sim.ego  # None unless "ego" is configured on its mount
        if m is None:
            return {}
        parent = "base_link" if m.parent == "base" else m.parent
        return {EGO_CAMERA: {"parent": parent, "T": optical_T(m)}}

    # --- LiDAR -------------------------------------------------------
    def _require_lidar(self):
        if self._lidar is None:
            raise ValueError("no LiDAR configured (SiteConfig.lidars)")
        return self._lidar

    def enable_lidar_drain(self, maxlen: int = 16) -> None:
        """Keep every cloud from now on for `drain_lidar()`. Bounded: when full the oldest is
        dropped and counted in `lidar_drain_dropped`. Callable before `connect()`."""
        self._require_lidar().enable_drain(maxlen)

    def enable_lidar_debug(self, maxlen: int = 16) -> None:
        """Debug hit labels per point from the next scan on
        (`LidarProducer.enable_debug`): rendering / test ground truth, never an observation."""
        self._require_lidar().enable_debug(maxlen)

    def drain_lidar_debug(self) -> list:
        """`LidarDebug` records (labels, object names, sensor world pose) of the clouds handed
        over since the last call. Empty without LiDAR or before `enable_lidar_debug`."""
        return [] if self._lidar is None else self._lidar.drain_debug()

    def drain_lidar(self) -> list[tuple[SensorFrame, float]]:
        """Clouds finished since the last call, in acquisition order: (SensorFrame
        "lidar_<n>", xyzi float32 (M, 4) in the LiDAR frame, read-only; perf_counter of the
        capture). Empty without LiDAR or before `enable_lidar_drain`."""
        return [] if self._lidar is None else self._lidar.drain()

    def flush_lidar(self) -> int:
        """Wait for the scans in flight and hand them over in this epoch (before a reset or at
        the end of a run). Returns the clouds handed over (0 without LiDAR)."""
        return 0 if self._lidar is None else self._lidar.flush()

    def lidar_extrinsics(self) -> dict[str, dict]:
        """Static LiDAR mounts {name: {"parent": "base_link" (the machine base) or the mount's
        URDF link ("swing_link" on cad_backhoe), "T": 4x4 LiDAR frame in the parent}}. The
        extrinsic a real machine calibrates, not ground truth. Callable before connect."""
        if self._lidar is None:
            return {}
        return self._lidar.extrinsics(lambda p: "base_link" if p == "base" else p)

    @property
    def lidar_skipped(self) -> int:
        return 0 if self._lidar is None else self._lidar.skipped

    @property
    def lidar_drain_dropped(self) -> int:
        return 0 if self._lidar is None else self._lidar.drain_dropped

    @property
    def lidar_reset_dropped(self) -> int:
        return 0 if self._lidar is None else self._lidar.reset_dropped

    def lidar_stats(self) -> dict:
        """Producer counters (submitted, skipped, delivered, dropped, physics-thread
        capture time); {} without LiDAR."""
        return {} if self._lidar is None else self._lidar.stats()

    def _drive_velocity(self) -> list[float]:
        sim, lay = self.sim, self.layout
        ph = sim._phys
        if lay.steering == "none":
            return []
        if lay.steering == "articulated":  # the rollers / the travel speed as one wheel speed
            if ph is not None and sim._crawler:
                return [float(np.mean(ph.track_velocity()))]
            return [sim.v / lay.radius]
        if ph is not None and sim._crawler:
            return list(ph.track_velocity())
        if ph is not None:
            return [float(x) for x in ph.wheel_velocity()]
        # kinematic: the drive speeds of the travel speed / yaw rate (no slip)
        half = sim.w * lay.track / 2
        side = {"left": (sim.v - half) / lay.radius, "right": (sim.v + half) / lay.radius}
        return [side[s] for s in lay.sides]


def _twist_fd(T0: np.ndarray, T1: np.ndarray, dt: float) -> tuple[np.ndarray, np.ndarray]:
    """Backward finite difference of a pose over dt: (origin velocity, angular velocity), world
    frame (rotation vector of R1 R0^T / dt)."""
    v = (T1[:3, 3] - T0[:3, 3]) / dt
    R = T1[:3, :3] @ T0[:3, :3].T
    c = float(np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0))
    a = float(np.arccos(c))
    axis = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])
    k = 0.5 if a < 1e-9 else a / (2.0 * np.sin(a))
    return v, axis * k / dt


def _quat_xyzw(R: np.ndarray) -> tuple[float, float, float, float]:
    """Unit quaternion (x, y, z, w) of a rotation matrix."""
    tr = float(np.trace(R))
    if tr > 0:
        s = 2.0 * np.sqrt(tr + 1.0)
        q = ((R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s, s / 4)
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2])
        q = (s / 4, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s, (R[2, 1] - R[1, 2]) / s)
    elif R[1, 1] > R[2, 2]:
        s = 2.0 * np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2])
        q = ((R[0, 1] + R[1, 0]) / s, s / 4, (R[1, 2] + R[2, 1]) / s, (R[0, 2] - R[2, 0]) / s)
    else:
        s = 2.0 * np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1])
        q = ((R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, s / 4, (R[1, 0] - R[0, 1]) / s)
    n = float(np.sqrt(sum(c * c for c in q)))
    return tuple(float(c) / n for c in q)  # type: ignore[return-value]


def site_machine_info(backend: SiteJointBackend):
    """`coaria.joint_io.MachineInfo` of a `SiteJointBackend`."""
    return machine_info_of(backend.machine)


def machine_info_of(machine: str):
    """`coaria.joint_io.MachineInfo` of a site machine from its description alone (no
    simulator): joint schema, work joints, drives; a custom machine also its drive mode per
    work joint."""
    from coaria.joint_io import MachineInfo
    from coaria.robots.site_machines import site_machine
    s = site_machine(machine)
    lay = drive_layout(machine)
    drives = joint_drives(machine)
    return MachineInfo(machine, site_joint_schema(machine), tuple(s.joints[r] for r in s.joints),
                       lay.names, lay.radius, wheel_sides=lay.sides, track=lay.track,
                       joint_modes=tuple(d.mode for d in drives) if drives else ())


__all__ = ["JOINT_SITE_MACHINES", "DriveLayout", "SiteJointBackend", "articulated_yaw_rate",
           "drive_layout", "drive_travel", "is_joint_site_machine", "joint_drives",
           "machine_info_of",
           "site_joint_schema", "site_machine_info", "skid_travel"]
