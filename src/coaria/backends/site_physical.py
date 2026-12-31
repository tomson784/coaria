"""Dynamic variant of the site machines: `SiteConfig.motion="dynamic"`.

cad_truck (`PhysicalSiteTruck`), cad_backhoe and cad_dozer (`PhysicalSiteCrawler`);
cad_backhoe20 as a crawler like cad_backhoe.

Truck: the truck is the fleet's rigid dump truck (box chassis and
cab, six rigid wheels on spring-damper suspension, wheel-velocity skid steering,
`parts.truck_body.DumpTruck`) with its bed on a physical rear hinge (`dump_truck.TippingBed`, joint
`bed_tip`) driven by a PD with a provisional torque limit (`BED_TORQUE_LIMIT`). The bed load
(`VesselLoad` of the site) is put on the `payload` link of the bed (mass, centre of mass).
On the T0 terrain the wheels stand on the ground plane (z = 0 = terrain base) and on one support
box per wheel that follows the heightfield under it (`parts.wheel_support.wheel_support_poses`).

The CAD model is drawn by a Kinematic URDF entity (no physics, no collision) posed from the
simulated truck: chassis pose, wheel angles and suspension travel, bed angle; the hoist
cylinder and the tailgate are placed by the display linkage (`LinkageSolver`, mimic joints).
No display joint is dynamic.

Terrain reaction (`dissipative_reaction`): a tool reaction from T0 is applied only as a force
that resists the motion (never pushes the machine), clamped to `REACTION_CLAMP_W` x the machine
weight (probe P6 of `crawler_probe.py`). cad_truck has no tool, so its reaction is 0 throughout.

Crawlers (`crawler_probe.py` P2-P6): a free-base rigid body
built from the CAD URDF (`crawler_urdf`): the driven joints only (backhoe swing / boom / arm /
bucket, dozer blade lift / tilt) with the CAD masses lumped per driven link (`lump_groups`;
display-only links such as cylinders, rods, sprockets, idlers and the ripper are frozen at their
zero pose into the link that carries them, so no display joint is dynamic), plus N driven
cylinder rollers per side (`CrawlerParams.n_rollers`: 5, cad_backhoe20 7) (skid steering, velocity control with a torque limit) and a chassis
box. The rollers stand on the ground plane and on one support plate per track that follows the
T0 heightfield under the track (`track_plate_poses`). The work joints are position PDs with the
static holding torque (gravity of the lumped links and the applied tool reaction,
`holding_torques`) as feed-forward, clipped to provisional torque limits. The tool reaction from
T0 is applied to the tool link as a resisting force only (`dissipative_reaction`, 3-D variant).
The CAD model is drawn by a Kinematic entity posed from the simulated body.

Imports Genesis only through the entities handed in (no module-level import).
"""
from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass, field, replace

import numpy as np

from coaria.backends.parts.tool_wrench import tool_wrench
from coaria.backends.parts.truck_body import CAD_TRUCK_WHEELS, DumpTruck
from coaria.backends.parts.util import _np, _write_atomic, write_dofs
from coaria.backends.parts.wheel_support import warm_up_wheel_support, wheel_support_poses
from coaria.robots.site_machines import on_tracks
from coaria.terrain.pit_entry import SupportHold, floor_open, support_lines

# machines with a dynamic variant in the site scene (others: ValueError)
PHYSICAL_SITE_MACHINES = ("cad_truck", "cad_backhoe", "cad_backhoe20", "cad_dozer")
PHYSICAL_CRAWLERS = ("cad_backhoe", "cad_backhoe20", "cad_dozer")
# Machines whose scene solves contacts with the elliptic friction cone of Genesis when the digging
# resistance is not "simple". With its default cone a sliding contact gets a larger normal force:
# tracks that slip under a push above their grip then throw the machine off the ground for some
# ticks. "simple" keeps the default cone: its force can stay above the grip of the dozer, which
# then does not get through its piles
ELLIPTIC_FRICTION = ("cad_dozer",)
GRAVITY = 9.81
# Bed hoist torque limit (N m, provisional, not a product value): 1.5 x the largest PD torque
# measured while tipping the conveyor load of the default scene (crushed_stone, 4.0 m3, 6.8 t)
# with an unlimited actuator, 1.74e5 N m (from 0.5 s after the tip starts; the break-away in the
# first 0.5 s reached 3.0e5 and is torque-limited here), rounded. The URDF
# effort of the CAD model (1000) is not used.
BED_TORQUE_LIMIT = 2.6e5
# Terrain reaction clamp as a multiple of the machine weight (genesis_wl: 250 kN on the 20.3 t
# loader, about 1.25 W)
REACTION_CLAMP_W = 1.25
# cad_backhoe20 work-joint torque limits (N m, provisional, not machine data),
# re-tuned after the upper-structure mass fix (scripts/fix_backhoe20_mass.py, 2026-12-16) on
# single runs of the physical scenes (default dig, grid cells 0.1 / 0.2 / 0.3, 60-grain
# pool, soil, coarse_rock). Arm 260 / bucket 130: about the largest holding torque (gravity +
# tool reaction feed-forward, at most 277 / 137 kN m in those scenes), so the arm and bucket
# are at the limit for 20-42 ticks of the default dig and the pool (the old 160 / 80: 196-289
# ticks). Higher arm / bucket limits trade that for a deeper third cut in coarse_rock, whose
# forward pitch grew with them (220 / 110: 0.05 deg, these: 0.53, 300 / 150: 4.6, 410 / 210:
# 9.7; the old 160 / 80: 7.9). Boom 320 (kept): above its holding torque (about 285 kN m);
# 280 let the boom sag under the heavy coarse_rock load and the machine rolled 10.7 deg.
# Swing 200: about 2.1 rad/s^2 on the ~0.94e5 kg m^2 swing inertia of the start pose (fixed
# mass), above the 1.0 rad/s^2 slew; at its limit about 180 ticks instead of ~1000 with 150.
# With unlimited actuators the fixed mass no longer tips over in the default dig (the
# export's front-heavy mass did); cad_backhoe's method (1.5 x those torques: 540 / 500 /
# 410 / 210 kN m) is the 9.7 deg coarse_rock case above. Before the mass fix: 150 / 320 /
# 160 / 80.
BH20_TORQUE = {"swing": 2.0e5, "boom": 3.2e5, "arm": 2.6e5, "bucket": 1.3e5}
# The same with a digging resistance other than "simple" (provisional, not machine data): arm and
# bucket 1.5 x. That resistance holds the bucket back while it digs. At the limits above the soil
# turned the bucket back against its command, and at times the force dropped out with it; a dig
# in coarse_rock asked for up to about 305 / 160 kN m. "simple" keeps the limits above
BH20_TORQUE_RESISTANCE = {**BH20_TORQUE, "arm": 3.9e5, "bucket": 1.95e5}
# Rate-command slew (rad/s^2, provisional, CrawlerParams.rate_accel). Without it the rate
# command steps at phase changes, the stiff PD (omega 20 rad/s) puts out the torque limit,
# and on the return swing (front sideways, boom lowering) the boom's +-320 kN m reaction
# lifted one track about 0.1 m (roll 4.6 deg, vertical acceleration 85 m/s^2 at landing).
# With these values: roll 0.05 deg, az 22 m/s^2 (the settle at t = 0) in the default dig.
# Re-checked with the fixed mass (2026-12-16): without them roll 1.5 deg, slide 0.43 m and the
# swing at its torque limit for 939 ticks; x2 slide 0.54 m (0.87 m on coarse_rock). Kept.
BH20_RATE_ACCEL = {"swing": 1.0, "boom": 1.0, "arm": 1.5, "bucket": 3.0}


@dataclass
class PhysicalTruckParams:
    """Provisional actuator values of the physical site truck (not machine data)."""
    bed_torque: float = BED_TORQUE_LIMIT  # N m, bed hoist torque limit (both directions)
    bed_kp: float = 2.0e7  # N m / rad
    bed_kv: float = 1.5e6  # N m s / rad
    bed_lead: float = 0.05  # rad: the PD target runs at most this far ahead of the bed angle
    friction: float = 1.0  # truck vs ground / support boxes (the fleet value)
    empty_mass: float = 9000.0  # kg (the fleet truck)
    reaction_clamp_w: float = REACTION_CLAMP_W


def truck_params(machine: str) -> PhysicalTruckParams:
    """PhysicalTruckParams of a site truck: the defaults (cad_truck), or a dump-truck machine
    package's [bed] empty_mass / bed_torque in place of them."""
    from coaria.machines.package import find_kind
    pkg = find_kind(machine, ("dump_truck",)) if machine != "cad_truck" else None
    kw = {} if pkg is None else {k: pkg.bed[k] for k in ("empty_mass", "bed_torque")
                                 if pkg.bed.get(k) is not None}
    return PhysicalTruckParams(**kw)


def truck_wheel_joints(machine: str) -> list[str]:
    """Wheel joints of a site truck's display URDF in the simulated truck's wheel order (axle by
    axle as `axles_x`, left then right): cad_truck's, or a package's [joints] wheels."""
    if machine == "cad_truck":
        return [f"{w}_joint" for w in CAD_TRUCK_WHEELS]
    from coaria.machines.package import find_kind
    pkg = find_kind(machine, ("dump_truck",))
    if pkg is None:
        raise ValueError(f"{machine!r} is not a dump truck")
    return list(pkg.wheels)


def dissipative_reaction(force: np.ndarray, velocity: np.ndarray, mass: float, dt: float,
                         clamp: float, keep_vertical: bool = True) -> np.ndarray:
    """Terrain reaction to apply to a machine (probe P6): the horizontal part only opposes
    the horizontal velocity of the point it acts on, and is at most what stops a body of `mass`
    within one step (`mass |v| / dt`), so a resisting force cannot push a machine that stands or
    reverse one that moves; a horizontal part along the motion is dropped. The vertical part
    (payload weight, lift) is kept. The whole is clamped to `clamp` N (scaled together).

    keep_vertical=False (a tool's cutting / passive part without the payload weight): the
    same rule in 3-D, only the component against the full velocity of the point is kept (at most
    `mass |v| / dt`); a standing tool gets no force at all."""
    f = np.asarray(force, float)
    v = np.asarray(velocity, float)
    if not keep_vertical:
        sp = float(np.linalg.norm(v))
        out = np.zeros(3)
        if sp > 1e-6:
            u = v / sp
            resist = -float(f @ u)
            if resist > 0:
                out = -min(resist, mass * sp / dt) * u
        n = float(np.linalg.norm(out))
        if n > clamp > 0:
            out *= clamp / n
        return out
    vh = np.array([v[0], v[1], 0.0])
    sp = float(np.linalg.norm(vh))
    out = np.array([0.0, 0.0, f[2]])
    if sp > 1e-6:
        u = vh / sp
        resist = -float(f[:2] @ u[:2])  # > 0: against the motion
        if resist > 0:
            out[:2] = -min(resist, mass * sp / dt) * u[:2]
    n = float(np.linalg.norm(out))
    if n > clamp > 0:
        out *= clamp / n
    return out


def _quat_wxyz_to_R(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class PhysicalSiteTruck:
    """The physical cad_truck of the site scene: a `parts.truck_body.DumpTruck` with the
    tipping bed. `sim` is the machine it belongs to: its
    `site_unit.TruckUnit`."""

    def __init__(self, sim, params: PhysicalTruckParams | None = None) -> None:
        from coaria.robots.dump_truck import tipping_bed, truck_spec
        self.sim = sim
        self.p = params or truck_params(sim.cfg.machine)
        self.bed = tipping_bed(sim.cfg.machine)
        self.truck = DumpTruck("site_truck", truck_spec(sim.cfg.machine), sim.cfg.start)
        self.q_target = 0.0
        self.tau_max = 0.0  # largest |bed control torque| seen (N m)
        self.tau_last = 0.0
        self.saturated_ticks = 0
        self.reaction_max = 0.0  # largest applied terrain reaction (N)
        self.support_active_ticks = 0

    # -- build
    def add_entities(self, scene, gs, out_dir, particles: bool = False) -> None:
        """particles: the truck and its support boxes do not couple with the MPM
        particles (`needs_coup=False`): the particles touch the bed / tailgate proxies driven from
        the simulated bed. The truck's own bed colliders are a floor plate and walls (hollow
        since 2026-12-16, `bed_collision_boxes`); the bed load is the VesselLoad heightfield,
        not a collider."""
        from coaria.robots.dump_truck import truck_urdf
        tr = self.truck
        path = out_dir / "urdf" / "site_truck_physical.urdf"
        path.parent.mkdir(parents=True, exist_ok=True)
        _write_atomic(path, truck_urdf(tr.spec, empty_mass=self.p.empty_mass,
                                       suspension=tr.suspension, tipping_bed=self.bed))
        nc = {"needs_coup": False} if particles else {}
        self.entity = scene.add_entity(gs.morphs.URDF(file=str(path), visualization=False,
                                                      links_to_keep=["payload"]),
                                       material=gs.materials.Rigid(friction=self.p.friction,
                                                                   **nc))
        # one support box per wheel (parked far away until the heightfield rises under it)
        self.supports = [scene.add_entity(gs.morphs.Box(pos=(-140.0 - 3 * k, 30.0, -2.0),
                                                        size=(2.0, 0.8, 1.0), fixed=True,
                                                        visualization=False),
                                          material=gs.materials.Rigid(friction=self.p.friction,
                                                                      **nc))
                         for k in range(2 * len(tr.spec.axles_x))]

    def post_build(self) -> None:
        tr, e = self.truck, self.entity
        tr.attach(e)  # wheel kv / torque range, suspension springs, payload link, start pose
        self.bed_dof = [e.get_joint("bed_tip").dofs_idx_local[0]]
        e.set_dofs_kp(np.array([self.p.bed_kp]), self.bed_dof)
        e.set_dofs_kv(np.array([self.p.bed_kv]), self.bed_dof)
        tau = self.p.bed_torque
        e.set_dofs_force_range(np.array([-tau]), np.array([tau]), self.bed_dof)
        self.wheel_links = [e.get_link(f"wheel_{k}_{s}").idx
                            for k in range(len(tr.spec.axles_x)) for s in ("left", "right")]
        self.support_links = [b.base_link.idx for b in self.supports]
        self._support_on, self._hold_at = False, SupportHold(0.3)
        self.mass = float(np.sum(_np(e.get_mass())))
        # wheel-support kernel (numba): compile / load now, not in the first tick
        warm_up_wheel_support(_np(self.sim.scene.sim.rigid_solver.get_links_quat(
            self.wheel_links)).dtype)
        # the (empty) bed load onto the payload link now, at build time: the first
        # set_links_mass / COM / inertia call loads and compiles their kernels (measured about
        # 0.65-0.77 s on the CPU in coaria:ros2-mio with a warm kernel cache), which otherwise
        # stalled the first tick after connect() (docs/ros2.md §16.7). Same values as the first
        # tick would set (the vessel is empty until the run loads it), so that tick skips it.
        if self.sim.vessel is not None:
            self.update_payload(self.sim.vessel, self.sim.material.density)
        self.reset()

    def reset(self) -> None:
        self.truck._place_at_start()
        self._hold_at.forget()
        self.entity.set_dofs_position(np.zeros(1), self.bed_dof)
        self.q_target = 0.0
        self.entity.control_dofs_position(np.zeros(1), self.bed_dof)
        self._sent = 0.0  # the bed target the simulation holds
        self.truck.drive(0.0, 0.0)

    # -- every tick
    def command(self, v: float, w: float, bed_rate: float, dt: float) -> None:
        """Wheel speeds for (v, w) and the bed PD target integrated from the rate command
        (within the joint limits and at most `bed_lead` ahead of the bed angle)."""
        self.truck.drive(v, w)
        self._bed_target(bed_rate, dt)

    def _bed_target(self, bed_rate: float, dt: float) -> None:
        q = self.bed_q()
        b = self.bed
        qt = self.q_target + bed_rate * dt
        qt = float(np.clip(qt, q - self.p.bed_lead, q + self.p.bed_lead))
        self.q_target = float(np.clip(qt, b.lower, b.upper))
        if self.q_target != self._sent:
            write_dofs(self.entity.control_dofs_position, self.bed_dof, np.array([self.q_target]))
            self._sent = self.q_target

    def command_wheels(self, omega: np.ndarray, bed_rate: float, dt: float) -> None:
        """Joint-level command: wheel spin velocity targets (rad/s, in the
        order of `truck.wheel_dofs`: axle 0 left, right, axle 1 ...) and the bed rate."""
        self.truck.spin(np.asarray(omega, float))
        self._bed_target(bed_rate, dt)

    def wheel_velocity(self) -> np.ndarray:
        return _np(self.truck.entity.get_dofs_velocity(self.truck.wheel_dofs))

    def bed_velocity(self) -> float:
        return float(_np(self.entity.get_dofs_velocity(self.bed_dof))[0])

    def update_payload(self, vessel, density: float, min_change: float = 50.0,
                       min_shift: float = 0.05) -> None:
        """Bed load onto the payload link (bed frame = vessel frame of the site; mass, centre of
        mass at the load centroid, box inertia of the bed footprint). Set again when the mass
        changed by `min_change` kg or the centroid of a load moved by `min_shift` m."""
        tr = self.truck
        m = max(1.0, vessel.volume * density)
        com = vessel.centroid()
        if tr._payload_mass is not None and abs(m - tr._payload_mass) < min_change and (
                m <= min_change or np.linalg.norm(com - self._payload_com) < min_shift):
            return
        (x0, x1), (y0, y1), _ = self.sim.spec.extra["vessel_box"]
        a, bb, c = x1 - x0, y1 - y0, 0.6
        inertia = np.diag([m * (bb * bb + c * c), m * (a * a + c * c), m * (a * a + bb * bb)]) / 12
        e = self.entity
        e.set_links_mass(np.array([m]), [tr._payload_link])
        e.set_links_COM(com[None], [tr._payload_link])
        e.set_links_inertia(inertia[None], [tr._payload_link])
        tr._payload_mass, self._payload_com = m, com

    def payload_changed(self) -> None:
        """Set the mass at the next `update_payload`, however small the change. Not when the bed
        was empty and stays so: the first call of the setter compiles kernels."""
        if self.truck._payload_mass != 1.0:
            self.truck._payload_mass = None

    def supports_parked(self) -> None:
        self._support_on = False
        self._hold_at.forget()

    def update_support(self, terrain) -> None:
        solver = self.sim.scene.sim.rigid_solver
        pos = _np(solver.get_links_pos(self.wheel_links))
        quat = _np(solver.get_links_quat(self.wheel_links))
        r = self.truck.spec.wheel_radius
        active, _, center, q = wheel_support_poses(
            terrain, pos, quat, s_=np.linspace(-r, r, 7), lat=(-0.2, 0.0, 0.2),
            park=lambda k: (-140.0 - 3 * k, 30.0, -2.0))
        if active.any():
            self.support_active_ticks += 1
        if not active.any() and not self._support_on:
            return
        self._support_on = bool(active.any())
        if getattr(terrain, "pit_box", None) is not None and not self._hold_at.moved(center, q):
            return
        solver.set_base_links_pos(center, self.support_links)
        solver.set_base_links_quat(q, self.support_links)

    def bed_q(self) -> float:
        return float(_np(self.entity.get_dofs_position(self.bed_dof))[0])

    def read(self) -> dict:
        """State after a step: chassis pose T, forward speed, yaw rate, bed angle, bed torque."""
        e = self.entity
        p = _np(e.get_pos())
        R = _quat_wxyz_to_R(_np(e.get_quat()))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, p
        vel = _np(e.get_vel())
        ang = _np(e.get_ang())
        tau = e.get_dofs_control_force(self.bed_dof)
        if tau is not None:
            self.tau_last = float(_np(tau)[0])
            self.tau_max = max(self.tau_max, abs(self.tau_last))
            if abs(self.tau_last) >= 0.999 * self.p.bed_torque:
                self.saturated_ticks += 1
        return {"T": T, "v": float(vel @ R[:, 0]), "w": float(ang[2]), "q_bed": self.bed_q(),
                "vel": vel}

    @staticmethod
    def euler(T: np.ndarray) -> tuple[float, float, float]:
        """(yaw, pitch, roll) with R = Rz(yaw) Ry(-pitch) Rx(roll) (SiteSimulator.base_T)."""
        R = T[:3, :3]
        yaw = math.atan2(R[1, 0], R[0, 0])
        pitch = math.asin(float(np.clip(R[2, 0], -1.0, 1.0)))
        roll = math.atan2(R[2, 1], R[2, 2])
        return yaw, pitch, roll

    def summary(self) -> dict:
        return {"model": "fleet DumpTruck + tipping bed (bed_tip)",
                "mass_kg": round(getattr(self, "mass", 0.0), 1),
                "bed_torque_limit_Nm": self.p.bed_torque, "bed_kp": self.p.bed_kp,
                "bed_kv": self.p.bed_kv, "bed_torque_max_Nm": round(self.tau_max, 1),
                "bed_torque_saturated_ticks": self.saturated_ticks,
                "wheel_torque_limit_Nm": 1.6e4, "friction": self.p.friction,
                "reaction_clamp_N": round(self.p.reaction_clamp_w * getattr(self, "mass", 0.0)
                                          * GRAVITY, 1),
                "reaction_max_N": self.reaction_max,
                "support_active_ticks": self.support_active_ticks}


# ============================================================================ crawlers
@dataclass
class CrawlerParams:
    """Provisional crawler / work-joint values (not machine data). Roller size, mass and track
    width are the probe values of `crawler_probe.py` P2 (track width from the CAD track meshes)."""
    roller_radius: float
    roller_mass: float  # kg per roller (taken from the chassis: the total mass is the CAD mass)
    track_width: float
    body: tuple[float, float, float]  # chassis collision box above the rollers (x, y, z)
    joint_torque: dict  # role -> torque limit (N m, both directions)
    tool_reaction_mass: float | None = None  # kg bound of `dissipative_reaction`; None: machine
    n_rollers: int = 5  # per side
    drawbar: float = 1.0  # total roller torque = drawbar * W * r (P2 / P6)
    slip_rad: float = 0.2  # roller kv = per-roller limit / slip_rad (rad/s)
    friction: float = 0.8  # rollers / plates vs ground (P1-P6)
    omega: float = 20.0  # rad/s: PD kp = M_ii omega^2, kv = 2 M_ii omega (P5)
    joint_lead: float = 0.1  # rad: the PD target runs at most this far ahead of the joint
    # role -> rad/s^2: the work-joint rate commands change at most this fast before they reach
    # the PD (empty: off, the rate steps at once). A step of the rate makes the PD put out its
    # torque limit, whose reaction can rock the machine (cad_backhoe20 with the export's
    # front-heavy mass)
    rate_accel: dict = field(default_factory=dict)
    # yaw-rate feedback on the track speed difference (skid steering turns 0.19-0.35 of the
    # command, P2): w_tracks = w_ref + kp e + ki int(e), |w_tracks| <= boost * max yaw rate
    yaw_kp: float = 3.0
    yaw_ki: float = 6.0
    yaw_i_max: float = 0.5  # rad/s, integral clamp
    yaw_boost: float = 4.0
    # "cylinder": one cylinder of the track width. "sphere_pair": two spheres of the roller
    # radius at +-width/4 across the track. A convex cylinder against a collision heightfield
    # (`gs.morphs.Terrain`, the fleet's quarry) gets flickering contacts and shakes the machine
    # even at rest; the pair behaves as the cylinder on the plane (P7)
    roller_shape: str = "cylinder"
    plates: bool = True  # one support plate per track (False: the rollers stand on the plane)
    plate_thick: float = 0.5
    # m above the terrain base: plate out (probe P3 used 0.03; 0.15 here: small spill under the
    # tracks is ridden through instead of kicking the machine)
    plate_threshold: float = 0.15
    plate_rise: float = 0.005  # m per tick: the plate top rises at most this fast (P3 jolt)
    reaction_clamp_w: float = REACTION_CLAMP_W
    # s: low-pass of the edge velocity whose direction the tool reaction opposes (0: raw)
    reaction_tau: float = 0.1
    # x W per tick: the applied reaction grows at most this fast (0: off); it drops at once
    reaction_rise_w: float = 0.0


def built_for_resistance(machine: str) -> bool:
    """Whether the scene of the dynamic `machine` differs between the "simple" digging resistance
    and the others (contacts or torque limits), so that a built one cannot change over."""
    return machine in ELLIPTIC_FRICTION or machine == "cad_backhoe20"


def crawler_params(machine: str, resistance: str = "simple") -> CrawlerParams:
    """Default parameters of the physical crawlers. `resistance`: the digging resistance model of
    the scene (cad_backhoe20 has other torque limits when it is not "simple")."""
    if machine == "cad_backhoe":
        # swing: P5 (42 kN m, fixed base). boom / arm / bucket: 1.5 x the largest torque of the
        # site dig with unlimited actuators (20 Hz samples, from 0.5 s after each phase change;
        # 13.5 / 21.9 / 8.3 kN m), rounded. The arm and the bucket carry the T0 cutting
        # reaction, which P5 (holding and swinging, no digging) did not have (3.5 / 0.5 kN m).
        return CrawlerParams(0.15, 30.0, 0.30, (2.2, 1.5, 0.45),
                             {"swing": 42e3, "boom": 20e3, "arm": 33e3, "bucket": 12.5e3})
    if machine == "cad_backhoe20":
        # 20 t class: track width 0.6 m and the chassis box
        # (2.6 x 1.6 x 0.5 m, top 1.0 m) from the export's collision boxes. 7 rollers of radius
        # 0.2 m per side, so that the end rollers stand under the ends of the ground contact
        # (x +-1.75 of +-1.93; with 5 rollers of 0.3 m: +-1.6, the machine, front-heavy with
        # the export's mass, lifted its rear). drawbar 2.5: with 1.0 the rigid chassis rested on a few rollers at a time, their
        # torque limits gave way and the dig dragged the machine 0.9 m toward the pile (the T0
        # reaction was 50-70 kN, 0.25-0.35 W); with 2.5 it moved at most 0.26 m. Roller mass
        # 100 kg (1.4 t of the 7 t base). Joint torque limits: BH20_TORQUE,
        # BH20_TORQUE_RESISTANCE (see there).
        # Re-checked with the fixed mass (2026-12-16, coarse_rock dig): 5 x 0.3 m pitched
        # 8-17 deg; drawbar 1.0 pitch 13.7 deg / slide 2.6 m, 1.5 roll 6.2 deg / 1.6 m, 2.0
        # stable but 0.7-0.8 m, 2.5 pitch 0.5 deg / 0.43 m. Kept.
        torque = BH20_TORQUE if resistance == "simple" else BH20_TORQUE_RESISTANCE
        return CrawlerParams(0.20, 100.0, 0.60, (2.6, 1.6, 0.5), dict(torque), n_rollers=7,
                             drawbar=2.5, rate_accel=dict(BH20_RATE_ACCEL))
    if machine == "cad_dozer":
        # 1.5 x the push with unlimited actuators (lift 176 kN m, tilt 13.5 kN m), rounded.
        # No plates: the berm that T0 relaxes back under the slowly pushing blade lifted the
        # dozer onto its own berm (z 0.7 m, roll 21 deg).
        return CrawlerParams(0.20, 80.0, 0.56, (3.6, 2.5, 0.8),
                             {"lift": 2.6e5, "tilt": 2.0e4}, plates=False)
    from coaria.robots.packaged import package_crawler_params
    p = package_crawler_params(machine)  # a machine package's [dynamic]
    if p is not None:
        return p
    raise ValueError(f"no physical crawler parameters for {machine!r}")


def is_physical_crawler(machine: str) -> bool:
    """A built-in crawler with a dynamic variant (`PHYSICAL_CRAWLERS`) or a machine package
    (excavator / dozer; its [dynamic] section is checked when the machine is built)."""
    if machine in PHYSICAL_CRAWLERS:
        return True
    from coaria.machines.package import CRAWLER_KINDS, find_kind
    return find_kind(machine, CRAWLER_KINDS) is not None


def is_physical_site_machine(machine: str) -> bool:
    """`PHYSICAL_SITE_MACHINES`, a crawler package or a dump-truck package."""
    if machine in PHYSICAL_SITE_MACHINES or is_physical_crawler(machine):
        return True
    from coaria.machines.package import find_kind
    return find_kind(machine, ("dump_truck",)) is not None


def parse_inertials(urdf: str) -> dict:
    """link -> (mass, centre of mass (3,), inertia about it (3, 3)) in the link frame."""
    import xml.etree.ElementTree as ET

    from coaria.robots.kinematics import rpy_matrix
    out = {}
    for lk in ET.fromstring(urdf).findall("link"):
        e = lk.find("inertial")
        if e is None:
            continue
        m = float(e.find("mass").get("value"))
        o = e.find("origin")
        xyz = np.array([float(v) for v in (o.get("xyz", "0 0 0") if o is not None
                                           else "0 0 0").split()])
        rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
        ii = e.find("inertia")
        g = {k: float(ii.get(k, 0.0)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        Ic = np.array([[g["ixx"], g["ixy"], g["ixz"]], [g["ixy"], g["iyy"], g["iyz"]],
                       [g["ixz"], g["iyz"], g["izz"]]])
        R = rpy_matrix(*rpy)
        out[lk.get("name")] = (m, xyz, R @ Ic @ R.T)
    return out


def _all_links(kin) -> list[str]:
    links = []
    for j in kin.joints.values():
        for n in (j.parent, j.child):
            if n not in links:
                links.append(n)
    return links


def lump_groups(kin, inertials: dict, driven: list[str]) -> tuple[dict, dict]:
    """Rigid groups of a URDF with only the `driven` joints moving: every other joint (fixed or
    a display joint) is frozen at its zero pose. Returns (group_of: link -> group link, props:
    group link -> (mass, com, inertia about the com) in the group link frame). The group of a
    link is the child link of the nearest driven joint above it, or the root."""
    links = _all_links(kin)
    roots = [n for n in links if n not in kin.parent_joint]
    if len(roots) != 1:
        raise ValueError(f"expected one root link, got {roots}")
    child_of = {kin.joints[j].child for j in driven}
    group_of = {}
    for n in links:
        cur = n
        while cur not in child_of and cur in kin.parent_joint:
            cur = kin.joints[kin.parent_joint[cur]].parent
        group_of[n] = cur
    T0 = {n: kin.link_transform(n, {}) for n in links}
    acc: dict = {}
    for n, (m, c, Ic) in inertials.items():
        if n not in group_of or m <= 0:
            continue
        T = T0[n]
        acc.setdefault(group_of[n], []).append((m, T[:3, :3] @ c + T[:3, 3],
                                                T[:3, :3] @ Ic @ T[:3, :3].T))
    props = {}
    for g in dict.fromkeys(group_of.values()):
        items = acc.get(g, [])
        G = T0[g]
        if not items:
            props[g] = (0.0, np.zeros(3), np.zeros((3, 3)))
            continue
        M = sum(m for m, _, _ in items)
        cw = sum(m * p for m, p, _ in items) / M
        Iw = sum(Ii + m * ((p - cw) @ (p - cw) * np.eye(3) - np.outer(p - cw, p - cw))
                 for m, p, Ii in items)
        R = G[:3, :3]
        props[g] = (float(M), R.T @ (cw - G[:3, 3]), R.T @ Iw @ R)
    return group_of, props


def _inertial_xml(m: float, com, I) -> str:
    return (f'<inertial><origin xyz="{com[0]:.6g} {com[1]:.6g} {com[2]:.6g}" rpy="0 0 0"/>'
            f'<mass value="{m:.6g}"/><inertia ixx="{I[0, 0]:.6g}" ixy="{I[0, 1]:.6g}" '
            f'ixz="{I[0, 2]:.6g}" iyy="{I[1, 1]:.6g}" iyz="{I[1, 2]:.6g}" izz="{I[2, 2]:.6g}"/>'
            '</inertial>')


def roller_positions(track_length: float, gauge: float, r: float, n: int) -> list:
    """(name, side, x, y) of the rollers: n per side, spread over the contact length."""
    xs = np.linspace(-track_length / 2 + r, track_length / 2 - r, n) if n > 1 else np.zeros(1)
    return [(f"roller_{side}_{k}", side, float(x), y) for side, y in (("left", gauge / 2),
                                                                     ("right", -gauge / 2))
            for k, x in enumerate(xs)]


def work_link_collisions(kin, group_of: dict, cad_urdf: str, links) -> dict:
    """group link -> `<collision>` XML for the work `links`: the
    collision geometry of the CAD URDF (`clearance.link_geometry`: its decimated collision
    meshes, or the visual mesh where the collision mesh lost most of the link, e.g. the
    cad_backhoe boom; Genesis convexifies each mesh of an articulated URDF into one convex hull,
    `decompose_robot_error_threshold` inf by default) re-expressed in the frame of the lumped
    group link that carries them. Links outside `group_of` are left out."""
    import xml.etree.ElementTree as ET

    from coaria.robots.cad_models import matrix_rpy
    from coaria.robots.clearance import link_geometry
    out: dict = {}
    want = [lk for lk in links if lk in group_of]
    if not want:
        return out
    T0 = {n: kin.link_transform(n, {}) for n in group_of}
    for lk in want:
        g = group_of[lk]
        for Tc, geo in link_geometry(cad_urdf, lk)[1]:
            T = np.linalg.solve(T0[g], T0[lk] @ Tc)
            rpy = matrix_rpy(T[:3, :3])
            out[g] = out.get(g, "") + (
                f'<collision><origin xyz="{T[0, 3]:.6f} {T[1, 3]:.6f} {T[2, 3]:.6f}" '
                f'rpy="{rpy[0]:.7f} {rpy[1]:.7f} {rpy[2]:.7f}"/>'
                f'<geometry>{ET.tostring(geo, encoding="unicode").strip()}</geometry>'
                '</collision>')
    return out


def crawler_urdf(name: str, kin, driven: list[str], group_of: dict, props: dict,
                 p: CrawlerParams, track_length: float, gauge: float,
                 limits: dict | None = None, work_collisions: dict | None = None) -> str:
    """Physical crawler URDF: the root group (chassis, its mass less the rollers) with a chassis
    collision box, the driven joints (origins, axes and limits from the CAD URDF, re-expressed in
    the group frames) and their lumped links, and the rollers (continuous joints, axis along +y
    so that positive turns roll forward, as `crawler_probe.crawler_urdf`).
    Link names: the root and the child links of the driven joints keep their CAD names, so the
    NumPy kinematics of the CAD URDF gives their poses. `limits`: joint -> effort (N m).
    `work_collisions` (group link -> `<collision>` XML, `work_link_collisions`: the CAD collision
    meshes of the work links, e.g. bucket / arm / boom or the dozer blade): added to the driven
    links that carry them (the contact mask that keeps them off the ground is set on the entity,
    `set_tool_masks`); None: the driven links have no collision (the earlier URDF)."""
    from coaria.robots.cad_models import matrix_rpy
    root = next(g for g in props if g not in {kin.joints[j].child for j in driven})
    T0 = {n: kin.link_transform(n, {}) for n in group_of}
    r, n, rm = p.roller_radius, p.n_rollers, p.roller_mass
    m_root, c_root, I_root = props[root]
    m_ch = m_root - 2 * n * rm
    if m_ch <= 0:
        raise ValueError("rollers heavier than the chassis")
    bx, by, bz = p.body
    z0 = 2 * r + 0.10
    links = [(f'<link name="{root}"><collision><origin xyz="0 0 {z0 + bz / 2:.4f}" rpy="0 0 0"/>'
             f'<geometry><box size="{bx:.4f} {by:.4f} {bz:.4f}"/></geometry></collision>'
             f'{_inertial_xml(m_ch, c_root, I_root * (m_ch / m_root))}</link>')]
    joints = []
    cols = work_collisions or {}
    for jn in driven:
        j = kin.joints[jn]
        pg = group_of[j.parent]
        O = np.linalg.solve(T0[pg], T0[j.parent] @ j.origin)
        rpy = matrix_rpy(O[:3, :3])
        m, c, I = props[j.child]
        links.append(f'<link name="{j.child}">{cols.get(j.child, "")}'
                     f'{_inertial_xml(max(m, 1e-3), c, I)}</link>')
        lo, hi = j.lower, j.upper
        eff = (limits or {}).get(jn, 1.0)
        kind = "continuous" if not (np.isfinite(lo) and np.isfinite(hi)) else "revolute"
        lim = (f'<limit effort="{eff:.6g}" velocity="10"/>' if kind == "continuous" else
               f'<limit lower="{lo:.9g}" upper="{hi:.9g}" effort="{eff:.6g}" velocity="10"/>')
        ax = j.axis / np.linalg.norm(j.axis)
        joints.append(f'<joint name="{jn}" type="{kind}"><origin xyz="{O[0, 3]:.9g} '
                      f'{O[1, 3]:.9g} {O[2, 3]:.9g}" rpy="{rpy[0]:.9g} {rpy[1]:.9g} '
                      f'{rpy[2]:.9g}"/><parent link="{pg}"/><child link="{j.child}"/>'
                      f'<axis xyz="{ax[0]:.9g} {ax[1]:.9g} {ax[2]:.9g}"/>{lim}</joint>')
    tw = p.track_width
    ia, iw = rm * (3 * r * r + tw * tw) / 12, rm * r * r / 2
    for nm, _, x, y in roller_positions(track_length, gauge, r, n):
        if p.roller_shape == "sphere_pair":  # the joint axis is the link z (rpy below)
            cols = "".join(f'<collision><origin xyz="0 0 {z:.4f}" rpy="0 0 0"/><geometry>'
                           f'<sphere radius="{r:.4f}"/></geometry></collision>'
                           for z in (-tw / 4, tw / 4))
        elif p.roller_shape == "cylinder":
            cols = (f'<collision><origin xyz="0 0 0" rpy="0 0 0"/><geometry>'
                    f'<cylinder radius="{r:.4f}" length="{tw:.4f}"/></geometry></collision>')
        else:
            raise ValueError(f"unknown roller_shape {p.roller_shape!r}")
        links.append(f'<link name="{nm}">{cols}'
                     f'{_inertial_xml(rm, np.zeros(3), np.diag([ia, ia, iw]))}</link>')
        joints.append(f'<joint name="{nm}" type="continuous"><origin xyz="{x:.4f} {y:.4f} '
                      f'{r:.4f}" rpy="-1.5707963267949 0 0"/><parent link="{root}"/>'
                      f'<child link="{nm}"/><axis xyz="0 0 1"/>'
                      f'<limit effort="1" velocity="100"/></joint>')
    return (f'<?xml version="1.0"?>\n<robot name="{name}_physical">' + "".join(links)
            + "".join(joints) + "</robot>\n")


def set_tool_masks(entity, work_links) -> int:
    """Contact masks of a physical machine entity, before `scene.build()`
    (docs/contacts.md §5): the geoms of `work_links` get contype = conaffinity = TOOL_CONTACT_BIT (they
    meet only geoms whose masks carry that bit: the trucks and the other machines, not the
    ground plane, the quarry heightfield, the support plates / boxes or the grains), every other
    geom of the entity adds the bit to its conaffinity (other machines' tools meet it). Genesis
    1.5.0 gives every URDF collision geom contype = conaffinity = 1 and has no per-link mask
    option on `gs.morphs.URDF`, so the masks are written into the geom descriptions, which the
    collider reads at build (genesis/engine/solvers/rigid/collider/collider.py, pair filter
    `(contype_a & conaffinity_b) | (contype_b & conaffinity_a)`; verified with a CPU probe:
    a masked URDF box falls through a Plane, a Terrain and a fixed Box and rests on a URDF box
    with the bit in its conaffinity). Returns the number of work-link geoms."""
    from coaria.robots.clearance import TOOL_CONTACT_BIT as B
    work = set(work_links)
    n = 0
    for g in entity.geoms:
        if g.link.name in work:
            g.desc.contype = B
            g.desc.conaffinity = B
            n += 1
        else:
            g.desc.conaffinity = int(g.desc.conaffinity) | B
    return n


def add_tool_affinity(entity) -> None:
    """Add TOOL_CONTACT_BIT to the conaffinity of every geom of `entity` (a truck, a wheel
    loader), before `scene.build()`, so the work-link colliders of a physical crawler meet it
    (`set_tool_masks`)."""
    from coaria.robots.clearance import TOOL_CONTACT_BIT as B
    for g in entity.geoms:
        g.desc.conaffinity = int(g.desc.conaffinity) | B


def joint_ancestors(kin, link: str, driven: list[str]) -> list[str]:
    """Driven joints between `link` and the root."""
    out, cur = [], link
    while cur in kin.parent_joint:
        jn = kin.parent_joint[cur]
        if jn in driven:
            out.append(jn)
        cur = kin.joints[jn].parent
    return out


def holding_torques(kin, driven: list[str], q: dict, base_T: np.ndarray, props: dict,
                    loads=(), gravity: float = GRAVITY) -> np.ndarray:
    """Static torques the driven joints must give to hold the lumped links against gravity and
    the external `loads` [(link, point (world), force (world))] at joint values q and base pose
    base_T: tau_j = -a_j . sum (x - p_j) x F over the masses and loads below joint j.

    With the numba kinematics kernel (`coaria.robots.kinematics.kernel_name()`) and a kin that
    has `link_transforms`: all frames in one FK kernel call and the sum in one torque kernel call
    (agrees with the NumPy path to about 1e-12 relative; COARIA_KINEMATICS_KERNEL=numpy forces
    the NumPy path)."""
    nb = _hold_kernel() if hasattr(kin, "link_transforms") else None
    if nb is not None:
        return _holding_torques_nb(nb, kin, driven, q, base_T, props, loads, gravity)
    g = np.array([0.0, 0.0, -gravity])
    frames = {}
    for jn in driven:
        j = kin.joints[jn]
        F = kin.link_transform(j.parent, q, base_T) @ j.origin
        frames[jn] = (F[:3, 3], F[:3, :3] @ (j.axis / np.linalg.norm(j.axis)))
    tau = np.zeros(len(driven))
    idx = {jn: k for k, jn in enumerate(driven)}
    items = []
    for link, (m, c, _) in props.items():
        if m > 0:
            T = kin.link_transform(link, q, base_T)
            items.append((link, T[:3, :3] @ c + T[:3, 3], m * g))
    items += [(link, np.asarray(x, float), np.asarray(f, float)) for link, x, f in loads]
    for link, x, f in items:
        for jn in joint_ancestors(kin, link, driven):
            p, a = frames[jn]
            tau[idx[jn]] -= float(a @ np.cross(x - p, f))
    return tau


_HOLD_NB: dict = {}


def _hold_kernel():
    """The numba torque kernel, or None (NumPy path: forced, or numba not importable)."""
    from coaria.robots import kinematics
    if kinematics.kernel_name() != "numba":
        return None
    if "k" in _HOLD_NB:
        return _HOLD_NB["k"]
    from numba import njit

    from coaria.numba_cache import cache_ok
    cache = cache_ok(holding_torques, __name__)  # False: no writable cache dir

    @njit(cache=cache, nogil=True)
    def torques(Tp, origin, unit, Tm, com, mg, xl, fl, mask, tau):
        # pragma: no cover - compiled
        """tau[j] -= a_j . (x - p_j) x f for the items (masses, then loads) below joint j."""
        nd = Tp.shape[0]
        P = np.empty((nd, 3))
        A = np.empty((nd, 3))
        for j in range(nd):
            for r in range(3):
                P[j, r] = Tp[j, r, 0] * origin[j, 0, 3] + Tp[j, r, 1] * origin[j, 1, 3] \
                    + Tp[j, r, 2] * origin[j, 2, 3] + Tp[j, r, 3] * origin[j, 3, 3]
                s = 0.0
                for c in range(3):
                    R = Tp[j, r, 0] * origin[j, 0, c] + Tp[j, r, 1] * origin[j, 1, c] \
                        + Tp[j, r, 2] * origin[j, 2, c] + Tp[j, r, 3] * origin[j, 3, c]
                    s += R * unit[j, c]
                A[j, r] = s
        nm = Tm.shape[0]
        x = np.empty(3)
        f = np.empty(3)
        for i in range(nm + xl.shape[0]):
            if i < nm:
                for r in range(3):
                    x[r] = Tm[i, r, 0] * com[i, 0] + Tm[i, r, 1] * com[i, 1] \
                        + Tm[i, r, 2] * com[i, 2] + Tm[i, r, 3]
                    f[r] = mg[i, r]
            else:
                x[:] = xl[i - nm]
                f[:] = fl[i - nm]
            for j in range(nd):
                if mask[i, j]:
                    d0 = x[0] - P[j, 0]
                    d1 = x[1] - P[j, 1]
                    d2 = x[2] - P[j, 2]
                    tau[j] -= A[j, 0] * (d1 * f[2] - d2 * f[1]) \
                        + A[j, 1] * (d2 * f[0] - d0 * f[2]) + A[j, 2] * (d0 * f[1] - d1 * f[0])

    _HOLD_NB["k"] = torques
    return torques


def _holding_torques_nb(nb, kin, driven, q, base_T, props, loads, gravity) -> np.ndarray:
    gz = -gravity
    loads = loads if isinstance(loads, (list, tuple)) else list(loads)  # read three times
    js = [kin.joints[jn] for jn in driven]
    mass = [(link, m, c) for link, (m, c, _) in props.items() if m > 0]
    links = [j.parent for j in js] + [lk for lk, _, _ in mass]
    Ts = kin.link_transforms(links, q, base_T)
    nd = len(js)
    key = (tuple(driven), tuple(lk for lk, _, _ in mass), tuple(lk for lk, _, _ in loads))
    cache = kin.__dict__.setdefault("_hold_nb", {})
    st = cache.get(key)
    if st is None:
        idx = {jn: k for k, jn in enumerate(driven)}
        mask = np.zeros((len(mass) + len(loads), nd), dtype=np.bool_)
        for i, lk in enumerate(key[1] + key[2]):
            for jn in joint_ancestors(kin, lk, driven):
                mask[i, idx[jn]] = True
        with np.errstate(invalid="ignore", divide="ignore"):
            unit = np.array([j.axis / np.linalg.norm(j.axis) for j in js], float).reshape(nd, 3)
        origin = np.array([j.origin for j in js], float).reshape(nd, 4, 4)
        st = cache[key] = (mask, unit, origin)
    mask, unit, origin = st
    nm = len(mass)
    com = np.array([c for _, _, c in mass], float).reshape(nm, 3)
    mg = np.zeros((nm, 3))
    mg[:, 2] = [m * gz for _, m, _ in mass]
    nl = len(loads)
    xl = np.array([x for _, x, _ in loads], float).reshape(nl, 3)
    fl = np.array([f for _, _, f in loads], float).reshape(nl, 3)
    tau = np.zeros(nd)
    nb(Ts[:nd], origin, unit, Ts[nd:], com, mg, xl, fl, mask, tau)
    return tau


def joint_mass_matrix(kin, driven: list[str], q: dict, props: dict,
                      armature: np.ndarray) -> np.ndarray:
    """Mass matrix (kg m^2) of the driven revolute joints at joint values q: the lumped links
    `props` (`lump_groups`) that they carry, on a base that stands still, and the `armature` of
    the joints on the diagonal. The block of these joints in the matrix of Genesis
    (`get_mass_mat`, which computes it for all bodies of the scene)."""
    base = np.eye(4)
    frames = [kin.link_transform(kin.joints[jn].parent, q, base) @ kin.joints[jn].origin
              for jn in driven]
    axes = [F[:3, :3] @ (kin.joints[jn].axis / np.linalg.norm(kin.joints[jn].axis))
            for F, jn in zip(frames, driven, strict=True)]
    M = np.diag(np.asarray(armature, float))
    for link, (m, c, inertia) in props.items():
        above = [driven.index(jn) for jn in joint_ancestors(kin, link, driven)] if m > 0 else []
        if not above:
            continue
        T = kin.link_transform(link, q, base)
        x = T[:3, :3] @ c + T[:3, 3]
        turn = np.array([axes[k] for k in above])
        move = np.array([np.cross(axes[k], x - frames[k][:3, 3]) for k in above])
        spin = turn @ T[:3, :3]
        M[np.ix_(above, above)] += m * move @ move.T + spin @ inertia @ spin.T
    return M


OPEN_MARGIN = 0.3  # m around ground without a floor (`floor_open`) in which the plates are out
PIT_RISE = 0.01  # m per call: a plate follows a slope of 24 deg at up to 2 m/s


def track_plate_poses(t, T_base: np.ndarray, gauge: float, width: float,
                      plate_length: float, thick: float, threshold: float,
                      prev_top: np.ndarray, rise: float, park,
                      sample_length: float | None = None, tracks: bool = True):
    """One support plate per track (probe P3, as genesis_wl._update_support with the track
    instead of a wheel): the least-squares line of the heightfield under the track (13 points
    along `sample_length` (default `plate_length`; the crawler uses the roller span, so heaps just
    beyond the track ends do not lift it), 3 across `width`), raised to its highest column,
    sloped along the heading only. A plate is out while its highest sample is `threshold` above the ground;
    its top then rises at most `rise` per call from the previous top (the ground when it was in),
    so a plate coming out does not kick the machine (P3: 61-70 m/s^2 in one tick); it drops at
    once. Where machines go down into pits (`HeightfieldTerrain.enter_pits`) the plates are always out,
    also below the ground, and rise up to `PIT_RISE` per call. Returns (active (2,), top (2,), centre (2, 3), quaternion wxyz (2, 4), target top
    before the rise limit (2,)); left first."""
    yaw = math.atan2(T_base[1, 0], T_base[0, 0])
    fwd = np.array([math.cos(yaw), math.sin(yaw)])
    lat = np.array([-fwd[1], fwd[0]])
    ls = plate_length if sample_length is None else sample_length
    s_ = np.linspace(-ls / 2, ls / 2, 13)
    l_ = np.array([-width / 2, 0.0, width / 2])
    base = float(t.ground_level)
    active = np.zeros(2, bool)
    top = np.full(2, base)
    centre = np.zeros((2, 3))
    quat = np.zeros((2, 4))
    target = np.full(2, base)
    sm = s_ - s_.mean()
    lines = None
    if getattr(t, "pit_box", None) is not None:
        c = T_base[:2, 3] + np.array([[0.5], [-0.5]]) * gauge * lat
        lines = support_lines(t, c[:, 0], c[:, 1], np.full(2, fwd[0]), np.full(2, fwd[1]), s_, l_,
                              tracks=tracks, one_slope=tracks and getattr(t, "tracks_press", False))
        near = floor_open(t, c[:, 0], c[:, 1], OPEN_MARGIN + math.hypot(ls, width) / 2)
    for k, side in enumerate((1.0, -1.0)):
        c = T_base[:2, 3] + side * gauge / 2 * lat
        if lines is None:
            X = c[0] + s_[:, None] * fwd[0] + l_[None] * lat[0]
            Y = c[1] + s_[:, None] * fwd[1] + l_[None] * lat[1]
            hs = t.support_heights_at(X, Y).max(axis=1)
            slope = float((hs - hs.mean()) @ sm / (sm @ sm))
            a, high, pit = float(hs.mean() + np.max(hs - (hs.mean() + slope * sm))), hs.max(), False
        else:
            (slope, a, high), pit = (float(v[k]) for v in lines), bool(near[k])
        if not pit and high <= base + threshold:
            centre[k] = park(k)
            quat[k] = (1.0, 0.0, 0.0, 0.0)
            continue
        active[k] = True
        target[k] = a
        a = min(a, float(prev_top[k]) + max(rise, PIT_RISE) if pit
                else max(float(prev_top[k]), base) + rise)
        top[k] = a
        th = math.atan(float(np.clip(slope, -0.9, 0.9)))
        ez = np.array([-math.cos(yaw) * math.sin(th), -math.sin(yaw) * math.sin(th),
                       math.cos(th)])
        centre[k] = np.array([c[0], c[1], a]) - 0.5 * thick * ez
        hy, ht = yaw / 2, -th / 2
        quat[k] = (math.cos(hy) * math.cos(ht), -math.sin(hy) * math.sin(ht),
                   math.cos(hy) * math.sin(ht), math.sin(hy) * math.cos(ht))
    return active, top, centre, quat, target


class YawRateFeedback:
    """PI on the yaw-rate error added to the yaw-rate reference of the track speeds (skid
    steering turns only 0.19-0.35 of a feed-forward command, probe P2). The roller torque
    limit is unchanged: the feedback asks for a larger speed difference, not more torque."""

    def __init__(self, kp: float, ki: float, i_max: float, out_max: float) -> None:
        self.kp, self.ki, self.i_max, self.out_max = kp, ki, i_max, out_max
        self.i = 0.0

    def reset(self) -> None:
        self.i = 0.0

    def __call__(self, w_ref: float, w_meas: float, dt: float) -> float:
        e = w_ref - w_meas
        self.i = float(np.clip(self.i + e * dt, -self.i_max, self.i_max))
        return float(np.clip(w_ref + self.kp * e + self.ki * self.i, -self.out_max,
                             self.out_max))


def tool_reaction(rep, edge: np.ndarray, centroid: np.ndarray, origin: np.ndarray,
                  velocity: np.ndarray, mass: float, dt: float, clamp: float,
                  v_dir: np.ndarray | None = None):
    """Tool reaction for a physical machine: the cutting / passive part (`rep.force` less the
    payload weight) as a 3-D resisting force at the cutting edge (`dissipative_reaction`,
    keep_vertical=False), the payload weight at the profile centroid (as genesis_wl), both scaled
    by one factor to at most `clamp` N. Returns (force, torque about `origin`, [(point, force)]).

    v_dir: velocity whose direction the resisting force opposes (e.g. low-passed: the edge
    velocity of a rigid body jitters from tick to tick, and a resistance that turns with that
    jitter feeds it). The force is still only applied while the edge moves along that direction
    (`velocity` . u > 0) and is at most `mass (velocity . u) / dt`, so it never pushes back."""
    w = np.asarray(rep.force_weight, float)
    v = np.asarray(velocity, float)
    if v_dir is None:
        fc = dissipative_reaction(np.asarray(rep.force, float) - w, v, mass, dt, 0.0,
                                  keep_vertical=False)
    else:
        fc = np.zeros(3)
        vd = np.asarray(v_dir, float)
        sp = float(np.linalg.norm(vd))
        if sp > 1e-6:
            u = vd / sp
            along = float(v @ u)  # current speed along that direction
            resist = -float((np.asarray(rep.force, float) - w) @ u)
            if along > 0 and resist > 0:
                fc = -min(resist, mass * along / dt) * u
    n = float(np.linalg.norm(fc + w))
    if n > clamp > 0:
        fc, w = fc * (clamp / n), w * (clamp / n)
    torque = np.cross(edge - origin, fc) + np.cross(centroid - origin, w)
    return fc + w, torque, [(edge, fc), (centroid, w)]


class PhysicalSiteCrawler:
    """The simulated body of a dynamic excavator, dozer or custom machine. `sim` is the machine
    it belongs to: its `site_unit.CrawlerUnit`. The command limits are the unit's;
    the terrain, the grain pool and the display are the scene host's."""

    def __init__(self, sim, params: CrawlerParams | None = None) -> None:
        self.sim = sim
        spec = sim.spec
        self.p = params or crawler_params(spec.name, sim.cfg.resistance)
        if sim.cfg.pit_entry and not self.p.plates:  # nothing else carries it in a pit
            self.p = replace(self.p, plates=True, plate_threshold=math.inf)  # and only there
        self.roles = list(spec.joints)
        self.driven = [spec.joints[r] for r in self.roles]
        self.group_of, self.props = lump_groups(sim.kin, parse_inertials(spec.urdf_text()),
                                                self.driven)
        self.tool_link = spec.tool.link
        if self.group_of.get(self.tool_link) != self.tool_link:
            raise ValueError(f"tool link {self.tool_link!r} is not a driven link")
        self.tau_lim = np.array([float(self.p.joint_torque[r]) for r in self.roles])
        # drive mode per role ("velocity" for every built-in machine): how a
        # joint-level command is read (`command_joints`)
        drive = spec.extra.get("drive", {}) if spec.kind == "custom" else {}
        self.modes = [drive.get(r, {}).get("mode", "velocity") for r in self.roles]
        if spec.kind == "custom":
            kin = sim.kin
            prism = [j for j in self.driven if kin.joints[j].type == "prismatic"]
            if prism:
                raise ValueError(f"{spec.name}: prismatic driven joints {prism} are not in the "
                                 "dynamic model yet (--motion kinematic takes them)")
        L, r = spec.track_length, self.p.roller_radius
        self.plate_length = L + 2 * r + 0.4  # P3
        self.yaw_fb = YawRateFeedback(self.p.yaw_kp, self.p.yaw_ki, self.p.yaw_i_max,
                                      self.p.yaw_boost * spec.max_yaw_rate)
        self._reset_stats()

    def _reset_stats(self) -> None:
        n = len(self.roles)
        self.rate_last = np.zeros(n)  # rate commands after the rate_accel limit
        self.tau_last = np.zeros(n)
        self.tau_max = np.zeros(n)
        self.sat_ticks = np.zeros(n, int)
        self.ff_max = np.zeros(n)
        self.ticks = 0
        self.roller_sat_ticks = 0  # ticks with any roller at its torque limit
        self.reaction_max = 0.0
        self.reaction_last = 0.0
        # of `parts.tool_wrench`
        self.resist_last, self.resist_clamped = 0.0, False
        self.v_edge_last = None  # edge velocity of the tick before, same use
        self.plate_ticks = 0
        self.plate_rise_ticks = 0  # ticks a plate top was rate-limited
        self.az_max = 0.0
        self.az_max_at = (0.0, 0.0, 0.0)  # (t, x, y)
        self.az_sq = 0.0
        self._vz_prev = None
        self.pitch_max = 0.0
        self.roll_max = 0.0
        self.turn = [0.0, 0.0, 0]  # sum w_ref, sum w_meas, ticks with |w_ref| > 0.05
        self.w_cmd_max = 0.0
        self.contact_ratio_max = 0.0
        self.contact_ratio_at = 0.0
        # base drift from the start pose (a standing excavator: slides / yaws under the swing
        # reaction; the planner's truck clearance assumes the start pose)
        self.drift_xy_max = 0.0
        self.drift_yaw_max = 0.0
        # torque-mode joints: ticks whose command exceeded the effort limit (clamped)
        # and ticks held after an expiry
        self.torque_clamped_ticks = np.zeros(n, int)
        self.hold_ticks = np.zeros(n, int)
        self.held = np.zeros(n, bool)
        # contacts on the work-link colliders (they meet only trucks / other machines)
        self.work_contact = {"ticks": 0, "episodes": 0, "max_N": 0.0, "first_s": None,
                             "last_s": None, "worst_link": None, "worst_s": None}
        self._work_in = False

    # -- build
    def work_links_cad(self) -> list[str]:
        """CAD work links that get colliders (`clearance.WORK_LINKS`)."""
        from coaria.robots.clearance import work_links
        return [lk for lk in work_links(self.sim.spec.name) if lk in self.group_of]

    def add_entities(self, scene, gs, out_dir, particles: bool = False) -> None:
        """particles: the crawler and its plates do not couple with the MPM
        particles (`needs_coup=False`): the particles touch the tool proxy driven from the
        simulated tool link. The work links carry their CAD collision meshes (convex hulls),
        masked to meet only the trucks and other machines (`set_tool_masks`, docs/contacts.md)."""
        spec, p = self.sim.spec, self.p
        nc = {"needs_coup": False} if particles else {}
        path = out_dir / "urdf" / f"{spec.name}_physical.urdf"
        path.parent.mkdir(parents=True, exist_ok=True)
        lim = dict(zip(self.driven, self.tau_lim, strict=True))
        work = self.work_links_cad()
        cols = work_link_collisions(self.sim.kin, self.group_of, spec.urdf_text(), work)
        _write_atomic(path, crawler_urdf(spec.name, self.sim.kin, self.driven, self.group_of,
                                         self.props, p, spec.track_length, spec.track_gauge,
                                         lim, work_collisions=cols))
        self.entity = scene.add_entity(gs.morphs.URDF(file=str(path), visualization=False),
                                       material=gs.materials.Rigid(friction=p.friction, **nc))
        self.work_links = sorted(cols)
        set_tool_masks(self.entity, self.work_links)
        self.plates = [scene.add_entity(gs.morphs.Box(pos=self._park(k),
                                                      size=(self.plate_length,
                                                            p.track_width + 0.2, p.plate_thick),
                                                      fixed=True, visualization=False),
                                        material=gs.materials.Rigid(friction=p.friction, **nc))
                       for k in range(2)]

    euler = staticmethod(PhysicalSiteTruck.euler)

    @staticmethod
    def _park(k: int) -> tuple[float, float, float]:
        return (-150.0 - 6 * k, 40.0, -2.0)

    def post_build(self) -> None:
        e, p, spec = self.entity, self.p, self.sim.spec
        self.jdof = [e.get_joint(j).dofs_idx_local[0] for j in self.driven]
        rollers = roller_positions(spec.track_length, spec.track_gauge, p.roller_radius,
                                   p.n_rollers)
        self.left = [e.get_joint(nm).dofs_idx_local[0] for nm, s, _, _ in rollers if s == "left"]
        self.right = [e.get_joint(nm).dofs_idx_local[0] for nm, s, _, _ in rollers
                      if s == "right"]
        self.rdof = self.left + self.right
        self.roller_links = [e.get_link(nm).idx_local for nm, _, _, _ in rollers]
        self.work_idx = [e.get_link(nm).idx_local for nm in getattr(self, "work_links", [])]
        self.tool_idx = e.get_link(self.tool_link).idx
        self.mass = float(np.sum(_np(e.get_mass())))
        self.armature = _np(e.get_dofs_armature(self.jdof)).astype(float)
        nr = len(self.rdof)
        # P2 / P6: per-roller torque limit = drawbar W r / (2N), kv = limit / slip_rad
        self.roller_tau = p.drawbar * self.mass * GRAVITY * p.roller_radius / nr
        e.set_dofs_kv(np.full(nr, self.roller_tau / p.slip_rad), self.rdof)
        e.set_dofs_force_range(np.full(nr, -self.roller_tau), np.full(nr, self.roller_tau),
                               self.rdof)
        e.set_dofs_force_range(-self.tau_lim, self.tau_lim, self.jdof)
        self.plate_links = [b.base_link.idx for b in self.plates]
        self.plate_on = np.zeros(2, bool)
        self.reset()
        # PD gains from the mass matrix at the start pose (P5: omega 20 rad/s, critical damping)
        M = _np(e.get_mass_mat())
        self.Mii = np.array([M[i, i] for i in self.jdof])
        self.kp = self.Mii * p.omega ** 2
        self.kv = 2.0 * self.Mii * p.omega
        e.set_dofs_kp(self.kp, self.jdof)
        e.set_dofs_kv(self.kv, self.jdof)
        self._hold()

    def reset(self) -> None:
        sim, e = self.sim, self.entity
        x, y, yaw = sim.cfg.start
        e.set_pos(np.array([x, y, float(sim.gt.base_z) + 0.002]))
        e.set_quat(np.array([math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]))
        e.set_dofs_velocity(np.zeros(e.n_dofs))
        q0 = np.array([sim.q[j] for j in self.driven])
        e.set_dofs_position(q0, self.jdof)
        self.q_target = q0.copy()
        if self.plate_on.any():  # it stood on a heap: no plate stays there
            sim.scene.sim.rigid_solver.set_base_links_pos(
                np.array([self._park(k) for k in range(2)]), self.plate_links)
        self.supports_parked()
        self.yaw_fb.reset()
        self._reset_stats()
        self.loads = []
        self.v_edge_f = np.zeros(3)
        if hasattr(self, "kp"):
            self._hold()

    def _hold(self) -> None:
        """Hold the current targets (no motion), with the holding torque feed-forward."""
        ff = self.holding(self.sim.q, self.sim.base_T(), [])
        self.entity.control_dofs_position_velocity(self.q_target + ff / self.kp,
                                                   np.zeros(len(self.jdof)), self.jdof)
        self.entity.control_dofs_velocity(np.zeros(len(self.rdof)), self.rdof)

    # -- every tick
    def holding(self, q: dict, base_T: np.ndarray, loads) -> np.ndarray:
        return holding_torques(self.sim.kin, self.driven, q, base_T, self.props,
                               [(self.tool_link, x, f) for x, f in loads])

    def reaction(self, rep, pose, edge: np.ndarray, dt: float, parts=None) -> np.ndarray:
        """Apply the T0 tool reaction to the tool link for the next step (resisting only).
        `parts`: what the resistance model gave (`terrain.last_resistance`), None without a tool on
        the terrain; "simple" does not need it."""
        g = self.sim.spec.tool.geometry
        cxz = np.asarray(g.profile_xz).mean(0)
        centroid = pose.origin + pose.rotation @ np.array([cxz[0], 0.0, cxz[1]])
        m = self.p.tool_reaction_mass or self.mass
        a = min(dt / self.p.reaction_tau, 1.0) if self.p.reaction_tau > 0 else 1.0
        self.v_edge_f = self.v_edge_f + a * (np.asarray(pose.velocity, float) - self.v_edge_f)
        if self.sim.cfg.resistance != "simple":
            return self._wedge_reaction(rep, parts, pose, edge, centroid, dt)
        f, torque, self.loads = tool_reaction(rep, edge, centroid, pose.origin, pose.velocity,
                                              m, dt, self.p.reaction_clamp_w * self.mass
                                              * GRAVITY, v_dir=self.v_edge_f)
        n = float(np.linalg.norm(f))
        cap = self.reaction_last + self.p.reaction_rise_w * self.mass * GRAVITY
        if self.p.reaction_rise_w > 0 and n > cap:  # a smaller resisting force is always safe
            k = cap / n
            f, torque = f * k, torque * k
            self.loads = [(x, ff * k) for x, ff in self.loads]
            n = cap
        self.reaction_last = n
        self.reaction_max = max(self.reaction_max, n)
        if n > 0:
            self.sim.scene.sim.rigid_solver.apply_links_external_wrench(
                force=f[None], torque=torque[None], links_idx=[self.tool_idx])
        return f

    def _edge_mass(self, edge: np.ndarray, direction: np.ndarray) -> float:
        """Mass (kg) that a force on the cutting edge along `direction` (unit) moves when the
        joints give way: the work links through their joints and the whole machine, one after the
        other."""
        lever = holding_torques(self.sim.kin, self.driven, self.sim.q, self.sim.base_T(),
                                self.props, [(self.tool_link, edge, direction)], gravity=0.0)
        M = joint_mass_matrix(self.sim.kin, self.driven, self.sim.q, self.props, self.armature)
        return 1.0 / (1.0 / self.mass + float(lever @ np.linalg.solve(M, lever)))

    def _wedge_reaction(self, rep, parts, pose, edge, centroid, dt: float) -> np.ndarray:
        """`reaction` with a digging resistance other than "simple" (`parts.tool_wrench`): the
        limits hold for the resistance, not for the payload weight."""
        clamp, rise = (k * self.mass * GRAVITY for k in (self.p.reaction_clamp_w,
                                                         self.p.reaction_rise_w))
        v = np.asarray(pose.velocity, float)
        last = v if self.v_edge_last is None else self.v_edge_last
        self.v_edge_last = v
        mass = self.p.tool_reaction_mass or (lambda u: self._edge_mass(edge, u))
        w = tool_wrench(parts, rep.force_weight, edge, centroid, pose.origin, v, last,
                        self.v_edge_f, self.resist_last, mass, dt, clamp, rise or np.inf)
        self.loads = w.loads
        self.resist_last, self.resist_clamped = w.resistance, w.clamped
        self.reaction_last = n = float(np.linalg.norm(w.force))
        self.reaction_max = max(self.reaction_max, n)
        if n > 0:
            self.sim.scene.sim.rigid_solver.apply_links_external_wrench(
                force=w.force[None], torque=w.torque[None], links_idx=[self.tool_idx])
        return w.force

    def command(self, v: float, w: float, w_meas: float, rates: np.ndarray, dt: float) -> None:
        """Roller speeds for (v, w) with the yaw-rate feedback, and the joint PD targets: rate
        commands integrated within the joint limits and at most `joint_lead` ahead of the joint,
        offset by the holding torque / kp (gravity and the applied tool reaction)."""
        p, spec = self.p, self.sim.spec
        w_cmd = self.yaw_fb(w, w_meas, dt)
        self.w_cmd_max = max(self.w_cmd_max, abs(w_cmd))
        if abs(w) > 0.05:
            self.turn[0] += w
            self.turn[1] += w_meas
            self.turn[2] += 1
        r, g = p.roller_radius, spec.track_gauge
        self._rollers((v - w_cmd * g / 2) / r, (v + w_cmd * g / 2) / r)
        self._joint_targets(rates, dt)

    def command_tracks(self, w_left: float, w_right: float, rates: np.ndarray,
                       dt: float) -> None:
        """Joint-level command: roller speeds (rad/s) of the left / right
        track as they are (no yaw-rate feedback) and the work-joint rates."""
        self._rollers(w_left, w_right)
        self._joint_targets(rates, dt)

    def command_joints(self, values: np.ndarray, hold: bool | Sequence[bool], dt: float) -> None:
        """Joint-level work-joint command with a drive mode per joint, values in
        `roles` order: velocity -> rate (clipped to the joint speed), as `_joint_targets`;
        position -> target joint value (clipped to the limits), approached at most at the joint
        speed through the same PD; torque -> joint torque, clamped to the effort limit and
        applied as it is (no holding-torque feed-forward: gravity is the sender's).
        hold (the command expired or none arrived yet): position and torque joints hold the
        position they had when the hold began, with the PD and the effort limit (never zero
        torque); velocity joints get rate 0. One value, or one per joint. A simulator convention,
        not a safety function."""
        p, sim, spec = self.p, self.sim, self.sim.spec
        values = np.asarray(values, float)
        q = np.array([sim.q[j] for j in self.driven])
        lo = np.array([sim.kin.limits(j)[0] for j in self.driven])
        hi = np.array([sim.kin.limits(j)[1] for j in self.driven])
        speed = np.array([float(spec.joint_speed[r]) for r in self.roles])
        holds = np.broadcast_to(np.asarray(hold, bool), len(self.roles))
        rates = np.zeros(len(self.roles))
        torque = np.zeros(len(self.roles), bool)
        for i, mode in enumerate(self.modes):
            if mode == "velocity":
                rates[i] = float(np.clip(values[i], -speed[i], speed[i]))
                continue
            if holds[i]:
                if not self.held[i]:  # the hold begins here: keep this position
                    self.q_target[i] = q[i]
                self.held[i] = True
                self.hold_ticks[i] += 1
                continue
            self.held[i] = False
            if mode == "position":
                goal = float(np.clip(values[i], lo[i], hi[i]))
                err = goal - self.q_target[i]
                vmax = speed[i]
                acc = float(p.rate_accel.get(self.roles[i], 0.0)) if p.rate_accel else 0.0
                if acc > 0:  # slow down in time to stop at the goal (rate_accel ramps)
                    vmax = min(vmax, math.sqrt(2.0 * acc * abs(err)))
                rates[i] = float(np.clip(err / dt, -vmax, vmax))
            else:  # torque: the PD target follows the joint, so a hold starts where it is
                torque[i] = True
                self.q_target[i] = q[i]
        if p.rate_accel:
            acc = np.array([float(p.rate_accel.get(r, np.inf)) for r in self.roles])
            rates = self.rate_last + np.clip(rates - self.rate_last, -acc * dt, acc * dt)
            rates[torque] = 0.0
        self.rate_last = rates
        qt = np.clip(self.q_target + rates * dt, q - p.joint_lead, q + p.joint_lead)
        self.q_target = np.where(torque, self.q_target, np.clip(qt, lo, hi))
        ff = self.holding(sim.q, sim.base_T(), self.loads)
        self.ff_max = np.maximum(self.ff_max, np.abs(ff))
        pd = np.flatnonzero(~torque)
        jdof = np.asarray(self.jdof)
        if len(pd):
            write_dofs(self.entity.control_dofs_position_velocity, jdof[pd],
                       (self.q_target + ff / self.kp)[pd], rates[pd])
        tq = np.flatnonzero(torque)
        if len(tq):
            tau = np.clip(values[tq], -self.tau_lim[tq], self.tau_lim[tq])
            self.torque_clamped_ticks[tq] += np.abs(values[tq]) > self.tau_lim[tq]
            write_dofs(self.entity.control_dofs_force, jdof[tq], tau)

    def command_drive(self, lay, drives: dict, values: np.ndarray, hold: bool | Sequence[bool],
                      w_meas: float, dt: float) -> None:
        """Joint-level command of a custom machine: drives by `lay.steering`
        (skid: the left / right roller speeds as they are; articulated: the `drive` speed with
        the yaw rate of the articulation angle through the yaw-rate feedback, the rollers
        standing in for the wheels; none: rollers held at 0) and `command_joints`."""
        if lay.steering == "skid":
            self._rollers(float(drives.get(lay.names[0], 0.0)),
                          float(drives.get(lay.names[1], 0.0)))
        elif lay.steering == "articulated":
            from coaria.backends.site_joint import articulated_yaw_rate
            v = lay.radius * float(drives.get("drive", 0.0))
            w = articulated_yaw_rate(lay, v, float(self.sim.q.get(lay.steer_joint, 0.0)))
            w_cmd = self.yaw_fb(w, w_meas, dt)
            self.w_cmd_max = max(self.w_cmd_max, abs(w_cmd))
            r, g = self.p.roller_radius, self.sim.spec.track_gauge
            self._rollers((v - w_cmd * g / 2) / r, (v + w_cmd * g / 2) / r)
        else:
            self._rollers(0.0, 0.0)
        self.command_joints(values, hold, dt)

    def _rollers(self, wl: float, wr: float) -> None:
        n = len(self.left)
        write_dofs(self.entity.control_dofs_velocity, self.rdof, np.array([wl] * n + [wr] * n))

    def track_velocity(self) -> tuple[float, float]:
        """Mean roller speed (rad/s) of the left and right track."""
        dq = _np(self.entity.get_dofs_velocity(self.rdof))
        n = len(self.left)
        return float(np.mean(dq[:n])), float(np.mean(dq[n:]))

    def joint_velocity(self) -> np.ndarray:
        """Work-joint velocities (rad/s) in `roles` order."""
        return _np(self.entity.get_dofs_velocity(self.jdof))

    def _joint_targets(self, rates: np.ndarray, dt: float) -> None:
        p, sim = self.p, self.sim
        q = np.array([sim.q[j] for j in self.driven])
        lo = np.array([sim.kin.limits(j)[0] for j in self.driven])
        hi = np.array([sim.kin.limits(j)[1] for j in self.driven])
        if p.rate_accel:
            acc = np.array([float(p.rate_accel.get(r, np.inf)) for r in self.roles])
            rates = self.rate_last + np.clip(np.asarray(rates, float) - self.rate_last,
                                             -acc * dt, acc * dt)
        self.rate_last = np.asarray(rates, float)
        qt = np.clip(self.q_target + rates * dt, q - p.joint_lead, q + p.joint_lead)
        self.q_target = np.clip(qt, lo, hi)
        ff = self.holding(sim.q, sim.base_T(), self.loads)
        self.ff_max = np.maximum(self.ff_max, np.abs(ff))
        write_dofs(self.entity.control_dofs_position_velocity, self.jdof,
                   self.q_target + ff / self.kp, rates)

    def supports_parked(self) -> None:
        self.plate_on, self.plate_top = np.zeros(2, bool), np.zeros(2)
        self._hold_at = SupportHold(0.1)

    def update_support(self, terrain, T_base: np.ndarray) -> None:
        p, spec = self.p, self.sim.spec
        if not p.plates:
            return
        prev = np.where(self.plate_on, self.plate_top, terrain.ground_level)
        active, top, centre, quat, target = track_plate_poses(
            terrain, T_base, spec.track_gauge, p.track_width,
            self.plate_length, p.plate_thick, p.plate_threshold, prev, p.plate_rise, self._park,
            sample_length=spec.track_length + 2 * p.roller_radius, tracks=on_tracks(spec))
        if active.any():
            self.plate_ticks += 1
        if np.any(active & (top < target - 1e-9)):
            self.plate_rise_ticks += 1
        if not active.any() and not self.plate_on.any():
            return
        self.plate_on, self.plate_top = active, top
        if getattr(terrain, "pit_box", None) is not None and not self._hold_at.moved(centre, quat):
            return
        solver = self.sim.scene.sim.rigid_solver
        solver.set_base_links_pos(centre, self.plate_links)
        solver.set_base_links_quat(quat, self.plate_links)

    def read(self, t: float) -> dict:
        """State after a step: base pose T, forward speed, yaw rate, joint values and torques,
        and the per-tick statistics (vertical acceleration, roller saturation, contacts)."""
        e, dt = self.entity, self.sim.dt
        pos = _np(e.get_pos()).astype(float)
        qw = _np(e.get_quat()).astype(float)
        # unit quaternion: the float32 one of Genesis gives a slightly scaled R, which a
        # rotation-vector of the tool proxy motion (tool_plates.rotvec) cannot take
        R = _quat_wxyz_to_R(qw / np.linalg.norm(qw))
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R, pos
        vel = _np(e.get_vel())
        ang = _np(e.get_ang())
        q = _np(e.get_dofs_position(self.jdof))
        tau = e.get_dofs_control_force(self.jdof)
        if tau is not None:
            self.ticks += 1
            self.tau_last = _np(tau).astype(float)
            self.tau_max = np.maximum(self.tau_max, np.abs(self.tau_last))
            self.sat_ticks += np.abs(self.tau_last) >= 0.999 * self.tau_lim
            tr = e.get_dofs_control_force(self.rdof)
            if tr is not None and np.any(np.abs(_np(tr)) >= 0.999 * self.roller_tau):
                self.roller_sat_ticks += 1
            if self._vz_prev is not None:
                az = (float(vel[2]) - self._vz_prev) / dt
                self.az_sq += az * az
                if abs(az) > self.az_max:
                    self.az_max, self.az_max_at = abs(az), (t, float(pos[0]), float(pos[1]))
            # net contact forces: the work links every tick (any force there is a contact
            # with a truck / machine), the rollers every 5th (P2: spikes)
            fc_all = (_np(e.get_links_net_contact_force())
                      if self.work_idx or self.ticks % 5 == 0 else None)
            if self.work_idx:
                self._work_contacts(t, fc_all[self.work_idx])
            if self.ticks % 5 == 0:
                fc = fc_all[self.roller_links]
                ratio = float(np.linalg.norm(fc, axis=1).max()) / (
                    self.mass * GRAVITY / len(self.roller_links))
                if ratio > self.contact_ratio_max:
                    self.contact_ratio_max, self.contact_ratio_at = ratio, t
        self._vz_prev = float(vel[2])
        yaw, pitch, roll = PhysicalSiteTruck.euler(T)
        self.pitch_max = max(self.pitch_max, abs(pitch))
        self.roll_max = max(self.roll_max, abs(roll))
        x0, y0, yaw0 = self.sim.cfg.start
        self.drift_xy_max = max(self.drift_xy_max, math.hypot(pos[0] - x0, pos[1] - y0))
        self.drift_yaw_max = max(self.drift_yaw_max,
                                 abs((yaw - yaw0 + math.pi) % (2 * math.pi) - math.pi))
        return {"T": T, "v": float(vel @ R[:, 0]), "w": float(ang[2]),
                "q": dict(zip(self.driven, (float(v) for v in q), strict=True)), "vel": vel}

    WORK_CONTACT_MIN_N = 1.0  # N: net contact force on a work link counted as a contact

    def _work_contacts(self, t: float, f: np.ndarray) -> None:
        n = np.linalg.norm(np.asarray(f, float).reshape(-1, 3), axis=1)
        k = int(np.argmax(n)) if len(n) else -1
        wc = self.work_contact
        if k >= 0 and n[k] > self.WORK_CONTACT_MIN_N:
            wc["ticks"] += 1
            if not self._work_in:
                wc["episodes"] += 1
            self._work_in = True
            wc["first_s"] = round(t, 2) if wc["first_s"] is None else wc["first_s"]
            wc["last_s"] = round(t, 2)
            if n[k] > wc["max_N"]:
                wc.update(max_N=round(float(n[k]), 1), worst_link=self.work_links[k],
                          worst_s=round(t, 2))
        else:
            self._work_in = False

    def work_contact_summary(self) -> dict:
        """Contacts the physics engine reported on the work-link colliders (net contact force
        above `WORK_CONTACT_MIN_N`; the colliders meet only trucks and other machines,
        `set_tool_masks`)."""
        return {"links": list(getattr(self, "work_links", [])), **self.work_contact,
                "min_force_N": self.WORK_CONTACT_MIN_N}

    def _drive_summary(self) -> dict:
        """Drive modes and the torque clamp / hold counts of a custom machine ({} for
        the built-in machines, whose report stays as it was)."""
        if self.sim.spec.kind != "custom":
            return {}
        roles = self.roles
        return {"joint_mode": dict(zip(roles, self.modes, strict=True)),
                "torque_clamped_ticks": dict(zip(roles, self.torque_clamped_ticks.tolist(),
                                                 strict=True)),
                "hold_ticks": dict(zip(roles, self.hold_ticks.tolist(), strict=True))}

    def summary(self) -> dict:
        p = self.p
        n = max(self.ticks, 1)
        tr = self.turn
        roles = self.roles
        return {
            "model": (f"crawler: {p.n_rollers} driven {p.roller_shape} rollers per side (skid steering, "
                      "yaw-rate feedback), one support plate per track, driven joints as PD + "
                      "holding-torque feed-forward"),
            "mass_kg": round(getattr(self, "mass", 0.0), 1),
            "joint_torque_limit_Nm": dict(zip(roles, self.tau_lim.tolist(), strict=True)),
            "joint_torque_max_Nm": dict(zip(roles, np.round(self.tau_max, 1).tolist(),
                                            strict=True)),
            "joint_saturated_ticks": dict(zip(roles, self.sat_ticks.tolist(), strict=True)),
            "joint_holding_ff_max_Nm": dict(zip(roles, np.round(self.ff_max, 1).tolist(),
                                                strict=True)),
            "joint_kp": dict(zip(roles, np.round(getattr(self, "kp", np.zeros(len(roles))),
                                                 1).tolist(), strict=True)),
            "joint_kv": dict(zip(roles, np.round(getattr(self, "kv", np.zeros(len(roles))),
                                                 1).tolist(), strict=True)),
            "ticks": self.ticks,
            "roller_torque_limit_Nm": round(getattr(self, "roller_tau", 0.0), 1),
            "roller_saturated_ticks": self.roller_sat_ticks,
            "roller_contact_max_over_static": round(self.contact_ratio_max, 2),
            "roller_contact_max_at_s": round(self.contact_ratio_at, 2),
            "turn_ratio": (round(tr[1] / tr[0], 3) if tr[2] and abs(tr[0]) > 1e-9 else None),
            "turn_ticks": tr[2], "yaw_cmd_max_rad_s": round(self.w_cmd_max, 3),
            "az_max_m_s2": round(self.az_max, 2),
            "az_max_at": [round(v, 2) for v in self.az_max_at],
            "az_rms_m_s2": round(math.sqrt(self.az_sq / n), 3),
            "pitch_max_deg": round(math.degrees(self.pitch_max), 2),
            "roll_max_deg": round(math.degrees(self.roll_max), 2),
            # from the start pose (meaningful for a standing machine, e.g. the fleet excavator)
            "base_drift_max_m": round(self.drift_xy_max, 4),
            "base_yaw_drift_max_deg": round(math.degrees(self.drift_yaw_max), 3),
            "work_contacts": self.work_contact_summary(),
            **self._drive_summary(),
            "plates": p.plates, "plate_threshold_m":
                p.plate_threshold if math.isfinite(p.plate_threshold) else None,
            "plate_rise_m_per_tick": p.plate_rise,
            "plate_active_ticks": self.plate_ticks, "plate_rise_limited_ticks":
                self.plate_rise_ticks,
            "friction": p.friction,
            "reaction_clamp_N": round(p.reaction_clamp_w * getattr(self, "mass", 0.0) * GRAVITY,
                                      1),
            "reaction_max_N": round(self.reaction_max, 1),
        }
